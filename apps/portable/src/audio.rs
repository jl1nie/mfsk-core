// SPDX-License-Identifier: GPL-3.0-only
//! A radio's USB sound card (the QDX's is 48 ksps stereo; the IC-705's 48 ksps too) through `arecord` / `aplay` as child processes: no audio crate, no link against libasound.
//! The commands are data (`Command`), so a test substitutes a shell that makes or swallows raw samples, and a board's device name is a setting, not code.
//!
//! The device is opened through ALSA's `plughw:` layer by default, which converts the card's own format (24-bit, say) to the 16-bit stereo asked for here; `-t raw -f S16_LE -r 48000 -c 2`.
//! **Not run against a sound card** (this machine has none, 2026-12-09); the filters and the process plumbing are tested.

use std::io::{Read, Write};
use std::process::{Child, ChildStdin, ChildStdout, Command as Proc, Stdio};
use std::sync::mpsc::{Receiver, sync_channel};
use std::time::Duration;

/// The card's rate and the decoder's.
pub const CARD_RATE: usize = 48_000;
pub const DECODER_RATE: usize = 8_000;
const RATIO: usize = CARD_RATE / DECODER_RATE;
/// FIR length: 8 kHz audio needs 4 kHz of it kept and the image at 8 - 3 = 5 kHz gone; 6 taps per output at 16 taps' width is plenty at this transition band.
const TAPS: usize = 97;
/// Pass edge (Hz, half-amplitude point of the windowed sinc): 3.6 kHz leaves FT8's 3 kHz and rejects 4 kHz (the decoder's Nyquist) and above.
const CUTOFF_HZ: f64 = 3_600.0;

fn kernel() -> [f32; TAPS] {
    let mut h = [0f32; TAPS];
    let (m, fc) = ((TAPS - 1) as f64 / 2.0, CUTOFF_HZ / CARD_RATE as f64);
    let mut sum = 0.0;
    for (i, t) in h.iter_mut().enumerate() {
        let x = i as f64 - m;
        let sinc = if x == 0.0 {
            2.0 * fc
        } else {
            (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x)
        };
        let w = 0.54 - 0.46 * (2.0 * std::f64::consts::PI * i as f64 / (TAPS - 1) as f64).cos();
        *t = (sinc * w) as f32;
        sum += sinc * w;
    }
    for t in &mut h {
        *t /= sum as f32;
    }
    h
}

/// 48 kHz mono -> 8 kHz: a FIR low-pass, then every 6th sample. Streaming: the history is kept between calls.
pub struct Down6 {
    h: [f32; TAPS],
    hist: Vec<f32>,
    phase: usize,
}

impl Default for Down6 {
    fn default() -> Self {
        Self::new()
    }
}

impl Down6 {
    pub fn new() -> Self {
        Down6 {
            h: kernel(),
            hist: vec![0.0; TAPS - 1],
            phase: 0,
        }
    }
    pub fn process(&mut self, src: &[i16], out: &mut Vec<i16>) {
        self.hist.extend(src.iter().map(|&s| s as f32));
        let mut i = self.phase;
        while i + TAPS <= self.hist.len() {
            let acc: f32 = self.hist[i..i + TAPS]
                .iter()
                .zip(&self.h)
                .map(|(a, b)| a * b)
                .sum();
            out.push(acc.round().clamp(-32768.0, 32767.0) as i16);
            i += RATIO;
        }
        // keep what the next output needs
        let drop = i.min(self.hist.len() - (TAPS - 1));
        self.hist.drain(..drop);
        self.phase = i - drop;
    }
}

/// 8 kHz -> 48 kHz: zero-stuff by 6, the same low-pass, gain 6.
pub struct Up6 {
    h: [f32; TAPS],
    hist: Vec<f32>,
}

impl Default for Up6 {
    fn default() -> Self {
        Self::new()
    }
}

impl Up6 {
    pub fn new() -> Self {
        Up6 {
            h: kernel(),
            hist: vec![0.0; TAPS - 1],
        }
    }
    pub fn process(&mut self, src: &[i16], out: &mut Vec<i16>) {
        for &s in src {
            self.hist.push(s as f32 * RATIO as f32);
            self.hist.extend([0.0; RATIO - 1]);
        }
        let n = self.hist.len() - (TAPS - 1);
        for i in 0..n {
            let acc: f32 = self.hist[i..i + TAPS]
                .iter()
                .zip(&self.h)
                .map(|(a, b)| a * b)
                .sum();
            out.push(acc.round().clamp(-32768.0, 32767.0) as i16);
        }
        self.hist.drain(..n);
    }
}

/// A program and its arguments.
#[derive(Clone, Debug)]
pub struct Command {
    pub program: String,
    pub args: Vec<String>,
}

impl Command {
    /// `arecord` of `device` (`plughw:CARD=QDX,DEV=0`, `default`): raw 16-bit stereo at 48 kHz.
    pub fn arecord(device: &str) -> Self {
        Self::alsa("arecord", device)
    }
    pub fn aplay(device: &str) -> Self {
        Self::alsa("aplay", device)
    }
    fn alsa(program: &str, device: &str) -> Self {
        let args = [
            "-q", "-D", device, "-t", "raw", "-f", "S16_LE", "-r", "48000", "-c", "2",
        ];
        Command {
            program: program.into(),
            args: args.iter().map(|s| s.to_string()).collect(),
        }
    }
    /// For tests and unusual setups: a shell line.
    pub fn sh(line: &str) -> Self {
        Command {
            program: "sh".into(),
            args: vec!["-c".into(), line.into()],
        }
    }
}

/// A source of 8 kHz mono audio that arrives with the clock (a sound card, a network stream).
pub trait AudioIn: Send {
    /// Up to `n` samples, waiting at most `wait` for them; fewer if the source was slow (the caller pads and counts), none if it stopped.
    fn read(&mut self, n: usize, wait: Duration) -> Vec<i16>;
    /// Drop what is queued (audio older than now is not the slot's); how many samples.
    fn flush(&mut self) -> usize;
    /// Position the stream at the UTC instant `utc_ms` (a slot's boundary): what is read next starts there. A source that knows where its samples were made drops what is
    /// older and keeps what is newer (a packet that arrived a few ms after the boundary is the slot's first); one that does not flushes.
    fn seek(&mut self, _utc_ms: i64) -> usize {
        self.flush()
    }
    /// Samples lost so far (a queue that overflowed, packets that never came).
    fn dropped(&self) -> u64;
}

/// A sink for 8 kHz mono audio, played in real time: `write` blocks when the device's buffer is full (that is the pacing).
pub trait AudioOut: Send {
    fn write(&mut self, samples: &[i16]) -> Result<(), String>;
    /// How long after `write` returns the first sample is heard on the air (the device's buffer): a frame is written this long before it is due.
    fn lead_ms(&self) -> i64;
}

/// The queue between a reader thread and the engine: chunks in, `read` / `flush` / `seek` out. Every chunk carries the index of its first sample in the stream, so a lost chunk
/// is a gap of zeros, not a shift. Bounded: a full queue drops the new chunk and counts it, never waits.
pub struct ChunkQueue {
    rx: Receiver<(u64, Vec<i16>)>,
    pending: Vec<i16>,
    /// Stream index of `pending[0]`.
    start_k: u64,
    /// Samples before this index are dropped as they come.
    skip_to: u64,
    pub dropped: std::sync::Arc<std::sync::atomic::AtomicU64>,
}

/// The sending end, for the reader thread.
pub struct ChunkSink {
    tx: std::sync::mpsc::SyncSender<(u64, Vec<i16>)>,
    dropped: std::sync::Arc<std::sync::atomic::AtomicU64>,
    /// The stream index of the next sample pushed.
    next_k: u64,
}

impl ChunkSink {
    /// Samples that never arrived (a lost packet), counted with the dropped ones.
    pub fn count_lost(&self, n: u64) {
        self.dropped
            .fetch_add(n, std::sync::atomic::Ordering::Relaxed);
    }
    /// Whether the reading end is gone.
    pub fn is_closed(&self) -> bool {
        matches!(
            self.tx.try_send((0, vec![])),
            Err(std::sync::mpsc::TrySendError::Disconnected(_))
        )
    }
    /// Samples pushed so far: the stream index of the next one.
    pub fn count(&self) -> u64 {
        self.next_k
    }
    pub fn push(&mut self, c: Vec<i16>) {
        let n = c.len() as u64;
        let k = self.next_k;
        self.next_k += n;
        if self.tx.try_send((k, c)).is_err() {
            self.dropped
                .fetch_add(n, std::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// Queue depth, in chunks of about 20 ms: 10 s of audio.
const QUEUE: usize = 500;

impl ChunkQueue {
    pub fn new() -> (ChunkSink, ChunkQueue) {
        let (tx, rx) = sync_channel::<(u64, Vec<i16>)>(QUEUE);
        let dropped = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
        (
            ChunkSink {
                tx,
                dropped: dropped.clone(),
                next_k: 0,
            },
            ChunkQueue {
                rx,
                pending: vec![],
                start_k: 0,
                skip_to: 0,
                dropped,
            },
        )
    }

    fn end_k(&self) -> u64 {
        self.start_k + self.pending.len() as u64
    }

    fn absorb(&mut self, mut k: u64, mut v: Vec<i16>) {
        let end = self.end_k();
        if k < end {
            let d = ((end - k) as usize).min(v.len());
            v.drain(..d);
            k += d as u64;
        }
        if v.is_empty() {
            return;
        }
        if k > end {
            // a chunk the queue dropped: the timeline keeps its place
            self.pending
                .resize(self.pending.len() + (k - end) as usize, 0);
        }
        self.pending.extend(v);
        self.apply_skip();
    }

    fn apply_skip(&mut self) {
        if self.start_k < self.skip_to {
            let d = ((self.skip_to - self.start_k) as usize).min(self.pending.len());
            self.pending.drain(..d);
            self.start_k += d as u64;
            if self.pending.is_empty() {
                self.start_k = self.start_k.max(self.skip_to);
            }
        }
    }

    /// Everything queued so far into `pending`.
    fn take_all(&mut self) {
        while let Ok((k, v)) = self.rx.try_recv() {
            self.absorb(k, v);
        }
    }

    /// The stream index of the next sample `read` would return.
    pub fn position(&self) -> u64 {
        self.start_k
    }

    /// Drop everything before stream index `k` (what is queued, and what comes): how many samples.
    pub fn skip_to(&mut self, k: u64) -> usize {
        self.take_all();
        let before = self.pending.len();
        self.skip_to = self.skip_to.max(k);
        self.apply_skip();
        before - self.pending.len()
    }
}

impl AudioIn for ChunkQueue {
    fn read(&mut self, n: usize, wait: Duration) -> Vec<i16> {
        let deadline = std::time::Instant::now() + wait;
        while self.pending.len() < n {
            let left = deadline.saturating_duration_since(std::time::Instant::now());
            match self.rx.recv_timeout(left) {
                Ok((k, v)) => self.absorb(k, v),
                Err(_) => break,
            }
        }
        let k = n.min(self.pending.len());
        self.start_k += k as u64;
        self.pending.drain(..k).collect()
    }

    fn flush(&mut self) -> usize {
        self.take_all();
        let n = self.pending.len();
        self.skip_to = self.skip_to.max(self.end_k());
        self.apply_skip();
        n
    }

    fn dropped(&self) -> u64 {
        self.dropped.load(std::sync::atomic::Ordering::Relaxed)
    }
}

/// The card's receive audio as 8 kHz mono chunks. A reader thread drains the child's pipe (a stalled decoder must not stall the card: the pipe would fill and samples be lost
/// in the kernel unseen) into a bounded queue; when the queue is full the new chunk is dropped and counted, not waited for.
pub struct Capture {
    child: Child,
    q: ChunkQueue,
}

impl Capture {
    pub fn spawn(cmd: &Command) -> Result<Self, String> {
        let mut child = Proc::new(&cmd.program)
            .args(&cmd.args)
            .stdout(Stdio::piped())
            .stdin(Stdio::null())
            .spawn()
            .map_err(|e| format!("{}: {e}", cmd.program))?;
        let mut out: ChildStdout = child.stdout.take().ok_or("no stdout")?;
        let (mut sink, q) = ChunkQueue::new();
        std::thread::Builder::new()
            .name("capture".into())
            .spawn(move || {
                let mut down = Down6::new();
                let mut buf = vec![0u8; 4 * 960]; // 960 stereo frames = 20 ms
                let mut carry: Vec<u8> = vec![];
                loop {
                    let n = match out.read(&mut buf) {
                        Ok(0) | Err(_) => return,
                        Ok(n) => n,
                    };
                    carry.extend_from_slice(&buf[..n]);
                    let frames = carry.len() / 4;
                    let mono: Vec<i16> = carry[..frames * 4]
                        .as_chunks::<4>()
                        .0
                        .iter()
                        .map(|f| {
                            ((i16::from_le_bytes([f[0], f[1]]) as i32
                                + i16::from_le_bytes([f[2], f[3]]) as i32)
                                / 2) as i16
                        })
                        .collect();
                    carry.drain(..frames * 4);
                    let mut o = vec![];
                    down.process(&mono, &mut o);
                    sink.push(o);
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(Capture { child, q })
    }
}

impl AudioIn for Capture {
    fn read(&mut self, n: usize, wait: Duration) -> Vec<i16> {
        self.q.read(n, wait)
    }
    fn flush(&mut self) -> usize {
        self.q.flush()
    }
    fn dropped(&self) -> u64 {
        self.q.dropped()
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// The card's transmit audio: 8 kHz mono in, 48 kHz stereo to `aplay`. Streamed: the process is kept open and silence is written between frames (the IC-705 measurement in
/// `IC705_NETWORK_REMOTE.md`: audio sent only while keyed left the radio's buffer empty and the transmitter's products 10 dB worse).
pub struct Playback {
    child: Child,
    stdin: Option<ChildStdin>,
    up: Up6,
}

impl Playback {
    pub fn spawn(cmd: &Command) -> Result<Self, String> {
        let mut child = Proc::new(&cmd.program)
            .args(&cmd.args)
            .stdin(Stdio::piped())
            .spawn()
            .map_err(|e| format!("{}: {e}", cmd.program))?;
        let stdin = child.stdin.take().ok_or("no stdin")?;
        Ok(Playback {
            child,
            stdin: Some(stdin),
            up: Up6::new(),
        })
    }
    /// Write 8 kHz samples (blocks when the card's buffer is full: that is the pacing).
    pub fn write(&mut self, samples: &[i16]) -> Result<(), String> {
        let mut o = Vec::with_capacity(samples.len() * RATIO);
        self.up.process(samples, &mut o);
        let mut bytes = Vec::with_capacity(o.len() * 4);
        for s in o {
            bytes.extend_from_slice(&s.to_le_bytes());
            bytes.extend_from_slice(&s.to_le_bytes());
        }
        self.stdin
            .as_mut()
            .ok_or("playback finished")?
            .write_all(&bytes)
            .map_err(|e| format!("playback: {e}"))
    }
}

impl AudioOut for Playback {
    fn write(&mut self, samples: &[i16]) -> Result<(), String> {
        Playback::write(self, samples)
    }
    /// `aplay`'s buffer, asked for as 150 ms (`radio.rs`): an assumption, not read back from the card.
    fn lead_ms(&self) -> i64 {
        150
    }
}

impl Playback {
    /// Close the pipe and wait for `aplay` to play what it was given.
    pub fn finish(mut self) {
        drop(self.stdin.take());
        let _ = self.child.wait();
    }
}

impl Drop for Playback {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(hz: f64, rate: usize, n: usize, amp: f64) -> Vec<i16> {
        (0..n)
            .map(|i| {
                (amp * (2.0 * std::f64::consts::PI * hz * i as f64 / rate as f64).sin()) as i16
            })
            .collect()
    }
    fn rms(x: &[i16]) -> f64 {
        (x.iter().map(|&s| (s as f64).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    }

    /// The passband keeps its level and what the 8 kHz decoder would fold back (a tone at 5 kHz folds to 3 kHz) is gone.
    #[test]
    fn down6_passes_the_signal_and_rejects_the_alias() {
        for (hz, lo, hi) in [
            (1_000.0, 0.95, 1.05),
            (3_000.0, 0.9, 1.1),
            (5_000.0, 0.0, 0.02),
            (9_000.0, 0.0, 0.02),
        ] {
            let mut d = Down6::new();
            let mut o = vec![];
            d.process(&tone(hz, CARD_RATE, 48_000, 10_000.0), &mut o);
            // the history starts as silence: every input sample yields its output (the filter delays by (TAPS-1)/2 input samples, 8 of the 8 kHz ones)
            assert_eq!(o.len(), 8_000, "{hz}: the count");
            let g = rms(&o[200..]) / (10_000.0 / 2f64.sqrt());
            assert!(g >= lo && g <= hi, "{hz} Hz: gain {g}");
        }
    }

    /// One call or many: the same samples (the state is carried).
    #[test]
    fn down6_is_the_same_in_pieces() {
        let x = tone(1_500.0, CARD_RATE, 9_600, 8_000.0);
        let (mut a, mut b) = (vec![], vec![]);
        Down6::new().process(&x, &mut a);
        let mut d = Down6::new();
        for c in x.chunks(777) {
            d.process(c, &mut b);
        }
        assert_eq!(a, b);
    }

    #[test]
    fn up6_then_down6_returns_the_tone() {
        let x = tone(1_500.0, DECODER_RATE, 8_000, 8_000.0);
        let (mut u, mut d) = (vec![], vec![]);
        Up6::new().process(&x, &mut u);
        assert_eq!(u.len(), x.len() * RATIO);
        // the image at 8 - 1.5 = 6.5 kHz is down: the 48 kHz tone is mostly the 1.5 kHz one
        let g = rms(&u[400..]) / (8_000.0 / 2f64.sqrt());
        assert!((0.95..1.05).contains(&g), "{g}");
        Down6::new().process(&u, &mut d);
        let g2 = rms(&d[200..d.len() - 100]) / (8_000.0 / 2f64.sqrt());
        assert!((0.9..1.1).contains(&g2), "{g2}");
    }

    /// A child that writes 1 s of 48 kHz stereo (left a 1 kHz tone, right silence): mono is the mean, at 8 kHz, in order.
    #[test]
    fn capture_reads_a_child_processs_stereo_as_8k_mono() {
        let mut raw = Vec::new();
        for s in tone(1_000.0, CARD_RATE, 48_000, 10_000.0) {
            raw.extend_from_slice(&s.to_le_bytes());
            raw.extend_from_slice(&0i16.to_le_bytes());
        }
        let p = std::env::temp_dir().join(format!("mfskp-audio-{}.raw", std::process::id()));
        std::fs::write(&p, &raw).unwrap();
        let mut c = Capture::spawn(&Command::sh(&format!("cat {}", p.display()))).unwrap();
        let got = c.read(7_000, Duration::from_secs(5));
        assert_eq!(got.len(), 7_000);
        // left alone at 10 000 averaged with silence: amplitude 5 000
        let g = rms(&got[200..]) / (5_000.0 / 2f64.sqrt());
        assert!((0.95..1.05).contains(&g), "{g}");
        assert_eq!(c.dropped(), 0);
        // the child ended: what is left is what it made, then nothing, and `read` does not hang
        let rest = c.read(100_000, Duration::from_millis(300));
        assert!(rest.len() <= 1_000, "{}", rest.len());
        let _ = std::fs::remove_file(p);
    }

    /// A program that does not exist is an error at once, not a silent source.
    #[test]
    fn a_missing_program_is_an_error() {
        assert!(
            Capture::spawn(&Command {
                program: "no-such-arecord".into(),
                args: vec![]
            })
            .is_err()
        );
    }

    /// Playback writes 48 kHz stereo: 8 000 samples in, 6 x 4 bytes each out, the two channels equal.
    #[test]
    fn playback_writes_stereo_at_six_times_the_rate() {
        let p = std::env::temp_dir().join(format!("mfskp-play-{}.raw", std::process::id()));
        let mut pb = Playback::spawn(&Command::sh(&format!("cat > {}", p.display()))).unwrap();
        pb.write(&tone(1_500.0, DECODER_RATE, 8_000, 8_000.0))
            .unwrap();
        pb.finish();
        let bytes = std::fs::read(&p).unwrap();
        assert_eq!(bytes.len(), 8_000 * RATIO * 4);
        assert!(
            bytes.as_chunks::<4>().0.iter().all(|f| f[..2] == f[2..]),
            "the channels differ"
        );
        let _ = std::fs::remove_file(p);
    }
}

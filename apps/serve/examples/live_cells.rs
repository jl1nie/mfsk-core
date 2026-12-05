// SPDX-License-Identifier: GPL-3.0-only
//! The FT8 cells flow on **live IQ**, timed against UTC: a SpyServer's IQ (`sdr-io`), one channel's continuous 12 kHz audio cut into slots on UTC the way
//! mfsk-skimmer cuts them (`IqReceiver`; the UTC of IQ sample 0 is the minimum over 30 s of `arrival - samples / rate`, `sdr_io::anchor`), taken to 8 kHz
//! (a polyphase low-pass of its own: `LinearResamplerI16To8k` interpolates and leaves images, `docs/notes/FT8_REPLY_TIMELINE.md` section 8.8), and fed to
//! `mfsk-serve`'s slot steps in 100 ms chunks as soon as each is complete: `slot_sic` once 13.4 s of the slot are in (no emit, `slot_driver.py`'s default),
//! `slot_finish` at 15.0 s. The steps run on their own thread, so the IQ is read while they work.
//!
//! ```sh
//! cargo run --release -p mfsk-serve --example live_cells -- --server HOST:PORT --dial 7074000 [--minutes 6] [--sic 13.4] [--ladder-ap] [--iq8k] \
//!     [--ntp HOST] [--wav DIR] [--record FILE] [--record-iq FILE]
//! cargo run --release -p mfsk-serve --example live_cells -- --replay FILE | --replay-iq FILE [--fast] [--iq8k] [--sic S] [--ladder-ap] [--wav DIR]
//! ```
//!
//! `--iq8k`: the 8 kHz audio straight from the IQ (`IqToAudio::with_audio_rate(.., AudioRate::Hz8000)`, fed the same IQ beside the receiver)
//! instead of the receiver's 12 kHz taken down by the polyphase below. `--record FILE` / `--replay FILE`: the receiver's 12 kHz audio before any
//! gain, with the UTC of its runs (the slicing and the steps see the same input again). `--record-iq FILE` / `--replay-iq FILE`: the IQ itself
//! with each message's arrival time, so either path (`--iq8k` or not) runs again on the identical IQ, the anchor included.
//!
//! It never tunes the device: the IQ centre is the device's centre as the server reports it, the smallest rate that holds the channel. Times are
//! `sdr_io::clock::now_ns` (the system clock, or with `--ntp` the system clock plus the offset measured against that server) minus the slot's UTC boundary.
//! stdout, per slot: `SLOT <hhmmss> decodes <n> chunk_late med/max <ms> sic <start> <end> finish <end> last_decode <s> dt_med <s> peak <i16>` and a `D` line
//! per decode (`<hhmmss> <in hand, s after the boundary> <freq> <dt> <snr> <where> <text>`); `--wav DIR` also writes each slot's 12 kHz audio as
//! `yymmdd_hhmmss.wav` (the slot as cut: a reference decoder run on it sees what the cells flow saw). What the anchor cannot see, the SpyServer's
//! own fixed latency, makes every boundary late by that much and every DT larger by it: `dt_med` is the check.

use mfsk_core::iq::{AudioRate, IqReceiver, IqSampleFormat, IqStream, IqToAudio};
use mfsk_serve::{Server, base64_encode};
use sdr_io::anchor::AnchorEstimate;
use sdr_io::clock;
use sdr_io::spyserver::{
    CMD_HELLO, CMD_PING, Conn, Device, FORMAT_FLOAT, MSG_CLIENT_SYNC, MSG_DEVICE_INFO,
    MSG_FLOAT_IQ, MSG_PONG, PROTOCOL_VERSION, SET_IQ_DECIMATION, SET_IQ_FORMAT, SET_IQ_FREQUENCY,
    SET_STREAMING_ENABLED, SET_STREAMING_MODE, STREAM_MODE_IQ_ONLY, Sync,
};
use serde_json::{Value, json};
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::mpsc::{Receiver, channel};

const SLOT_NS: i64 = 15_000_000_000;

/// `--replay`: how far the clock is moved back, to the recording's (0 live).
static CLOCK_OFFSET_NS: AtomicI64 = AtomicI64::new(0);

/// The clock the steps are timed on: `sdr_io::clock::now_ns`, moved back to the recording's in a replay.
fn now_ns() -> i64 {
    clock::now_ns() - CLOCK_OFFSET_NS.load(Ordering::Relaxed)
}
/// 100 ms of 8 kHz.
const CHUNK: usize = 800;
/// The level a slot is scaled to (`IqReceiver`'s slots: RMS 2 000 in `i16` units).
const TARGET_RMS: f32 = 2_000.0;

/// 12 -> 8 kHz, streamed: up 2, a Kaiser-windowed low-pass at 24 kHz (pass 3 200 Hz, stop 4 000 Hz, 60 dB), down 3. Output `n` is the input's time
/// `1.5 n` exactly (the filter's delay is taken out by reading ahead).
struct Down32 {
    h: Vec<f32>,
    x: Vec<f32>,
    /// global index of `x[0]`
    x0: u64,
    /// next output index
    n: u64,
}

impl Down32 {
    fn new() -> Self {
        let (taps, fs, fc, beta) = (121usize, 24_000.0f64, 3_600.0f64, 5.653f64);
        let i0 = |x: f64| {
            let (mut s, mut t) = (1.0f64, 1.0f64);
            for k in 1..40 {
                t *= (x / 2.0 / k as f64).powi(2);
                s += t;
            }
            s
        };
        let m = (taps - 1) as f64 / 2.0;
        let mut h: Vec<f64> = (0..taps)
            .map(|i| {
                let t = i as f64 - m;
                let sinc = if t == 0.0 {
                    2.0 * fc / fs
                } else {
                    (2.0 * std::f64::consts::PI * fc / fs * t).sin() / (std::f64::consts::PI * t)
                };
                sinc * i0(beta * (1.0 - (t / m).powi(2)).max(0.0).sqrt()) / i0(beta)
            })
            .collect();
        let sum: f64 = h.iter().sum();
        h.iter_mut().for_each(|v| *v *= 2.0 / sum);
        Self {
            h: h.into_iter().map(|v| v as f32).collect(),
            x: Vec::new(),
            x0: 0,
            n: 0,
        }
    }

    /// Restart at input index `k` (a break in the audio); the index of the next output.
    fn reset(&mut self, k: u64) -> u64 {
        self.x.clear();
        self.x0 = k;
        self.n = (k * 2).div_ceil(3);
        self.n
    }

    fn push(&mut self, input: &[f32], out: &mut Vec<f32>) {
        self.x.extend_from_slice(input);
        let d = (self.h.len() as u64 - 1) / 2;
        let end = self.x0 + self.x.len() as u64;
        loop {
            // the 24 kHz index of output n with the delay taken out, and the input samples it reads
            let m = 3 * self.n + d;
            if m / 2 >= end {
                break;
            }
            let lo = m
                .saturating_sub(self.h.len() as u64 - 1)
                .div_ceil(2)
                .max(self.x0);
            let mut acc = 0.0f32;
            for j in lo..=m / 2 {
                acc += self.h[(m - 2 * j) as usize] * self.x[(j - self.x0) as usize];
            }
            out.push(acc);
            self.n += 1;
        }
        // keep what the next outputs read
        let keep_from = (3 * self.n + d).saturating_sub(self.h.len() as u64 - 1) / 2;
        if keep_from > self.x0 + 4_096 {
            let drop = (keep_from - self.x0) as usize;
            self.x.drain(..drop);
            self.x0 = keep_from;
        }
    }
}

enum Job {
    Open {
        slot: i64,
        peak: i32,
    },
    Feed {
        bytes: Vec<u8>,
        due_ns: i64,
    },
    /// the slot's 12 kHz audio, for `--wav`
    Wav {
        slot: i64,
        pcm: Vec<i16>,
    },
}

fn hhmmss(slot: i64) -> String {
    let s = (slot * 15).rem_euclid(86_400);
    format!("{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

fn yymmdd(slot: i64) -> String {
    let d = (slot * 15).div_euclid(86_400);
    let z = d + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{:02}{month:02}{day:02}", year % 100)
}

fn write_wav(path: &str, pcm: &[i16]) {
    let mut w = Vec::with_capacity(44 + 2 * pcm.len());
    let n = 2 * pcm.len() as u32;
    w.extend_from_slice(b"RIFF");
    w.extend_from_slice(&(36 + n).to_le_bytes());
    w.extend_from_slice(b"WAVEfmt ");
    w.extend_from_slice(&16u32.to_le_bytes());
    for v in [1u16, 1u16] {
        w.extend_from_slice(&v.to_le_bytes());
    }
    w.extend_from_slice(&12_000u32.to_le_bytes());
    w.extend_from_slice(&24_000u32.to_le_bytes());
    for v in [2u16, 16u16] {
        w.extend_from_slice(&v.to_le_bytes());
    }
    w.extend_from_slice(b"data");
    w.extend_from_slice(&n.to_le_bytes());
    pcm.iter()
        .for_each(|v| w.extend_from_slice(&v.to_le_bytes()));
    let _ = std::fs::write(path, w);
}

/// The slot steps on their own thread, timed on UTC.
fn steps(jobs: Receiver<Job>, sic_at: f64, ap: bool, wav_dir: Option<String>) {
    let mut server = Server::new();
    let mut ask = |r: Value| server.handle(&r.to_string());
    let (mut slot, mut fed, mut sicced, mut open) = (0i64, 0usize, false, false);
    let (mut late, mut rows, mut sic): (Vec<f64>, Vec<String>, (f64, f64)) =
        (Vec::new(), Vec::new(), (f64::NAN, f64::NAN));
    let (mut last, mut dts, mut peak_now) = (f64::NAN, Vec::<f64>::new(), 0i32);
    let since = |slot: i64| (now_ns() - slot * SLOT_NS) as f64 * 1e-9;
    let take =
        |lines: &[Value], slot: i64, rows: &mut Vec<String>, last: &mut f64, dts: &mut Vec<f64>| {
            let t = since(slot);
            for l in lines.iter().filter(|l| l["type"] == "row") {
                let dt = l["dt_sec"].as_f64().unwrap_or(f64::NAN);
                dts.push(dt);
                *last = t;
                rows.push(format!(
                    "D {} {t:.3} {:.1} {dt:+.2} {:+.0} {} {}",
                    hhmmss(slot),
                    l["freq_hz"].as_f64().unwrap_or(0.0),
                    l["snr_db"].as_f64().unwrap_or(0.0),
                    l["where"].as_str().unwrap_or(""),
                    l["text"].as_str().unwrap_or("")
                ));
            }
        };
    for job in jobs {
        match job {
            Job::Open { slot: s, peak } => {
                slot = s;
                (fed, sicced, open) = (0, false, true);
                (late, rows, sic, last, dts, peak_now) = (
                    Vec::new(),
                    Vec::new(),
                    (f64::NAN, f64::NAN),
                    f64::NAN,
                    Vec::new(),
                    peak,
                );
                ask(json!({"op": "slot_open", "peak": peak, "ap": ap}));
            }
            Job::Feed { bytes, due_ns } if open => {
                late.push((now_ns() - due_ns) as f64 * 1e-6);
                ask(json!({"op": "slot_feed", "samples": base64_encode(&bytes)}));
                fed += 1;
                if !sicced && fed as f64 * 0.1 >= sic_at - 1e-9 {
                    sicced = true;
                    let t0 = since(slot);
                    let l = ask(json!({"op": "slot_sic", "staged": false}));
                    sic = (t0, since(slot));
                    take(&l, slot, &mut rows, &mut last, &mut dts);
                }
                if fed == 150 {
                    let l = ask(json!({"op": "slot_finish"}));
                    let fin = since(slot);
                    take(&l, slot, &mut rows, &mut last, &mut dts);
                    open = false;
                    let mut ls = late.clone();
                    ls.sort_by(f64::total_cmp);
                    let mut d = dts.clone();
                    d.sort_by(f64::total_cmp);
                    println!(
                        "SLOT {} decodes {} chunk_late {:.0}/{:.0} ms sic {:.3} {:.3} finish {:.3} last_decode {:.3} dt_med {:+.2} peak {peak_now}",
                        hhmmss(slot),
                        rows.len(),
                        ls[ls.len() / 2],
                        ls[ls.len() - 1],
                        sic.0,
                        sic.1,
                        fin,
                        last,
                        d.get(d.len() / 2).copied().unwrap_or(f64::NAN)
                    );
                    rows.iter().for_each(|r| println!("{r}"));
                }
            }
            Job::Feed { .. } => {}
            Job::Wav { slot, pcm } => {
                if let Some(dir) = &wav_dir {
                    write_wav(
                        &format!("{dir}/{}_{}.wav", yymmdd(slot), hhmmss(slot)),
                        &pcm,
                    );
                }
            }
        }
    }
}

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

/// Audio runs: (audio index of the first sample, samples).
type Runs = Vec<(u64, Vec<f32>)>;

/// Where the IQ messages come from: the SpyServer, or a `--record-iq` file replayed at the moments the messages arrived (or at once).
enum Src {
    Net(Conn),
    File {
        msgs: IqFile,
        fast: bool,
        started: bool,
    },
}

/// A `--record-iq` file read a message at a time (a Pi Zero 2 W has 415 MB: six minutes of IQ is 540 MB).
struct IqFile(std::io::BufReader<std::fs::File>);

impl Iterator for IqFile {
    /// (seq, arrival_ns, body)
    type Item = (u32, i64, Vec<u8>);

    fn next(&mut self) -> Option<Self::Item> {
        use std::io::Read;
        let mut h = [0u8; 16];
        self.0.read_exact(&mut h).ok()?;
        let n = u32::from_le_bytes(h[12..16].try_into().unwrap()) as usize;
        let mut body = vec![0u8; n];
        self.0.read_exact(&mut body).ok()?;
        Some((
            u32::from_le_bytes(h[0..4].try_into().unwrap()),
            i64::from_le_bytes(h[4..12].try_into().unwrap()),
            body,
        ))
    }
}

impl IqFile {
    /// `FILE.iq`, and (rate, centre, dial) from `FILE.iqhdr`.
    fn open(base: &str) -> (Self, u32, f64, f64) {
        let hdr = std::fs::read_to_string(format!("{base}.iqhdr")).expect("FILE.iqhdr");
        let f: Vec<f64> = hdr.split_whitespace().map(|v| v.parse().unwrap()).collect();
        let file = std::fs::File::open(format!("{base}.iq")).expect("FILE.iq");
        (
            Self(std::io::BufReader::with_capacity(1 << 20, file)),
            f[0] as u32,
            f[1],
            f[2],
        )
    }
}

/// The IQ source through `IqReceiver`: a 12 kHz audio channel (the 12 kHz path, and `--wav` / `--record`), and with `--iq8k` an 8 kHz one
/// (`add_audio_channel_at(.., AudioRate::Hz8000)`); the UTC of audio index 0 from the receiver's anchor (both start at IQ sample 0).
struct Live {
    src: Src,
    rx: IqReceiver,
    ch: Option<mfsk_core::iq::ChannelId>,
    ch8: Option<mfsk_core::iq::ChannelId>,
    rate: u32,
    est: AnchorEstimate,
    next_seq: Option<u32>,
    gaps: u32,
    /// `--record-iq`: every IQ message as `seq u32, arrival_ns i64, len u32, body`
    rec_iq: Option<std::io::BufWriter<std::fs::File>>,
}

impl Live {
    /// `with12`: a 12 kHz channel beside the 8 kHz one (`--iq8k` with `--wav` or `--record`; always without `--iq8k`).
    fn build(src: Src, rate: u32, center: f64, dial: f64, iq8k: bool, with12: bool) -> Self {
        let mut rx = IqReceiver::new(IqStream::new(rate, center, IqSampleFormat::Cf32));
        let ch8 = iq8k.then(|| {
            rx.add_audio_channel_at(dial, AudioRate::Hz8000)
                .expect("the channel fits at 8 kHz")
        });
        let ch = (!iq8k || with12).then(|| rx.add_audio_channel(dial).expect("the channel fits"));
        Self {
            src,
            rx,
            ch,
            ch8,
            rate,
            est: AnchorEstimate::new(rate, 30.0),
            next_seq: None,
            gaps: 0,
            rec_iq: None,
        }
    }

    fn connect(
        server: &str,
        dial: f64,
        ap: bool,
        iq8k: bool,
        with12: bool,
        rec_iq: Option<&str>,
    ) -> std::io::Result<Self> {
        let stop = AtomicBool::new(false);
        let mut c = Conn::connect(server)?;
        let mut hello = PROTOCOL_VERSION.to_le_bytes().to_vec();
        hello.extend_from_slice(b"mfsk-core live_cells");
        c.command(CMD_HELLO, &hello)?;
        let (mut dev, mut sync): (Option<Device>, Option<Sync>) = (None, None);
        while dev.is_none() || sync.is_none() {
            let m = c.read(&stop)?;
            match m.kind {
                MSG_DEVICE_INFO => dev = Some(Device::parse(&m.body)),
                MSG_CLIENT_SYNC => sync = Some(Sync::parse(&m.body)),
                _ => {}
            }
        }
        let (dev, sync) = (dev.unwrap(), sync.unwrap());
        // the device's centre, not moved; the lowest rate the receiver takes (a small rational ratio to 12 kHz) whose band holds the channel
        let center = sync.device_hz.round();
        let &(decimation, rate) = dev
            .rates
            .iter()
            .find(|&&(_, r)| {
                IqReceiver::new(IqStream::new(r, center, IqSampleFormat::Cf32))
                    .add_audio_channel(dial)
                    .is_ok()
            })
            .expect("no rate holds the channel around the device's centre");
        eprintln!(
            "device centre {center} Hz (control {}), dial {dial}, decimation {decimation} rate {rate}, AP {ap}, 8 kHz {}, clock: {}",
            sync.can_control,
            if iq8k { "from the IQ" } else { "from 12 kHz" },
            clock::report()
        );
        c.set(SET_STREAMING_ENABLED, 0)?;
        c.set(SET_IQ_FORMAT, FORMAT_FLOAT)?;
        c.set(SET_IQ_FREQUENCY, center as u32)?;
        c.set(SET_IQ_DECIMATION, decimation)?;
        c.set(SET_STREAMING_MODE, STREAM_MODE_IQ_ONLY)?;
        c.command(CMD_PING, &[])?;
        loop {
            let m = c.read(&stop)?;
            if m.kind == MSG_PONG {
                break;
            }
        }
        c.set(SET_STREAMING_ENABLED, 1)?;
        let mut live = Self::build(Src::Net(c), rate, center, dial, iq8k, with12);
        if let Some(base) = rec_iq {
            std::fs::write(format!("{base}.iqhdr"), format!("{rate} {center} {dial}\n"))?;
            live.rec_iq = Some(std::io::BufWriter::new(std::fs::File::create(format!(
                "{base}.iq"
            ))?));
        }
        Ok(live)
    }

    /// A `--record-iq` recording as the source: its rate, centre and dial from `FILE.iqhdr`, its messages from `FILE.iq`.
    fn open(base: &str, iq8k: bool, with12: bool, fast: bool) -> Self {
        let (msgs, rate, center, dial) = IqFile::open(base);
        eprintln!(
            "replay-iq {base}: rate {rate}, centre {center}, dial {dial}, 8 kHz {}",
            if iq8k { "from the IQ" } else { "from 12 kHz" }
        );
        Self::build(
            Src::File {
                msgs,
                fast,
                started: false,
            },
            rate,
            center,
            dial,
            iq8k,
            with12,
        )
    }

    /// The next IQ message's audio: the 12 kHz runs of (audio index, samples), the 8 kHz runs with `--iq8k`, and the UTC of audio
    /// index 0 once the clock is set. `None` at the end of a recording.
    fn next(&mut self) -> std::io::Result<Option<(Runs, Runs, Option<i64>)>> {
        let stop = AtomicBool::new(false);
        loop {
            let m = match &mut self.src {
                Src::Net(c) => c.read(&stop)?,
                Src::File {
                    msgs,
                    fast,
                    started,
                } => {
                    let Some((seq, arrival_ns, body)) = msgs.next() else {
                        return Ok(None);
                    };
                    // the clock moved back to the recording's: at once (`--fast`), or waiting for the moment the message arrived
                    if *fast || !*started {
                        CLOCK_OFFSET_NS.store(clock::now_ns() - arrival_ns, Ordering::Relaxed);
                        *started = true;
                    } else {
                        let wait = arrival_ns - now_ns();
                        if wait > 0 {
                            std::thread::sleep(std::time::Duration::from_nanos(wait as u64));
                        }
                    }
                    sdr_io::spyserver::Message {
                        kind: MSG_FLOAT_IQ,
                        seq,
                        body,
                        arrival_ns,
                    }
                }
            };
            if m.kind != MSG_FLOAT_IQ {
                continue;
            }
            if let Some(w) = self.rec_iq.as_mut() {
                use std::io::Write;
                w.write_all(&m.seq.to_le_bytes())?;
                w.write_all(&m.arrival_ns.to_le_bytes())?;
                w.write_all(&(m.body.len() as u32).to_le_bytes())?;
                w.write_all(&m.body)?;
            }
            if let Some(want) = self.next_seq {
                let missed = m.seq.wrapping_sub(want);
                if missed != 0 && missed < u32::MAX / 2 {
                    self.gaps += 1;
                    self.rx.gap(missed as u64 * (m.body.len() / 8) as u64);
                }
            }
            self.next_seq = Some(m.seq.wrapping_add(1));
            let mut none = Vec::new();
            self.rx.push_bytes(&m.body, &mut none);
            let samples = self.rx.samples_in();
            let elapsed = self.rx.elapsed_ns(samples);
            let best = self.est.push_elapsed(samples, elapsed, m.arrival_ns);
            if samples >= 2 * self.rate as u64 || self.rx.utc_of(0).is_none() {
                self.rx.set_time(best + elapsed, samples);
            }
            let take = |rx: &mut IqReceiver, ch: Option<mfsk_core::iq::ChannelId>| {
                let mut runs = Vec::new();
                while let Some(ch) = ch {
                    let mut run = Vec::new();
                    let Some(k) = rx.take_audio_from(ch, &mut run) else {
                        break;
                    };
                    runs.push((k, run));
                }
                runs
            };
            let runs = take(&mut self.rx, self.ch);
            let runs8 = take(&mut self.rx, self.ch8);
            return Ok(Some((runs, runs8, self.rx.utc_of_audio(0))));
        }
    }
}

/// `--record FILE`: every audio run as the receiver gave it (12 kHz f32, before any gain) to `FILE.f32`, and a line `k n anchor_ns take_ns` per run
/// to `FILE.idx` (`anchor_ns` the UTC of audio index 0 then, `take_ns` the clock when it was taken), so `--replay FILE` gives the slicing and the steps
/// the same input at the same moments.
struct Record {
    f32s: std::io::BufWriter<std::fs::File>,
    idx: std::io::BufWriter<std::fs::File>,
}

impl Record {
    fn create(base: &str) -> std::io::Result<Self> {
        Ok(Self {
            f32s: std::io::BufWriter::new(std::fs::File::create(format!("{base}.f32"))?),
            idx: std::io::BufWriter::new(std::fs::File::create(format!("{base}.idx"))?),
        })
    }

    fn put(
        &mut self,
        k: u64,
        run: &[f32],
        anchor: Option<i64>,
        take_ns: i64,
    ) -> std::io::Result<()> {
        use std::io::Write;
        for v in run {
            self.f32s.write_all(&v.to_le_bytes())?;
        }
        writeln!(
            self.idx,
            "{k} {} {} {take_ns}",
            run.len(),
            anchor.map_or("-".into(), |a| a.to_string())
        )
    }
}

/// The recorded runs, in order: (audio index, samples, anchor, take time).
fn replay_runs(base: &str) -> Vec<(u64, Vec<f32>, Option<i64>, i64)> {
    let raw = std::fs::read(format!("{base}.f32")).expect("FILE.f32");
    let mut at = 0usize;
    std::fs::read_to_string(format!("{base}.idx"))
        .expect("FILE.idx")
        .lines()
        .map(|l| {
            let f: Vec<&str> = l.split_whitespace().collect();
            let n: usize = f[1].parse().unwrap();
            let run: Vec<f32> = raw[at..at + 4 * n]
                .as_chunks::<4>()
                .0
                .iter()
                .map(|b| f32::from_le_bytes(*b))
                .collect();
            at += 4 * n;
            (
                f[0].parse().unwrap(),
                run,
                f[2].parse().ok(),
                f[3].parse().unwrap(),
            )
        })
        .collect()
}

/// The slot being fed.
struct Cur {
    slot: i64,
    /// its first 8 kHz sample
    first8: u64,
    /// the chunks sent
    sent: usize,
    gain: f32,
    /// its 12 kHz audio (`--wav`, and the level on the 12 kHz path)
    pcm: Vec<i16>,
    /// the 8 kHz samples sent, as sent: their sum of squares and peak (the level on the `--iq8k` path)
    s2: f64,
    peak8: i32,
}

/// The audio cut into slots on UTC, at 8 kHz (taken down from 12 kHz, or `--iq8k` straight from the IQ), levelled per parity, and handed to
/// the steps in 100 ms chunks.
struct Slicer {
    tx: std::sync::mpsc::Sender<Job>,
    down: Down32,
    a12: Vec<f32>,
    a8: Vec<f32>,
    /// the audio index each buffer starts at (12 kHz, 8 kHz), and the index each next run should start at
    k12: u64,
    k8: u64,
    expect_k: Option<u64>,
    expect_k8: Option<u64>,
    cur: Option<Cur>,
    /// the start-up level (the first two seconds), then each parity's own: FT8's stations take turns, so the even and the odd slots can differ by
    /// 15 dB and the slot before is the wrong one to set a slot's level from (measured 2026-12-05 on 7041 kHz: 3 even slots lost 3, 4 and 9 decodes)
    gain: Option<f32>,
    /// per parity: the gain to use and the peak the slot had at that gain
    level: [Option<(f32, i32)>; 2],
    sum2: f64,
    nsum: u64,
    /// `--iq8k`: the 8 kHz audio is the receiver's 8 kHz channel ([`Self::push8`], which slices); the 12 kHz runs, when there are any
    /// (`with12`: `--wav`, `--record`), only fill the slot's WAV
    direct8: bool,
    with12: bool,
}

impl Slicer {
    fn new(tx: std::sync::mpsc::Sender<Job>, direct8: bool, with12: bool) -> Self {
        Self {
            tx,
            down: Down32::new(),
            a12: Vec::new(),
            a8: Vec::new(),
            k12: 0,
            k8: 0,
            expect_k: None,
            expect_k8: None,
            cur: None,
            gain: None,
            level: [None, None],
            sum2: 0.0,
            nsum: 0,
            direct8,
            with12,
        }
    }

    fn warm_up(&mut self, run: &[f32], rate: f64) {
        for v in run {
            self.sum2 += (*v as f64).powi(2);
        }
        self.nsum += run.len() as u64;
        if self.gain.is_none() && self.nsum as f64 >= 2.0 * rate {
            self.gain = Some(TARGET_RMS / (self.sum2 / self.nsum as f64).sqrt().max(1e-12) as f32);
        }
    }

    /// `--iq8k`: the receiver's 8 kHz audio from 8 kHz index `k8`; the slicing runs on it.
    fn push8(&mut self, k8: u64, run: &[f32], anchor: Option<i64>) {
        if self.expect_k8 != Some(k8) {
            // a break: start again here; the slot being fed is lost
            (self.a8, self.k8) = (Vec::new(), k8);
            if self.cur.take().is_some() {
                eprintln!("break in the 8 kHz audio at index {k8}: slot dropped");
            }
        }
        self.expect_k8 = Some(k8 + run.len() as u64);
        self.a8.extend_from_slice(run);
        self.warm_up(run, 8_000.0);
        self.advance(anchor);
    }

    /// The receiver's 12 kHz audio from index `k`: taken down to 8 kHz and sliced, or with `--iq8k` only kept for the slot's WAV.
    fn push(&mut self, k: u64, run: &[f32], anchor: Option<i64>) {
        if self.expect_k != Some(k) {
            (self.a12, self.k12) = (Vec::new(), k);
            if !self.direct8 {
                // a break: start again here; the slot being fed is lost
                self.k8 = self.down.reset(k);
                self.a8 = Vec::new();
                if self.cur.take().is_some() {
                    eprintln!("break in the audio at index {k}: slot dropped");
                }
            }
        }
        self.expect_k = Some(k + run.len() as u64);
        self.a12.extend_from_slice(run);
        if self.direct8 {
            self.fill_pcm();
            self.finish_if_done();
        } else {
            self.down.push(run, &mut self.a8);
            self.warm_up(run, 12_000.0);
            self.advance(anchor);
        }
        self.trim();
    }

    /// Open the next slot whose boundary is in the 8 kHz audio, send the chunks that are complete, finish the slot when it is all sent.
    fn advance(&mut self, anchor: Option<i64>) {
        let (Some(g0), Some(anchor)) = (self.gain, anchor) else {
            return;
        };
        let end8 = self.k8 + self.a8.len() as u64;
        if self.cur.is_none() {
            let utc_first = anchor + (self.k8 as i128 * 1_000_000_000 / 8_000) as i64;
            let slot = utc_first.div_euclid(SLOT_NS) + 1;
            let first8 = ((slot * SLOT_NS - anchor) as i128 * 8_000 / 1_000_000_000) as u64;
            if first8 >= self.k8 && first8 < end8 {
                let (gain, peak) = self.level[slot.rem_euclid(2) as usize].unwrap_or((g0, 16_000));
                let _ = self.tx.send(Job::Open { slot, peak });
                (self.sum2, self.nsum) = (0.0, 0);
                self.cur = Some(Cur {
                    slot,
                    first8,
                    sent: 0,
                    gain,
                    pcm: Vec::with_capacity(180_000),
                    s2: 0.0,
                    peak8: 0,
                });
            }
        }
        if let Some(c) = self.cur.as_mut() {
            while c.sent < 150 {
                let s = c.first8 + (c.sent * CHUNK) as u64;
                if s + CHUNK as u64 > end8 {
                    break;
                }
                let i = (s - self.k8) as usize;
                let mut bytes = Vec::with_capacity(2 * CHUNK);
                for v in &self.a8[i..i + CHUNK] {
                    let x = (v * c.gain).round().clamp(-32_768.0, 32_767.0) as i16;
                    c.s2 += (x as f64).powi(2);
                    c.peak8 = c.peak8.max((x as i32).abs());
                    bytes.extend_from_slice(&x.to_le_bytes());
                }
                let due = c.slot * SLOT_NS + (c.sent as i64 + 1) * 100_000_000;
                let _ = self.tx.send(Job::Feed { bytes, due_ns: due });
                c.sent += 1;
            }
        }
        self.fill_pcm();
        self.finish_if_done();
        self.trim();
    }

    /// The slot's 12 kHz audio, as far as it is in.
    fn fill_pcm(&mut self) {
        let Some(c) = self.cur.as_mut() else { return };
        let f12 = c.first8 * 3 / 2;
        while c.pcm.len() < 180_000 {
            let k = f12 + c.pcm.len() as u64;
            if k < self.k12 || k >= self.k12 + self.a12.len() as u64 {
                break;
            }
            c.pcm.push(
                (self.a12[(k - self.k12) as usize] * c.gain)
                    .round()
                    .clamp(-32_768.0, 32_767.0) as i16,
            );
        }
    }

    /// All sent (and the WAV complete, where there is one): the next slot of this parity's level, from this one's (the 12 kHz audio on the
    /// 12 kHz path, the 8 kHz audio sent on the `--iq8k` path), brought to the target, and its peak at that gain.
    fn finish_if_done(&mut self) {
        let done = self.cur.as_ref().is_some_and(|c| {
            c.sent == 150 && (c.pcm.len() == 180_000 || (self.direct8 && !self.with12))
        });
        if !done {
            return;
        }
        let c = self.cur.take().unwrap();
        let (rms, peak) = if self.direct8 {
            ((c.s2 / (150 * CHUNK) as f64).sqrt(), c.peak8)
        } else {
            (
                (c.pcm.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / c.pcm.len() as f64)
                    .sqrt(),
                c.pcm.iter().map(|v| (*v as i32).abs()).max().unwrap_or(0),
            )
        };
        let k = TARGET_RMS / rms.max(1e-6) as f32;
        self.level[c.slot.rem_euclid(2) as usize] =
            Some((c.gain * k, (peak as f32 * k).round() as i32));
        if c.pcm.len() == 180_000 {
            let _ = self.tx.send(Job::Wav {
                slot: c.slot,
                pcm: c.pcm,
            });
        }
    }

    /// Drop what no slot will read: before the slot being fed, or with none, all but the last second.
    fn trim(&mut self) {
        let end8 = self.k8 + self.a8.len() as u64;
        let keep8 = self.cur.as_ref().map_or(end8.saturating_sub(8_000), |c| {
            c.first8 + (c.sent * CHUNK) as u64
        });
        let keep12 = self.cur.as_ref().map_or(
            (self.k12 + self.a12.len() as u64).saturating_sub(12_000),
            |c| c.first8 * 3 / 2 + c.pcm.len() as u64,
        );
        if keep8 > self.k8 + 16_000 {
            self.a8.drain(..(keep8 - self.k8) as usize);
            self.k8 = keep8;
        }
        // (with `--iq8k` and no 12 kHz channel the 12 kHz buffer stays empty)
        if keep12 > self.k12 + 24_000 && !self.a12.is_empty() {
            let d = ((keep12 - self.k12) as usize).min(self.a12.len());
            self.a12.drain(..d);
            self.k12 += d as u64;
        }
    }
}

/// `--bench-fe FILE`: the recorded IQ through the two ways to 8 kHz, each timed alone on this thread: `IqToAudio` at 12 kHz then `Down32`, and
/// `IqToAudio` at 8 kHz; then the same through `IqReceiver` (a 12 kHz audio channel then `Down32`, an 8 kHz audio channel). Prints the seconds
/// of audio, each path's time and its share of one core.
fn bench_front_ends(base: &str) {
    let (_, rate, center, dial) = IqFile::open(base);
    let stream = IqStream::new(rate, center, IqSampleFormat::Cf32);
    for round in 0..2 {
        // each path reads the file again: the read is outside the timing, each push inside it
        let (mut t12, mut t8, mut samples) = (0.0f64, 0.0f64, 0usize);
        let mut fe = IqToAudio::new(stream, dial).unwrap();
        let mut down = Down32::new();
        let mut fe8 = IqToAudio::with_audio_rate(stream, dial, AudioRate::Hz8000).unwrap();
        let (mut a12, mut a8, mut b8, mut n8, mut m8) =
            (Vec::new(), Vec::new(), Vec::new(), 0usize, 0usize);
        for (_, _, b) in IqFile::open(base).0 {
            samples += b.len() / 8;
            let t = std::time::Instant::now();
            a12.clear();
            fe.push_bytes(&b, &mut a12);
            a8.clear();
            down.push(&a12, &mut a8);
            n8 += a8.len();
            t12 += t.elapsed().as_secs_f64();
            let t = std::time::Instant::now();
            b8.clear();
            fe8.push_bytes(&b, &mut b8);
            m8 += b8.len();
            t8 += t.elapsed().as_secs_f64();
        }
        let secs = samples as f64 / rate as f64;
        println!(
            "round {round}: {secs:.1} s of IQ at {rate} S/s; 12 kHz + Down32 {t12:.3} s ({:.2} % of a core, {n8} samples); 8 kHz direct {t8:.3} s ({:.2} %, {m8} samples)",
            100.0 * t12 / secs,
            100.0 * t8 / secs
        );
        // the same through IqReceiver as `live_cells` runs it: a 12 kHz audio channel then Down32, and an 8 kHz audio channel
        let (mut r12, mut r8, mut n12, mut n8b) = (0.0f64, 0.0f64, 0usize, 0usize);
        let mut rx12 = IqReceiver::new(stream);
        let c12 = rx12.add_audio_channel(dial).unwrap();
        let mut down = Down32::new();
        let mut rx8 = IqReceiver::new(stream);
        let c8 = rx8.add_audio_channel_at(dial, AudioRate::Hz8000).unwrap();
        let (mut none, mut run, mut out8) = (Vec::new(), Vec::new(), Vec::new());
        for (_, _, b) in IqFile::open(base).0 {
            let t = std::time::Instant::now();
            rx12.push_bytes(&b, &mut none);
            while rx12.take_audio_from(c12, &mut run).is_some() {
                out8.clear();
                down.push(&run, &mut out8);
                n12 += out8.len();
                run.clear();
            }
            r12 += t.elapsed().as_secs_f64();
            let t = std::time::Instant::now();
            rx8.push_bytes(&b, &mut none);
            while rx8.take_audio_from(c8, &mut run).is_some() {
                n8b += run.len();
                run.clear();
            }
            r8 += t.elapsed().as_secs_f64();
        }
        println!(
            "round {round}: IqReceiver 12 kHz channel + Down32 {r12:.3} s ({:.2} %, {n12} samples); IqReceiver 8 kHz channel {r8:.3} s ({:.2} %, {n8b} samples)",
            100.0 * r12 / secs,
            100.0 * r8 / secs
        );
    }
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let dial: f64 = arg(&args, "--dial").map_or(7_074_000.0, |v| v.parse().expect("--dial HZ"));
    let minutes: f64 = arg(&args, "--minutes").map_or(6.0, |v| v.parse().expect("--minutes"));
    let sic_at: f64 = arg(&args, "--sic").map_or(13.4, |v| v.parse().expect("--sic S"));
    let wav_dir = arg(&args, "--wav");
    // a 12 kHz channel beside the 8 kHz one with `--iq8k`: only for what is kept at 12 kHz
    let with12 = wav_dir.is_some() || arg(&args, "--record").is_some();
    // the blind CQ AP step (`slot_open`'s `ap`): off as mfsk-serve's default is since 2026-12-05 (it made the SIC 0.77 -> 1.20 s on the Pi for one decode)
    let ap = args.iter().any(|a| a == "--ladder-ap");
    let _ntp = arg(&args, "--ntp").map(|h| clock::NtpSync::start(&h));

    if let Some(base) = arg(&args, "--bench-fe") {
        bench_front_ends(&base);
        return Ok(());
    }
    let iq8k = args.iter().any(|a| a == "--iq8k");
    let fast = args.iter().any(|a| a == "--fast");
    let (tx, jobs) = channel::<Job>();
    let worker = std::thread::spawn(move || steps(jobs, sic_at, ap, wav_dir));
    let mut slicer = Slicer::new(tx, iq8k, with12);

    if let Some(base) = arg(&args, "--replay-iq") {
        // the recorded IQ through the same receiver, front end and slicing (`--iq8k` or not), at the moments it arrived (`--fast`: at once)
        let mut live = Live::open(&base, iq8k, with12, fast);
        // `--record FILE` here writes the receiver's 12 kHz audio of the recorded IQ (the same as it was live: the receiver is deterministic)
        let mut rec = arg(&args, "--record")
            .map(|b| Record::create(&b))
            .transpose()?;
        while let Some((runs, runs8, anchor)) = live.next()? {
            let take_ns = now_ns();
            for (k8, run) in runs8 {
                slicer.push8(k8, &run, anchor);
            }
            for (k, run) in runs {
                if let Some(r) = rec.as_mut() {
                    r.put(k, &run, anchor, take_ns)?;
                }
                slicer.push(k, &run, anchor);
            }
        }
        eprintln!("done; {} gap(s) in the IQ", live.gaps);
    } else if let Some(base) = arg(&args, "--replay") {
        assert!(
            !iq8k,
            "--replay has the 12 kHz audio only: --iq8k needs --replay-iq"
        );
        // the recorded runs at the moments they were taken (`--fast`: at once), on a clock moved back to the recording's
        let runs = replay_runs(&base);
        if let Some(first) = runs.first() {
            CLOCK_OFFSET_NS.store(clock::now_ns() - first.3, Ordering::Relaxed);
        }
        eprintln!(
            "replay {base}: {} runs, AP {ap}, SIC at {sic_at} s{}",
            runs.len(),
            if fast { ", fast" } else { "" }
        );
        for (k, run, anchor, take_ns) in runs {
            if fast {
                CLOCK_OFFSET_NS.store(clock::now_ns() - take_ns, Ordering::Relaxed);
            } else {
                let wait = take_ns - now_ns();
                if wait > 0 {
                    std::thread::sleep(std::time::Duration::from_nanos(wait as u64));
                }
            }
            slicer.push(k, &run, anchor);
        }
    } else {
        let server = arg(&args, "--server").expect("--server HOST:PORT (or --replay FILE)");
        let mut live = Live::connect(
            &server,
            dial,
            ap,
            iq8k,
            with12,
            arg(&args, "--record-iq").as_deref(),
        )?;
        let mut rec = arg(&args, "--record")
            .map(|b| Record::create(&b))
            .transpose()?;
        let end_ns = clock::now_ns() + (minutes * 60e9) as i64;
        // past the time asked for, the slot being fed is finished
        while clock::now_ns() < end_ns || slicer.cur.is_some() {
            let Some((runs, runs8, anchor)) = live.next()? else {
                break;
            };
            let take_ns = clock::now_ns();
            for (k8, run) in runs8 {
                slicer.push8(k8, &run, anchor);
            }
            for (k, run) in runs {
                if let Some(r) = rec.as_mut() {
                    r.put(k, &run, anchor, take_ns)?;
                }
                slicer.push(k, &run, anchor);
            }
        }
        eprintln!("done; {} gap(s) in the IQ", live.gaps);
    }
    drop(slicer);
    let _ = worker.join();
    Ok(())
}

// SPDX-License-Identifier: GPL-3.0-only
//! A radio as an [`Air`]: its USB sound card in and out ([`crate::audio`]) and its CAT line ([`crate::cat`]). The sound card is the slot's audio; a transmission is PTT over CAT and the
//! frame's tones played to the card.
//!
//! **Not run against a radio** (2026-12-09: none on this machine; QDX from its manual, the IC-705 not yet in this module). What is tested: the order of a transmission (PTT on, audio,
//! audio done, PTT off), the keep-alive while keyed, an abort, and a CAT that fails.
//!
//! Choices, not measurements:
//! - the transmit audio is streamed all the time (silence between frames), as `IC705_NETWORK_REMOTE.md` measured for the IC-705 (audio only while keyed left the transmitter's products 10 dB worse);
//!   whether a QDX wants the same is **not measured**: it measures the frequency of the audio it is sent, so silence between frames is only what its VOX / PTT ignore;
//! - `aplay`'s buffer is asked to be 150 ms (the lead the IC-705 numbers used); the frame is written that long before its start, PTT on 0.3 s before the audio;
//! - the amplitude 4 000 of 32 767 (the IC-705's figure: ALC about 20, the set power; a QDX's needs its own measurement, its manual's section 5 "Troubleshooting Transmit issues" says the level is judged by its LED).

use crate::air::{Air, Proto, RATE};
use crate::audio::{AudioIn, AudioOut, Capture, Command, Playback};
use crate::cat::Cat;
use mfsk_core::encoder::{self, TxAudio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// PTT on this long before the audio is due to play.
const PTT_LEAD_MS: i64 = 300;
/// PTT off this long after the audio ended.
const PTT_TAIL_MS: i64 = 150;
/// A command to the radio at least this often while keyed (QDX: the CAT timeout; its default is not in the manual's text read, the setting is `QC`).
const KEEPALIVE_MS: u64 = 1_000;

fn now_ms() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as i64)
}

fn sleep_until(ms: i64, abort: &AtomicBool) -> bool {
    loop {
        if abort.load(Ordering::Relaxed) {
            return false;
        }
        let left = ms - now_ms();
        if left <= 0 {
            return true;
        }
        std::thread::sleep(Duration::from_millis(left.min(20) as u64));
    }
}

pub struct RadioAir {
    name: &'static str,
    cap: Box<dyn AudioIn>,
    /// how long before a frame is due it is written (the sink's buffer)
    lead_ms: i64,
    cat: Arc<Mutex<Box<dyn Cat>>>,
    /// frames for the writer thread; it writes silence when there is none
    frames: Sender<Vec<i16>>,
    play_alive: Arc<AtomicBool>,
    proto: Proto,
    amplitude: i16,
    abort: Arc<AtomicBool>,
    job: Option<std::thread::JoinHandle<()>>,
    /// the first read of a slot drops the audio queued before its boundary
    slot_started: Option<i64>,
    /// the last CAT or card error of a transmission, for the engine to show
    tx_error: Arc<Mutex<Option<String>>>,
    last_dial: Option<u32>,
}

impl RadioAir {
    /// A sound card through `arecord` / `aplay`.
    pub fn from_alsa(
        name: &'static str,
        capture: &Command,
        playback: &Command,
        cat: Box<dyn Cat>,
    ) -> Result<Self, String> {
        Self::new(
            name,
            Box::new(Capture::spawn(capture)?),
            Box::new(Playback::spawn(playback)?),
            cat,
        )
    }

    pub fn new(
        name: &'static str,
        cap: Box<dyn AudioIn>,
        play: Box<dyn AudioOut>,
        cat: Box<dyn Cat>,
    ) -> Result<Self, String> {
        let lead_ms = play.lead_ms();
        let (frames, rx) = channel::<Vec<i16>>();
        let alive = Arc::new(AtomicBool::new(true));
        let a = alive.clone();
        // the writer: a frame when there is one, 20 ms of silence otherwise; its blocking write to the card is the clock
        std::thread::Builder::new()
            .name("playback".into())
            .spawn(move || {
                let mut play = play;
                let silence = vec![0i16; RATE as usize / 50];
                loop {
                    let r = match rx.try_recv() {
                        Ok(f) => play.write(&f),
                        Err(std::sync::mpsc::TryRecvError::Empty) => play.write(&silence),
                        Err(_) => return,
                    };
                    if r.is_err() {
                        a.store(false, Ordering::Relaxed);
                        return;
                    }
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(RadioAir {
            name,
            cap,
            lead_ms,
            cat: Arc::new(Mutex::new(cat)),
            frames,
            play_alive: alive,
            proto: Proto::Ft8,
            amplitude: 4_000,
            abort: Arc::new(AtomicBool::new(false)),
            job: None,
            slot_started: None,
            tx_error: Arc::new(Mutex::new(None)),
            last_dial: None,
        })
    }

    pub fn with_amplitude(mut self, a: i16) -> Self {
        self.amplitude = a;
        self
    }

    /// The last transmit error, once (the engine shows it).
    pub fn take_tx_error(&mut self) -> Option<String> {
        self.tx_error.lock().ok()?.take()
    }

    /// Samples the capture dropped (a decoder that fell behind).
    pub fn dropped(&self) -> u64 {
        self.cap.dropped()
    }
}

impl Air for RadioAir {
    fn slot(&mut self, _slot_ms: i64) -> Vec<i16> {
        // a live source is read by `chunk`
        Vec::new()
    }

    fn live(&self) -> bool {
        true
    }

    fn chunk(&mut self, slot_ms: i64, n: usize) -> Vec<i16> {
        if self.slot_started != Some(slot_ms) {
            // the engine waited for the boundary: what is queued is older than it
            self.cap.seek(slot_ms);
            self.slot_started = Some(slot_ms);
        }
        let mut v = self.cap.read(n, Duration::from_millis(500));
        // a stalled card: silence of the right length, so the slot's clock keeps its place (the count is the card's `dropped` and the engine's)
        v.resize(n, 0);
        v
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        self.proto = p;
        Ok(())
    }

    fn tx_start(&mut self, slot_ms: i64, text: &str, proto: Proto, hz: f32) -> Result<(), String> {
        if !self.play_alive.load(Ordering::Relaxed) {
            return Err("the sound card's playback stopped".into());
        }
        if let Some(j) = self.job.take()
            && !j.is_finished()
        {
            self.job = Some(j);
            return Err("the last transmission is still going".into());
        }
        let enc =
            encoder::encode(proto.mode(), text).map_err(|e| format!("encode {text:?}: {e:?}"))?;
        let audio = enc.synthesize_i16(&TxAudio::new(RATE, hz), self.amplitude);
        let t = proto.timing();
        let audio_ms = slot_ms + t.audio_start_ns / 1_000_000;
        let dur_ms = audio.len() as i64 * 1000 / RATE as i64;
        let (ptt_on, queue_at, ptt_off) = (
            audio_ms - PTT_LEAD_MS,
            audio_ms - self.lead_ms,
            audio_ms + dur_ms + self.lead_ms + PTT_TAIL_MS,
        );
        self.abort.store(false, Ordering::Relaxed);
        let (abort, cat, frames, err) = (
            self.abort.clone(),
            self.cat.clone(),
            self.frames.clone(),
            self.tx_error.clone(),
        );
        let fail = move |e: String| {
            if let Ok(mut g) = err.lock() {
                *g = Some(e);
            }
        };
        self.job = Some(
            std::thread::Builder::new()
                .name("tx".into())
                .spawn(move || {
                    if !sleep_until(ptt_on, &abort) {
                        return;
                    }
                    if let Err(e) = cat
                        .lock()
                        .map_err(|e| e.to_string())
                        .and_then(|mut c| c.ptt(true))
                    {
                        // nothing is played to an unkeyed radio
                        return fail(format!("PTT on: {e}"));
                    }
                    let mut result = Ok(());
                    if sleep_until(queue_at, &abort) {
                        let _ = frames.send(audio);
                        // keyed until the audio is out; a command to the radio each second so its CAT timeout does not unkey us
                        let mut next = Instant::now() + Duration::from_millis(KEEPALIVE_MS);
                        while now_ms() < ptt_off && !abort.load(Ordering::Relaxed) {
                            std::thread::sleep(Duration::from_millis(20));
                            if Instant::now() >= next {
                                next += Duration::from_millis(KEEPALIVE_MS);
                                if let Err(e) = cat
                                    .lock()
                                    .map_err(|e| e.to_string())
                                    .and_then(|mut c| c.keepalive())
                                {
                                    result = Err(format!("keep-alive: {e}"));
                                    break;
                                }
                            }
                        }
                    }
                    // always unkey, aborted or not
                    if let Err(e) = cat
                        .lock()
                        .map_err(|e| e.to_string())
                        .and_then(|mut c| c.ptt(false))
                    {
                        result = Err(format!("PTT off: {e}"));
                    }
                    if let Err(e) = result {
                        fail(e);
                    }
                })
                .map_err(|e| e.to_string())?,
        );
        Ok(())
    }

    fn take_error(&mut self) -> Option<String> {
        self.take_tx_error()
    }

    fn tx_abort(&mut self) {
        self.abort.store(true, Ordering::Relaxed);
        if let Some(j) = self.job.take() {
            let _ = j.join();
        }
    }

    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        self.cat.lock().map_err(|e| e.to_string())?.set_dial(hz)?;
        self.last_dial = Some(hz);
        Ok(())
    }

    fn dial(&mut self) -> Option<u32> {
        self.cat.lock().ok()?.dial().ok().or(self.last_dial)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cat::Cat;

    /// A radio that logs what happened to it with the sound card's file size at that moment.
    #[derive(Clone)]
    struct Rec {
        log: Arc<Mutex<Vec<String>>>,
        file: std::path::PathBuf,
        fail_ptt_on: bool,
    }
    impl Rec {
        fn note(&self, what: &str) {
            // "tone" when the file holds a non-zero sample, "quiet" while it is all silence
            let tone = std::fs::read(&self.file)
                .unwrap_or_default()
                .iter()
                .any(|&b| b != 0);
            self.log
                .lock()
                .unwrap()
                .push(format!("{what} {}", if tone { "tone" } else { "quiet" }));
        }
    }
    impl Cat for Rec {
        fn set_dial(&mut self, hz: u32) -> Result<(), String> {
            self.note(&format!("dial {hz}"));
            Ok(())
        }
        fn dial(&mut self) -> Result<u32, String> {
            Ok(7_074_000)
        }
        fn ptt(&mut self, on: bool) -> Result<(), String> {
            if on && self.fail_ptt_on {
                return Err("no answer".into());
            }
            self.note(if on { "ptt on" } else { "ptt off" });
            Ok(())
        }
        fn keepalive(&mut self) -> Result<(), String> {
            self.note("keepalive");
            Ok(())
        }
    }

    fn radio(tag: &str, fail: bool) -> (RadioAir, Rec) {
        let file =
            std::env::temp_dir().join(format!("mfskp-radio-{}-{tag}.raw", std::process::id()));
        let _ = std::fs::remove_file(&file);
        let rec = Rec {
            log: Arc::new(Mutex::new(vec![])),
            file: file.clone(),
            fail_ptt_on: fail,
        };
        // the card in: nothing (a child that sleeps); out: a file
        let r = RadioAir::from_alsa(
            "test",
            &Command::sh("sleep 60"),
            &Command::sh(&format!("cat > {}", file.display())),
            Box::new(rec.clone()),
        )
        .unwrap();
        (r, rec)
    }

    /// FT4, 5 s of frame: PTT on while the card is still silent, the tones, keep-alives while keyed, the audio all out before PTT off, and PTT off once.
    #[test]
    fn a_transmission_is_keyed_before_the_tones_and_unkeyed_after_them() {
        let (mut r, rec) = radio("order", false);
        let slot = now_ms();
        r.tx_start(slot, "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
        // FT4's frame ends at 0.5 + 5.04 s; the tail and the buffer make it about 6 s
        std::thread::sleep(Duration::from_millis(6_800));
        let log = rec.log.lock().unwrap().clone();
        assert_eq!(
            log.first().map(String::as_str),
            Some("ptt on quiet"),
            "{log:?}"
        );
        assert_eq!(
            log.last().map(String::as_str),
            Some("ptt off tone"),
            "{log:?}"
        );
        assert_eq!(
            log.iter().filter(|l| l.starts_with("ptt on")).count(),
            1,
            "{log:?}"
        );
        assert_eq!(
            log.iter().filter(|l| l.starts_with("ptt off")).count(),
            1,
            "{log:?}"
        );
        assert!(
            log.iter().filter(|l| l.starts_with("keepalive")).count() >= 3,
            "{log:?}"
        );
        assert!(r.take_tx_error().is_none());
        drop(r);
        let _ = std::fs::remove_file(&rec.file);
    }

    /// An abort mid-frame unkeys at once, and the next frame can be sent.
    #[test]
    fn an_abort_unkeys_without_waiting_for_the_frame() {
        let (mut r, rec) = radio("abort", false);
        r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
        std::thread::sleep(Duration::from_millis(1_200));
        let t = Instant::now();
        r.tx_abort();
        assert!(
            t.elapsed() < Duration::from_millis(500),
            "{:?}",
            t.elapsed()
        );
        let log = rec.log.lock().unwrap().clone();
        assert!(log.last().unwrap().starts_with("ptt off"), "{log:?}");
        std::thread::sleep(Duration::from_millis(1_200));
        assert_eq!(
            log.len(),
            rec.log.lock().unwrap().len(),
            "nothing after the abort"
        );
        r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
        r.tx_abort();
        drop(r);
        let _ = std::fs::remove_file(&rec.file);
    }

    /// A radio that does not key plays nothing and says why.
    #[test]
    fn a_radio_that_will_not_key_gets_no_audio() {
        let (mut r, rec) = radio("fail", true);
        r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
        std::thread::sleep(Duration::from_millis(1_500));
        assert!(r.take_tx_error().unwrap().contains("PTT on"));
        assert!(rec.log.lock().unwrap().is_empty());
        let bytes = std::fs::read(&rec.file).unwrap_or_default();
        assert!(
            bytes.iter().all(|&b| b == 0),
            "a tone was played to an unkeyed radio"
        );
        drop(r);
        let _ = std::fs::remove_file(&rec.file);
    }

    #[test]
    fn the_dial_goes_to_the_radio() {
        let (mut r, rec) = radio("dial", false);
        r.set_dial(14_074_000).unwrap();
        assert_eq!(rec.log.lock().unwrap().clone(), ["dial 14074000 quiet"]);
        assert_eq!(
            r.dial(),
            Some(7_074_000),
            "the radio's answer is the dial, not what was asked"
        );
        drop(r);
        let _ = std::fs::remove_file(&rec.file);
    }
}

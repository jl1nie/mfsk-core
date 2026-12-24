// SPDX-License-Identifier: GPL-3.0-only
//! A radio as an [`Air`]: its USB sound card in and out ([`crate::audio`]) and its CAT line ([`crate::cat`]). The sound card is the slot's audio; a transmission is PTT over CAT and the
//! frame's tones played to the card.
//!
//! **Not run against a radio** (2026-12-24: none on this machine). What is tested: the order of a transmission (PTT on, audio, audio done, PTT off), the keep-alive while keyed, an
//! abort, a CAT that fails, and long runs against the mock IC-705 over the network and over USB, with lost packets, a link that goes down and a cable that is pulled.
//!
//! **Once PTT on has been asked for, PTT off is asked for until the radio confirms it**, whatever went wrong between: an answer that was lost says nothing of what the radio did. While
//! that lasts no other transmission starts. What this cannot reach is a radio whose link is gone while it is keyed: its own time-out timer is the only stop (the bench checklist of
//! `docs/notes/ZERO2W_WEB_UI.md`).
//!
//! Choices, not measurements:
//! - the transmit audio is streamed all the time (silence between frames), as `IC705_NETWORK_REMOTE.md` measured for the IC-705 (audio only while keyed left the transmitter's products 10 dB worse);
//!   whether a QDX wants the same is **not measured**: it measures the frequency of the audio it is sent, so silence between frames is only what its VOX / PTT ignore;
//! - `aplay`'s buffer is asked to be 150 ms (the lead the IC-705 numbers used); the frame is written the sink's `lead_ms` before its start, PTT on 0.3 s before the audio; a frame that
//!   is held up past its start (a PTT that was slow to be confirmed) loses its head and keeps its place, as WSJT-X does, up to the protocol's limit;
//! - the amplitude 4 000 of 32 767 (the IC-705's figure: ALC about 20, the set power; a QDX's needs its own measurement, its manual's section 5 "Troubleshooting Transmit issues" says the level is judged by its LED).

use crate::air::{Air, Proto, RATE};
use crate::audio::{AudioIn, AudioOut, Capture, Command, Playback};
use crate::cat::Cat;
use crate::clock::{GpsSync, raw_ns, sync_gps};
use mfsk_core::encoder::{self, TxAudio};
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// PTT on this long before the audio is due to play.
const PTT_LEAD_MS: i64 = 300;
/// PTT off this long after the audio ended.
const PTT_TAIL_MS: i64 = 150;
/// A command to the radio at least this often while keyed (QDX: the CAT timeout; its default is not in the manual's text read, the setting is `QC`).
const KEEPALIVE_MS: u64 = 1_000;
/// A chunk of audio is waited for until this long after its last sample was made; then its place is filled with silence and the slot goes on. Longer than any arrival delay seen (37 ms on
/// the home Wi-Fi) and short enough that a slot whose link is down ends with its period, not a minute later.
const CHUNK_GRACE_MS: i64 = 500;
/// PTT off is asked for again after this long without a confirmation.
const UNKEY_EVERY: Duration = Duration::from_millis(250);
/// A sound card that has taken nothing for this long is not played to.
const STUCK_NS: i64 = 1_000_000_000;

fn now_ms() -> i64 {
    crate::clock::utc_ns().div_euclid(1_000_000)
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

/// Blocks of 20 ms an output that was opened again must take before it is used: 1 s.
const PROOF_BLOCKS: usize = 50;

/// The radio's control line, shared by the engine, a transmission and the GPS reader: held for one request at a time, so none of them waits for another's sequence to end.
#[derive(Clone)]
struct SharedCat(Arc<Mutex<Box<dyn Cat>>>);

impl SharedCat {
    fn with<T>(&self, f: impl FnOnce(&mut dyn Cat) -> Result<T, String>) -> Result<T, String> {
        f(&mut **self.0.lock().map_err(|e| e.to_string())?)
    }
}

impl Cat for SharedCat {
    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        self.with(|c| c.set_dial(hz))
    }
    fn dial(&mut self) -> Result<u32, String> {
        self.with(|c| c.dial())
    }
    fn ptt(&mut self, on: bool) -> Result<(), String> {
        self.with(|c| c.ptt(on))
    }
    fn keepalive(&mut self) -> Result<(), String> {
        self.with(|c| c.keepalive())
    }
    fn gps_utc(&mut self) -> Result<Option<i64>, String> {
        self.with(|c| c.gps_utc())
    }
}

/// A transmission under way.
struct TxJob {
    abort: Arc<AtomicBool>,
    thread: std::thread::JoinHandle<()>,
}

/// What a GPS reader found, when it is done.
type GpsAnswer = Arc<Mutex<Option<Option<GpsSync>>>>;

pub struct RadioAir {
    name: &'static str,
    cap: Box<dyn AudioIn>,
    /// how long before a frame is due it is written (the sink's buffer)
    lead_ms: i64,
    cat: SharedCat,
    /// frames for the writer thread, numbered; it writes silence when there is none
    frames: Sender<(u64, Vec<i16>)>,
    frame_no: u64,
    /// the frames up to this number are not played (any more)
    cut: Arc<AtomicU64>,
    play_alive: Arc<AtomicBool>,
    /// when the card last took audio (`raw_ns`)
    played: Arc<AtomicI64>,
    proto: Proto,
    amplitude: i16,
    job: Option<TxJob>,
    /// the air is gone: a radio that does not confirm PTT off is not asked for ever
    gone: Arc<AtomicBool>,
    /// the slot being read, and how many of its samples have been
    slot_started: Option<i64>,
    slot_read: usize,
    /// a chunk of this slot was missing or cut short
    short: bool,
    /// samples of this slot that are gone already
    pad: usize,
    gps: Option<GpsAnswer>,
    ask_gps: bool,
    /// the radio's GPS time is this late (`--gps-lag-ms`)
    gps_lag_ns: i64,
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
        let (frames, rx) = channel::<(u64, Vec<i16>)>();
        let alive = Arc::new(AtomicBool::new(true));
        let cut = Arc::new(AtomicU64::new(0));
        let played = Arc::new(AtomicI64::new(raw_ns()));
        let (a, c, w) = (alive.clone(), cut.clone(), played.clone());
        // the writer: a frame when there is one, 20 ms of silence otherwise; its blocking write to the card is the clock
        std::thread::Builder::new()
            .name("playback".into())
            .spawn(move || {
                let mut play = play;
                let silence = vec![0i16; RATE as usize / 50];
                loop {
                    let r = match rx.try_recv() {
                        // block by block: a frame that is halted, or whose link went, stops here and does not come out later
                        Ok((no, f)) => f
                            .chunks(silence.len())
                            .take_while(|_| c.load(Ordering::Relaxed) < no)
                            .try_for_each(|b| {
                                w.store(raw_ns(), Ordering::Relaxed);
                                play.write(b)
                            }),
                        Err(std::sync::mpsc::TryRecvError::Empty) => play.write(&silence),
                        Err(_) => return,
                    };
                    if let Err(e) = r {
                        a.store(false, Ordering::Relaxed);
                        eprintln!("radio: {e}: the sound output is opened again");
                        // back only once it has taken more than its buffers hold: a program whose device is not there may take a while to say so (`aplay` on a Zero 2 W's card), and
                        // takes what the pipe takes until then
                        while play.reopen().is_err()
                            || (0..PROOF_BLOCKS).any(|_| play.write(&silence).is_err())
                        {
                            std::thread::sleep(Duration::from_secs(1));
                            // what was to be sent is not sent late
                            loop {
                                match rx.try_recv() {
                                    Ok(_) => {}
                                    Err(std::sync::mpsc::TryRecvError::Empty) => break,
                                    Err(_) => return,
                                }
                            }
                        }
                        a.store(true, Ordering::Relaxed);
                        eprintln!("radio: the sound output is back");
                    }
                    w.store(raw_ns(), Ordering::Relaxed);
                }
            })
            .map_err(|e| e.to_string())?;
        Ok(RadioAir {
            name,
            cap,
            lead_ms,
            cat: SharedCat(Arc::new(Mutex::new(cat))),
            frames,
            frame_no: 0,
            cut,
            play_alive: alive,
            played,
            proto: Proto::Ft8,
            amplitude: 4_000,
            job: None,
            gone: Arc::new(AtomicBool::new(false)),
            slot_started: None,
            slot_read: 0,
            short: false,
            pad: 0,
            gps: None,
            ask_gps: true,
            gps_lag_ns: 0,
            tx_error: Arc::new(Mutex::new(None)),
            last_dial: None,
        })
    }

    /// Whether the radio's GPS is asked for the time while the engine runs, and how late it is known to be.
    pub fn with_gps(mut self, ask: bool, lag_ms: i64) -> Self {
        self.ask_gps = ask;
        self.gps_lag_ns = lag_ms * 1_000_000;
        self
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
            self.slot_read = 0;
            self.short = false;
            self.pad = self.cap.behind();
        }
        self.slot_read += n;
        let due = slot_ms + self.slot_read as i64 * 1000 / RATE as i64 + CHUNK_GRACE_MS;
        let wait = Duration::from_millis((due - now_ms()).max(0) as u64);
        // the slot's first samples were read with the last slot's (the clock was moved forward): silence in their place
        let z = self.pad.min(n);
        self.pad -= z;
        let mut v = vec![0i16; z];
        v.extend(self.cap.read(n - z, wait));
        if v.len() < n {
            // a stalled source: silence of the right length, and what comes late is not taken for what follows it, so the slot keeps its place
            self.short = true;
            self.cap.skip(n - v.len());
            v.resize(n, 0);
        }
        v
    }

    fn link_up(&self) -> bool {
        self.cap.up() && self.play_alive.load(Ordering::Relaxed)
    }

    fn timed(&self) -> bool {
        self.cap.timed() && !self.short
    }

    fn gps_start(&mut self) -> bool {
        if !self.ask_gps || self.gps.is_some() {
            return false;
        }
        let answer = GpsAnswer::default();
        let (a, mut cat, lag) = (answer.clone(), self.cat.clone(), self.gps_lag_ns);
        let ok = std::thread::Builder::new()
            .name("gps".into())
            .spawn(move || {
                // no answer and no fix are the same here: asked again later
                let r = sync_gps(&mut cat).ok().flatten().map(|mut g| {
                    g.offset_ns += lag;
                    g
                });
                if let Ok(mut a) = a.lock() {
                    *a = Some(r);
                }
            })
            .is_ok();
        if ok {
            self.gps = Some(answer);
        }
        ok
    }

    fn gps_take(&mut self) -> Option<Option<GpsSync>> {
        let r = self.gps.as_ref()?.lock().ok()?.take()?;
        self.gps = None;
        Some(r)
    }

    fn name(&self) -> &'static str {
        self.name
    }

    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        self.proto = p;
        Ok(())
    }

    fn tx_start(&mut self, slot_ms: i64, text: &str, proto: Proto, hz: f32) -> Result<(), String> {
        if !self.play_alive.load(Ordering::Relaxed)
            || raw_ns() - self.played.load(Ordering::Relaxed) > STUCK_NS
        {
            return Err("the sound output takes no audio".into());
        }
        if let Some(j) = self.job.take()
            && !j.thread.is_finished()
        {
            self.job = Some(j);
            return Err(
                "the last transmission has not ended (the radio has not confirmed PTT off)".into(),
            );
        }
        let enc =
            encoder::encode(proto.mode(), text).map_err(|e| format!("encode {text:?}: {e:?}"))?;
        let mut audio = enc.synthesize_i16(&TxAudio::new(RATE, hz), self.amplitude);
        let t = proto.timing();
        let audio_ms = slot_ms + t.audio_start_ns / 1_000_000;
        let dur_ms = audio.len() as i64 * 1000 / RATE as i64;
        let max_cut_ms = t.max_cut_ns / 1_000_000;
        let (ptt_on, queue_at, ptt_off) = (
            audio_ms - PTT_LEAD_MS,
            audio_ms - self.lead_ms,
            // `lead_ms` more than the frame's end: the sink's delay is derived, not measured, and a frame that comes out later than thought keeps its end
            audio_ms + dur_ms + self.lead_ms + PTT_TAIL_MS,
        );
        self.frame_no += 1;
        let no = self.frame_no;
        let abort = Arc::new(AtomicBool::new(false));
        let (ab, mut cat, frames, err, cut, gone) = (
            abort.clone(),
            self.cat.clone(),
            self.frames.clone(),
            self.tx_error.clone(),
            self.cut.clone(),
            self.gone.clone(),
        );
        let fail = move |e: String| {
            if let Ok(mut g) = err.lock() {
                *g = Some(e);
            }
        };
        let thread = std::thread::Builder::new()
            .name("tx".into())
            .spawn(move || {
                if !sleep_until(ptt_on, &ab) {
                    return;
                }
                match cat.ptt(true) {
                    // nothing is played to a radio that did not say it is keyed
                    Err(e) => fail(format!("PTT on: {e}")),
                    Ok(()) if sleep_until(queue_at, &ab) => {
                        let late_ms = now_ms() - queue_at;
                        if late_ms > max_cut_ms {
                            fail(format!("PTT on took {late_ms} ms too long: not sent"));
                        } else {
                            // (within the scheduling of a thread it is on time)
                            if late_ms > 25 {
                                audio.drain(..late_ms as usize * RATE as usize / 1000);
                            }
                            let _ = frames.send((no, audio));
                            // keyed until the audio is out; a command to the radio each second so its CAT timeout does not unkey us
                            let mut next = Instant::now() + Duration::from_millis(KEEPALIVE_MS);
                            while now_ms() < ptt_off && !ab.load(Ordering::Relaxed) {
                                std::thread::sleep(Duration::from_millis(20));
                                if Instant::now() >= next {
                                    next += Duration::from_millis(KEEPALIVE_MS);
                                    if let Err(e) = cat.keepalive() {
                                        fail(format!("keep-alive: {e}"));
                                        break;
                                    }
                                }
                            }
                        }
                    }
                    Ok(()) => {}
                }
                cut.store(no, Ordering::Relaxed);
                // always unkey, whatever happened, until the radio confirms it
                let mut said = false;
                while let Err(e) = cat.ptt(false) {
                    if !said {
                        said = true;
                        fail(format!(
                            "PTT off: {e}: asked again until the radio confirms it"
                        ));
                    }
                    if gone.load(Ordering::Relaxed) {
                        return;
                    }
                    std::thread::sleep(UNKEY_EVERY);
                }
            })
            .map_err(|e| e.to_string())?;
        self.job = Some(TxJob { abort, thread });
        Ok(())
    }

    fn take_error(&mut self) -> Option<String> {
        self.take_tx_error()
    }

    fn tx_abort(&mut self) {
        self.cut.store(self.frame_no, Ordering::Relaxed);
        if let Some(j) = self.job.take() {
            j.abort.store(true, Ordering::Relaxed);
            // the usual unkey is a round trip or two; a radio that does not answer is not waited for here (its job goes on asking, and blocks the next transmission)
            let t = Instant::now();
            while !j.thread.is_finished() && t.elapsed() < Duration::from_millis(400) {
                std::thread::sleep(Duration::from_millis(5));
            }
            if !j.thread.is_finished() {
                self.job = Some(j);
            }
        }
    }

    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        self.cat.set_dial(hz)?;
        self.last_dial = Some(hz);
        Ok(())
    }

    fn dial(&mut self) -> Option<u32> {
        self.cat.dial().ok().or(self.last_dial)
    }
}

impl Drop for RadioAir {
    fn drop(&mut self) {
        // not left keyed
        self.tx_abort();
        self.gone.store(true, Ordering::Relaxed);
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
        // it may have keyed all the same (its answer was lost): unkeyed, and nothing else
        assert_eq!(rec.log.lock().unwrap().clone(), ["ptt off quiet"]);
        let bytes = std::fs::read(&rec.file).unwrap_or_default();
        assert!(
            bytes.iter().all(|&b| b == 0),
            "a tone was played to an unkeyed radio"
        );
        drop(r);
        let _ = std::fs::remove_file(&rec.file);
    }

    /// PTT off is asked for until the radio confirms it, no other frame starts before that, and a Halt meanwhile does not wait for the radio.
    #[test]
    fn a_radio_that_does_not_confirm_the_unkey_is_asked_until_it_does() {
        #[derive(Clone)]
        struct Deaf {
            keyed: Arc<AtomicBool>,
            deaf: Arc<AtomicBool>,
            offs: Arc<AtomicU64>,
        }
        impl Cat for Deaf {
            fn set_dial(&mut self, _: u32) -> Result<(), String> {
                Ok(())
            }
            fn dial(&mut self) -> Result<u32, String> {
                Ok(0)
            }
            fn ptt(&mut self, on: bool) -> Result<(), String> {
                if !on {
                    self.offs.fetch_add(1, Ordering::Relaxed);
                    if self.deaf.load(Ordering::Relaxed) {
                        return Err("no answer".into());
                    }
                }
                self.keyed.store(on, Ordering::Relaxed);
                Ok(())
            }
            fn keepalive(&mut self) -> Result<(), String> {
                Ok(())
            }
        }
        let d = Deaf {
            keyed: Default::default(),
            deaf: Arc::new(AtomicBool::new(true)),
            offs: Default::default(),
        };
        let mut r = RadioAir::from_alsa(
            "test",
            &Command::sh("sleep 60"),
            &Command::sh("cat > /dev/null"),
            Box::new(d.clone()),
        )
        .unwrap();
        r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
        std::thread::sleep(Duration::from_millis(700));
        assert!(d.keyed.load(Ordering::Relaxed));
        let t = Instant::now();
        r.tx_abort();
        assert!(t.elapsed() < Duration::from_secs(1), "the Halt waited");
        std::thread::sleep(Duration::from_millis(700));
        assert!(d.offs.load(Ordering::Relaxed) >= 3, "asked once and left");
        let e = r
            .tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap_err();
        assert!(e.contains("PTT off"), "{e}");
        // it answers again
        d.deaf.store(false, Ordering::Relaxed);
        std::thread::sleep(Duration::from_millis(600));
        assert!(!d.keyed.load(Ordering::Relaxed), "left keyed");
        r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
            .unwrap();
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

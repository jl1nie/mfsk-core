//! Slot-boundary time sync.
//!
//! Two correction sources, both feeding the same `slot_index()` /
//! `next_slot_boundary()` API:
//!
//! 1. **GPS UTC** (CI-V `0x23 0x00`) — placed on the radio's second by
//!    [`crate::gps_edge`] and set into the system clock by the board
//!    (`note_clock_from_gps`); the CoreS3's `civ_usb.rs`.
//!
//! 2. **Median DT estimation** across the slot's decoded messages —
//!    `record_decode_dt()` per result + `finalize_slot()` at slot
//!    end. Median is robust to weak-signal misalignment + per-tone
//!    fading; same rationale as `mfsk-core`'s dt-estimator (commit
//!    269ba0a). Used as:
//!    - the fallback time source when GPS is unavailable;
//!    - a sanity check on incoming GPS packets (drop GPS values
//!      that diverge from `slot_dt_offset()` by more than ~1 s).
//!
//! DF (audio frequency offset) is not tracked here — IC-705's USB
//! Audio path is baseband-locked to its internal TCXO, so any LO
//! drift is invisible to the S3.

use core::sync::atomic::{AtomicI32, Ordering};
use std::sync::Mutex;

use crate::parity::Parity;

/// Maximum decodes-per-slot we'll keep for the median computation.
/// qso3_busy peaks at ~7 on M5StickS3 / ship config, so 50 leaves
/// >7× headroom for a more aggressive build.
const MAX_DT_PER_SLOT: usize = 50;

/// Latest finalised median(DT) for the slot, in microseconds.
/// `i32::MIN` = "no slot finalised yet", which lets readers detect
/// cold-boot vs an actual zero offset.
static MEDIAN_DT_US: AtomicI32 = AtomicI32::new(i32::MIN);

/// Number of slots whose decodes we've folded into the median —
/// status bar can show this so the user knows the time estimate
/// is settling.
static SLOT_FINALISED_COUNT: AtomicI32 = AtomicI32::new(0);

/// Live decoder buffer for the **current** slot. Sorted at
/// `finalize_slot()` time; cleared right after.
static CURRENT_SLOT_DT: Mutex<heapless::Vec<f32, MAX_DT_PER_SLOT>> =
    Mutex::new(heapless::Vec::new());

/// Append one decode's DT (seconds, signed) to the in-progress
/// slot. Drops silently when the per-slot cap is reached — the cap
/// is high enough that exceeding it on the embedded ship config
/// would itself indicate a phantom storm worth ignoring.
pub fn record_decode_dt(dt_sec: f32) {
    if !dt_sec.is_finite() {
        return;
    }
    if let Ok(mut buf) = CURRENT_SLOT_DT.lock() {
        let _ = buf.push(dt_sec);
    }
    if let Ok(mut pool) = DT_POOL.lock() {
        if pool.len() == DT_POOL_CAP {
            pool.remove(0);
        }
        let _ = pool.push(dt_sec);
    }
}

/// Ring buffer of the most recent individual decode DTs, spanning
/// however many recent slots that takes — unlike `CURRENT_SLOT_DT`,
/// never cleared per-slot (only by [`reset_dt_pool`]).
///
/// A single slot's own median is a *small*-N statistic on a real,
/// multi-station band: which stations happen to decode varies slot to
/// slot, and each carries its own TX-clock offset (independent of our
/// grid, routinely hundreds of ms on real air — this is not a
/// synthetic-corpus artifact, `qso3_busy.wav` is a genuine off-air
/// WSJT-X reference recording of a real, multi-operator band, so the
/// same variance applies live). `MFSK_CORES3_SIM` measured this
/// directly: the raw per-slot median swung by >0.5 s between adjacent
/// slots with *zero* correction applied in between. Smoothing the
/// resulting noisy series after the fact (the cross-slot EMA below)
/// only trades oscillation amplitude for oscillation persistence — the
/// filtered value kept wandering across a ±0.2-0.4 s band indefinitely
/// rather than settling (2026-09-04 trim-fix run 2).
///
/// Pooling the *raw per-decode* observations across several slots
/// before taking a median, instead, directly grows the effective
/// sample size the median is computed over — attacking the actual
/// root cause (small per-slot N) rather than smoothing its symptom.
const DT_POOL_CAP: usize = 32;
static DT_POOL: Mutex<heapless::Vec<f32, DT_POOL_CAP>> = Mutex::new(heapless::Vec::new());

/// Median over the pooled multi-slot DT observations, or `None` if
/// the pool is empty (cold boot, or since the last [`reset_dt_pool`]).
pub fn pooled_dt_median() -> Option<f32> {
    let pool = DT_POOL.lock().ok()?;
    if pool.is_empty() {
        return None;
    }
    let mut v: heapless::Vec<f32, DT_POOL_CAP> = pool.clone();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
    Some(v[v.len() / 2])
}

/// How many observations the pool currently holds.
pub fn dt_pool_len() -> usize {
    DT_POOL.lock().map(|p| p.len()).unwrap_or(0)
}

/// Clear the pool — call whenever a one-shot correction (cold
/// acquisition) is about to invalidate every observation gathered
/// before it, same reasoning as [`reset_slot_phase`].
pub fn reset_dt_pool() {
    if let Ok(mut pool) = DT_POOL.lock() {
        pool.clear();
    }
}

/// Compute the median over the current slot's collected DTs, store
/// it as the new offset, then clear the buffer. Should be called
/// once per slot, after the last `record_decode_dt()` for that
/// slot. No-op if the slot produced no decodes — we keep the
/// previous estimate, which is better than zeroing on a transient
/// loss of signal.
pub fn finalize_slot() {
    let median_us: Option<i32> = CURRENT_SLOT_DT.lock().ok().and_then(|mut buf| {
        if buf.is_empty() {
            return None;
        }
        // Median of f32 — partial_cmp because NaN was filtered at
        // record_decode_dt time; unwrap_or is defensive.
        buf.sort_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
        let median_sec = buf[buf.len() / 2];
        let v = (median_sec * 1_000_000.0).round() as i32;
        buf.clear();
        Some(v)
    });
    if let Some(us) = median_us {
        MEDIAN_DT_US.store(us, Ordering::Release);
        SLOT_FINALISED_COUNT.fetch_add(1, Ordering::AcqRel);
    }
}

/// Latest finalised median(DT) in seconds, or `None` if no slot has
/// been finalised yet (cold boot).
pub fn slot_dt_offset() -> Option<f32> {
    let v = MEDIAN_DT_US.load(Ordering::Acquire);
    if v == i32::MIN {
        None
    } else {
        Some((v as f32) / 1_000_000.0)
    }
}

/// How many slots have contributed at least one decode. Useful for
/// "estimate is still warming up" indicators in the UI.
pub fn slots_finalised() -> u32 {
    SLOT_FINALISED_COUNT.load(Ordering::Acquire).max(0) as u32
}

// ────────────────────────────────────────────────────────────────
// Bootstrap slot-boundary auto-sync for live audio sources (UAC /
// Acoustic). wav_sim doesn't use this — its slot boundaries are
// wav-defined and already aligned. NTP is also not used (山頂運用 /
// off-grid: no WiFi). Self-sync via raw coarse_sync candidate DT
// is the only realistic time source.
//
// Flow:
//   - decode_pipeline computes median DT from pass1 candidates after
//     each coarse_sync (raw, not confirmed decodes — gives a signal
//     even when 0 decodes happen yet, which is the cold-start case).
//   - It writes the corresponding sample-count offset via
//     `set_bootstrap_slot_shift_12k`.
//   - The audio source (capture_thread for ES8311 mic /
//     UAC reader_thread for IC-705 USB) reads + clears via
//     `take_bootstrap_slot_shift_12k` at SlotEnd time and lengthens
//     / shortens the next slot by that many samples.
//   - One pass through this loop is usually enough to align (within
//     ±50 ms); subsequent slots see median DT ≈ 0 and the shift goes
//     to zero, so the mechanism is idempotent in steady state.
//
// FT8 slot-shift convention:
//   median DT > 0 → signal arrived LATER than our slot's TX_START
//                 → our slot started TOO EARLY
//                 → lengthen NEXT slot by +DT samples to catch up
//   median DT < 0 → our slot started TOO LATE → shorten next slot.

/// Sample-count adjustment to add to the next slot boundary (12 kHz
/// units). Positive = next slot lasts longer than the nominal 15 s,
/// negative = shorter. Reset to 0 after the consumer reads it via
/// `take_bootstrap_slot_shift_12k`.
static BOOTSTRAP_SLOT_SHIFT_12K: AtomicI32 = AtomicI32::new(0);

/// Count of slots where coarse_sync emitted at least one pass1
/// candidate (i.e. any signal-shaped energy in band). Increments
/// every call to `set_bootstrap_slot_shift_12k`. Used by the menu
/// UX to gate Auto-DF: chicken-and-egg avoidance for the case where
/// `slots_finalised` (= confirmed BP-passing decodes) stays at 0
/// because the band is misaligned or weak. `slots_observed` lets the
/// UI say "ok, sync is at least running" after 2-3 slots even when
/// no full decode has landed yet.
static SLOTS_OBSERVED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// Producer side (decode_pipeline). Overwrites any prior unread value
/// — the most recent slot's estimate is always the freshest. Also
/// increments `SLOTS_OBSERVED` so the UX layer can know how many
/// coarse_sync windows have run.
pub fn set_bootstrap_slot_shift_12k(samples: i32) {
    BOOTSTRAP_SLOT_SHIFT_12K.store(samples, Ordering::Release);
    SLOTS_OBSERVED.fetch_add(1, Ordering::AcqRel);
}

/// How many slots have run coarse_sync since boot. Climbs every
/// ~15 s once the audio source is producing samples. UX gate for
/// Auto-DF: typically allow after `slots_observed() >= 2` so the
/// shift estimator has had a chance to settle.
pub fn slots_observed() -> u32 {
    SLOTS_OBSERVED.load(Ordering::Acquire)
}

/// Consumer side (audio capture thread). Returns the current shift
/// and clears it atomically. Call at SlotEnd time.
pub fn take_bootstrap_slot_shift_12k() -> i32 {
    BOOTSTRAP_SLOT_SHIFT_12K.swap(0, Ordering::AcqRel)
}

/// One-shot cold-acquisition grid shift, 12 kHz samples (#356b).
/// Separate channel from `BOOTSTRAP_SLOT_SHIFT_12K` because this one is
/// **uncapped** — the whole point is a phase error the ±0.2 s bootstrap
/// shift cannot express — and the consumer applies it by lengthening a
/// single slot rather than by nudging. `0` = nothing pending.
static ACQUISITION_SHIFT_12K: AtomicI32 = AtomicI32::new(0);

/// Post the cold-acquisition shift (`ft8::acquire::acquire_slot_phase`'s
/// phase × 12 000). The consumer takes it once and lengthens/shortens
/// the next slot by that much, then reverts to nominal and lets the
/// narrow tracking take over.
pub fn set_acquisition_shift_12k(samples: i32) {
    ACQUISITION_SHIFT_12K.store(samples, Ordering::Release);
}

/// Consumer side — read once at SlotEnd, clears atomically.
pub fn take_acquisition_shift_12k() -> i32 {
    ACQUISITION_SHIFT_12K.swap(0, Ordering::AcqRel)
}

// ────────────────────────────────────────────────────────────────
// Cross-slot phase filter — the "tracking" half of #356

/// Filtered slot-phase estimate, microseconds, wrapped to
/// (−½ period, ½ period]. `i32::MIN` = no observation yet.
static GRID_PHASE_US: AtomicI32 = AtomicI32::new(i32::MIN);

/// Observations folded into [`GRID_PHASE_US`]. The "still settling" /
/// "locked after a few" counter #356 wants — a single-slot median is
/// too noisy to lock a grid to, four is enough.
static GRID_PHASE_OBS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// EMA weight for a new per-slot observation. `0.4` reaches a step
/// within ~4 slots (≈1 min on FT8) and then holds against a single
/// deep-fade slot's outlier — the issue's "four slots is enough" made
/// a filter constant.
const GRID_PHASE_ALPHA: f32 = 0.4;

/// Fold one slot's phase observation into the cross-slot filter.
///
/// `dt_sec` is that slot's own phase estimate — the decode-DT median
/// while tracking, the `ft8::acquire` circular estimate during cold
/// start — and `period_s` is the slot length, so the EMA update
/// wraps correctly at ±½ period (`+7.4 s` and `−7.4 s` are one small
/// step apart, not a period). A single-slot median stays the *input*;
/// this is the layer across slots that `MEDIAN_DT_US` never had.
pub fn observe_slot_phase(dt_sec: f32, period_s: f32) {
    if !dt_sec.is_finite() || !period_s.is_finite() || period_s <= 0.0 {
        return;
    }
    let period = (period_s * 1e6) as i32;
    let half = period / 2;
    let wrap = |x: i32| -> i32 {
        let m = x.rem_euclid(period);
        if m > half { m - period } else { m }
    };
    let obs = wrap((dt_sec * 1e6) as i32);
    let prev = GRID_PHASE_US.load(Ordering::Acquire);
    let next = if prev == i32::MIN {
        obs
    } else {
        wrap(prev + (GRID_PHASE_ALPHA * wrap(obs - prev) as f32) as i32)
    };
    GRID_PHASE_US.store(next, Ordering::Release);
    GRID_PHASE_OBS.fetch_add(1, Ordering::AcqRel);
}

/// The cross-slot-filtered grid phase, seconds, or `None` before the
/// first [`observe_slot_phase`].
pub fn filtered_slot_phase() -> Option<f32> {
    let v = GRID_PHASE_US.load(Ordering::Acquire);
    (v != i32::MIN).then_some(v as f32 / 1e6)
}

/// How many slot observations the filter has folded in.
pub fn slot_phase_observations() -> u32 {
    GRID_PHASE_OBS.load(Ordering::Acquire)
}

/// Clear the filter — on QSY, or a deliberate re-acquire.
pub fn reset_slot_phase() {
    GRID_PHASE_US.store(i32::MIN, Ordering::Release);
    GRID_PHASE_OBS.store(0, Ordering::Release);
}

// ────────────────────────────────────────────────────────────────
// Capture-slot index + parity (issue #110).
//
// Published by the audio source (capture_thread / wav_sim driver /
// TxTest 15 s timer) at each slot boundary. Read by the TX scheduler
// to decide whether to fire in this slot (parity match) and how much
// time is left in the slot (TX must complete within 15 s).
//
// `wav_idx` is the audio-source canonical slot counter — same value
// that ends up in `embedded_shared::pipeline::SpecBundle.wav_idx`
// and `Slot.wav_idx`. Using one counter for both audio framing and
// FSM gating guarantees the FSM's notion of "peer's slot" matches
// the audio that actually fed the decode.
//
// Stored together behind a `Mutex` because Xtensa LX6 / LX7 don't
// expose lock-free 64-bit atomics — and we need the (wav_idx,
// start_us) pair to be torn-read-free anyway. Contention is trivial:
// producer writes once per 15 s slot boundary, consumer reads once
// per 100 ms scheduler poll.
//
// `None` = not yet published (cold boot). Readers return `None` so
// the TX scheduler skips this iteration rather than firing on parity
// bit 0 of an undefined counter.

/// The capture slot the audio source is filling right now.
///
/// `len_us` is the slot's *own* length, which is not always the
/// nominal 15 s: cold acquisition lengthens one slot by up to a whole
/// period to move the grid, and air-sync nudges it by up to ±200 ms.
/// A source that knows its next boundary publishes it through
/// [`publish_capture_slot_len_us`]; one that does not leaves `None`
/// and readers fall back to the nominal length.
#[derive(Clone, Copy)]
struct CaptureSlot {
    wav_idx: u32,
    start_us: i64,
    len_us: Option<i64>,
}

static CAPTURE_SLOT: Mutex<Option<CaptureSlot>> = Mutex::new(None);

/// Audio source side. Call once per slot boundary, AT slot START
/// (i.e. when capture of the new slot's audio begins). `wav_idx` is
/// the slot identifier that will travel with this slot's audio
/// through stage1_inc → SpecBundle/Slot → decode. `now_mono_us` is
/// `esp_timer_get_time()` (or equivalent monotonic μs).
pub fn publish_capture_slot(wav_idx: u32, now_mono_us: i64) {
    if let Ok(mut g) = CAPTURE_SLOT.lock() {
        *g = Some(CaptureSlot {
            wav_idx,
            start_us: now_mono_us,
            len_us: None,
        });
    }
}

/// Audio source side, optional companion to [`publish_capture_slot`]:
/// how long the slot just started will run. Call it after the
/// boundary has been published and after any shift has been applied
/// to the new slot's target, so the value is the one the source will
/// actually count to.
///
/// Sources that never shift a slot can skip it — readers treat a
/// missing length as the nominal one.
pub fn publish_capture_slot_len_us(len_us: i64) {
    let Ok(mut g) = CAPTURE_SLOT.lock() else {
        return;
    };
    if let Some(slot) = g.as_mut() {
        slot.len_us = Some(len_us);
    }
}

/// Current capture slot's `wav_idx`, or `None` before the audio
/// source has published any boundary.
pub fn current_capture_wav_idx() -> Option<u32> {
    CAPTURE_SLOT.lock().ok().and_then(|g| g.map(|s| s.wav_idx))
}

/// Parity of the current capture slot. `None` before first publish.
pub fn current_capture_parity() -> Option<Parity> {
    current_capture_wav_idx().map(Parity::from_slot_index)
}

/// Microseconds elapsed since the current capture slot started.
/// Clamped to `>= 0` in case the monotonic clock somehow regresses
/// (it doesn't on esp-idf, but defensive). `None` before first publish.
pub fn time_into_capture_slot_us(now_mono_us: i64) -> Option<i64> {
    CAPTURE_SLOT
        .lock()
        .ok()
        .and_then(|g| g.map(|s| (now_mono_us - s.start_us).max(0)))
}

/// Atomic combined read of `(wav_idx, time_into_slot_us)`. Callers
/// that need *both* values to refer to the same slot (e.g. the TX
/// scheduler's parity + launch-deadline check) must use this instead
/// of pairing `current_capture_wav_idx()` with
/// `time_into_capture_slot_us()` — the two-call form holds the
/// mutex twice and races with `publish_capture_slot()` if a slot
/// boundary crosses between them, yielding `(slot N, time_into_N+1)`.
/// `None` before the audio source has published any boundary.
pub fn current_capture_info(now_mono_us: i64) -> Option<(u32, i64)> {
    current_capture_info_with_len(now_mono_us).map(|(w, into, _)| (w, into))
}

/// [`current_capture_info`] plus the slot's own length, when the
/// audio source published one ([`publish_capture_slot_len_us`]).
/// Same single-lock guarantee: all three values describe one slot.
pub fn current_capture_info_with_len(now_mono_us: i64) -> Option<(u32, i64, Option<i64>)> {
    CAPTURE_SLOT
        .lock()
        .ok()
        .and_then(|g| g.map(|s| (s.wav_idx, (now_mono_us - s.start_us).max(0), s.len_us)))
}

/// Where the slot a decoder is *working on* ends, on the monotonic
/// clock, given how far `now` is into the slot the audio source is
/// capturing (`into`) and that slot's length.
///
/// A decoder gets a slot's audio shortly before the audio source
/// finishes capturing it, so the slot it holds is normally the one
/// being captured and ends `len_us - into` from now. If the source
/// has already crossed the boundary, the slot the decoder holds is
/// the one that ended `into` ago.
///
/// The discriminator is half a slot, and the distance from it is the
/// whole point. An earlier version of this in the CoreS3 pipeline
/// compared `into` against the emit point itself (14.0 s of 15) —
/// which is exactly where the decoder reads it, so a few ms of jitter
/// either way flipped the answer by a whole slot. Hardware
/// (`sim_slotendhint_noclock_offset3000_2026-09-18.log`) alternated:
/// every other slot was reported as long over when it had ~1.1 s
/// left, and the key-up floor threw it away. Both real readings —
/// just before the boundary, or shortly after it — are seconds clear
/// of `len/2`.
pub fn decoded_slot_end_us(now_mono_us: i64, into_us: i64, len_us: i64) -> i64 {
    if into_us >= len_us / 2 {
        now_mono_us + (len_us - into_us)
    } else {
        now_mono_us - into_us
    }
}

/// Test-only reset. The statics persist for the whole process so
/// each test case starts uninitialised.
#[cfg(test)]
pub fn reset_capture_slot_for_test() {
    if let Ok(mut g) = CAPTURE_SLOT.lock() {
        *g = None;
    }
}

// ──────────────────────────────────────────────────────────────────────
// UTC slot phase — the bootstrap the two correction sources above cannot
// provide

/// Below this, the system clock has not been set by NTP and is still
/// counting from the epoch the ESP-IDF boot left it at. 2020-09-13.
const PLAUSIBLE_UNIX_SECS: u64 = 1_600_000_000;

/// When set, [`utc_now_ms`] reports no clock regardless of the real
/// one.
///
/// Two callers, one reason. The on-device `MFSK_CORES3_SIM` harness
/// uses it to reproduce the clockless hilltop the grid-alignment code
/// is for, without having to stop `pmic::init` seeding the system
/// clock from the RTC. And `grid_src::GridSource::AirDt` — the
/// operator choosing the air over UTC — uses it so the choice cannot
/// be undone mid-session by a clock that syncs later: a phase handed
/// to UTC halfway through is a phase taken away from a grid that was
/// working.
static SIM_SUPPRESS_CLOCK: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Force [`utc_now_ms`] to report no clock.
pub fn suppress_clock(on: bool) {
    SIM_SUPPRESS_CLOCK.store(on, Ordering::Release);
}

/// Wall-clock UTC in milliseconds, or `None` while the clock is still
/// unset.
///
/// The distinction matters more than it looks: a receiver that aligns
/// its slots to an unset clock is not "roughly aligned", it is aligned
/// to an arbitrary phase *and cannot tell*. Callers are expected to
/// say which of the two they are doing.
pub fn utc_now_ms() -> Option<u64> {
    if SIM_SUPPRESS_CLOCK.load(Ordering::Acquire) {
        return None;
    }
    let d = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?;
    (d.as_secs() >= PLAUSIBLE_UNIX_SECS).then_some(d.as_millis() as u64)
}

/// Wall-clock UTC in microseconds, or `None` while the clock is unset.
///
/// [`utc_now_ms`]'s floor to the millisecond is 12 samples of phase at
/// 12 kHz — as large as the error the slot grid is now held to. Only
/// [`GridPhase`]'s measurement needs this; everything that asks "is it
/// a new slot yet" is fine with milliseconds.
pub fn utc_now_us() -> Option<u64> {
    if SIM_SUPPRESS_CLOCK.load(Ordering::Acquire) {
        return None;
    }
    let d = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?;
    (d.as_secs() >= PLAUSIBLE_UNIX_SECS).then_some(d.as_micros() as u64)
}

/// 12 kHz samples from `now_us` to the next boundary of a
/// `period_ms`-millisecond grid, to the microsecond (floored to the
/// sample). A whole period exactly on a boundary, as
/// [`samples_to_next_slot_12k_from`].
pub fn samples_to_next_slot_12k_from_us(now_us: u64, period_ms: u64) -> i64 {
    let period_us = period_ms * 1_000;
    let remain_us = period_us - now_us % period_us;
    (remain_us * 12 / 1_000) as i64
}

/// **Where a sample-counted slot grid sits against UTC**, from the
/// blocks of audio that arrive — not from one clock read.
///
/// A grid anchored by reading the clock when a block arrives inherits
/// that block's delivery delay: the tick the reader woke on, the USB
/// transfer it came in. Measured on the CoreS3 SIM (2026-09-22,
/// `logs/sim_gridprobe_exact_*`), one-shot anchors landed −9 to +2 ms
/// from the audio's true start, and a weak FT8 station can hang on
/// 5 ms of phase.
///
/// Each block gives `grid_remain − clock_remain`: samples to the grid's
/// next boundary counted from the block's **last** sample, minus
/// samples to UTC's next boundary counted from *now*. The block's last
/// sample was captured some delay `L ≥ 0` before now, so that
/// difference is the grid's error plus `12·L`. Its minimum over a slot's
/// worth of blocks is the error plus the *smallest* delay seen — the
/// jitter falls out, and what is left is the path's fixed latency,
/// which no receiver can see without a reference and WSJT-X does not
/// correct either. Positive: the grid's boundary is later than UTC's.
#[derive(Clone, Copy, Debug, Default)]
pub struct GridPhase {
    min: Option<i64>,
    n: u32,
    /// The [`clock_epoch`] this window's blocks were read on.
    epoch: Option<u32>,
}

impl GridPhase {
    /// Blocks needed before [`GridPhase::take`] answers. A slot is
    /// ~700 blocks of radio audio; this only stops a slot cut short by
    /// a re-anchor from reporting on a handful.
    pub const MIN_BLOCKS: u32 = 32;

    pub const fn new() -> Self {
        Self {
            min: None,
            n: 0,
            epoch: None,
        }
    }

    /// One block. Both arguments in samples; `slot_len` the grid's
    /// period in samples. The difference is taken modulo the period,
    /// so a block straddling a boundary reads the same as any other.
    ///
    /// `epoch` is [`clock_epoch`] at the read. **A block on a new
    /// epoch restarts the window**: the minimum would otherwise keep
    /// whichever clock read lower. Measured on the CoreS3 with an
    /// IC-705, 2026-09-23 (`logs/udp_civ_probe_2026-09-23.log`): NTP
    /// landed inside slot 2, its RTC-clock blocks read −20 and won the
    /// minimum over the NTP ones, the grid was "corrected" by −20, and
    /// the real +972 (+81 ms) stood until slot 3 had measured it
    /// cleanly — two slots decoded 81 ms late. The same shape is in
    /// 2026-09-22's `live_ft8_fea56c84` (+61.6, +94.8 ms, then +1.6).
    pub fn observe(&mut self, epoch: u32, grid_remain: i64, clock_remain: i64, slot_len: i64) {
        if self.epoch != Some(epoch) {
            *self = Self {
                epoch: Some(epoch),
                ..Self::new()
            };
        }
        let d = (grid_remain - clock_remain).rem_euclid(slot_len);
        let d = if d > slot_len / 2 { d - slot_len } else { d };
        self.min = Some(self.min.map_or(d, |m| m.min(d)));
        self.n += 1;
    }

    /// The estimate, and a fresh window. `None` below
    /// [`GridPhase::MIN_BLOCKS`].
    pub fn take(&mut self) -> Option<i64> {
        let out = (self.n >= Self::MIN_BLOCKS).then_some(self.min).flatten();
        *self = Self::new();
        out
    }
}

/// The modular arithmetic behind [`samples_to_next_slot_12k`] and
/// [`samples_to_next_slot_12k_ms`], with the clock read passed in.
///
/// Split out so the phase maths can be tested without a settable
/// system clock — `utc_now_ms` reads `SystemTime::now()` and there is
/// no seam. Exactly on a boundary (`now_ms % period_ms == 0`) this
/// returns a whole slot, not zero: the *next* boundary is a full
/// period away.
fn samples_to_next_slot_12k_from(now_ms: u64, period_ms: u64) -> usize {
    let into_slot = now_ms % period_ms;
    let remain_ms = period_ms - into_slot;
    (remain_ms * 12) as usize
}

/// 12 kHz samples from now until the next UTC boundary of a
/// `period_ms`-millisecond slot grid.
///
/// FT4's slot is 7.5 s, which [`samples_to_next_slot_12k`]'s whole-second
/// argument cannot express — this is the same phase source in
/// milliseconds. See that function for why UTC is the bootstrap the
/// DT-median correction cannot be.
///
/// `None` while the clock is unset ([`utc_now_ms`]).
pub fn samples_to_next_slot_12k_ms(period_ms: u64) -> Option<usize> {
    Some(samples_to_next_slot_12k_from(utc_now_ms()?, period_ms))
}

/// 12 kHz samples from now until the next UTC boundary of a
/// `slot_len_s`-second slot grid, and how far the current stream
/// position is from that grid.
///
/// This is the phase source a capture path needs and neither
/// [`slot_dt_offset`] nor GPS currently supplies. The DT-median
/// correction above is a *refinement*: it needs decodes to exist
/// before it can say anything, and on FT8 a slot that is more than
/// ±2.5 s out produces no decodes at all — so it cannot pull itself
/// up from an arbitrary phase. UTC can, and NTP is already in every
/// app that has WiFi.
///
/// `None` while the clock is unset ([`utc_now_ms`]).
pub fn samples_to_next_slot_12k(slot_len_s: u64) -> Option<usize> {
    samples_to_next_slot_12k_ms(slot_len_s * 1_000)
}

// ──────────────────────────────────────────────────────────────────────
// Where the system clock came from

/// What last set the system clock.
///
/// A `SystemTime` carries a value and nothing else, and that is the
/// whole of the bug this exists to prevent: on the CoreS3 the boot
/// order is `pmic::init` → `rtc::read_into_system_clock` → (30 s
/// later) WiFi → NTP, so by the time anything asks "is the clock
/// set?" the answer is yes and the honest answer is "yes, from the
/// chip we were about to correct".
///
/// Measured consequence, 2026-09-02: every CoreS3 log from 08-31
/// onwards shows `rtc: BM8563 set to X` about one second after
/// `rtc: system clock set from BM8563 — X`, with the same X, and
/// *before* `NTP: starting sync`. The chip had been writing its own
/// value back to itself on every boot for the whole history of those
/// logs, so NTP never reached it. Worse, the round trip is lossy in
/// one direction — `read_epoch` returns whole seconds and
/// `read_into_system_clock` commits them with `tv_usec: 0`, then the
/// write happens ~1 s later and truncates again — so each boot set
/// the RTC back by between 0.98 and 1.98 s. The 8 h drift run found
/// the chip **186 s** behind NTP at t0, which 62.75 ppm cannot
/// explain over any plausible interval; ~120 boots of that ratchet
/// can (#354).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClockSource {
    /// Never set: still counting from whatever the ESP-IDF boot left.
    Unset,
    /// Read out of the battery-backed RTC. Plausible, not disciplined.
    Rtc,
    /// Disciplined by NTP. Worth writing back to the RTC.
    Ntp,
    /// Set from the radio's GPS clock (CI-V `23 00`, [`crate::gps_edge`]): placed on
    /// the radio's second to within the CI-V round trip, so as good as NTP for a
    /// slot grid, and the only one on a summit. Also worth writing back.
    Gps,
}

static CLOCK_SOURCE: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// Bumped each time the clock's source changes — the moments it can
/// step. See [`clock_epoch`].
static CLOCK_EPOCH: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The system clock now holds a value read out of the RTC.
pub fn note_clock_from_rtc() {
    // Never demote a disciplined clock: NTP may already have run.
    if CLOCK_SOURCE
        .compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
    {
        CLOCK_EPOCH.fetch_add(1, Ordering::AcqRel);
    }
}

/// The system clock has been set from the radio's GPS clock. NTP, when it runs,
/// is not demoted by this (and does not demote it: either is a disciplined clock).
pub fn note_clock_from_gps() {
    if CLOCK_SOURCE.swap(3, Ordering::AcqRel) != 3 {
        CLOCK_EPOCH.fetch_add(1, Ordering::AcqRel);
    }
}

/// The system clock has been disciplined by NTP.
pub fn note_clock_from_ntp() {
    // Polled (`ntp::note_sync_completed`), so only the transition
    // counts as a step.
    if CLOCK_SOURCE.swap(2, Ordering::AcqRel) != 2 {
        CLOCK_EPOCH.fetch_add(1, Ordering::AcqRel);
    }
}

/// Which clock a measurement against [`utc_now_us`] was taken on.
///
/// Changes when the source does: RTC → NTP is a step of up to a few
/// hundred ms (the RTC holds whole seconds and is written back within
/// ~50 ms), and a comparison that spans it compares two clocks.
/// [`GridPhase`] uses it to drop the blocks read before a step.
pub fn clock_epoch() -> u32 {
    CLOCK_EPOCH.load(Ordering::Acquire)
}

/// What last set the system clock.
pub fn clock_source() -> ClockSource {
    match CLOCK_SOURCE.load(Ordering::Acquire) {
        1 => ClockSource::Rtc,
        2 => ClockSource::Ntp,
        3 => ClockSource::Gps,
        _ => ClockSource::Unset,
    }
}

/// Whether the system clock was set from the radio's GPS ([`note_clock_from_gps`]).
///
/// **Not part of [`clock_is_disciplined`] on purpose.** That predicate hands the slot grid to
/// UTC and stops the air acquisition, and labels the grid `ntp`; a GPS-set clock is placed to
/// the CI-V round trip but has not been seen to hold a grid on a radio. Whether it may take
/// the same role (and what the grid is then called) is the owner's decision after a run on
/// the board; until then the air acquisition runs on top of the better starting clock.
pub fn clock_is_from_gps() -> bool {
    clock_source() == ClockSource::Gps
}

/// Whether the system clock is good enough to write back into the RTC.
///
/// This is the predicate the three RTC-write sites want.
/// [`utc_now_ms`] is not: it answers "is this value plausible", which
/// an RTC-seeded clock satisfies by construction.
pub fn clock_is_disciplined() -> bool {
    clock_source() == ClockSource::Ntp
}

// ────────────────────────────────────────────────────────────────
// What the slot grid's phase is anchored to

/// What the slot grid's *phase* is currently anchored to — a separate
/// question from [`ClockSource`], which is what last set the system
/// *clock*.
///
/// The two come apart in the field (#356): with no network, the grid
/// can be locked to off-air FT8 Costas phase (`Air`) while the system
/// clock is only ever a plausible `Rtc` value. The issue's rule — "an
/// operator must never have to guess what the grid is anchored to" — is
/// why this is a first-class value, meant for the panel, every log line,
/// and the ADIF record.
///
/// Ordered worst-to-best so `>=` comparisons read naturally. `Air` and
/// `Ntp` are both "good": `Ntp` additionally carries a UTC epoch,
/// `Air` carries only phase-mod-slot-length, but for the capture window
/// that is all either one is used for.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Default)]
pub enum GridLock {
    /// Never anchored — free-running from the first captured sample.
    #[default]
    FreeRun,
    /// A plausible RTC value set the phase. Good to seconds, drifting
    /// at tens of ppm.
    Rtc,
    /// Locked to off-air FT8 Costas phase (#356). No UTC epoch; the
    /// phase, mod the slot length, tracks the band's median clock.
    Air,
    /// NTP disciplined the system clock and the grid follows it.
    Ntp,
}

impl GridLock {
    /// Short tag for the link bar / log line / ADIF `APP_*` field.
    pub fn label(self) -> &'static str {
        match self {
            GridLock::FreeRun => "free-run",
            GridLock::Rtc => "rtc",
            GridLock::Air => "air",
            GridLock::Ntp => "ntp",
        }
    }
}

static GRID_LOCK: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// Record what anchored the grid phase. Idempotent; the caller owns the
/// precedence policy (e.g. whether a fresh `Air` lock should override a
/// stale `Ntp` one) — this only stores.
pub fn note_grid_lock(state: GridLock) {
    GRID_LOCK.store(state as u8, Ordering::Release);
}

/// What the grid phase is anchored to right now.
pub fn grid_lock() -> GridLock {
    match GRID_LOCK.load(Ordering::Acquire) {
        1 => GridLock::Rtc,
        2 => GridLock::Air,
        3 => GridLock::Ntp,
        _ => GridLock::FreeRun,
    }
}

/// Whether the grid is anchored well enough to demodulate against —
/// `Air` or `Ntp`. `Rtc` is deliberately *not* enough: it can be
/// seconds out, past what the ±1 s coarse search can recover (#356).
pub fn grid_is_locked() -> bool {
    grid_lock() >= GridLock::Air
}

#[cfg(test)]
mod clock_source_tests {
    use super::*;

    /// The ordering the CoreS3 boot actually performs, and the one
    /// that used to launder an RTC error back into the chip.
    #[test]
    fn rtc_then_ntp_ends_disciplined_and_rtc_cannot_demote() {
        CLOCK_SOURCE.store(0, Ordering::Release);
        assert_eq!(clock_source(), ClockSource::Unset);
        assert!(!clock_is_disciplined());

        note_clock_from_rtc();
        assert_eq!(clock_source(), ClockSource::Rtc);
        // The whole point: a plausible clock is not a disciplined one.
        assert!(!clock_is_disciplined());

        note_clock_from_ntp();
        assert!(clock_is_disciplined());

        // GPS sets the source but is not NTP-disciplined (see `clock_is_from_gps`).
        CLOCK_SOURCE.store(1, Ordering::Release);
        note_clock_from_gps();
        assert!(clock_is_from_gps() && !clock_is_disciplined());
        CLOCK_SOURCE.store(2, Ordering::Release);

        // A later RTC read (a second receiver starting, say) must not
        // pull the state back down.
        note_clock_from_rtc();
        assert!(clock_is_disciplined());
    }
}

#[cfg(test)]
mod slot_phase_filter_tests {
    use super::*;

    #[test]
    fn ema_converges_then_holds_against_an_outlier() {
        reset_slot_phase();
        assert!(filtered_slot_phase().is_none());

        for _ in 0..6 {
            observe_slot_phase(0.30, 15.0);
        }
        let after = filtered_slot_phase().unwrap();
        assert!((after - 0.30).abs() < 0.02, "converged to {after}");
        assert!(slot_phase_observations() >= 6);

        // One deep-fade slot throws a wild median; the filter barely moves.
        observe_slot_phase(-5.0, 15.0);
        let jerked = filtered_slot_phase().unwrap();
        assert!((jerked - 0.30).abs() < 2.4, "outlier moved it to {jerked}");
    }

    #[test]
    fn ema_wraps_at_the_half_period() {
        reset_slot_phase();
        // Estimates jittering around +7.4 / −7.4 (the same phase on a
        // 15 s grid) must not average toward zero.
        for dt in [7.4_f32, -7.4, 7.3, -7.45, 7.35] {
            observe_slot_phase(dt, 15.0);
        }
        let p = filtered_slot_phase().unwrap();
        assert!(p.abs() > 7.0, "wrapped estimate landed at {p}");
    }

    #[test]
    fn rejects_bad_input_and_resets() {
        reset_slot_phase();
        observe_slot_phase(f32::NAN, 15.0);
        observe_slot_phase(0.1, 0.0);
        observe_slot_phase(0.1, f32::INFINITY);
        assert!(filtered_slot_phase().is_none());

        observe_slot_phase(0.1, 15.0);
        assert!(filtered_slot_phase().is_some());
        reset_slot_phase();
        assert!(filtered_slot_phase().is_none());
        assert_eq!(slot_phase_observations(), 0);
    }
}

#[cfg(test)]
mod grid_lock_tests {
    use super::*;

    #[test]
    fn ordering_and_locked_predicate() {
        assert!(GridLock::FreeRun < GridLock::Rtc);
        assert!(GridLock::Rtc < GridLock::Air);
        assert!(GridLock::Air < GridLock::Ntp);

        GRID_LOCK.store(0, Ordering::Release);
        assert_eq!(grid_lock(), GridLock::FreeRun);
        assert!(!grid_is_locked());

        note_grid_lock(GridLock::Rtc);
        assert_eq!(grid_lock(), GridLock::Rtc);
        // An RTC value alone can be seconds out — not "locked".
        assert!(!grid_is_locked());

        note_grid_lock(GridLock::Air);
        assert_eq!(grid_lock(), GridLock::Air);
        assert!(grid_is_locked());

        note_grid_lock(GridLock::Ntp);
        assert!(grid_is_locked());

        // `note_grid_lock` only stores — precedence is the caller's.
        note_grid_lock(GridLock::FreeRun);
        assert_eq!(grid_lock(), GridLock::FreeRun);
    }

    #[test]
    fn labels_are_stable() {
        assert_eq!(GridLock::FreeRun.label(), "free-run");
        assert_eq!(GridLock::Rtc.label(), "rtc");
        assert_eq!(GridLock::Air.label(), "air");
        assert_eq!(GridLock::Ntp.label(), "ntp");
    }
}

#[cfg(test)]
mod slot_phase_tests {
    use super::samples_to_next_slot_12k_from;

    #[test]
    fn ft4_seven_point_five_second_grid() {
        // 2.0 s into a 7.5 s slot → 5.5 s left → 66 000 samples @ 12 kHz.
        assert_eq!(samples_to_next_slot_12k_from(2_000, 7_500), 66_000);
    }

    #[test]
    fn ft8_fifteen_second_grid_still_matches_the_seconds_form() {
        // 10 s into 15 s → 5 s → 60 000. `samples_to_next_slot_12k(15)`
        // now routes through here; this pins that it did not change.
        assert_eq!(samples_to_next_slot_12k_from(10_000, 15_000), 60_000);
    }

    #[test]
    fn on_the_boundary_is_a_whole_slot_not_zero() {
        assert_eq!(samples_to_next_slot_12k_from(0, 7_500), 90_000);
        assert_eq!(samples_to_next_slot_12k_from(45_000, 7_500), 90_000);
    }

    #[test]
    fn millisecond_offsets_the_seconds_form_could_not_reach() {
        // 3 750 ms into a 7.5 s slot — the half-slot FT4 sequencing
        // boundary — → 3.75 s → 45 000.
        assert_eq!(samples_to_next_slot_12k_from(3_750, 7_500), 45_000);
        // 7 499 ms in → 1 ms → 12 samples.
        assert_eq!(samples_to_next_slot_12k_from(7_499, 7_500), 12);
    }
}

#[cfg(test)]
mod capture_slot_end_tests {
    use super::*;

    /// One FT8 slot, and where stage1_inc emits its SpecBundle inside
    /// one — 168 000 of 180 000 samples at 12 kHz.
    const SLOT_US: i64 = 15_000_000;
    const EMIT_INTO_SLOT_US: i64 = 14_000_000;

    #[test]
    fn a_bundle_read_before_the_boundary_ends_at_that_boundary() {
        let now = 1_000_000_000;
        assert_eq!(
            decoded_slot_end_us(now, EMIT_INTO_SLOT_US, SLOT_US),
            now + 1_000_000
        );
    }

    #[test]
    fn a_few_milliseconds_either_side_of_the_emit_point_read_the_same() {
        // The regression this rule exists for: the CoreS3 hint used to
        // split at the emit point, so 13.997 s in — the audio source a
        // chunk ahead of stage1_inc — reported a slot that had ended
        // 14 s ago, and the key-up floor dropped a slot with 1.1 s left.
        let now = 1_000_000_000;
        for into in [
            EMIT_INTO_SLOT_US - 3_000,
            EMIT_INTO_SLOT_US,
            EMIT_INTO_SLOT_US + 3_000,
        ] {
            let end = decoded_slot_end_us(now, into, SLOT_US);
            assert!(
                (end - now - 1_000_000).abs() <= 3_000,
                "into={into} gave end-now={}",
                end - now
            );
        }
    }

    #[test]
    fn a_bundle_read_after_the_boundary_ended_that_long_ago() {
        // The decoder was busy: the bundle is picked up 0.3 s into the
        // next capture slot, so its own slot ended 0.3 s ago.
        let now = 1_000_000_000;
        assert_eq!(decoded_slot_end_us(now, 300_000, SLOT_US), now - 300_000);
    }

    #[test]
    fn the_slot_a_cold_acquisition_lengthened_ends_where_it_says() {
        // Acquisition shifts the grid by lengthening one slot — here by
        // 38 093 samples (+3.17 s). The bundle still leaves stage1_inc
        // 14.0 s in, and the extra 3.17 s of tail is real decode time:
        // reading it as a nominal slot would throw it away.
        let now = 1_000_000_000;
        let len = SLOT_US + 3_174_000;
        assert_eq!(
            decoded_slot_end_us(now, EMIT_INTO_SLOT_US, len),
            now + 4_174_000
        );
    }

    #[test]
    fn a_published_length_travels_with_its_boundary() {
        reset_capture_slot_for_test();
        publish_capture_slot(7, 500_000);
        assert_eq!(
            current_capture_info_with_len(500_000 + 14_000_000),
            Some((7, 14_000_000, None)),
            "a source that publishes no length must not invent one"
        );
        publish_capture_slot_len_us(18_174_000);
        assert_eq!(
            current_capture_info_with_len(500_000 + 14_000_000),
            Some((7, 14_000_000, Some(18_174_000)))
        );
        // A new boundary clears the previous slot's length rather than
        // carrying it into a slot that may be nominal again.
        publish_capture_slot(8, 18_674_000);
        assert_eq!(
            current_capture_info_with_len(18_674_000),
            Some((8, 0, None))
        );
        reset_capture_slot_for_test();
    }
}

#[cfg(test)]
mod grid_phase_tests {
    use super::{GridPhase, samples_to_next_slot_12k_from_us};

    const SLOT: i64 = 180_000;

    #[test]
    fn microsecond_remain_is_sample_exact() {
        // 10.000 s into a 15 s slot: 5 s = 60 000 samples.
        assert_eq!(samples_to_next_slot_12k_from_us(10_000_000, 15_000), 60_000);
        // 84 µs later: 4 999 916 µs = 59 998.99 samples, floored.
        assert_eq!(samples_to_next_slot_12k_from_us(10_000_084, 15_000), 59_998);
        // Exactly on a boundary: a whole period.
        assert_eq!(samples_to_next_slot_12k_from_us(15_000_000, 15_000), SLOT);
    }

    /// Delivery delay only ever adds; the minimum recovers the error.
    #[test]
    fn minimum_over_blocks_strips_delivery_jitter() {
        let err = -108; // grid 9 ms early
        let mut g = GridPhase::new();
        for k in 0..700i64 {
            let delay = (k * 37) % 120; // 0-10 ms of jitter, in samples
            let clock_remain = 90_000 - k * 256;
            let grid_remain = clock_remain + err + delay;
            g.observe(0, grid_remain, clock_remain, SLOT);
        }
        assert_eq!(g.take(), Some(err));
        // The window is fresh afterwards.
        assert_eq!(g.take(), None);
    }

    /// A block whose grid boundary has just passed while UTC's is a
    /// whole slot away reads the same small error, not ±SLOT.
    #[test]
    fn straddling_a_boundary_wraps() {
        let mut g = GridPhase::new();
        for _ in 0..GridPhase::MIN_BLOCKS {
            g.observe(0, -50, SLOT - 60, SLOT);
        }
        assert_eq!(g.take(), Some(10));
    }

    #[test]
    fn too_few_blocks_is_no_answer() {
        let mut g = GridPhase::new();
        for _ in 0..GridPhase::MIN_BLOCKS - 1 {
            g.observe(0, 0, 0, SLOT);
        }
        assert_eq!(g.take(), None);
    }

    /// Blocks read before a clock step are dropped, not minimised
    /// against the ones after it — the RTC→NTP handover of 2026-09-23.
    #[test]
    fn a_clock_step_restarts_the_window() {
        let mut g = GridPhase::new();
        for k in 0..400i64 {
            let clock_remain = 90_000 - k * 256;
            g.observe(1, clock_remain - 20, clock_remain, SLOT); // RTC clock
        }
        for k in 400..700i64 {
            let clock_remain = 90_000 - k * 256;
            g.observe(2, clock_remain + 972, clock_remain, SLOT); // NTP
        }
        assert_eq!(g.take(), Some(972));
    }

    /// A step too late in the slot leaves too few blocks to answer:
    /// no correction beats a wrong one.
    #[test]
    fn a_late_clock_step_is_no_answer() {
        let mut g = GridPhase::new();
        for _ in 0..600 {
            g.observe(1, -20, 0, SLOT);
        }
        for _ in 0..GridPhase::MIN_BLOCKS - 1 {
            g.observe(2, 972, 0, SLOT);
        }
        assert_eq!(g.take(), None);
    }
}

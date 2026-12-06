// SPDX-License-Identifier: GPL-3.0-only
//! Slot arithmetic on a sample clock: which sample opens which UTC slot, and
//! how a clock that is observed to drift is followed without losing one.
//!
//! Pure integer arithmetic, no `std`, no allocation, no atomics, so the
//! same code runs in the IQ receiver, in the C ABI's stream and on an
//! embedded board.
//!
//! - [`SlotGrid`] is the grid of one period at one sample rate: slot `j`
//!   covers UTC `[j·T, (j+1)·T)`, and starts at the first sample at or after
//!   that boundary.
//! - [`SampleClock`] says what UTC sample 0 fell on. It is told what the
//!   clock reads now ([`SampleClock::observe`]) and moves its answer towards
//!   it at a bounded rate, so a slot boundary slides by milliseconds
//!   instead of jumping and no slot is dropped. A difference past a step
//!   threshold is taken as the clock having been set, and re-anchors at
//!   once.

const NS: i128 = 1_000_000_000;

fn ceil_div(a: i128, b: i128) -> i128 {
    a.div_euclid(b) + i128::from(a.rem_euclid(b) != 0)
}

/// The slots of one period at one sample rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotGrid {
    period_ns: i128,
    rate_hz: u32,
}

impl SlotGrid {
    /// Slots of `period_ns` at `rate_hz` samples per second.
    pub const fn new(period_ns: i64, rate_hz: u32) -> Self {
        Self {
            period_ns: period_ns as i128,
            rate_hz,
        }
    }

    /// A slot's length in samples.
    pub const fn slot_samples(&self) -> u64 {
        (self.period_ns * self.rate_hz as i128 / NS) as u64
    }

    /// First sample of slot `j` when sample 0 is at UTC `anchor_ns`: the
    /// boundary, rounded up to a whole sample.
    pub fn start_of(&self, j: i64, anchor_ns: i64) -> i64 {
        let (j, p, a) = (j as i128, self.period_ns, anchor_ns as i128);
        ceil_div(j * p * self.rate_hz as i128 - a * self.rate_hz as i128, NS) as i64
    }

    /// The slot index whose start is the first at or after sample `k`, and
    /// that start: `(j, start_of(j))`.
    ///
    /// A start is its boundary rounded *up* to a sample, so the sample after
    /// one slot's last can lie up to a sample past the next boundary.
    /// Choosing the boundary by time alone would then skip that slot and open
    /// the one after, losing every other slot of a continuous stream, which
    /// is what a wall-clock anchor off the sample grid used to do. The
    /// candidate one slot earlier is taken when its rounded start is still
    /// at or after `k`.
    pub fn next_start(&self, k: u64, anchor_ns: i64) -> (i64, u64) {
        let (p, a, r) = (self.period_ns, anchor_ns as i128, self.rate_hz as i128);
        let mut j = ceil_div(a * r + k as i128 * NS, p * r) as i64;
        if self.start_of(j - 1, anchor_ns) >= k as i64 {
            j -= 1;
        }
        (j, self.start_of(j, anchor_ns).max(0) as u64)
    }

    /// The slot that follows slot `prev`, which ended just before sample
    /// `prev_end`: slot `prev + 1`, starting at its boundary, which is at
    /// `prev_end` or later (the anchor moved later, or the stream is slower
    /// than the clock: samples between are skipped) or up to `overlap`
    /// samples earlier (the stream is faster: the slot's first samples are
    /// the previous slot's last). `None` if the boundary is further behind
    /// than that, when [`Self::next_start`] should decide.
    ///
    /// This is what lets a clock slew, and a crystal run fast or slow, without
    /// losing a slot or drifting off the grid: a slot always starts on its
    /// own boundary, whichever way the anchor moved, instead of on whichever
    /// boundary the time then points at, or a fixed slot length after the
    /// last (which slides off by the crystal's ppm until it overruns).
    pub fn follow(
        &self,
        prev: i64,
        prev_end: u64,
        anchor_ns: i64,
        overlap: u64,
    ) -> Option<(i64, u64)> {
        let j = prev + 1;
        let start = self.start_of(j, anchor_ns);
        (start >= prev_end as i64 || (prev_end as i64 - start) as u64 <= overlap)
            .then_some((j, start.max(0) as u64))
    }
}

/// What an observation did to a [`SampleClock`].
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockChange {
    /// The first observation: the clock is set.
    First,
    /// Within bounds: the clock moved `by_ns` (possibly 0) towards the
    /// observation. Open slots are unaffected.
    Slewed { by_ns: i64 },
    /// The observation was more than the step threshold away: the clock
    /// re-anchored on it, moving `by_ns`. Slots that were open straddle the
    /// jump and are not slots any more.
    Stepped { by_ns: i64 },
}

/// What UTC sample 0 of a stream fell on, followed through drift.
#[derive(Clone, Copy, Debug)]
pub struct SampleClock {
    rate_hz: u32,
    /// UTC of sample 0 in use.
    anchor_ns: Option<i64>,
    /// Sample index of the last observation, for the slew budget.
    last_sample: u64,
    max_slew_ppm: u32,
    step_ns: i64,
}

impl SampleClock {
    /// A clock for a stream of `rate_hz` samples per second, slewing at most
    /// [`Self::DEFAULT_MAX_SLEW_PPM`] and stepping past
    /// [`Self::DEFAULT_STEP_NS`].
    pub const fn new(rate_hz: u32) -> Self {
        Self {
            rate_hz,
            anchor_ns: None,
            last_sample: 0,
            max_slew_ppm: Self::DEFAULT_MAX_SLEW_PPM,
            step_ns: Self::DEFAULT_STEP_NS,
        }
    }

    /// 400 ppm: 6 ms across an FT8 slot, 60 ms across a minute. A
    /// quartz-and-NTP drift of 13 ppm (1.6 ms per 2 minutes) is absorbed
    /// with room to spare, and a 50 ms host step is followed in two minutes
    /// without moving any one boundary by more than the slot's slack.
    pub const DEFAULT_MAX_SLEW_PPM: u32 = 400;

    /// A difference of more than a second is a clock that was set, not one
    /// that drifted.
    pub const DEFAULT_STEP_NS: i64 = 1_000_000_000;

    pub const fn with_max_slew_ppm(mut self, ppm: u32) -> Self {
        self.max_slew_ppm = ppm;
        self
    }

    pub const fn with_step_ns(mut self, ns: i64) -> Self {
        self.step_ns = ns;
        self
    }

    /// UTC of sample 0 in use, if the clock has been set.
    pub fn anchor_ns(&self) -> Option<i64> {
        self.anchor_ns
    }

    /// The UTC the stream's sample `k` is at, if the clock has been set.
    pub fn utc_of(&self, k: u64) -> Option<i64> {
        self.anchor_ns
            .map(|a| a + (k as i128 * NS / self.rate_hz as i128) as i64)
    }

    /// Set the clock to this reading at once, as a step: for a caller who knows the clock was
    /// wrong, not drifting (the stream's rate was corrected by a lot, #686), and does not want to wait
    /// for the slew to catch up. Returns `First` on a clock not set yet, else `Stepped` by the error.
    pub fn step_to(&mut self, utc_ns: i64, at_sample: u64) -> ClockChange {
        let implied = utc_ns - (at_sample as i128 * NS / self.rate_hz as i128) as i64;
        self.last_sample = at_sample;
        match self.anchor_ns.replace(implied) {
            None => ClockChange::First,
            Some(current) => ClockChange::Stepped {
                by_ns: implied - current,
            },
        }
    }

    /// The stream's sample `at_sample` was at UTC `utc_ns` (nanoseconds
    /// since the Unix epoch).
    pub fn observe(&mut self, utc_ns: i64, at_sample: u64) -> ClockChange {
        let implied = utc_ns - (at_sample as i128 * NS / self.rate_hz as i128) as i64;
        let Some(current) = self.anchor_ns else {
            self.anchor_ns = Some(implied);
            self.last_sample = at_sample;
            return ClockChange::First;
        };
        let error = implied - current;
        let elapsed_ns =
            (at_sample.saturating_sub(self.last_sample) as i128 * NS / self.rate_hz as i128) as i64;
        self.last_sample = at_sample;
        if error.abs() > self.step_ns {
            self.anchor_ns = Some(implied);
            return ClockChange::Stepped { by_ns: error };
        }
        let budget = (elapsed_ns as i128 * self.max_slew_ppm as i128 / 1_000_000) as i64;
        let by_ns = error.clamp(-budget, budget);
        self.anchor_ns = Some(current + by_ns);
        ClockChange::Slewed { by_ns }
    }
}

/// Samples kept so a slot can start before the previous one ended: 0.2 s of
/// 12 kHz audio, which covers 400 ppm of a 300 s slot.
pub const OVERLAP_SAMPLES: usize = 2_400;

/// What a [`SlotStream`] reports as samples go by.
#[derive(Debug)]
#[non_exhaustive]
pub enum SlotEvent<'a, T> {
    /// Slot `slot` opens at sample `start`. Its first `replayed` samples were fed before (the previous slot's last ones, when the anchor moved earlier or the stream
    /// runs fast): they come next, as [`Samples`](Self::Samples) at offset 0.
    Open {
        slot: i64,
        start: u64,
        replayed: usize,
    },
    /// The slot's samples from `offset` on (offset 0 is its first sample).
    Samples {
        slot: i64,
        offset: usize,
        samples: &'a [T],
    },
    /// The slot is complete (it had all its samples).
    Close { slot: i64, start: u64 },
}

/// Cuts a continuous stream of samples (at the grid's rate) into the slots of a [`SlotGrid`] **as they go by**, each on its own boundary, following a [`SampleClock`]'s anchor as it
/// slews: the first slot at [`SlotGrid::next_start`], every next one at [`SlotGrid::follow`] with [`OVERLAP_SAMPLES`] kept to replay. It holds no slot, only that history, so a
/// consumer that cannot hold a whole slot (a board feeding a producer sample by sample) cuts with the same logic as one that can ([`SlotCutter`], built on it).
pub struct SlotStream<T> {
    grid: SlotGrid,
    slot_len: usize,
    /// Index of the next sample [`Self::feed`] will be given.
    k_next: u64,
    /// The open slot: its index, first sample and the samples it has had.
    open: Option<(i64, u64, usize)>,
    /// The last slot that ran to its end: its index and the sample after it.
    last: Option<(i64, u64)>,
    /// The last `overlap` samples fed.
    hist: alloc::vec::Vec<T>,
    /// Samples kept to replay (the caller's, [`Self::new`]).
    overlap: usize,
}

impl<T> core::fmt::Debug for SlotStream<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlotStream")
            .field("slot_len", &self.slot_len)
            .field("k_next", &self.k_next)
            .field("open", &self.open)
            .field("hist_len", &self.hist.len())
            .finish_non_exhaustive()
    }
}

impl<T: Copy> SlotStream<T> {
    /// A stream for `grid`, whose first sample is index `k`, keeping `overlap` samples to replay: a slot may start up to that many samples before the last one ended
    /// (the anchor moved later, the stream runs fast). A slot whose boundary falls further behind than that is **skipped**: the next one opens from the clock
    /// ([`SlotGrid::next_start`]). **The caller sizes it** for its slots and its memory: [`OVERLAP_SAMPLES`] (2 400, 0.2 s at 12 kHz) is what [`SlotCutter`] keeps, made for
    /// 400 ppm of a 300 s slot; 400 ppm of a 15 s slot is 6 ms (48 samples at 8 kHz); with 0 any move of the anchor later skips a slot.
    pub fn new(grid: SlotGrid, k: u64, overlap: usize) -> Self {
        Self {
            slot_len: grid.slot_samples() as usize,
            grid,
            k_next: k,
            open: None,
            last: None,
            hist: alloc::vec::Vec::new(),
            overlap,
        }
    }

    /// Forget the open slot and the continuity (a retune, a hole in the samples, a clock that jumped); the next slot is found from the clock again, at index `k`.
    pub fn restart(&mut self, k: u64) {
        self.open = None;
        self.last = None;
        self.hist.clear();
        self.k_next = k;
    }

    /// Forget the open slot and the continuity, keeping the position.
    pub fn forget_slots(&mut self) {
        self.open = None;
        self.last = None;
    }

    /// Index of the next sample to feed.
    pub fn position(&self) -> u64 {
        self.k_next
    }

    /// The open slot, if any: its index, first sample and the samples it has had.
    pub fn open_slot(&self) -> Option<(i64, u64, usize)> {
        self.open
    }

    /// Feed the next samples. `anchor_ns` is the clock's UTC of sample 0 (`None`: the grid free-runs from sample 0). `on` is told each slot's opening, its samples in order
    /// and its close.
    pub fn feed(
        &mut self,
        anchor_ns: Option<i64>,
        audio: &[T],
        mut on: impl FnMut(SlotEvent<'_, T>),
    ) {
        let (mut pos, mut k) = (0usize, self.k_next);
        let end_k = k + audio.len() as u64;
        let a = anchor_ns.unwrap_or(0);
        while pos < audio.len() {
            match self.open {
                None => {
                    let (j, mut start_k) = match self.last {
                        Some((p, e)) => self
                            .grid
                            .follow(p, e, a, self.overlap as u64)
                            .unwrap_or_else(|| self.grid.next_start(k, a)),
                        None => self.grid.next_start(k, a),
                    };
                    if start_k >= end_k {
                        break;
                    }
                    let mut filled = 0usize;
                    if start_k < k {
                        // The slot starts in samples already consumed: take them from the kept history, or this block's head.
                        let need = (k - start_k) as usize;
                        let from_block = need.min(pos);
                        let from_hist = need - from_block;
                        if from_hist > self.hist.len() {
                            start_k = k;
                            on(SlotEvent::Open {
                                slot: j,
                                start: start_k,
                                replayed: 0,
                            });
                        } else {
                            on(SlotEvent::Open {
                                slot: j,
                                start: start_k,
                                replayed: need,
                            });
                            if from_hist > 0 {
                                on(SlotEvent::Samples {
                                    slot: j,
                                    offset: 0,
                                    samples: &self.hist[self.hist.len() - from_hist..],
                                });
                            }
                            if from_block > 0 {
                                on(SlotEvent::Samples {
                                    slot: j,
                                    offset: from_hist,
                                    samples: &audio[pos - from_block..pos],
                                });
                            }
                            filled = need;
                        }
                    } else {
                        pos += (start_k - k) as usize;
                        k = start_k;
                        on(SlotEvent::Open {
                            slot: j,
                            start: start_k,
                            replayed: 0,
                        });
                    }
                    self.open = Some((j, start_k, filled));
                }
                Some((j, start_k, filled)) => {
                    let take = (self.slot_len - filled).min(audio.len() - pos);
                    on(SlotEvent::Samples {
                        slot: j,
                        offset: filled,
                        samples: &audio[pos..pos + take],
                    });
                    pos += take;
                    k += take as u64;
                    if filled + take == self.slot_len {
                        self.open = None;
                        self.last = Some((j, start_k + self.slot_len as u64));
                        on(SlotEvent::Close {
                            slot: j,
                            start: start_k,
                        });
                    } else {
                        self.open = Some((j, start_k, filled + take));
                    }
                }
            }
        }
        // the last `overlap` samples: those of this block, after what is kept from before
        let keep = self
            .overlap
            .saturating_sub(audio.len())
            .min(self.hist.len());
        self.hist.drain(..self.hist.len() - keep);
        self.hist
            .extend_from_slice(&audio[audio.len().saturating_sub(self.overlap)..]);
        self.k_next = end_k;
    }
}

/// Cuts a continuous stream of samples (at the grid's rate) into the slots
/// of a [`SlotGrid`], each on its own boundary, following a [`SampleClock`]'s
/// anchor as it slews: a [`SlotStream`] that collects each slot.
///
/// This is the one place that logic lives: the IQ receiver's channels and the
/// C ABI's audio stream both cut with it, so a clock that is slewed, stepped
/// or dropped means the same to both.
pub struct SlotCutter<T> {
    stream: SlotStream<T>,
    slot_len: usize,
    open: Option<Open<T>>,
    /// Prefix lengths [`Self::feed_parts`] reports for each slot that opens
    /// from now on: increasing, each inside `1..slot_len`.
    points: alloc::vec::Vec<usize>,
}

impl<T> core::fmt::Debug for SlotCutter<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SlotCutter")
            .field("slot_len", &self.slot_len)
            .field("stream", &self.stream)
            .finish_non_exhaustive()
    }
}

struct Open<T> {
    buf: alloc::vec::Vec<T>,
    start_k: u64,
    j: i64,
    /// The points this slot opened with, and the next one not yet reached.
    points: alloc::vec::Vec<usize>,
    next_pt: usize,
}

impl<T: Copy> SlotCutter<T> {
    /// A cutter for `grid`, whose first sample is index `k`.
    pub fn new(grid: SlotGrid, k: u64) -> Self {
        Self {
            slot_len: grid.slot_samples() as usize,
            stream: SlotStream::new(grid, k, OVERLAP_SAMPLES),
            open: None,
            points: alloc::vec::Vec::new(),
        }
    }

    /// Report each slot's prefixes of these lengths through
    /// [`Self::feed_parts`], from the next slot that opens (an open slot keeps
    /// the points it opened with). Sorted and de-duplicated here; a length of
    /// 0, or of a whole slot or more, is not a prefix and is dropped.
    pub fn set_points(&mut self, points: &[usize]) {
        let mut p: alloc::vec::Vec<usize> = points
            .iter()
            .copied()
            .filter(|&n| n > 0 && n < self.slot_len)
            .collect();
        p.sort_unstable();
        p.dedup();
        self.points = p;
    }

    /// Whether [`Self::set_points`] left any.
    pub fn has_points(&self) -> bool {
        !self.points.is_empty()
    }

    /// Forget the open slot and the continuity (a retune, a hole in the
    /// samples, a clock that jumped); the next slot is found from the clock
    /// again, at index `k`.
    pub fn restart(&mut self, k: u64) {
        self.open = None;
        self.stream.restart(k);
    }

    /// Forget the open slot and the continuity, keeping the position.
    pub fn forget_slots(&mut self) {
        self.open = None;
        self.stream.forget_slots();
    }

    /// Index of the next sample to feed.
    pub fn position(&self) -> u64 {
        self.stream.position()
    }

    /// Feed the next samples. `anchor_ns` is the clock's UTC of sample 0
    /// (`None`: the grid free-runs from sample 0). For each slot that
    /// completes, `done(index, start_sample, samples)`.
    pub fn feed(
        &mut self,
        anchor_ns: Option<i64>,
        audio: &[T],
        done: impl FnMut(i64, u64, alloc::vec::Vec<T>),
    ) {
        self.feed_parts(anchor_ns, audio, |_, _, _| {}, done);
    }

    /// [`Self::feed`], also calling `prefix(index, start_sample, samples)`
    /// when an open slot reaches one of its points ([`Self::set_points`]),
    /// with exactly that many samples, however the feed is split. A slot's
    /// prefixes come before its `done`, in order. For early decode
    /// (`Decoder::decode_prefix`): the C ABI's audio stream cuts with it, as
    /// `IqReceiver` does (`docs/notes/IQ_PREFIX_DESIGN.md`).
    pub fn feed_parts(
        &mut self,
        anchor_ns: Option<i64>,
        audio: &[T],
        mut prefix: impl FnMut(i64, u64, &[T]),
        mut done: impl FnMut(i64, u64, alloc::vec::Vec<T>),
    ) {
        let Self {
            stream,
            slot_len,
            open,
            points,
        } = self;
        stream.feed(anchor_ns, audio, |ev| match ev {
            SlotEvent::Open {
                slot,
                start,
                replayed,
            } => {
                // A point already inside the history the slot opened with is not reached at its length: skip it.
                *open = Some(Open {
                    buf: alloc::vec::Vec::with_capacity(*slot_len),
                    start_k: start,
                    j: slot,
                    points: points.clone(),
                    next_pt: points.partition_point(|&p| p <= replayed),
                });
            }
            SlotEvent::Samples { samples, .. } => {
                let o = open.as_mut().expect("samples of an open slot");
                o.buf.extend_from_slice(samples);
                while let Some(&p) = o.points.get(o.next_pt) {
                    if o.buf.len() < p {
                        break;
                    }
                    prefix(o.j, o.start_k, &o.buf[..p]);
                    o.next_pt += 1;
                }
            }
            SlotEvent::Close { .. } => {
                let o = open.take().expect("close of an open slot");
                done(o.j, o.start_k, o.buf);
            }
        });
    }
}

/// The UTC of sample 0 of a stream that carries no timestamps (a SpyServer's IQ), from arrival times alone: each message gives a candidate,
/// `arrival - elapsed`, which network and buffering delay only ever make late, so the estimate is the **minimum** candidate over the last `window_s` seconds of samples (a sliding
/// window). Against an Airspy HF+ on the LAN (2026-10-03) it moved 2 ms in 120 s and 7 ms in 9 min (the host clock against the device's sample clock, ~13 ppm), delivery delay
/// 3-11 ms. Moved here from `sdr-io` (which re-exports it) so a `no_std` receiver (the RP2350 prototype) uses the same estimator as the skimmer and `mfsk-serve`'s `live_cells`.
#[derive(Clone, Debug)]
pub struct AnchorEstimate {
    fs: u64,
    /// The window in whole seconds of samples.
    window_secs: u64,
    /// (second of the stream the candidates were taken in, the smallest of them, ns), increasing in both: only seconds whose minimum can still become the window's.
    /// One entry a second at most, so at most `window_secs + 1` (2026-12-06: an entry a message, with a rate offset left uncorrected every candidate rose and every one
    /// stayed, about 700 entries over 30 s, 16 KB of an RP2350's heap).
    window: alloc::collections::VecDeque<(u64, i64)>,
}

impl AnchorEstimate {
    /// An estimator over the last `window_s` seconds (rounded up to whole seconds) of a stream at `fs` samples a second. Its memory is reserved here: one entry a
    /// second of the window, and one more.
    pub fn new(fs: u32, window_s: f64) -> Self {
        let w = window_s.max(1.0);
        let window_secs = w as u64 + u64::from(w > (w as u64) as f64);
        AnchorEstimate {
            fs: u64::from(fs.max(1)),
            window_secs,
            window: alloc::collections::VecDeque::with_capacity(window_secs as usize + 1),
        }
    }

    /// The entries held (at most the window's seconds and one more).
    pub fn len(&self) -> usize {
        self.window.len()
    }

    /// Nothing held yet.
    pub fn is_empty(&self) -> bool {
        self.window.is_empty()
    }

    /// Add the message whose last sample is sample `samples - 1`, which
    /// arrived at `arrival_ns`; the current estimate.
    pub fn push(&mut self, samples: u64, fs: u32, arrival_ns: i64) -> i64 {
        self.push_elapsed(
            samples,
            (samples as f64 * 1e9 / fs as f64) as i64,
            arrival_ns,
        )
    }

    /// [`Self::push`] with the time the stream had run as the caller knows it: the receiver's own
    /// (`mfsk_core::iq::IqReceiver::elapsed_ns`, not linked: this crate builds mfsk-core without
    /// the FFT and modes `IqReceiver` needs), which follows a rate offset
    /// that is learned and changes. `samples` still bounds the window.
    /// The window is whole seconds of samples: a candidate counts while its second is within `window_s` of the latest.
    pub fn push_elapsed(&mut self, samples: u64, elapsed_ns: i64, arrival_ns: i64) -> i64 {
        let cand = arrival_ns - elapsed_ns;
        let sec = samples / self.fs;
        while self
            .window
            .front()
            .is_some_and(|&(s, _)| s + self.window_secs < sec)
        {
            self.window.pop_front();
        }
        // this second's minimum, and the earlier seconds it makes useless
        let keep_back = self
            .window
            .back()
            .is_some_and(|&(s, c)| s == sec && c <= cand);
        if !keep_back {
            if self.window.back().is_some_and(|&(s, _)| s == sec) {
                self.window.pop_back();
            }
            while self.window.back().is_some_and(|&(_, c)| c >= cand) {
                self.window.pop_back();
            }
            self.window.push_back((sec, cand));
        }
        self.window.front().unwrap().1
    }
}

/// The RMS a slot's audio is brought to, in `i16` units: `IqReceiver`'s slots, `mfsk-serve`'s live slicer and the RP2350 receiver ([`SlotLevel`]).
pub const TARGET_RMS: f32 = 2_000.0;

/// The level of each slot of a live stream turned into `i16` for a decoder: the audio scaled to [`TARGET_RMS`], the gain of a slot from **the slot two before** (the same parity),
/// and before one has been seen, from the stream's first two seconds. FT8's stations take turns, so the even and the odd slots can differ by 15 dB, and the slot before is the
/// wrong one to set a slot's level from (measured 2026-12-05 on 7041 kHz, `FT8_REPLY_TIMELINE.md` 8.10: three even slots lost 3, 4 and 9 decodes; from the same parity, 488
/// against 490 of `jt9`'s 509). The peak a slot is expected to have at its gain sets the cells' gain shift (`gain_shift_for_peak`): 16 000 before a slot of that parity.
#[derive(Clone, Debug)]
pub struct SlotLevel {
    warm_need: u64,
    warm: (f64, u64),
    gain0: Option<f32>,
    /// per parity: the gain to use and the peak the slot had at it
    level: [Option<(f32, i32)>; 2],
    /// the open slot: its parity, its gain, and the sum of squares, count and peak of the samples it gave
    open: Option<(usize, f32, f64, u64, i32)>,
}

impl SlotLevel {
    /// The peak a slot is expected to have before one of its parity has been seen.
    pub const DEFAULT_PEAK: i32 = 16_000;

    /// A level for audio at `rate_hz`.
    pub fn new(rate_hz: u32) -> Self {
        Self {
            warm_need: 2 * rate_hz as u64,
            warm: (0.0, 0),
            gain0: None,
            level: [None; 2],
            open: None,
        }
    }

    /// The stream's audio before the first slot (as the receiver gives it, before any gain); `true` once two seconds of it have set the start-up gain.
    pub fn warm_up(&mut self, audio: &[f32]) -> bool {
        if self.gain0.is_none() {
            for &x in audio {
                self.warm.0 += (x as f64) * (x as f64);
            }
            self.warm.1 += audio.len() as u64;
            if self.warm.1 >= self.warm_need {
                let rms = num_traits::Float::sqrt(self.warm.0 / self.warm.1 as f64);
                self.gain0 = Some(TARGET_RMS / rms.max(1e-12) as f32);
            }
        }
        self.gain0.is_some()
    }

    /// Whether the start-up gain is set (a slot may open).
    pub fn ready(&self) -> bool {
        self.gain0.is_some()
    }

    /// Slot `slot` (its index on the grid: its parity is `slot % 2`) opens: its gain and the peak it is expected to have at it. `None` before [`Self::ready`].
    pub fn open(&mut self, slot: i64) -> Option<(f32, i32)> {
        let g0 = self.gain0?;
        let par = slot.rem_euclid(2) as usize;
        let (gain, peak) = self.level[par].unwrap_or((g0, Self::DEFAULT_PEAK));
        self.open = Some((par, gain, 0.0, 0, 0));
        Some((gain, peak))
    }

    /// The open slot's samples as given to the decoder (after its gain): their level for the slot of the same parity two slots on.
    pub fn observe(&mut self, samples: &[i16]) {
        if let Some((_, _, s2, n, peak)) = self.open.as_mut() {
            for &x in samples {
                *s2 += (x as f64) * (x as f64);
                *peak = (*peak).max((x as i32).abs());
            }
            *n += samples.len() as u64;
        }
    }

    /// The open slot is complete: the next slot of its parity gets the gain that brings this one to [`TARGET_RMS`], and this one's peak at that gain.
    pub fn close(&mut self) {
        if let Some((par, gain, s2, n, peak)) = self.open.take()
            && n > 0
        {
            let k = TARGET_RMS / num_traits::Float::sqrt(s2 / n as f64).max(1e-6) as f32;
            self.level[par] = Some((gain * k, num_traits::Float::round(peak as f32 * k) as i32));
        }
    }

    /// The open slot is dropped (a break in the stream): nothing learned from it.
    pub fn abandon(&mut self) {
        self.open = None;
    }
}

#[cfg(test)]
mod anchor_tests {
    use super::*;

    const FS: u32 = 1_000;
    const T0: i64 = 1_700_000_000_000_000_000;

    /// Jittered delays never pull the estimate later than the least-delayed
    /// message, and a quiet moment is forgotten once out of the window.
    #[test]
    fn minimum_delay_within_the_window() {
        let mut e = AnchorEstimate::new(FS, 10.0);
        let delays_ms = [30, 12, 45, 5, 20, 60, 8];
        let mut best = i64::MAX;
        for (i, d) in delays_ms.iter().enumerate() {
            let samples = (i as u64 + 1) * FS as u64; // one message per second
            let arrival = T0 + (i as i64 + 1) * 1_000_000_000 + d * 1_000_000;
            best = e.push(samples, FS, arrival);
        }
        assert_eq!(best, T0 + 5_000_000);
        // 20 s later, every message 25 ms late: the 5 ms one has aged out.
        for i in 7..30u64 {
            let arrival = T0 + (i as i64 + 1) * 1_000_000_000 + 25_000_000;
            best = e.push((i + 1) * FS as u64, FS, arrival);
        }
        assert_eq!(best, T0 + 25_000_000);
    }

    /// The estimate is the smallest candidate of the seconds within the window, on a stream whose candidates rise steadily (a rate offset of 300 ppm left uncorrected)
    /// with jittered delays and a few early outliers, and what it holds stays at one entry a second. **Fails if** the minimum is taken over other seconds than the
    /// window's, or the deque keeps more than `window + 1` entries (an entry a message, as it did).
    #[test]
    fn the_window_minimum_with_one_entry_a_second() {
        let fs = 23_040u32;
        let mut e = AnchorEstimate::new(fs, 30.0);
        let mut seen: alloc::vec::Vec<(u64, i64)> = alloc::vec::Vec::new();
        let mut x = 0x2545_f491_4f6c_dd1du64;
        let mut samples = 0u64;
        for m in 0..30_000u64 {
            samples += 230;
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let delay =
                3_000_000 + (x % 8_000_000) as i64 - if m % 997 == 0 { 2_500_000 } else { 0 };
            let elapsed = (samples as f64 * 1e9 / fs as f64) as i64;
            // the stream's own time runs 300 ppm slow against the clock: each candidate later than the last
            let arrival = T0 + (elapsed as f64 * 1.0003) as i64 + delay;
            let got = e.push_elapsed(samples, elapsed, arrival);
            let sec = samples / fs as u64;
            seen.push((sec, arrival - elapsed));
            let want = seen
                .iter()
                .filter(|(s, _)| s + 30 >= sec)
                .map(|&(_, c)| c)
                .min()
                .unwrap();
            assert_eq!(got, want, "message {m}");
            assert!(e.len() <= 31, "message {m}: {} entries", e.len());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: u32 = 12_000;
    const FT8: SlotGrid = SlotGrid::new(15_000_000_000, FS);

    /// Consecutive slots on any anchor, however far off the sample grid:
    /// every slot opens exactly where the previous closed or at its own
    /// rounded boundary, never one slot late.
    #[test]
    fn consecutive_slots_follow_on_any_anchor() {
        for off in [0, 1, 41_667, 83_333, 1_000_000, 999_999_999] {
            let anchor = 1_700_000_010_000_000_000 + off;
            let (j0, s0) = FT8.next_start(0, anchor);
            let (j1, s1) = FT8.next_start(s0 + FT8.slot_samples(), anchor);
            assert_eq!((j1, s1), (j0 + 1, FT8.start_of(j0 + 1, anchor) as u64));
            assert!(s1 >= s0 + FT8.slot_samples());
        }
    }

    /// 24 hours at +13 ppm, the clock observed once a second with 3-11 ms of
    /// jitter: driven the way a receiver drives it (one second of samples,
    /// then an observation), no slot is lost, indices are consecutive, and
    /// every slot opens within the slew budget of its true boundary.
    #[test]
    fn a_day_of_drift_loses_no_slot() {
        let ppm = 13i128;
        let t0: i64 = 1_700_000_010_000_000_000;
        // True UTC of sample k: the crystal runs 13 ppm fast.
        let true_utc =
            |k: u64| t0 + (k as i128 * NS * (1_000_000 + ppm) / (FS as i128 * 1_000_000)) as i64;
        let mut clock = SampleClock::new(FS);
        let mut rng = 0x9E37_79B9_7F4A_7C15u64;
        let mut jitter = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            3_000_000 + (rng % 8_000_000) as i64
        };
        let slot = FT8.slot_samples();
        // The receiver's state: the open slot's index and last sample + 1.
        let mut open: Option<(i64, u64)> = None;
        let mut prev_closed: Option<(i64, u64)> = None;
        let (mut k, mut slots, mut worst_ns) = (0u64, 0u64, 0i64);
        let day = 24 * 3600u64;
        for sec in 0..day {
            // One second of samples. A slot that ends inside it closes, and
            // the next opens with the anchor as it stands now.
            let end_of_second = k + FS as u64;
            let anchor = clock.anchor_ns().unwrap_or(t0);
            loop {
                match open {
                    Some((j, end)) if end <= end_of_second => {
                        open = None;
                        prev_closed = Some((j, end));
                        k = end;
                    }
                    Some(_) => break,
                    None => {
                        let next = prev_closed
                            .and_then(|(p, e)| FT8.follow(p, e, anchor, 12_000))
                            .unwrap_or_else(|| {
                                let (j, s) = FT8.next_start(k, anchor);
                                (j, s)
                            });
                        if next.1 >= end_of_second {
                            break;
                        }
                        if let Some((p, e)) = prev_closed {
                            assert_eq!(
                                next.0,
                                p + 1,
                                "slot lost at {sec} s: prev_end {e}, k {k}, start_of(p+1) {}, anchor {anchor}",
                                FT8.start_of(p + 1, anchor)
                            );
                        }
                        // Against the true boundary of that slot.
                        let boundary = next.0 as i128 * 15 * NS;
                        worst_ns = worst_ns
                            .max((true_utc(next.1) as i128 - boundary).unsigned_abs() as i64);
                        open = Some((next.0, next.1 + slot));
                        slots += 1;
                    }
                }
            }
            k = end_of_second;
            clock.observe(true_utc(k) + jitter(), k);
        }
        assert!(slots >= day / 15 - 2, "{slots} slots in a day");
        // The clock follows the crystal's drift with the observation noise on
        // top: far inside a 15 s slot's tolerance.
        assert!(
            worst_ns < 60_000_000,
            "worst boundary error {} ms",
            worst_ns / 1_000_000
        );
    }

    #[test]
    fn a_two_second_step_is_one_step() {
        let mut c = SampleClock::new(FS);
        assert_eq!(c.observe(1_000_000_000_000, 0), ClockChange::First);
        assert!(matches!(
            c.observe(1_000_000_000_000 + 10 * 1_000_000_000 + 2_000_000_000, 10 * FS as u64),
            ClockChange::Stepped { by_ns } if by_ns == 2_000_000_000
        ));
        assert!(matches!(
            c.observe(
                1_000_000_000_000 + 11 * 1_000_000_000 + 2_000_000_000,
                11 * FS as u64
            ),
            ClockChange::Slewed { by_ns: 0 }
        ));
    }

    /// Feeds `n` samples (each its own index) in chunks of `chunk`, the anchor given by `anchor(k)` at each chunk's first index; returns, per slot that closed, its index, start
    /// and the samples it got, in order.
    fn stream_slots(
        grid: SlotGrid,
        n: u64,
        chunk: usize,
        anchor: impl Fn(u64) -> i64,
    ) -> alloc::vec::Vec<(i64, u64, alloc::vec::Vec<u64>)> {
        let mut st = SlotStream::<u64>::new(grid, 0, OVERLAP_SAMPLES);
        let mut out = alloc::vec::Vec::new();
        let mut cur: Option<(i64, u64, alloc::vec::Vec<u64>)> = None;
        let mut k = 0u64;
        while k < n {
            let m = (chunk as u64).min(n - k);
            let audio: alloc::vec::Vec<u64> = (k..k + m).collect();
            st.feed(Some(anchor(k)), &audio, |ev| match ev {
                SlotEvent::Open { slot, start, .. } => {
                    cur = Some((slot, start, alloc::vec::Vec::new()))
                }
                SlotEvent::Samples {
                    slot,
                    offset,
                    samples,
                } => {
                    let c = cur.as_mut().unwrap();
                    assert_eq!((c.0, c.2.len()), (slot, offset), "samples out of order");
                    c.2.extend_from_slice(samples);
                }
                SlotEvent::Close { slot, start } => {
                    let c = cur.take().unwrap();
                    assert_eq!((c.0, c.1), (slot, start));
                    out.push(c);
                }
            });
            k += m;
        }
        out
    }

    /// Every slot gets exactly the samples `start .. start + len` of the stream, in order, on its own rounded boundary, and no slot of a continuous stream is lost, on anchors off
    /// the sample grid and in chunks of any size. **Fails if** a slot is cut at the wrong sample, a sample is dropped or repeated inside a slot, or a slot is skipped.
    #[test]
    fn a_stream_delivers_each_slot_whole_on_its_boundary() {
        const G: SlotGrid = SlotGrid::new(15_000_000_000, 8_000);
        for off in [0i64, 1, 62_500, 124_999, 999_999_999] {
            let anchor = 1_700_000_010_000_000_000 + off;
            for chunk in [1usize, 37, 800, 4_096] {
                let slots = stream_slots(G, 5 * G.slot_samples() + 1_000, chunk, |_| anchor);
                assert!(
                    slots.len() >= 4,
                    "off {off} chunk {chunk}: {} slots",
                    slots.len()
                );
                for w in slots.windows(2) {
                    assert_eq!(w[1].0, w[0].0 + 1, "a slot was skipped");
                }
                for (j, start, got) in &slots {
                    assert_eq!(
                        *start as i64,
                        G.start_of(*j, anchor),
                        "slot {j} not on its boundary"
                    );
                    assert!(
                        got.iter().copied().eq(*start..*start + G.slot_samples()),
                        "slot {j}: wrong samples"
                    );
                }
            }
        }
    }

    /// The anchor (the UTC of sample 0) moves 20 ms later between two slots (the stream ran fast against the clock): the next boundary falls 160 samples before the last slot
    /// ended, and the next slot gets those samples again from the kept history; moved earlier, the samples between are skipped. **Fails if** the replay is lost (the slot would
    /// start late) or the wrong samples are replayed.
    #[test]
    fn a_stream_replays_the_overlap_when_the_anchor_moves_later() {
        const G: SlotGrid = SlotGrid::new(15_000_000_000, 8_000);
        let a0 = 1_700_000_010_000_000_000i64;
        let len = G.slot_samples();
        for (shift_ns, chunk) in [
            (20_000_000i64, 800usize),
            (20_000_000, 50),
            (-20_000_000, 800),
        ] {
            // the anchor changes once the first slot is well under way
            let slots = stream_slots(
                G,
                4 * len,
                chunk,
                |k| if k < len { a0 } else { a0 + shift_ns },
            );
            let (j0, s0, _) = &slots[0];
            let (j1, s1, got1) = &slots[1];
            assert_eq!(*j1, j0 + 1);
            assert_eq!(*s1 as i64, G.start_of(*j1, a0 + shift_ns));
            // 20 ms at 8 kHz: 160 samples earlier or later than the first slot's end
            assert_eq!(
                *s1 as i64 - (*s0 + len) as i64,
                if shift_ns > 0 { -160 } else { 160 }
            );
            assert!(
                got1.iter().copied().eq(*s1..*s1 + len),
                "shift {shift_ns} chunk {chunk}: wrong samples"
            );
        }
        // kept history shorter than the 160 samples: the next slot cannot start in the past and is found again from the clock (it starts later, with a whole slot)
        let mut st = SlotStream::<u64>::new(G, 0, 100);
        let mut opens = alloc::vec::Vec::new();
        let mut k = 0u64;
        while k < 3 * len {
            let audio: alloc::vec::Vec<u64> = (k..k + 800).collect();
            st.feed(
                Some(if k < len { a0 } else { a0 + 20_000_000 }),
                &audio,
                |ev| {
                    if let SlotEvent::Open {
                        start, replayed, ..
                    } = ev
                    {
                        opens.push((start, replayed));
                    }
                },
            );
            k += 800;
        }
        assert_eq!(opens[1].1, 0, "a replay longer than the kept history");
        assert!(
            opens[1].0 >= opens[0].0 + len,
            "the slot started in samples no longer kept"
        );
    }

    /// Odd and even slots 15 dB apart: each slot is brought to the target from its own parity's slot two before, not from the slot before. **Fails if** the gain comes from the
    /// previous slot (each slot would then be 15 dB off) or the expected peak is not the same parity's.
    #[test]
    fn each_parity_keeps_its_own_level() {
        let mut lv = SlotLevel::new(8_000);
        // the start-up: 2 s of the quiet parity's level
        assert!(!lv.warm_up(&[0.001; 8_000]));
        assert!(lv.warm_up(&[0.001; 8_000]));
        let amp = |slot: i64| {
            if slot % 2 == 0 {
                0.001f32
            } else {
                0.001 * 10f32.powf(15.0 / 20.0)
            }
        };
        let mut rms_out = alloc::vec::Vec::new();
        for slot in 100..110i64 {
            let (gain, _) = lv.open(slot).unwrap();
            // a sine of the slot's amplitude (RMS amp / sqrt 2), scaled
            let x: alloc::vec::Vec<i16> = (0..8_000)
                .map(|i| {
                    num_traits::Float::round(
                        amp(slot) * num_traits::Float::sin(i as f32 * 0.3) * gain,
                    )
                    .clamp(-32_768.0, 32_767.0) as i16
                })
                .collect();
            lv.observe(&x);
            lv.close();
            let r = num_traits::Float::sqrt(
                x.iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / x.len() as f64,
            ) as f32;
            rms_out.push(r);
        }
        // from the third slot on, each parity has its own level
        for (i, r) in rms_out.iter().enumerate().skip(2) {
            assert!(
                (r - TARGET_RMS).abs() / TARGET_RMS < 0.01,
                "slot {i}: RMS {r}"
            );
        }
        let (_, peak_even) = lv.open(110).unwrap();
        lv.abandon();
        let (_, peak_odd) = lv.open(111).unwrap();
        assert!(
            (peak_even - peak_odd).abs() < 100,
            "the expected peaks at the target differ: {peak_even} {peak_odd}"
        );
    }
}

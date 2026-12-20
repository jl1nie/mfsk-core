// SPDX-License-Identifier: GPL-3.0-only
//! The FT8 receive path on the **cells flow** (`docs/notes/PROFILES.md` section 10; the CoreS3 is P1 since 2026-12-06, section 0): the chunk queue's 12 kHz audio becomes 8 kHz, a [`CellsProducer`] makes the half-dB cells
//! while the slot is captured, the candidates whose rows have arrived are decoded at **row pair 87** (14.08 s into the slot), the rest when the slot ends, the capped OSD pass last, and the
//! SNR is `SnrBaseline`'s. Selected by the `ft8-cells-flow` feature in place of `decode_pipeline` (the old S3 flow: `dual_core`, `stage1_inc`).
//!
//! **One task that never leaves the audio waiting.** The decode is a queue of small jobs (a slice of the search, one candidate, the OSD pass, the end of the slot) and the loop takes **one job
//! between two looks at the chunk queue**, so a chunk waits at most one job (a candidate: tens of ms, the OSD pass in attempts of 5 ms) against the 485 ms the UAC ring and the queue hold. The first run
//! did the whole emit in one go (985 ms) and would have dropped audio on a radio. The next slot's audio is kept in a second buffer while the first slot's jobs finish (the producer's store is the first
//! slot's until its [`Job::Finalize`]).
//!
//! The QSO machine is `qso_activator::QsoStep` (the `Activator` and the heard queue, which the late path in `cells_sic` also feeds). **What it does not do**: no cold acquisition and no grid trim (the sink's slot grid is used as it is),
//! no FT8 A/B knobs. After the slot's end only the candidates the partial search found and did not decode (their rows had not arrived) are decoded, no second search: host, 60 slots, 1 019 decodes
//! of the complete flow, 1 014 here (`embedded-early` with `NO_FULL=1`: 6 lost, 1 gained) for 470 ms less on the board.
//! The decode window is the library's [`CellsOptions::p1_window`] (`p0_window` at 24 candidates, section 36d: `d` floor 16, `CELLS_GATE_OSD`, seeds `AD`, OSD capped at 6),
//! its search [`CellsOptions::search`], the emit at [`EMIT_ROWS`] and the partner pass at [`ApContext::rows_needed`](mfsk_core::ft8::decode_block::ApContext::rows_needed).
//!
//! **Kept as they are, with their reasons** (the P0-P2 review, 2026-12-06): the gain from the slot's own first second (`gain_shift_for_peak`; the loss `FT8_REPLY_TIMELINE.md` 8.10
//! measured came from a gain taken from the slot *before*, which this does not do); the emit's search cut into [`SEARCH_PARTS`] shared with core 1 and `advance` held back while core 1
//! reads the store (so the store is never written while it is read: no race; the AP and the late path get copies); `Ft8ChunkSink`'s grid (#356); the QSO parity counted from the
//! slots (`qso_activator`: the transmit scheduler's choice).

use std::collections::VecDeque;

use embedded_shared::pipeline::{self, ChunkMsg};
use embedded_shared::{esp_dsp_fft, internal_pool};
use esp_idf_svc::sys::QueueHandle_t;
use mfsk_app_shared::ui::state::{SlotDecode, UI};
use mfsk_core::engine::dsp::resample::Polyphase12To8k;
use mfsk_core::engine::sync::SyncCandidate;
use mfsk_core::ft8::decode_block::{
    candidate_ready, gain_shift_for_peak, merge_cells_parts, search_cells,
    CellsOptions, CellsPart, CellsProducer, CellsWorker, Found, Ft8BpScratch, Ft8Rate, GatedSearch,
    HalfDbCells, OsdOptions, SnrBaseline,
};

/// Samples of a slot at 8 kHz.
const SLOT_8K: usize = 120_000;
/// The row the early emit waits for: the library's [`mfsk_core::ft8::decode_block::EMIT_ROWS`] (174 rows, 14.08 s of audio; design note section 31).
///
/// `MFSK_EMIT_ROWS=N` (compile time) overrides it for a measurement run: the emit is where the jobs that must finish by the reply deadline start, and what is not ready then waits for the slot's end.
const EMIT_ROWS: usize = match option_env!("MFSK_EMIT_ROWS") {
    Some(s) => parse_usize(s),
    None => mfsk_core::ft8::decode_block::EMIT_ROWS,
};

/// `str` to `usize` in a `const` context (the digits of a build-time knob).
const fn parse_usize(s: &str) -> usize {
    let b = s.as_bytes();
    let mut n = 0usize;
    let mut i = 0;
    while i < b.len() {
        assert!(b[i] >= b'0' && b[i] <= b'9', "MFSK_EMIT_ROWS is not a number");
        n = n * 10 + (b[i] - b'0') as usize;
        i += 1;
    }
    n
}
/// The first second of a slot sets the producer's gain (what `stage1_inc` does): the cells are made from here on.
const GAIN_SAMPLES: usize = 8_000;
/// The search is cut into this many ranges of carriers, a job each (a range is about 60 ms on the board).
const SEARCH_PARTS: usize = 8;

fn now_us() -> i64 {
    unsafe { esp_idf_svc::sys::esp_timer_get_time() }
}

/// One entry of a slot's timeline: a tag, and the start and end in µs from the slot's first audio. Core 0's jobs (`P` search part, `M` merge, `D` decode, `F` finish, `L` the tail's
/// hand-off to core 1, `T` the tail's decodes, `O` the OSD job) and, inside the OSD job, `w` waiting for core 1's tail reply, `o` core 0's own OSD attempts, `r` waiting for core 1's OSD
/// result; and core 1's own jobs as it reports them, `t` (tail decodes) and `s` (OSD attempts); inside `Finalize` (which is not a stamp of its own: it resets the slot), `a` the AP reply, `b` the SNR baseline over the store, `n` the SNR of each decode, `q` the log and the QSO hand-off, `u` the UI and storage publish. Printed once a slot, from the slot's end: `CELLS slot N: timeline`.
type Stamp = (u8, i32, i32);

fn stamp(tl: &mut Vec<Stamp>, first_at: i64, tag: u8, a: i64, b: i64) {
    if tl.len() < tl.capacity() {
        tl.push((tag, (a - first_at) as i32, (b - first_at) as i32));
    }
}

/// `MFSK_SNR_ACC=0` (compile time) turns the SNR baseline's summing during the reception off (the whole scan after the slot's end, as before): for the A / B of a measurement run.
const SNR_ACC: bool = match option_env!("MFSK_SNR_ACC") {
    Some(v) => !(v.len() == 1 && v.as_bytes()[0] == b'0'),
    None => true,
};

/// What one slot has: its audio, and what the jobs made of it.
struct Slot {
    audio: Vec<i16>,
    have: usize,
    peak: i32,
    emitted: bool,
    /// The partner's AP decode went to core 1 for this slot.
    ap_started: bool,
    found: Vec<Found>,
    early_cands: Vec<SyncCandidate>,
    /// The candidates of the partial search that were not ready (their rows had not arrived).
    late: Vec<(SyncCandidate, u8)>,
    parts: Vec<CellsPart>,
    /// The window path's candidate list (30 at most, with their hard-sync counts): the late path's first pass decodes these.
    cands: Vec<(SyncCandidate, u8)>,
    emit_at: i64,
    emit_decoded: usize,
    /// `esp_timer` microseconds at the slot's end (the `SlotEnd` message) and the sample count the sink reported.
    end_at: i64,
    /// When the slot's first audio arrived (wall time, µs): `end_at - first_at` is how long the source took to deliver the slot.
    first_at: i64,
    /// Time spent in jobs that ran after the slot's end, by kind: `[Finish, Decode, Osd, Finalize, other]` (µs), and how many `Decode`s that was.
    tail_us: [i64; 5],
    tail_decodes: u32,
    wav_idx: usize,
    total_samples: usize,
    /// Microseconds spent in jobs, by kind (search, decode, OSD, finish).
    us_search: i64,
    us_decode: i64,
    us_osd: i64,
    longest_job: i64,
}

impl Slot {
    fn new() -> Self {
        Self {
            audio: vec![0i16; SLOT_8K],
            have: 0,
            peak: 0,
            emitted: false,
            ap_started: false,
            found: Vec::new(),
            early_cands: Vec::new(),
            late: Vec::new(),
            parts: Vec::new(),
            cands: Vec::new(),
            emit_at: 0,
            emit_decoded: 0,
            end_at: 0,
            first_at: 0,
            tail_us: [0; 5],
            tail_decodes: 0,
            wav_idx: 0,
            total_samples: 0,
            us_search: 0,
            us_decode: 0,
            us_osd: 0,
            longest_job: 0,
        }
    }

    fn reset(&mut self) {
        self.audio.fill(0);
        self.have = 0;
        self.peak = 0;
        self.emitted = false;
        self.ap_started = false;
        self.found.clear();
        self.early_cands.clear();
        self.late.clear();
        self.parts.clear();
        self.cands.clear();
        self.emit_at = 0;
        self.first_at = 0;
        self.end_at = 0;
        self.tail_us = [0; 5];
        self.tail_decodes = 0;
        self.emit_decoded = 0;
        self.us_search = 0;
        self.us_decode = 0;
        self.us_osd = 0;
        self.longest_job = 0;
    }
}

/// One unit of the decode. A job runs on the slot that owns the producer's store.
enum Job {
    /// Score the carriers of this range of the store.
    Part(core::ops::Range<usize>),
    /// The search shared with core 1: take the next range of the list (one a job, so the audio chunks are served in between), and once none is left wait for core 1's parts.
    SearchShared(std::sync::Arc<Vec<core::ops::Range<usize>>>, std::sync::Arc<core::sync::atomic::AtomicUsize>),
    /// The candidates ready at the emit, decoded by both cores from one list (core 1 as for the tail: `cells_sic::TailJob`): one a job here, then the wait for core 1's reply.
    ReadyShared(std::sync::Arc<Vec<(SyncCandidate, u8)>>, std::sync::Arc<core::sync::atomic::AtomicUsize>),
    /// Merge the parts into the candidate list: decode the ready ones, keep the rest for after the slot's end.
    MergeEmit,
    /// The slot ended before the emit (a short slot): merge and decode all of them.
    MergeAll,
    Decode(SyncCandidate, u8),
    /// The tail's candidates, shared with core 1: this core takes the next one until none is left (see `cells_sic::TailJob`).
    TailDecode(std::sync::Arc<Vec<(SyncCandidate, u8)>>, std::sync::Arc<core::sync::atomic::AtomicUsize>),
    /// The slot's end: the rest of the rows.
    Finish,
    /// Decode the candidates kept for after the end.
    LateExpand,
    Osd,
    /// SNR, the list, the log; the producer is free for the next slot.
    Finalize,
}

/// The fewest candidates the emit left for after the slot's end that are worth splitting with core 1.
const TAIL_SPLIT_MIN: usize = 4;

/// Wait for every reply core 1 still owes for the tail: it reads the window path's store, which must not be reset or reused until it is done.
fn drain_tail(rx: &std::sync::mpsc::Receiver<crate::cells_sic::TailReply>, inflight: &mut u32) {
    while *inflight > 0 {
        if rx.recv().is_err() {
            *inflight = 0;
            return;
        }
        *inflight -= 1;
    }
}

/// The entry point, the shape of `decode_pipeline::run_with_source`: `source_spawn` gets the chunk queue (wav_sim, or the UAC reader's `set_chunk_q`). Never returns.
pub fn run_with_source<F: FnOnce(QueueHandle_t)>(source: &'static str, source_spawn: F) -> ! {
    crate::board::log_stack_place("decode");
    crate::log_free_internal("pre-cells-pipeline");
    unsafe {
        esp_idf_svc::sys::vTaskPrioritySet(core::ptr::null_mut(), 6);
    }
    esp_dsp_fft::prewarm(2560);
    let chunk_q = pipeline::create_chunk_queue(4);
    source_spawn(chunk_q);

    // 24 candidates, not `p0_window`'s 30: on 60 real slots the window path loses 2.3 % of its decodes (975 of jt9's 998) and the final list (window + late path, which keeps 30) loses none (1 210 of 1 458
    // either way); the tail after the slot's end has 5 candidates fewer (design note sections 36d). The late path (`p1_late`) is unchanged.
    let options = CellsOptions::p1_window();
    let search = options.search();
    let rate = Ft8Rate::Hz8000;
    let depth = options.depth();
    let osd_k = match options.osd {
        OsdOptions::Capped { k, .. } => k,
        _ => 0,
    };
    let tables = crate::cells_sic::shared_tables();
    // SAFETY: this task is the only user of the main staging buffer (`Ft8Controller::prepare` reserved the arena).
    let cs = unsafe { internal_pool::cs_scratch_main() };
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut worker = CellsWorker::new(cs, &mut bp, &tables).with_options(&options);
    worker.reserve_osd_work();
    // two slots: the one receiving audio (`cur`) and the one whose jobs are running (`owner`, the producer's store is its)
    let mut slots = [Slot::new(), Slot::new()];
    let mut cur = 0usize;
    let mut owner: Option<usize> = None;
    let mut producer: Option<CellsProducer> = None;
    let mut jobs: VecDeque<Job> = VecDeque::new();
    // the owner's jobs' timeline (see `Stamp`): 96 entries of 12 bytes, kept until the slot's `Finalize` prints it
    let mut tl: Vec<Stamp> = Vec::with_capacity(96);
    // the SNR baseline of the slot's cells, summed as the rows are written (`SnrBaselineAccum`: bit for bit `SnrBaseline::new`'s, 27 ms less after the slot's end)
    let mut snr_acc: Option<mfsk_core::ft8::decode_block::SnrBaselineAccum> = None;
    // the search shared with core 1 is in flight: the producer's `advance` (the store's only writer) waits for it; the parts scored so far, with their index in the list of ranges
    let mut search_busy = false;
    let mut shared_parts: Vec<(usize, CellsPart)> = Vec::new();
    // the ready candidates are being decoded on core 1 too (the store is read on both cores: `advance` waits), and the OSD attempts its BP staircase queued, kept for the OSD job
    let mut ready_busy = false;
    let mut ready_attempts: Vec<mfsk_core::ft8::decode_block::OsdAttempt> = Vec::new();
    // 12 -> 8 kHz through the polyphase low-pass (`resample_to_8k`'s design and delay, streamed): `LinearResamplerI16To8k`'s interpolation put an image of each signal at
    // `4000 - f` (the window path 978 -> 1 012 of 60 slots without it, `FT8_REPLY_TIMELINE.md` 8.8). `push_f32` with buffers kept here (`process` makes two `Vec`s a call); a
    // chunk's (1 200 samples) are over `SPIRAM_MALLOC_ALWAYSINTERNAL`'s 2 KB and live in PSRAM, as does the resampler's history: internal DRAM holds only its 109 taps
    let mut rs = Polyphase12To8k::new();
    let (mut f_in, mut f_out): (Vec<f32>, Vec<f32>) = (Vec::new(), Vec::new());
    // the late path (core 1): its jobs in, its memory back; two spares (audio and store) recycled between them and the slots
    // (the task itself was started before this one: `cells_sic::spawn_early`, from the app's `start`)
    let crate::cells_sic::Ends {
        late_tx,
        back_rx,
        ap_rx,
        tail_rx,
    } = crate::cells_sic::take_ends();
    // Replies core 1 still owes for the tail (its decodes, its OSD attempts): the store is not touched until they are in.
    let mut tail_inflight: u32 = 0;
    let mut spares: Vec<crate::cells_sic::LateDone> = Vec::new();
    let mut slot_n = 0u32;
    let mut qso = Box::new(crate::qso_activator::QsoStep::new());
    log::info!(
        "cells pipeline ready ({source}): {} candidates, d floor {}, OSD capped at {osd_k}, emit at {EMIT_ROWS} rows",
        options.max_cand,
        options.d_min_score
    );
    crate::log_free_internal("cells-pipeline-ready");

    loop {
        // a job waits? then look at the queue without waiting; otherwise wait for a message
        let msg = if jobs.is_empty() {
            Some(pipeline::recv_box::<ChunkMsg>(chunk_q))
        } else {
            pipeline::try_recv_box::<ChunkMsg>(chunk_q)
        };
        if let Some(msg) = msg {
            match *msg {
                ChunkMsg::Samples(v) => {
                    f_in.clear();
                    f_in.extend(v.iter().map(|&x| x as f32));
                    f_out.clear();
                    rs.push_f32(&f_in, &mut f_out);
                    let slot = &mut slots[cur];
                    if slot.have == 0 && slot.first_at == 0 {
                        slot.first_at = now_us();
                    }
                    for x in f_out.iter().map(|y| y.round().clamp(-32_768.0, 32_767.0) as i16) {
                        if slot.have < SLOT_8K {
                            if slot.have < GAIN_SAMPLES {
                                slot.peak = slot.peak.max((x as i32).abs());
                            }
                            slot.audio[slot.have] = x;
                            slot.have += 1;
                        }
                    }
                }
                ChunkMsg::SlotEnd {
                    wav_idx,
                    total_samples,
                } => {
                    slot_n += 1;
                    if owner == Some(1 - cur) {
                        // the previous slot's jobs are still running a whole slot later: it is lost
                        log::warn!("CELLS slot {slot_n}: the previous slot's decode is not done a slot later ({} jobs): dropped", jobs.len());
                        drain_tail(&tail_rx, &mut tail_inflight);
                        jobs.clear();
                        search_busy = false;
                        shared_parts.clear();
                        ready_busy = false;
                        ready_attempts.clear();
                        slots[1 - cur].reset();
                        owner = None;
                    }
                    let slot = &mut slots[cur];
                    slot.end_at = now_us();
                    slot.wav_idx = wav_idx;
                    slot.total_samples = total_samples;
                    if owner == Some(cur) {
                        // The emit's candidates still waiting to be decoded (about 17 of 29 at the end, 0.9 s after the emit) leave the queue and join the ones the emit had no rows for: `Finish`
                        // (the last rows, under 1 ms) goes first, and then `LateExpand` deals all of them out between the two cores over the complete store.
                        let mut pending: Vec<(SyncCandidate, u8)> = Vec::new();
                        jobs.retain(|j| match j {
                            Job::Decode(c, hs) => {
                                pending.push((c.clone(), *hs));
                                false
                            }
                            _ => true,
                        });
                        pending.append(&mut slot.late);
                        slot.late = pending;
                        jobs.push_back(Job::Finish);
                        if !slot.emitted {
                            for r in split(&producer, &search) {
                                jobs.push_back(Job::Part(r));
                            }
                            jobs.push_back(Job::MergeAll);
                        }
                        jobs.push_back(Job::LateExpand);
                        jobs.push_back(Job::Osd);
                        jobs.push_back(Job::Finalize);
                        cur = 1 - cur; // the audio of the next slot goes to the other buffer
                    } else {
                        log::warn!("CELLS slot {slot_n}: {} samples of 8 kHz, the producer was not started", slot.have);
                        slot.reset();
                    }
                }
                ChunkMsg::SlotResetMark => {
                    drain_tail(&tail_rx, &mut tail_inflight);
                    if owner == Some(cur) {
                        jobs.clear();
                        search_busy = false;
                        shared_parts.clear();
                        ready_busy = false;
                        ready_attempts.clear();
                        tl.clear();
                        owner = None;
                    }
                    slots[cur].reset();
                }
            }
        } else if let Some(job) = jobs.pop_front() {
            let w = owner.expect("a job runs on the owner's slot");
            let t0 = now_us();
            let kind = match &job {
                Job::Finish => 0,
                Job::Decode(..) | Job::TailDecode(..) | Job::ReadyShared(..) => 1,
                Job::Osd => 2,
                Job::Finalize => 3,
                _ => 4,
            };
            let tag = match &job {
                Job::Part(..) | Job::SearchShared(..) => b'P',
                Job::MergeEmit => b'M',
                Job::MergeAll => b'm',
                Job::Decode(..) | Job::ReadyShared(..) => b'D',
                Job::TailDecode(..) => b'T',
                Job::Finish => b'F',
                Job::LateExpand => b'L',
                Job::Osd => b'O',
                Job::Finalize => b'Z',
            };
            let p = producer.as_mut().expect("the owner has the producer");
            match job {
                Job::Part(r) => {
                    let part = search_cells(p.store(), &search, r);
                    slots[w].parts.push(part);
                    slots[w].us_search += now_us() - t0;
                }
                Job::SearchShared(ranges, next) => {
                    let i = next.fetch_add(1, core::sync::atomic::Ordering::AcqRel);
                    if let Some(r) = ranges.get(i) {
                        let part = search_cells(p.store(), &search, r.clone());
                        shared_parts.push((i, part));
                        slots[w].us_search += now_us() - t0;
                        jobs.push_front(Job::SearchShared(ranges, next));
                    } else {
                        // every range is taken: core 1's parts, when it has them (the audio chunks are served between the polls)
                        let mut waiting = tail_inflight > 0;
                        if waiting {
                            match tail_rx.try_recv() {
                                Ok(crate::cells_sic::TailReply::Search(v, span)) => {
                                    shared_parts.extend(v);
                                    stamp(&mut tl, slots[w].first_at, b'p', span.0, span.1);
                                    tail_inflight -= 1;
                                    waiting = false;
                                }
                                Ok(_) => {
                                    tail_inflight -= 1;
                                    waiting = tail_inflight > 0;
                                }
                                Err(std::sync::mpsc::TryRecvError::Empty) => unsafe { esp_idf_svc::sys::vTaskDelay(1) },
                                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                                    tail_inflight = 0;
                                    waiting = false;
                                }
                            }
                        }
                        if waiting {
                            jobs.push_front(Job::SearchShared(ranges, next));
                        } else {
                            shared_parts.sort_by_key(|x| x.0);
                            slots[w].parts.extend(shared_parts.drain(..).map(|x| x.1));
                            search_busy = false;
                        }
                    }
                }
                Job::MergeEmit | Job::MergeAll => {
                    let all = matches!(job, Job::MergeAll);
                    let parts = core::mem::take(&mut slots[w].parts);
                    let list = merge_cells_parts(&parts, &search, rate);
                    let st = p.store();
                    slots[w].cands = list.iter().take(options.max_cand).cloned().collect();
                    // the decodes go to the front of the queue, in order, so that they run before the end-of-slot jobs
                    let mut decode_jobs = Vec::new();
                    for (c, hs) in list.into_iter().take(options.max_cand) {
                        if all || candidate_ready(st, &c) {
                            slots[w].early_cands.push(c.clone());
                            decode_jobs.push(Job::Decode(c, hs));
                        } else {
                            slots[w].late.push((c, hs));
                        }
                    }
                    // the ready candidates are decoded by both cores when core 1 is free (not on the previous slot's late path, nothing owed) and there are enough of them
                    let ready: Vec<(SyncCandidate, u8)> = decode_jobs
                        .iter()
                        .filter_map(|j| if let Job::Decode(c, hs) = j { Some((c.clone(), *hs)) } else { None })
                        .collect();
                    if !all
                        && ready.len() >= TAIL_SPLIT_MIN
                        && tail_inflight == 0
                        && !crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire)
                    {
                        let cands = std::sync::Arc::new(ready);
                        let next = std::sync::Arc::new(core::sync::atomic::AtomicUsize::new(0));
                        let tj = crate::cells_sic::TailJob {
                            store: p.store() as *const HalfDbCells as usize,
                            cands: cands.clone(),
                            next: next.clone(),
                        };
                        if late_tx.send(crate::cells_sic::CoreOneJob::Tail(tj)).is_ok() {
                            tail_inflight += 1;
                            ready_busy = true;
                            jobs.push_front(Job::ReadyShared(cands, next));
                            decode_jobs.clear();
                        }
                    }
                    for j in decode_jobs.into_iter().rev() {
                        jobs.push_front(j);
                    }
                    slots[w].us_search += now_us() - t0;
                }
                Job::ReadyShared(cands, next) => {
                    let i = next.fetch_add(1, core::sync::atomic::Ordering::AcqRel);
                    if let Some((c, hs)) = cands.get(i) {
                        if let Some(f) = worker.decode_candidate_hs(p.store(), c, *hs, depth, 0.25) {
                            slots[w].found.push(f);
                        }
                        slots[w].us_decode += now_us() - t0;
                        jobs.push_front(Job::ReadyShared(cands, next));
                    } else {
                        // every candidate is taken: core 1's decodes and the OSD attempts its staircase queued (the audio chunks are served between the polls)
                        let mut waiting = tail_inflight > 0;
                        if waiting {
                            match tail_rx.try_recv() {
                                Ok(crate::cells_sic::TailReply::Decoded { found, attempts, span }) => {
                                    slots[w].found.extend(found);
                                    ready_attempts.extend(attempts);
                                    stamp(&mut tl, slots[w].first_at, b'd', span.0, span.1);
                                    tail_inflight -= 1;
                                    waiting = false;
                                }
                                Ok(_) => {
                                    tail_inflight -= 1;
                                    waiting = tail_inflight > 0;
                                }
                                Err(std::sync::mpsc::TryRecvError::Empty) => unsafe { esp_idf_svc::sys::vTaskDelay(1) },
                                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                                    tail_inflight = 0;
                                    waiting = false;
                                }
                            }
                        }
                        if waiting {
                            jobs.push_front(Job::ReadyShared(cands, next));
                        } else {
                            ready_busy = false;
                        }
                    }
                }
                Job::Decode(c, hs) => {
                    if let Some(f) = worker.decode_candidate_hs(p.store(), &c, hs, depth, 0.25) {
                        slots[w].found.push(f);
                    }
                    slots[w].us_decode += now_us() - t0;
                }
                Job::Finish => {
                    // what is decoded when the slot ends is what the emit gave
                    slots[w].emit_decoded = slots[w].found.len();
                    let slot = &slots[w];
                    p.finish(&slot.audio[..slot.have]);
                    if let (true, Some(a)) = (SNR_ACC, snr_acc.as_mut()) {
                        a.add_rows(p.store(), &tables, p.store().filled_rows());
                    }
                }
                Job::LateExpand => {
                    let mine = core::mem::take(&mut slots[w].late);
                    // What is left to decode goes into one list that both cores take from (core 1 is idle until the slot's SIC): they finish together, over the complete store (read
                    // only on both; core 0 waits for the reply in `Job::Osd` before anything writes it). Not while core 1 is busy with the last slot's late path.
                    let share = mine.len() >= TAIL_SPLIT_MIN
                        && tail_inflight == 0
                        && !crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire);
                    let n = mine.len();
                    let cands = std::sync::Arc::new(mine);
                    let next = std::sync::Arc::new(core::sync::atomic::AtomicUsize::new(0));
                    if share {
                        let job = crate::cells_sic::TailJob {
                            store: p.store() as *const HalfDbCells as usize,
                            cands: cands.clone(),
                            next: next.clone(),
                        };
                        if late_tx.send(crate::cells_sic::CoreOneJob::Tail(job)).is_ok() {
                            tail_inflight += 1;
                        }
                    }
                    log::info!(
                        "CELLS slot {slot_n}: the tail's decodes: {n} candidates for both cores: {} (core 1 busy with the last late path: {})",
                        tail_inflight > 0,
                        crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire)
                    );
                    jobs.push_front(Job::TailDecode(cands, next));
                }
                Job::TailDecode(cands, next) => {
                    let mut taken = 0usize;
                    loop {
                        let i = next.fetch_add(1, core::sync::atomic::Ordering::AcqRel);
                        let Some((c, hs)) = cands.get(i) else { break };
                        taken += 1;
                        let t1 = now_us();
                        let f = worker.decode_candidate_hs(p.store(), c, *hs, depth, 0.25);
                        log::debug!(
                            "TAILC core 0 #{i} {:4.0} Hz hs {hs}: {} in {} ms",
                            c.freq_hz,
                            if f.is_some() { "DECODED" } else { "-" },
                            (now_us() - t1) / 1000
                        );
                        if let Some(f) = f {
                            slots[w].found.push(f);
                        }
                    }
                    slots[w].us_decode += now_us() - t0;
                    slots[w].tail_decodes += taken as u32;
                }
                Job::Osd => {
                    // core 0's decodes are in; core 1's come now, with the attempts that failed its BP staircase
                    let mut attempts = worker.take_osd_attempts();
                    attempts.extend(core::mem::take(&mut ready_attempts));
                    let t_wait = now_us();
                    while tail_inflight > 0 {
                        match tail_rx.try_recv() {
                            Ok(crate::cells_sic::TailReply::Decoded { found, attempts: a, span }) => {
                                slots[w].found.extend(found);
                                attempts.extend(a);
                                stamp(&mut tl, slots[w].first_at, b't', span.0, span.1);
                                tail_inflight -= 1;
                            }
                            Ok(_) => tail_inflight -= 1,
                            Err(std::sync::mpsc::TryRecvError::Empty) => unsafe { esp_idf_svc::sys::vTaskDelay(1) },
                            Err(std::sync::mpsc::TryRecvError::Disconnected) => tail_inflight = 0,
                        }
                    }
                    stamp(&mut tl, slots[w].first_at, b'w', t_wait, now_us());
                    if osd_k > 0 && !attempts.is_empty() {
                        // the best `osd_k` of both workers' attempts (as `osd_pass` ranks them), dealt out: the even ranks here, the odd ones to core 1; the results are merged in rank order
                        mfsk_core::ft8::decode_block::rank_osd_attempts(&mut attempts, osd_k);
                        let n = attempts.len();
                        let core_one_free = !crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire);
                        // core 1 takes the odd ranks, core 0 the even ones. A 2 / 4 split (core 1 the ranks that are not 0 mod 3) was tried on 2026-12-01 because one slot showed core 0 at 54 ms an
                        // attempt and core 1 at 36: over 12 slots the three attempts took 144 ms on core 0 and 138 on core 1, and the 2 / 4 split moved the OSD's end from 292 to 321 ms. Every attempt
                        // is independent, so the results do not depend on who runs it
                        let (mut mine, mut theirs, mut their_ranks) = (Vec::new(), Vec::new(), Vec::new());
                        for (i, a) in attempts.into_iter().enumerate() {
                            if core_one_free && n >= 2 && i % 2 == 1 {
                                theirs.push(a);
                                their_ranks.push(i);
                            } else {
                                mine.push((i, a));
                            }
                        }
                        let mut remote: Option<Vec<Option<mfsk_core::ft8::decode_block::Found>>> = None;
                        if !theirs.is_empty() {
                            let job = crate::cells_sic::OsdJob {
                                store: p.store() as *const HalfDbCells as usize,
                                attempts: theirs,
                            };
                            match late_tx.send(crate::cells_sic::CoreOneJob::Osd(job)) {
                                Ok(()) => tail_inflight += 1,
                                Err(std::sync::mpsc::SendError(crate::cells_sic::CoreOneJob::Osd(j))) => {
                                    for (k, a) in j.attempts.into_iter().enumerate() {
                                        mine.push((their_ranks[k], a));
                                    }
                                }
                                Err(_) => {}
                            }
                        }
                        mine.sort_by_key(|m| m.0);
                        let t_own = now_us();
                        let mut results: Vec<(usize, Option<mfsk_core::ft8::decode_block::Found>)> = Vec::new();
                        for (i, a) in &mine {
                            let t1 = now_us();
                            let r = worker.run_osd_attempt(p.store(), a, depth);
                            log::debug!(
                                "TAILO core 0 rank {i} logit {:+.2}: {} in {} ms",
                                a.logit(),
                                if r.is_some() { "DECODED" } else { "-" },
                                (now_us() - t1) / 1000
                            );
                            results.push((*i, r));
                        }
                        let t_own_end = now_us();
                        stamp(&mut tl, slots[w].first_at, b'o', t_own, t_own_end);
                        while tail_inflight > 0 {
                            match tail_rx.try_recv() {
                                Ok(crate::cells_sic::TailReply::Osd(v, span)) => {
                                    remote = Some(v);
                                    stamp(&mut tl, slots[w].first_at, b's', span.0, span.1);
                                    tail_inflight -= 1;
                                }
                                Ok(_) => tail_inflight -= 1,
                                Err(std::sync::mpsc::TryRecvError::Empty) => unsafe { esp_idf_svc::sys::vTaskDelay(1) },
                                Err(std::sync::mpsc::TryRecvError::Disconnected) => tail_inflight = 0,
                            }
                        }
                        stamp(&mut tl, slots[w].first_at, b'r', t_own_end, now_us());
                        if let Some(v) = remote {
                            for (k, d) in v.into_iter().enumerate() {
                                results.push((their_ranks[k], d));
                            }
                        }
                        results.sort_by_key(|r| r.0);
                        for (_, d) in results {
                            // every decode in: the duplicates are settled after the SNR (Finalize)
                            if let Some(d) = d {
                                slots[w].found.push(d);
                            }
                        }
                    }
                    slots[w].us_osd += now_us() - t0;
                }
                Job::Finalize => {
                    let tz_a = now_us();
                    // the partner's AP decode (core 1, started before the slot ended): what it found that the window did not, from the slot's complete cells for the SNR below
                    let mut ap_note = String::from("no AP job");
                    while let Ok(d) = ap_rx.try_recv() {
                        if d.slot_n != slot_n {
                            log::warn!("AP: a result for slot {} arrived at slot {slot_n}: dropped", d.slot_n);
                            continue;
                        }
                        let mut added = 0;
                        for f in d.found {
                            // counted as new when its message is not in yet; pushed either way: the duplicates are settled after the SNR, below
                            if !slots[w].found.iter().any(|o| o.res.message77() == f.res.message77()) {
                                added += 1;
                            }
                            slots[w].found.push(f);
                        }
                        ap_note = format!("AP {} ms on core 1, {added} new", d.us / 1000);
                    }
                    if slots[w].ap_started && ap_note == "no AP job" {
                        ap_note = String::from("AP job not back at the end of the window (its result is lost)");
                        log::warn!("CELLS slot {slot_n}: {ap_note}");
                    }
                    let tz_b = now_us();
                    stamp(&mut tl, slots[w].first_at, b'a', tz_a, tz_b);
                    let st = p.store();
                    // the baseline summed during the reception, when it has every row the store has (it has not after a reset or a slot that never finished): else the whole scan
                    let base = match snr_acc.as_ref() {
                        Some(a) if a.rows() == st.filled_rows() && a.rows() > 0 => a.finish(),
                        _ => SnrBaseline::new(st, &tables),
                    };
                    let tz_n = now_us();
                    stamp(&mut tl, slots[w].first_at, b'b', tz_b, tz_n);
                    for f in slots[w].found.iter_mut() {
                        base.apply(st, &tables, f);
                    }
                    // duplicates by the whole message: a later one takes the place of an earlier one when it has no more hard errors and an SNR more than 3 dB higher
                    // (the library's rule, `cells_flow.rs` `keep_stronger`); the window's two cores, the tail, the OSD and the AP push in any order, and a strong
                    // signal's 100 Hz copies decode too (2026-12-06, an IC-705 into a dummy load: the first was a copy, +2 dB for +29)
                    {
                        let f = &mut slots[w].found;
                        let mut i = 0;
                        while i < f.len() {
                            match (0..i).find(|&j| f[j].res.message77() == f[i].res.message77()) {
                                Some(j) => {
                                    // a clean decode (5 hard errors at most) needs only the 3 dB (the library's `CLEAN_HARD_ERRORS`)
                                    if (f[i].res.hard_errors <= f[j].res.hard_errors || f[i].res.hard_errors <= 5) && f[i].res.snr_db > f[j].res.snr_db + 3.0 {
                                        f.swap(i, j);
                                    }
                                    f.remove(i);
                                }
                                None => i += 1,
                            }
                        }
                    }
                    let tz_q = now_us();
                    stamp(&mut tl, slots[w].first_at, b'n', tz_n, tz_q);
                    let mut published: Vec<(String, f32, f32, f32, u32, Option<mfsk_core::decoder::DecodeMethod>, u8)> = Vec::new();
                    for f in &slots[w].found {
                        let r = &f.res;
                        if let Some(text) = crate::cells_sic::render(&r.message77()) {
                            // an own period is two slots; a decode belongs to the period of its slot
                            let bits = r.message77();
                            qso.push(&text, &bits[..], r.snr_db, slot_n / 2, r.freq_hz, r.dt_sec);
                            published.push((text, r.freq_hz, r.snr_db, r.dt_sec, r.hard_errors, r.method, r.pass));
                        }
                    }
                    let tz_u = now_us();
                    stamp(&mut tl, slots[w].first_at, b'q', tz_q, tz_u);
                    if let Ok(mut ui) = UI.lock() {
                        let rows: Vec<SlotDecode> = published
                            .iter()
                            .map(|(text, freq_hz, snr_db, dt_sec, hard, _, _)| SlotDecode {
                                freq_hz: *freq_hz,
                                snr_db: *snr_db,
                                dt_sec: *dt_sec,
                                text,
                                hard_errors: *hard,
                            })
                            .collect();
                        crate::storage::publish_slot(
                            &mut ui,
                            mfsk_app_shared::boot_mode::BootMode::Uac,
                            crate::storage::decoded_slot_unix(15_000),
                            &rows,
                        );
                    }
                    let done = now_us();
                    stamp(&mut tl, slots[w].first_at, b'u', tz_u, done);
                    // the decode log: after the hand-off to the QSO logic and the UI (about 4-5 ms a line on the serial console, 50 ms for 11 decodes, measured: `timeline`'s `q`); the reply
                    // path does not wait for it, and `done` (the time after the end the line below reports) no longer includes it
                    for (text, freq_hz, snr_db, dt_sec, _, method, pass) in &published {
                        // a decode that assumed bits (the a-priori and a7 / a8 rows) says so and with which pass (`docs/notes/PASS_IDS.md`): the blind rows' lines are unchanged. Without it a
                        // log cannot tell a weak reply read by the AP rung from one the blind passes read (#792)
                        use mfsk_core::decoder::DecodeMethod as M;
                        let tag = match method {
                            Some(M::Ap { .. }) => " [ap]",
                            Some(M::ListA7) => " [a7]",
                            Some(M::ListA8) => " [a8]",
                            _ => "",
                        };
                        if tag.is_empty() {
                            log::info!("{:+5.1}dB {:+5.2}s {:4.0}Hz {}", snr_db, dt_sec, freq_hz, text);
                        } else {
                            log::info!("{:+5.1}dB {:+5.2}s {:4.0}Hz {}{} pass {}", snr_db, dt_sec, freq_hz, text, tag, pass);
                        }
                    }
                    log::info!("CELLS slot {slot_n}: {ap_note}");
                    log::info!(
                        "CELLS slot {slot_n}: the source took {} ms (first audio to the slot end) for {} samples; emit {} ms after the first audio",
                        (slots[w].end_at - slots[w].first_at) / 1000,
                        slots[w].total_samples,
                        (slots[w].emit_at - slots[w].first_at) / 1000,
                    );
                    let t = slots[w].tail_us;
                    log::info!(
                        "CELLS slot {slot_n}: after the end, by job: Finish {} ms, {} late Decodes {} ms, OSD {} ms, other {} ms (the Finalize that follows is not in the sum: it resets the slot)",
                        t[0] / 1000,
                        slots[w].tail_decodes,
                        t[1] / 1000,
                        t[2] / 1000,
                        t[4] / 1000,
                    );
                    {
                        // the slot's job timeline, in ms from the slot's end (negative: before it); core 0's jobs and core 1's replies, in the order they ended
                        use core::fmt::Write;
                        let end_rel = (slots[w].end_at - slots[w].first_at) as i32;
                        let mut line = String::with_capacity(900);
                        for (tag, a, b) in tl.iter() {
                            let _ = write!(line, "{}{}..{} ", *tag as char, (*a - end_rel) / 1000, (*b - end_rel) / 1000);
                        }
                        log::info!("CELLS slot {slot_n}: timeline (ms from the slot's end): {line}");
                        tl.clear();
                    }
                    let s = &slots[w];
                    // `after the end` is what the reply deadline cares about: how long after the slot's last audio its decodes were all out
                    log::info!(
                        "CELLS slot {slot_n} wav {} samples {}: {} decodes ({} from the {} ready candidates at the emit), {} ms after the end; jobs: search {} ms, decode {} ms, OSD {} ms, longest job {} ms; emit {} ms before the end",
                        s.wav_idx,
                        s.total_samples,
                        s.found.len(),
                        s.emit_decoded,
                        s.early_cands.len(),
                        (done - s.end_at) / 1000,
                        s.us_search / 1000,
                        s.us_decode / 1000,
                        s.us_osd / 1000,
                        s.longest_job / 1000,
                        if s.emitted { (s.end_at - s.emit_at) / 1000 } else { -1 },
                    );
                    // the window path is out: the reply deadline of every second slot (`qso_activator`'s doc)
                    if slot_n % 2 == 0 {
                        qso.on_reply_deadline(slot_n / 2);
                    }
                    crate::log_free_internal("cells-slot-end");
                    if slot_n <= 3 || slot_n % 20 == 0 {
                        crate::board::log_task_stacks();
                    }
                    // the late path: a copy of the cells and the slot's audio go to core 1, unless it is still busy with the last slot (the window path never waits for it)
                    while let Ok(s) = back_rx.try_recv() {
                        spares.push(s);
                    }
                    if !crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire) {
                        let (mut audio_new, mut cells) = spares.pop().unwrap_or_else(|| {
                            let st = p.store();
                            (
                                vec![0i16; SLOT_8K],
                                HalfDbCells::new(rate, st.first_bin(), st.n_freq(), st.n_time()),
                            )
                        });
                        cells.copy_from(p.store());
                        audio_new.fill(0);
                        let audio = core::mem::replace(&mut slots[w].audio, audio_new);
                        let known = slots[w]
                            .found
                            .iter()
                            .map(|f| {
                                mfsk_app_shared::heard_queue::pack_bits(&f.res.message77()[..])
                            })
                            .collect();
                        let job = crate::cells_sic::LateJob {
                            audio,
                            cells,
                            cands: core::mem::take(&mut slots[w].cands),
                            known,
                            slot_n,
                            period: slot_n / 2,
                            slot_unix: crate::storage::decoded_slot_unix(15_000),
                        };
                        crate::cells_sic::LATE_BUSY
                            .store(true, core::sync::atomic::Ordering::Release);
                        let _ = late_tx.send(crate::cells_sic::CoreOneJob::Late(job));
                    } else {
                        log::warn!("CELLS slot {slot_n}: the late path is still busy with the last slot: no SIC for this one");
                    }
                    slots[w].reset();
                    owner = None;
                }
            }
            let took = now_us() - t0;
            if let Some(w) = owner {
                stamp(&mut tl, slots[w].first_at, tag, t0, t0 + took);
                slots[w].longest_job = slots[w].longest_job.max(took);
                if slots[w].end_at != 0 && t0 >= slots[w].end_at {
                    slots[w].tail_us[kind] += took;
                }
            }
        }

        // the producer: start it on the receiving slot once its first second is in and the store is free, then make the rows the audio so far allows
        if owner.is_none() && slots[cur].have >= GAIN_SAMPLES {
            let shift = gain_shift_for_peak(slots[cur].peak);
            match producer.as_mut() {
                Some(p) => p.restart(shift),
                None => producer = CellsProducer::new(rate, &search, shift),
            }
            if let Some(p) = producer.as_ref() {
                match snr_acc.as_mut() {
                    Some(a) => a.reset(),
                    None => snr_acc = Some(mfsk_core::ft8::decode_block::SnrBaselineAccum::new(p.store())),
                }
            }
            if producer.is_some() {
                owner = Some(cur);
            }
        }
        if owner == Some(cur) {
            if let Some(p) = producer.as_mut() {
                let slot = &mut slots[cur];
                // while a search is shared with core 1 the store is read on both cores: no writer (the audio is kept, `advance` catches up afterwards)
                let rows = if search_busy || ready_busy {
                    p.store().filled_rows()
                } else {
                    p.advance(&slot.audio, slot.have)
                };
                if let (true, Some(a)) = (SNR_ACC, snr_acc.as_mut()) {
                    a.add_rows(p.store(), &tables, rows);
                }
                // the partner's AP decode, on core 1, as soon as the rows of the partner's place are in: only in the slots that end on a reply deadline (an own period is two slots)
                if !slot.ap_started && (slot_n + 1) % 2 == 0 {
                    if let Some(ctx) = qso.ap_context() {
                        if rows >= ctx.rows_needed(rate) {
                            slot.ap_started = true;
                            while let Ok(s) = back_rx.try_recv() {
                                spares.push(s);
                            }
                            if crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire) {
                                log::warn!("CELLS slot {}: AP wanted but core 1 is busy with the last slot's late path", slot_n + 1);
                            } else {
                                let st = p.store();
                                let (audio, mut cells) = spares.pop().unwrap_or_else(|| {
                                    (vec![0i16; 1], HalfDbCells::new(rate, st.first_bin(), st.n_freq(), st.n_time()))
                                });
                                cells.copy_from(st);
                                crate::cells_sic::LATE_BUSY.store(true, core::sync::atomic::Ordering::Release);
                                let _ = late_tx.send(crate::cells_sic::CoreOneJob::Ap(crate::cells_sic::ApJob {
                                    audio,
                                    cells,
                                    ctx,
                                    slot_n: slot_n + 1,
                                }));
                            }
                        }
                    }
                }
                if !slot.emitted && rows >= EMIT_ROWS {
                    slot.emitted = true;
                    slot.emit_at = now_us();
                    let ranges = split(&producer, &search);
                    // core 1 takes part of the search when it is free (not on the previous slot's late path, no AP job, nothing owed): the 8 ranges are taken from one list by both cores
                    let share = !ranges.is_empty()
                        && tail_inflight == 0
                        && !crate::cells_sic::LATE_BUSY.load(core::sync::atomic::Ordering::Acquire);
                    let store_addr = producer.as_ref().map(|p| p.store() as *const HalfDbCells as usize);
                    let mut shared = false;
                    if let (true, Some(addr)) = (share, store_addr) {
                        let ranges = std::sync::Arc::new(ranges.clone());
                        let next = std::sync::Arc::new(core::sync::atomic::AtomicUsize::new(0));
                        let job = crate::cells_sic::SearchJob {
                            store: addr,
                            search,
                            ranges: ranges.clone(),
                            next: next.clone(),
                        };
                        if late_tx.send(crate::cells_sic::CoreOneJob::Search(job)).is_ok() {
                            tail_inflight += 1;
                            search_busy = true;
                            shared = true;
                            jobs.push_back(Job::SearchShared(ranges, next));
                        }
                    }
                    if !shared {
                        for r in ranges {
                            jobs.push_back(Job::Part(r));
                        }
                    }
                    jobs.push_back(Job::MergeEmit);
                }
            }
        }
    }
}

/// The store's carriers cut into [`SEARCH_PARTS`] ranges.
fn split(producer: &Option<CellsProducer>, _search: &GatedSearch) -> Vec<core::ops::Range<usize>> {
    let Some(p) = producer else { return Vec::new() };
    let c = p.store().carrier_bins();
    let n = c.len();
    (0..SEARCH_PARTS)
        .map(|i| (c.start + i * n / SEARCH_PARTS)..(c.start + (i + 1) * n / SEARCH_PARTS))
        .collect()
}

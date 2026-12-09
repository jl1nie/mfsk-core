// SPDX-License-Identifier: GPL-3.0-only
//! The **late path** of the cells flow (`docs/notes/PROFILES.md` section 10): after the window path has published a slot, [`CellsOptions::p1_late`] (the same cells, **two subtraction passes**, the OSD
//! capped at 6 in every round) runs over a copy of the slot's cells and its audio on core 1, and what it decodes that the window path did not goes to the heard queue (the `Activator` hears it at the
//! next reply deadline), the station list (`UiState::publish_late`: rows of the slot already published, the watermark unmoved), `ALL.TXT` and the log.
//!
//! **Where the subtraction comes from**: the incremental one of `ft8dec.c` (icap-sdk 1ca9f04, MIT), ported in `mfsk_core::ft8::decode_block::ft8dec_sic` (each decoded signal is subtracted
//! from the audio as it is read forward, no whole-slot FFT; a deliberate divergence from WSJT-X's `subtractft8.f90`).
//!
//! **Memory**: a second store (172 KB) and the slot's audio (240 KB) are handed over with the job and handed back when it is done ([`LateDone`]), so a slot costs no allocation after the first; the
//! subtraction's own memory ([`SicStorage`], 32 KB ring and the signals' states) is made once. A slot whose predecessor's late path is still running is not given one ([`LATE_BUSY`]): the window path
//! never waits for it. Task: core 1, priority 4 (below `uac_reader` 8 and the decode task 6), a 28 KB stack (32 KB until the decode call's frames came down 6.3 kB, section 36g; 26 KB was tried: its lowest free was 4.4 KB over 7 late slots, the tail decodes the cores share vary from slot to slot in depth (22.2 KB used at most, against the 20.5 KB the first measurement saw), so 28 KB for a 6.4 KB margin; 48 KB until 2026-11-29: it kept 22 468 B free, 26.7 KB used, and with WiFi up a 48 KB block was not left after the decode task's: see `apps/ft8.rs::spawn_decode`).
//!
//! **What is not known yet**: what this does to the window path on core 0 (the esp-dsp FFT scratch is behind a spin lock both use: `docs/notes/ESP32S3_TWO_CORE_BEHAVIOUR.md`); read the `longest job`
//! of the `CELLS slot` line with the late path running against without it.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::Mutex;

use embedded_shared::internal_pool;
use mfsk_app_shared::heard_queue::pack_bits;
use mfsk_app_shared::ui::state::{SlotDecode, UI};
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::sync::SyncCandidate;
use mfsk_core::ft8::decode_block::{
    search_cells, sic_passes_osd, sic_signal_capacity, ApContext, CellTables, CellsOptions, CellsPart, CellsWorker, Found,
    Ft8BpScratch, Ft8Rate, GatedSearch, HalfDbCells, OsdAttempt, SicStorage,
};
use mfsk_core::msg::CallsignHashTable;

/// A late job is running (set by the window path when it hands one over, cleared by the task when it is done).
pub static LATE_BUSY: AtomicBool = AtomicBool::new(false);

/// The callsign hash table both paths resolve and learn through (a message decoded by one teaches the other).
static CALLS: Mutex<Option<CallsignHashTable>> = Mutex::new(None);

/// The rendered text of a decode's 77 bits, learning its callsigns.
pub fn render(bits: &[u8; 77]) -> Option<String> {
    let mut g = CALLS.lock().ok()?;
    let table = g.get_or_insert_with(|| {
        let mut t = CallsignHashTable::new();
        // a station whose call goes out as a hash (`/digit`) is addressed `<MYCALL>` by a station whose call does too (#792 step 3.1): the table resolves it only if it knows the call
        // (an entry in the table already allocated: no heap)
        let my = crate::qso_activator::MY_CALL;
        if mfsk_app_shared::activator::needs_hash(my) {
            t.insert(my);
        }
        t
    });
    mfsk_core::msg::wsjt77::unpack77_learn(bits, table)
}

/// One slot's late work.
pub struct LateJob {
    pub audio: Vec<i16>,
    pub cells: HalfDbCells,
    /// The window path's candidates (the first pass of the subtraction decodes these).
    pub cands: Vec<(SyncCandidate, u8)>,
    /// The 77 bits (packed) of what the window path decoded: not reported again.
    pub known: Vec<u128>,
    pub slot_n: u32,
    pub period: u32,
    pub slot_unix: Option<i64>,
}

/// The memory handed back.
pub type LateDone = (Vec<i16>, HalfDbCells);

/// What core 1 is given: a slot's late work, or the partner's AP decode of the slot being received.
pub enum CoreOneJob {
    Late(LateJob),
    Ap(ApJob),
    /// Half of the window path's work after the slot's end (the candidates the emit did not have the rows for), decoded here while core 0 decodes the other half.
    Tail(TailJob),
    /// The other half of the OSD attempts, run here while core 0 runs its own.
    Osd(OsdJob),
    /// Part of the window path's search at the emit, scored here while core 0 scores the rest (`SearchJob`).
    Search(SearchJob),
}

/// The ranges of carriers of the window path's search, **taken from one list by both cores** (`next.fetch_add`): `store` is the address of the window path's cells, read only on both
/// cores until the reply is in (`cells_pipeline` holds back the producer's `advance`, the only writer, while a search is shared). The parts are merged by `merge_cells_parts`, which
/// gives the same list whatever the split.
pub struct SearchJob {
    pub store: usize,
    pub search: GatedSearch,
    pub ranges: std::sync::Arc<Vec<core::ops::Range<usize>>>,
    pub next: std::sync::Arc<std::sync::atomic::AtomicUsize>,
}

/// Candidates for [`CoreOneJob::Tail`]. `store` is the address of the window path's cells: **read only on both cores until the window path has the reply** (it waits for it before it
/// touches the store again: `cells_pipeline`'s `Job::Osd`, `drain_tail`).
pub struct TailJob {
    pub store: usize,
    /// The candidates, best first, and the index of the next one to take: **both cores take from the same list** (`next.fetch_add`), so they finish together whatever each costs.
    pub cands: std::sync::Arc<Vec<(SyncCandidate, u8)>>,
    pub next: std::sync::Arc<std::sync::atomic::AtomicUsize>,
}

/// Attempts for [`CoreOneJob::Osd`], over the same store.
pub struct OsdJob {
    pub store: usize,
    pub attempts: Vec<OsdAttempt>,
}

/// What core 1 sends back for a [`TailJob`] or an [`OsdJob`].
pub enum TailReply {
    /// The decodes of the candidates, and the attempts that failed the BP staircase and wait for the OSD.
    Decoded {
        found: Vec<Found>,
        attempts: Vec<OsdAttempt>,
        /// `esp_timer` µs at which core 1 started and ended this job (for the slot's timeline line).
        span: (i64, i64),
    },
    /// One result per attempt, in the order given, and the job's start and end (`esp_timer` µs).
    Osd(Vec<Option<Found>>, (i64, i64)),
    /// The parts of the search core 1 scored, each with its index in the list of ranges, and the job's start and end (`esp_timer` µs).
    Search(Vec<(usize, CellsPart)>, (i64, i64)),
}

/// The partner's AP decode, started when the rows of the partner's place have arrived (before the slot ends): `cells` is a copy of the store so far, `audio` only travels with it (the pair is
/// handed back together).
pub struct ApJob {
    pub audio: Vec<i16>,
    pub cells: HalfDbCells,
    pub ctx: ApContext,
    /// The number the slot being received will have at its end.
    pub slot_n: u32,
}

/// The partner decode's result: what the window path folds in at the end of the slot (it has the complete cells for the SNR).
pub struct ApDone {
    pub slot_n: u32,
    pub found: Vec<Found>,
    pub us: i64,
}

/// The lowest free stack this task has had so far (bytes), logged at a stage: high-water marks only grow, so the step between two lines is the stage's own use.
fn stack_mark(stage: &str) {
    // SAFETY: no arguments; the calling task.
    let free = unsafe { esp_idf_svc::sys::uxTaskGetStackHighWaterMark(core::ptr::null_mut()) };
    log::info!("[late-stack] {stage}: lowest free {free} B");
}

fn now_us() -> i64 {
    unsafe { esp_idf_svc::sys::esp_timer_get_time() }
}

/// The cells' amplitude / power tables, one for both tasks: read only, the same values in each, 1.56 kB that were on each task's stack (`CellTables::new()` in the decode task's `run_with_source` and the late task's `body`: two frames
/// 1.56 kB wider than they need be, section 36i). A `static`, so internal DRAM, once.
pub fn shared_tables() -> &'static CellTables {
    static TABLES: std::sync::OnceLock<CellTables> = std::sync::OnceLock::new();
    TABLES.get_or_init(CellTables::new)
}

/// The window path's ends of the late path's three channels: jobs out, the memory back, the AP decodes back.
pub struct Ends {
    pub late_tx: Sender<CoreOneJob>,
    pub back_rx: Receiver<LateDone>,
    pub ap_rx: Receiver<ApDone>,
    pub tail_rx: Receiver<TailReply>,
}

static ENDS: Mutex<Option<Ends>> = Mutex::new(None);
static GO: Mutex<Option<Sender<()>>> = Mutex::new(None);

/// Start the late task **before the decode task**, and keep the window path's ends for [`take_ends`]. The task takes its stack now and **waits for [`release`]** before it allocates anything else.
///
/// Why: with WiFi up the largest internal block is 73 728 B at `pre-thread-spawn`, and what is left after the decode task's stack and the sim feed's is a block of 31 744 B: a 32 KB stack (48 KB
/// before) does not fit there, so the task, spawned from the decode task as it was, never started (`os error 12`, 40 slots, 2026-11-29: no SIC and no partner AP in the app). Spawned first, its 32 KB and then
/// the decode task's 36 KB both come out of the 73 728 B block, **if** the late task's own allocations (18 KB at its start: `late-path-ready` shows free internal DRAM down by 52 KB, 32 KB of it the stack)
/// wait until the decode task has its stack: spawned first and left to run, they took what the decode task needed (`decode_pipeline spawn failed`, os error 12, 2026-11-29).
pub fn spawn_early() {
    let (late_tx, late_rx) = std::sync::mpsc::channel::<CoreOneJob>();
    let (back_tx, back_rx) = std::sync::mpsc::channel::<LateDone>();
    let (ap_tx, ap_rx) = std::sync::mpsc::channel::<ApDone>();
    let (tail_tx, tail_rx) = std::sync::mpsc::channel::<TailReply>();
    let (go_tx, go_rx) = std::sync::mpsc::channel::<()>();
    spawn(late_rx, back_tx, ap_tx, tail_tx, go_rx);
    crate::log_free_internal("late-stack-taken");
    *GO.lock().unwrap() = Some(go_tx);
    *ENDS.lock().unwrap() = Some(Ends {
        late_tx,
        back_rx,
        ap_rx,
        tail_rx,
    });
}

/// Let the late task allocate: call it once the decode task has been spawned.
pub fn release() {
    if let Some(go) = GO.lock().unwrap().take() {
        let _ = go.send(());
    }
}

/// The window path's ends: what [`spawn_early`] made, or, when nothing called it (a build or a path that did not), a late task started now.
pub fn take_ends() -> Ends {
    let early = ENDS.lock().unwrap().take();
    early.unwrap_or_else(|| {
        spawn_early();
        release();
        ENDS.lock()
            .unwrap()
            .take()
            .expect("spawn_early stores the ends")
    })
}

/// Start the late task: jobs in on `rx`, the memory back on `back`.
fn spawn(
    rx: Receiver<CoreOneJob>,
    back: Sender<LateDone>,
    ap: Sender<ApDone>,
    tail: Sender<TailReply>,
    go: Receiver<()>,
) {
    let spawned = crate::board::spawn_named_psram(
        c"sic",
        40 * 1024, // PSRAM (spawn_named_psram): 28 KB left 6.5 KB at its lowest, the room costs no internal DRAM (section 36j)
        Some(4),
        Some(esp_idf_svc::hal::cpu::Core::Core1),
        move || body(rx, back, ap, tail, go),
    );
    if let Err(e) = spawned {
        log::error!("late path: the task did not start ({e})");
    }
}

fn body(
    rx: Receiver<CoreOneJob>,
    back: Sender<LateDone>,
    ap: Sender<ApDone>,
    tail: Sender<TailReply>,
    go: Receiver<()>,
) {
    // the stack is ours; nothing else until the decode task has its own (see `spawn_early`)
    crate::board::log_stack_place("sic");
    let _ = go.recv();
    crate::log_free_internal("late: before its allocations");
    let options = CellsOptions::p1_late();
    let passes = options.sic.map_or(1, |s| s.passes);
    let osd_k = match options.osd {
        mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. } => k,
        _ => 0,
    };
    let rate = Ft8Rate::Hz8000;
    let search = options.search();
    let depth = options.depth();
    let tables = shared_tables();
    crate::log_free_internal("late: CellTables");
    // SAFETY: the window path uses the main half of the arena; this task is the only user of the worker half.
    let cs = unsafe { internal_pool::cs_scratch_worker() };
    let mut bp = Box::new(Ft8BpScratch::new());
    crate::log_free_internal("late: Ft8BpScratch");
    let mut worker = CellsWorker::new(cs, &mut bp, &tables).with_options(&options);
    worker.reserve_osd_work();
    crate::log_free_internal("late: worker + OSD work");
    let mut storage = SicStorage::new(rate, sic_signal_capacity(options.max_cand, passes));
    crate::log_free_internal("late: SicStorage");
    stack_mark("start");
    log::info!("late path ready: {passes} passes, OSD capped at {osd_k} a round, core 1");
    crate::log_free_internal("late-path-ready");

    while let Ok(msg) = rx.recv() {
        let mut job = match msg {
            CoreOneJob::Late(j) => j,
            CoreOneJob::Search(j) => {
                let t0 = now_us();
                // SAFETY: the window path does not write the store until it has the reply (see `SearchJob`).
                let store = unsafe { &*(j.store as *const HalfDbCells) };
                let mut out: Vec<(usize, CellsPart)> = Vec::new();
                loop {
                    let i = j.next.fetch_add(1, core::sync::atomic::Ordering::AcqRel);
                    let Some(r) = j.ranges.get(i) else { break };
                    out.push((i, search_cells(store, &j.search, r.clone())));
                }
                log::info!("SEARCH: {} parts on core 1 in {} ms", out.len(), (now_us() - t0) / 1000);
                let _ = tail.send(TailReply::Search(out, (t0, now_us())));
                continue;
            }
            CoreOneJob::Tail(j) => {
                let t0 = now_us();
                // SAFETY: the window path keeps the store, unchanged, until it has the reply (see `TailJob`).
                let store = unsafe { &*(j.store as *const HalfDbCells) };
                let _ = worker.take_osd_attempts();
                let mut found: Vec<Found> = Vec::new();
                let mut taken = 0usize;
                loop {
                    let i = j.next.fetch_add(1, Ordering::AcqRel);
                    let Some((c, hs)) = j.cands.get(i) else { break };
                    taken += 1;
                    let t1 = now_us();
                    let f = worker.decode_candidate_hs(store, c, *hs, depth, 0.25);
                    log::debug!(
                        "TAILC core 1 #{i} {:4.0} Hz hs {hs}: {} in {} ms",
                        c.freq_hz,
                        if f.is_some() { "DECODED" } else { "-" },
                        (now_us() - t1) / 1000
                    );
                    if let Some(f) = f {
                        found.push(f);
                    }
                }
                let attempts = worker.take_osd_attempts();
                log::info!(
                    "TAIL: {} candidates decoded on core 1 in {} ms: {} decoded, {} attempts for the OSD",
                    taken,
                    (now_us() - t0) / 1000,
                    found.len(),
                    attempts.len()
                );
                stack_mark("after a tail decode");
                let _ = tail.send(TailReply::Decoded { found, attempts, span: (t0, now_us()) });
                continue;
            }
            CoreOneJob::Osd(j) => {
                let t0 = now_us();
                // SAFETY: as above.
                let store = unsafe { &*(j.store as *const HalfDbCells) };
                let out: Vec<Option<Found>> = j
                    .attempts
                    .iter()
                    .map(|a| {
                        let t1 = now_us();
                        let r = worker.run_osd_attempt(store, a, depth);
                        log::debug!(
                            "TAILO core 1 logit {:+.2}: {} in {} ms",
                            a.logit(),
                            if r.is_some() { "DECODED" } else { "-" },
                            (now_us() - t1) / 1000
                        );
                        r
                    })
                    .collect();
                log::info!("TAIL: {} OSD attempts on core 1 in {} ms", j.attempts.len(), (now_us() - t0) / 1000);
                stack_mark("after tail OSD attempts");
                let _ = tail.send(TailReply::Osd(out, (t0, now_us())));
                continue;
            }
            CoreOneJob::Ap(j) => {
                let t0 = now_us();
                worker.set_ap_context(Some(j.ctx));
                let mut found: Vec<Found> = Vec::new();
                let _ = worker.take_bp_stats();
                let n = worker.decode_partner(&j.cells, depth, 0.25, &mut found);
                worker.set_ap_context(None);
                let st = worker.take_bp_stats();
                let us = now_us() - t0;
                log::info!(
                    "AP slot {}: partner {:4.0} Hz {:+.2} s, {n} decoded, {} ms on core 1 ({} BP calls, {} passes)",
                    j.slot_n,
                    j.ctx.freq_hz(),
                    j.ctx.dt_sec(),
                    us / 1000,
                    st.calls,
                    st.passes
                );
                stack_mark("after the AP job");
                let _ = ap.send(ApDone { slot_n: j.slot_n, found, us });
                let _ = back.send((j.audio, j.cells));
                LATE_BUSY.store(false, Ordering::Release);
                continue;
            }
        };
        let t0 = now_us();
        let res = sic_passes_osd(
            &mut SliceSource(&job.audio[..]),
            rate,
            &search,
            options.max_cand,
            depth,
            passes,
            &job.cands,
            &mut job.cells,
            &tables,
            &mut worker,
            &mut storage.scratch(),
            osd_k,
        );
        let t_sic = now_us();
        stack_mark("after the SIC passes");
        let mut rows: Vec<(String, f32, f32, f32, u32)> = Vec::new();
        for r in &res {
            let bits = r.message77();
            if job.known.contains(&pack_bits(&bits[..])) {
                continue;
            }
            if let Some(text) = render(&bits) {
                log::info!(
                    "LATE {:+5.1}dB {:+5.2}s {:4.0}Hz {}",
                    r.snr_db,
                    r.dt_sec,
                    r.freq_hz,
                    text
                );
                crate::qso_activator::push_heard(&text, &bits[..], r.snr_db, job.period);
                rows.push((text, r.freq_hz, r.snr_db, r.dt_sec, r.hard_errors));
            }
        }
        if !rows.is_empty() {
            if let Ok(mut ui) = UI.lock() {
                let decodes: Vec<SlotDecode> = rows
                    .iter()
                    .map(|(text, freq_hz, snr_db, dt_sec, hard)| SlotDecode {
                        freq_hz: *freq_hz,
                        snr_db: *snr_db,
                        dt_sec: *dt_sec,
                        text,
                        hard_errors: *hard,
                    })
                    .collect();
                crate::storage::publish_late(
                    &mut ui,
                    mfsk_app_shared::boot_mode::BootMode::Uac,
                    job.slot_unix,
                    &decodes,
                );
            }
        }
        log::info!(
            "LATE slot {}: {} decodes in all, {} new, SIC {} ms, then {} ms; min free internal after",
            job.slot_n,
            res.len(),
            rows.len(),
            (t_sic - t0) / 1000,
            (now_us() - t_sic) / 1000
        );
        crate::log_free_internal("late-slot-end");
        let _ = back.send((job.audio, job.cells));
        LATE_BUSY.store(false, Ordering::Release);
    }
}

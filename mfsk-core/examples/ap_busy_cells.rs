// SPDX-License-Identifier: GPL-3.0-only
//! The QSO-context AP **together with the SIC**, in a busy band: what the partner's reply gains from the AP pass when the cells flow's SIC has already taken the neighbours out
//! (`docs/notes/FT8_REPLY_TIMELINE.md` section 8; the method of `ap_qso busy`, `docs/notes/PI3_JT9_GAP.md` section 23, for the cells flow).
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,cells-ap,internal-testing --example ap_busy_cells -- [phantoms|near] [faithful] recording.wav...
//! ```
//!
//! **The trial.** A real recording is the background; the reply `K1JT HA0DU <field>` (`RR73`, stage Rogers; `-15`, stage Replying) is added at the recording's most free frequency (800-2400 Hz,
//! nothing the faithful decode finds within 40 Hz), at two start times, at an SNR on the faithful decoder's own scale (the ruler of `ap_qso busy`: the reading of the faithful Deep decode at a level it can
//! decode, linear in the amplitude). The QSO context says where the partner was last heard: its frequency + 1 Hz and its DT + 20 ms (a partner's place does not move between two periods). A **hit** is the reply's text
//! in the decodes. The cells flows, all at 8 kHz:
//!
//! - `win`: the window path's flow (`p0_window`: 30 candidates, the OSD capped at 6, one pass) on the whole slot, no context;
//! - `win+ap`: the same with the context (the AP rung on the candidates near the partner) and `decode_partner`;
//! - `sic`: the late path's flow with the **OSD at once** (`OsdOptions::Inline`), two SIC passes, started at `T` = 14.0 s (the audio zero after it), no context;
//! - `sic+ap`: the same with the context in every round, and `decode_partner` on the **original** store (the AP pass of the stream, `pi3_stream`);
//! - `sic+ap+r`: `sic+ap`, and `decode_partner` also on the **residual** store the SIC leaves (the neighbours subtracted).
//!
//! **`near`** (before the recordings): the reply goes 25 Hz from the strongest signal of the recording instead of at a free frequency: the neighbour overlaps it, and the SIC has something to take out.
//!
//! **`faithful`** (before the recordings): two more columns, `deep` and `deep+ap`: the faithful `Decoder<Ft8>` at `Depth::Deep`, AP off and with the QSO context and the Rx frequency, on the same trials.
//!
//! **`phantoms`**: the recordings without any reply, the context set, the SIC flows with the AP: a decode of a message with both calls is a **false accept**.
//!
//! stdout: `R <label> <snr_db> <trials> <win> <win+ap> <sic> <sic+ap> <sic+ap+r> <deep> <deep+ap>` hits per cell (the last two 0 without `faithful`); `F <stage> <slots> <false accepts>` for `phantoms`.
use std::time::Instant;

use mfsk_core::Ft8;
use mfsk_core::decoder::{ApMode, DecodeParams, Decoder, Depth, Ft8Extras, QsoProgress, SlotInput};
use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsWorker, Found, Ft8BpScratch, Ft8Rate,
    GatedSearch, HalfDbCells, OsdOptions, OsdSeeds, SicStorage, coarse_sync_gated_cells,
    sic_passes_with, sic_signal_capacity,
};
use mfsk_core::msg::wsjt77::{pack77, unpack77};

const MYCALL: &str = "K1JT";
const PARTNER: &str = "HA0DU";
const START: usize = 6_000;
/// When the SIC starts (the audio so far; zero after it).
const T_SIC_S: f64 = 14.0;

/// The SIC as configured: `ABC_T` (start, s; 14.0), `ABC_PASSES` (2), `ABC_WHOLE` (the whole-slot subtraction with the start of a decode at that SNR or more
/// refined, `SicScratch::whole_slot`; streamed if unset), `ABC_LATER_CAP` (a pass after the second at most that many candidates, `SicScratch::later_cap`).
/// The defaults are section 8.6's; `mfsk-serve`'s of 2026-12-05 is `ABC_T=13.4 ABC_PASSES=3 ABC_WHOLE=10 ABC_LATER_CAP=8`.
fn sic_config() -> (f64, usize, Option<f32>, Option<usize>) {
    let env = |k: &str| std::env::var(k).ok();
    (
        env("ABC_T").map_or(T_SIC_S, |v| v.parse().expect("ABC_T")),
        env("ABC_PASSES").map_or(2, |v| v.parse().expect("ABC_PASSES")),
        env("ABC_WHOLE").map(|v| v.parse().expect("ABC_WHOLE")),
        env("ABC_LATER_CAP").map(|v| v.parse().expect("ABC_LATER_CAP")),
    )
}
const RATE: Ft8Rate = Ft8Rate::Hz8000;

fn load_wav(path: &str) -> Vec<i16> {
    let w = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    w[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(180_000)
        .map(|b| i16::from_le_bytes(*b))
        .collect()
}

fn extras() -> Ft8Extras {
    let mut e = Ft8Extras::default();
    e.tuning.sync_min = Some(1.3);
    e.tuning.max_cand = Some(50);
    e
}

fn faithful_rows(pcm: &[i16]) -> Vec<(String, f32, f32)> {
    Decoder::<Ft8>::new(
        DecodeParams::for_band((200.0, 3000.0))
            .depth(Depth::Deep)
            .ap(ApMode::Off),
    )
    .with_extras(extras())
    .decode(&SlotInput::i16(pcm))
    .rows
    .into_iter()
    .map(|r| (r.decoded.text, r.decoded.snr_db, r.decoded.freq_hz))
    .collect()
}

fn free_frequency(rec: &[i16]) -> f32 {
    let busy: Vec<f32> = faithful_rows(rec).iter().map(|r| r.2).collect();
    let mut best = (0f32, 1_500.0f32);
    let mut f = 800.0f32;
    while f <= 2_400.0 {
        let d = busy.iter().map(|b| (b - f).abs()).fold(f32::MAX, f32::min);
        if d > best.0 {
            best = (d, f);
        }
        f += 12.5;
    }
    best.1
}

/// `near`: 25 Hz from the strongest signal the faithful decode finds (inside its 50 Hz of bandwidth): the reply overlaps a strong neighbour, the case the SIC is for.
fn near_frequency(rec: &[i16]) -> f32 {
    let rows = faithful_rows(rec);
    let Some(top) = rows.iter().max_by(|a, b| a.1.total_cmp(&b.1)) else {
        return 1_500.0;
    };
    let f = top.2 + 25.0;
    if f <= 2_400.0 { f } else { top.2 - 25.0 }
}

fn into_recording(rec: &[i16], clean: &[i16], snr0: f32, snr_db: f32, start: usize) -> Vec<i16> {
    let gain = 10f32.powf((snr_db - snr0) / 20.0);
    let mut out = rec.to_vec();
    for (i, &v) in clean.iter().enumerate() {
        if start + i < out.len() {
            let x = f32::from(out[start + i]) + gain * f32::from(v);
            out[start + i] = x.round().clamp(-32768.0, 32767.0) as i16;
        }
    }
    out
}

fn text(res: &mfsk_core::ft8::decode::DecodeResult) -> String {
    unpack77(res.message77())
        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

fn texts_of(found: &[Found]) -> Vec<String> {
    found.iter().map(|f| text(&f.res)).collect()
}

/// What a `CellsWorker` borrows: the tables, the staging block and the BP scratch.
struct WorkerParts {
    tables: CellTables,
    cs: Box<[[Cmplx<f32>; 8]; 79]>,
    bp: Box<Ft8BpScratch>,
}

fn worker_parts() -> WorkerParts {
    WorkerParts {
        tables: CellTables::new(),
        cs: vec![[Cmplx::<f32>::default(); 8]; 79]
            .try_into()
            .expect("79 x 8"),
        bp: Box::new(Ft8BpScratch::new()),
    }
}

/// The window path's flow on the whole slot, with or without the context.
fn window(a: &[i16], ctx: Option<ApContext>) -> Vec<String> {
    let opts = CellsOptions::p0_window();
    let search = GatedSearch::new(200.0, 3000.0, 1.3, 30);
    let (cands, cells) =
        coarse_sync_gated_cells(&mut SliceSource(a), RATE, &search, 1).expect("8 kHz");
    let mut parts = worker_parts();
    let tables = &parts.tables;
    let mut w = CellsWorker::new(&mut parts.cs, &mut parts.bp, tables)
        .with_options(&opts)
        .with_ap_context(ctx);
    let mut known = Vec::new();
    w.decode_round_osd(
        &cells,
        &cands,
        opts.max_cand,
        opts.depth(),
        0.25,
        &mut known,
        6,
    );
    if ctx.is_some() {
        w.decode_partner(&cells, opts.depth(), 0.25, &mut known);
    }
    texts_of(&known)
}

/// The late path's flow, the OSD at once, the SIC of [`sic_config`] (two passes, started at `T_SIC_S`, by default): the SIC's decodes, the AP pass on the original store, the AP pass on the residual store.
fn sic(a8: &[i16], ctx: Option<ApContext>) -> (Vec<String>, Vec<String>, Vec<String>) {
    let (t_sic, passes, whole, later) = sic_config();
    let mut a = a8.to_vec();
    let n = (t_sic * 8_000.0) as usize;
    for v in a.iter_mut().skip(n) {
        *v = 0;
    }
    let opts = CellsOptions::p0_late().with_osd(OsdOptions::Inline {
        seeds: OsdSeeds::Faithful,
    });
    let depth = opts.depth();
    let search = GatedSearch::new(200.0, 3000.0, 1.3, 100);
    let (cands, cells) =
        coarse_sync_gated_cells(&mut SliceSource(&a), RATE, &search, 1).expect("8 kHz");
    let mut work = HalfDbCells::new(RATE, cells.first_bin(), cells.n_freq(), cells.n_time());
    work.copy_from(&cells);
    let mut parts = worker_parts();
    let tables = &parts.tables;
    let mut w = CellsWorker::new(&mut parts.cs, &mut parts.bp, tables)
        .with_options(&opts)
        .with_ap_context(ctx);
    let mut storage = SicStorage::new(RATE, sic_signal_capacity(opts.max_cand, passes));
    let mut scratch = storage.scratch();
    if let Some(db) = whole {
        scratch = scratch.whole_slot(Some(db));
    }
    if let Some(n) = later {
        scratch = scratch.later_cap(n);
    }
    let results = sic_passes_with(
        &mut SliceSource(&a),
        RATE,
        &search,
        opts.max_cand,
        passes,
        &cands,
        &mut work,
        tables,
        &mut scratch,
        |cells, cands, max_cand, known| {
            let _ = w.decode_round(cells, cands, max_cand, depth, 0.25, known);
        },
    );
    let sic_msgs: Vec<String> = results.iter().map(text).collect();
    let (mut orig, mut resid) = (Vec::new(), Vec::new());
    if ctx.is_some() {
        let mut k1 = Vec::new();
        w.decode_partner(&cells, depth, 0.25, &mut k1);
        orig = texts_of(&k1);
        let mut k2 = Vec::new();
        w.decode_partner(&work, depth, 0.25, &mut k2);
        resid = texts_of(&k2);
    }
    (sic_msgs, orig, resid)
}

/// The faithful `Decoder<Ft8>` at `Depth::Deep` (the ceiling), AP off or full, with the QSO context and the Rx frequency (`ap_qso`'s `blind` and `ap`).
fn faithful_hit(pcm: &[i16], msg: &str, stage: ApStage, f0: f32, ap: ApMode) -> bool {
    let progress = if matches!(stage, ApStage::Rogers) {
        QsoProgress::Rogers
    } else {
        QsoProgress::Replying
    };
    Decoder::<Ft8>::new(
        DecodeParams::for_band((200.0, 3000.0))
            .depth(Depth::Deep)
            .ap(ap)
            .station(MYCALL, "FN20")
            .qso(PARTNER, "", progress)
            .rx_freq(f0),
    )
    .with_extras(extras())
    .decode(&SlotInput::i16(pcm))
    .rows
    .iter()
    .any(|r| r.decoded.text == msg)
}

fn context(stage: ApStage, f0: f32, dt: f32) -> Option<ApContext> {
    ApContext::new(MYCALL, PARTNER, stage, f0 + 1.0, dt + 0.02)
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let phantoms = args.first().is_some_and(|a| a == "phantoms");
    if phantoms {
        args.remove(0);
    }
    let near = args.first().is_some_and(|a| a == "near");
    if near {
        args.remove(0);
    }
    // `faithful`: two more columns, the faithful Deep decoder without and with the AP, on the same trials (about 0.9 s a trial)
    let faithful = args.first().is_some_and(|a| a == "faithful");
    if faithful {
        args.remove(0);
    }
    let recs: Vec<Vec<i16>> = args.iter().map(|p| load_wav(p)).collect();
    let t0 = Instant::now();
    let fs: Vec<f32> = recs
        .iter()
        .map(|r| {
            if near {
                near_frequency(r)
            } else {
                free_frequency(r)
            }
        })
        .collect();
    eprintln!(
        "{} recordings, free frequencies found in {:.0} s",
        recs.len(),
        t0.elapsed().as_secs_f32()
    );
    let scenarios: [(&str, &str, ApStage); 2] = [
        ("Rogers  RR73", "RR73", ApStage::Rogers),
        ("Report  -15 ", "-15", ApStage::Replying),
    ];
    if phantoms {
        for (label, _, stage) in scenarios {
            let (mut slots, mut fa) = (0u32, 0u32);
            for (rec, &f0) in recs.iter().zip(&fs) {
                let a8 = resample_to_8k(rec, 12_000);
                // the context at the free frequency and 100 Hz either side: three places a partner might be assumed at
                for df in [-100.0f32, 0.0, 100.0] {
                    let Some(ctx) = context(stage, f0 + df, 0.0) else {
                        continue;
                    };
                    slots += 1;
                    let (s, o, r) = sic(&a8, Some(ctx));
                    let bad = |m: &String| m.contains(MYCALL) && m.contains(PARTNER);
                    // a decode that the recording itself carries is not a false accept: only the AP-pass decodes are judged (`o`, `r`), and the rounds' own with the context set (`s`)
                    if s.iter().chain(&o).chain(&r).any(bad) {
                        fa += 1;
                    }
                }
            }
            println!("F {label} {slots} {fa}");
        }
        return;
    }
    for (label, field, stage) in scenarios {
        let msg = format!("{MYCALL} {PARTNER} {field}");
        let bits = pack77(MYCALL, PARTNER, field).expect("pack");
        let clean_at = |f0: f32, amp: i16| {
            synthesize_i16::<Ft8>(&message_to_tones::<Ft8>(&bits), 12_000, f0, amp)
        };
        // the rulers, once per recording
        let rulers: Vec<Option<(i16, f32)>> = recs
            .iter()
            .zip(&fs)
            .map(|(rec, &f0)| {
                for a in [100i16, 200, 400, 800, 1_600, 3_200] {
                    let probe = into_recording(rec, &clean_at(f0, a), 0.0, 0.0, START);
                    let snr = faithful_rows(&probe)
                        .into_iter()
                        .find(|r| r.0 == msg)
                        .map(|r| r.1);
                    if let Some(x) = snr.filter(|x| (-14.0..=2.0).contains(x)) {
                        return Some((a, x));
                    }
                }
                None
            })
            .collect();
        eprintln!(
            "{label}: rulers done ({} recordings)",
            rulers.iter().flatten().count()
        );
        for snr in [-16.0f32, -18.0, -20.0, -22.0, -24.0] {
            let (mut hits, mut trials) = ([0u32; 7], 0u32);
            for ((rec, &f0), ruler) in recs.iter().zip(&fs).zip(&rulers) {
                let Some((a0, snr0)) = *ruler else { continue };
                for start in [START, START + 2_400] {
                    let pcm = into_recording(rec, &clean_at(f0, a0), snr0, snr, start);
                    let a8 = resample_to_8k(&pcm, 12_000);
                    let dt = (start as f32 / 12_000.0) - 0.5;
                    let ctx = context(stage, f0, dt);
                    trials += 1;
                    let has = |v: &[String]| v.iter().any(|m| m == &msg);
                    hits[0] += u32::from(has(&window(&a8, None)));
                    hits[1] += u32::from(has(&window(&a8, ctx)));
                    let (s0, _, _) = sic(&a8, None);
                    hits[2] += u32::from(has(&s0));
                    let (s1, o1, r1) = sic(&a8, ctx);
                    hits[3] += u32::from(has(&s1) || has(&o1));
                    hits[4] += u32::from(has(&s1) || has(&o1) || has(&r1));
                    if faithful {
                        hits[5] += u32::from(faithful_hit(&pcm, &msg, stage, f0, ApMode::Off));
                        hits[6] += u32::from(faithful_hit(&pcm, &msg, stage, f0, ApMode::Full));
                    }
                }
            }
            println!(
                "R {label} {snr:.1} {trials} {} {} {} {} {} {} {}",
                hits[0], hits[1], hits[2], hits[3], hits[4], hits[5], hits[6]
            );
        }
    }
}

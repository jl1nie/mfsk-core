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
//! stdout: `R <label> <snr_db> <trials> <win> <win+ap> <sic> <sic+ap> <sic+ap+r> <deep> <deep+ap> <tsic60> <tsic100> <nsic60> <nsic60r25> <nsic60r25-no-residual-pass>` hits per cell (`deep` 0 without `faithful`;
//! `tsicW`: `sic+ap+r` with the SIC aimed at the partner, only the first round's decodes within W Hz of it subtracted; `nsic60`: `tsic60` with the later
//! passes reading only a 1 kHz baseband round the partner, `NarrowBand`); `F <stage> <slots> <false accepts>` for `phantoms`.
use std::time::Instant;

use mfsk_core::Ft8;
use mfsk_core::decoder::{ApMode, DecodeParams, Decoder, Depth, Ft8Extras, QsoProgress, SlotInput};
use mfsk_core::engine::dsp::fir_decimate::design_lowpass_kaiser;
use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::{PcmSource, SliceSource};
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsWorker, Found, Ft8BpScratch, Ft8Rate,
    GatedSearch, HalfDbCells, OsdOptions, OsdSeeds, SicStorage, coarse_sync_gated_cells,
    gain_shift_for_peak, sic_passes_with, sic_signal_capacity,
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

/// The slot **as a narrow band round the partner**, all a QSO terminal keeps of the audio for its SIC: the 8 kHz audio mixed down by `fc`, low-passed
/// (`NB_TAPS` Kaiser taps, cutoff `NB_CUT_HZ`) and decimated by `NB_DECIM` to a complex baseband of `i16` pairs (1 kHz: 60 KB for 15 s), made as the audio
/// arrives. Read back ([`PcmSource`]) as 8 kHz audio: interpolated by the same filter and mixed up again, so the subtraction and the cells of the
/// later passes run unchanged on it; outside the band it is silence.
struct NarrowBand {
    bb: Vec<[i16; 2]>,
    h: Vec<f32>,
    /// [`nb_board`]: the exact `fc` (the board's mixer is not rounded to 1/8 Hz) and the taps in `i16` at `2^15`
    board: Option<(f64, Vec<i16>)>,
    /// `exp(j 2 pi fc n / 8000)` for `n` mod `period`, `period` the samples after which the phase repeats (an integer number of cycles)
    rot: Vec<(f32, f32)>,
    len: usize,
}
const NB_DECIM: usize = 8;
/// `NB_TAPS` / `NB_CUT_HZ` (environment): the filter (129 taps at 450 Hz by default; 65 at 500 Hz is the cheaper one the board wants).
fn nb_taps() -> usize {
    std::env::var("NB_TAPS").map_or(129, |v| v.parse().expect("NB_TAPS"))
}
/// `NB_BOARD` (environment): the board's numeric path (`embedded-poc/rp2350-pico`): the taps in `i16` at `2^15`, the mixed samples rounded to `i16` before the
/// filter, integer sums.
fn nb_board() -> bool {
    std::env::var_os("NB_BOARD").is_some()
}
fn nb_cut_hz() -> f64 {
    std::env::var("NB_CUT_HZ").map_or(450.0, |v| v.parse().expect("NB_CUT_HZ"))
}

impl NarrowBand {
    fn new(audio: &[i16], fc: f32) -> Self {
        let h = design_lowpass_kaiser(nb_taps(), nb_cut_hz() / 8_000.0, 6.0);
        // the mixer's phase table over one period of `fc` on the 8 kHz grid (fc to 1/8 Hz: at most 64 000 samples)
        let fc8 = (f64::from(fc) * 8.0).round() as i64;
        let g = gcd(fc8.unsigned_abs() as i64, 64_000);
        let period = (64_000 / g) as usize;
        let rot: Vec<(f32, f32)> = (0..period)
            .map(|n| {
                let a = core::f64::consts::TAU * (fc8 as f64 / 8.0) * n as f64 / 8_000.0;
                (a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let c = (h.len() - 1) / 2;
        let n_bb = audio.len().div_ceil(NB_DECIM);
        if nb_board() {
            // the board's `NbBuilder`: mixed by the exact fc, each mixed sample rounded to `i16`, the taps at 2^15, an `i32` sum, rounded back
            let hq: Vec<i16> = h.iter().map(|&v| (v * 32_768.0).round() as i16).collect();
            let fcd = f64::from(fc);
            let q = |v: f32| v.round().clamp(-32768.0, 32767.0) as i16;
            let mixed: Vec<[i16; 2]> = audio
                .iter()
                .enumerate()
                .map(|(n, &x)| {
                    let a = core::f64::consts::TAU * fcd * n as f64 / 8_000.0;
                    let (co, si) = (a.cos() as f32, a.sin() as f32);
                    [q(f32::from(x) * co), q(-f32::from(x) * si)]
                })
                .collect();
            let bb = (0..n_bb)
                .map(|k| {
                    let (mut re, mut im) = (0i32, 0i32);
                    for (t, &ht) in hq.iter().enumerate() {
                        let n = (k * NB_DECIM + c) as i64 - t as i64;
                        if n < 0 || n as usize >= audio.len() {
                            continue;
                        }
                        let [mr, mi] = mixed[n as usize];
                        re += i32::from(mr) * i32::from(ht);
                        im += i32::from(mi) * i32::from(ht);
                    }
                    let r = |v: i32| (v.saturating_add(1 << 14) >> 15).clamp(-32768, 32767) as i16;
                    [r(re), r(im)]
                })
                .collect();
            return Self {
                bb,
                h,
                board: Some((fcd, hq)),
                rot,
                len: audio.len(),
            };
        }
        let bb = (0..n_bb)
            .map(|k| {
                let (mut re, mut im) = (0f32, 0f32);
                for (t, &ht) in h.iter().enumerate() {
                    let n = (k * NB_DECIM + c) as i64 - t as i64;
                    if n < 0 || n as usize >= audio.len() {
                        continue;
                    }
                    let (co, si) = rot[n as usize % period];
                    let x = f32::from(audio[n as usize]) * ht;
                    re += x * co;
                    im -= x * si;
                }
                let q = |v: f32| v.round().clamp(-32768.0, 32767.0) as i16;
                [q(re), q(im)]
            })
            .collect();
        Self {
            bb,
            h,
            board: None,
            rot,
            len: audio.len(),
        }
    }
}

/// A `&mut dyn PcmSource` as a sized source.
struct DynSource<'a>(&'a mut dyn PcmSource);
impl PcmSource for DynSource<'_> {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read(&mut self, start: i64, out: &mut [i16]) {
        self.0.read(start, out)
    }
}

fn gcd(a: i64, b: i64) -> i64 {
    if b == 0 { a.max(1) } else { gcd(b, a % b) }
}

impl PcmSource for NarrowBand {
    fn len(&self) -> usize {
        self.len
    }
    fn read(&mut self, start: i64, out: &mut [i16]) {
        let taps = self.h.len() as i64;
        let c = (taps - 1) / 2;
        let d = NB_DECIM as i64;
        let period = self.rot.len() as i64;
        for (j, o) in out.iter_mut().enumerate() {
            let n = start + j as i64;
            if n < 0 || n as usize >= self.len {
                *o = 0;
                continue;
            }
            if let Some((fcd, hq)) = &self.board {
                // the board's `NbSource`: `i16` taps at 2^15, an `i32` sum, the mixer at the exact fc
                let (mut zr, mut zi) = (0i32, 0i32);
                let k_lo = ((n + c - (taps - 1)).max(0) + d - 1) / d;
                let k_hi = ((n + c) / d).min(self.bb.len() as i64 - 1);
                for k in k_lo..=k_hi {
                    let ht = i32::from(hq[(n - k * d + c) as usize]);
                    let [br, bi] = self.bb[k as usize];
                    zr += i32::from(br) * ht;
                    zi += i32::from(bi) * ht;
                }
                let a = core::f64::consts::TAU * fcd * n as f64 / 8_000.0;
                let (co, si) = (a.cos() as f32, a.sin() as f32);
                let y = 2.0 * d as f32 / 32_768.0 * (zr as f32 * co - zi as f32 * si);
                *o = y.round().clamp(-32768.0, 32767.0) as i16;
                continue;
            }
            // z[n] = D sum_k bb[k] h[n - kD + c]: the taps that land on a baseband sample
            let (mut re, mut im) = (0f32, 0f32);
            let k_lo = ((n + c - (taps - 1)).max(0) + d - 1) / d;
            let k_hi = ((n + c) / d).min(self.bb.len() as i64 - 1);
            for k in k_lo..=k_hi {
                let t = (n - k * d + c) as usize;
                let [br, bi] = self.bb[k as usize];
                re += f32::from(br) * self.h[t];
                im += f32::from(bi) * self.h[t];
            }
            let (co, si) = self.rot[n.rem_euclid(period) as usize];
            // 2 Re(D z e^{j wc n})
            let y = 2.0 * d as f32 * (re * co - im * si);
            *o = y.round().clamp(-32768.0, 32767.0) as i16;
        }
    }
}

/// The late path's flow, the OSD at once, the SIC of [`sic_config`] (two passes, started at `T_SIC_S`, by default): the SIC's decodes, the AP pass on the original store, the AP pass on the residual store.
fn sic(a8: &[i16], ctx: Option<ApContext>) -> (Vec<String>, Vec<String>, Vec<String>) {
    sic_target(a8, ctx, None)
}

/// [`sic`] **aimed at the partner** (`target`: its frequency and a half width, Hz): the first round's decodes outside the band are dropped before the subtraction, so
/// only the signals near the partner are taken out and the later passes search only near them (the SIC's own `search_near`, 9 bins of each new signal). A QSO
/// terminal's SIC: the partner's reply is what it is for, not the band.
fn sic_target(
    a8: &[i16],
    ctx: Option<ApContext>,
    target: Option<(f32, f32)>,
) -> (Vec<String>, Vec<String>, Vec<String>) {
    sic_target_src(a8, ctx, target, false)
}

/// [`sic_target`], the later passes reading the slot from [`NarrowBand`] round the target (`narrow`) instead of the whole audio, with the slot's own gain.
fn sic_target_src(
    a8: &[i16],
    ctx: Option<ApContext>,
    target: Option<(f32, f32)>,
    narrow: bool,
) -> (Vec<String>, Vec<String>, Vec<String>) {
    sic_target_round(a8, ctx, target, narrow, None)
}

/// [`sic_target_src`] whose later rounds decode only the candidates within `round_half` Hz of the target (`Some`): a QSO terminal decodes the partner's
/// neighbourhood after the subtraction, not every candidate next to the signals it took out.
fn sic_target_round(
    a8: &[i16],
    ctx: Option<ApContext>,
    target: Option<(f32, f32)>,
    narrow: bool,
    round_half: Option<f32>,
) -> (Vec<String>, Vec<String>, Vec<String>) {
    let (t_sic, passes, whole, later) = sic_config();
    let mut a = a8.to_vec();
    let n = (t_sic * 8_000.0) as usize;
    for v in a.iter_mut().skip(n) {
        *v = 0;
    }
    let opts = CellsOptions::p1_late().with_osd(OsdOptions::Inline {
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
    let mut first_round = true;
    let mut scratch = storage.scratch();
    if let Some(db) = whole {
        scratch = scratch.whole_slot(Some(db));
    }
    if let Some(n) = later {
        scratch = scratch.later_cap(n);
    }
    let mut nb = None;
    if let (true, Some((f, _))) = (narrow, target) {
        let peak = a.iter().map(|&v| i32::from(v).abs()).max().unwrap_or(1);
        scratch = scratch.gain_shift(gain_shift_for_peak(peak));
        nb = Some(NarrowBand::new(&a, f));
    }
    let mut whole_src = SliceSource(&a);
    let src: &mut dyn PcmSource = match nb.as_mut() {
        Some(n) => n,
        None => &mut whole_src,
    };
    let results = sic_passes_with(
        &mut DynSource(src),
        RATE,
        &search,
        opts.max_cand,
        passes,
        &cands,
        &mut work,
        tables,
        &mut scratch,
        |cells, cands, max_cand, known| {
            match (round_half, target, first_round) {
                (Some(rh), Some((f, _)), false) => {
                    let near: Vec<_> = cands
                        .iter()
                        .filter(|(c, _)| (c.freq_hz - f).abs() <= rh)
                        .cloned()
                        .collect();
                    let _ = w.decode_round(cells, &near, max_cand, depth, 0.25, known);
                }
                _ => {
                    let _ = w.decode_round(cells, cands, max_cand, depth, 0.25, known);
                }
            }
            if let (Some((f, half)), true) = (target, first_round) {
                known.retain(|k| (k.res.freq_hz - f).abs() <= half);
            }
            first_round = false;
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
    // `nbcheck`: `NarrowBand` against a tone in its band and one outside it (the residual of the rebuild, dB under the tone)
    if args.first().is_some_and(|a| a == "nbcheck") {
        let fc = 1_234.5f32;
        for df in [25.0f32, 250.0, 600.0] {
            let x: Vec<i16> = (0..120_000)
                .map(|n| {
                    (8_000.0
                        * (core::f32::consts::TAU * (fc + df) * n as f32 / 8_000.0 + 0.3).cos())
                        as i16
                })
                .collect();
            let mut nb = NarrowBand::new(&x, fc);
            let mut y = vec![0i16; x.len()];
            nb.read(0, &mut y);
            let (mut e, mut p) = (0f64, 0f64);
            for n in 1_000..119_000 {
                p += f64::from(x[n]).powi(2);
                e += (f64::from(y[n]) - if df < 500.0 { f64::from(x[n]) } else { 0.0 }).powi(2);
            }
            println!(
                "tone at +{df} Hz: residual {:.1} dB under the tone",
                10.0 * (p / e.max(1e-9)).log10()
            );
        }
        return;
    }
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
            let (mut slots, mut fa, mut fa_t, mut fa_n) = (0u32, 0u32, 0u32, 0u32);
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
                    let (ts, to, tr) = sic_target(&a8, Some(ctx), Some((f0 + df, 100.0)));
                    if ts.iter().chain(&to).chain(&tr).any(bad) {
                        fa_t += 1;
                    }
                    let (ns, no, nr) =
                        sic_target_round(&a8, Some(ctx), Some((f0 + df, 60.0)), true, Some(25.0));
                    if ns.iter().chain(&no).chain(&nr).any(bad) {
                        fa_n += 1;
                    }
                    // a decode that the recording itself carries is not a false accept: only the AP-pass decodes are judged (`o`, `r`), and the rounds' own with the context set (`s`)
                    if s.iter().chain(&o).chain(&r).any(bad) {
                        fa += 1;
                    }
                }
            }
            println!("F {label} {slots} {fa} targeted(100 Hz) {fa_t} narrow(60 Hz) {fa_n}");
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
            let (mut hits, mut trials) = ([0u32; 12], 0u32);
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
                    // the SIC aimed at the partner: the neighbours within 60 / 100 Hz taken out, the AP in the rounds and both AP passes
                    for (j, half) in [(7usize, 60.0f32), (8, 100.0)] {
                        let (s2, o2, r2) = sic_target(&a8, ctx, Some((f0, half)));
                        hits[j] += u32::from(has(&s2) || has(&o2) || has(&r2));
                    }
                    // the same at 60 Hz, the later passes reading only the narrow band round the partner (`NarrowBand`)
                    let (s3, o3, r3) = sic_target_src(&a8, ctx, Some((f0, 60.0)), true);
                    hits[9] += u32::from(has(&s3) || has(&o3) || has(&r3));
                    // the same, the later rounds only within 25 Hz of the partner; with and without the AP pass on the residual store
                    let (s4, o4, r4) =
                        sic_target_round(&a8, ctx, Some((f0, 60.0)), true, Some(25.0));
                    hits[10] += u32::from(has(&s4) || has(&o4) || has(&r4));
                    hits[11] += u32::from(has(&s4) || has(&o4));
                    if faithful {
                        hits[5] += u32::from(faithful_hit(&pcm, &msg, stage, f0, ApMode::Off));
                        hits[6] += u32::from(faithful_hit(&pcm, &msg, stage, f0, ApMode::Full));
                    }
                }
            }
            println!(
                "R {label} {snr:.1} {trials} {} {} {} {} {} {} {} {} {} {} {} {}",
                hits[0],
                hits[1],
                hits[2],
                hits[3],
                hits[4],
                hits[5],
                hits[6],
                hits[7],
                hits[8],
                hits[9],
                hits[10],
                hits[11]
            );
        }
    }
}

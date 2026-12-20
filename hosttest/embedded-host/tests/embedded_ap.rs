// SPDX-License-Identifier: GPL-3.0-only
//! The cells flow's QSO-context AP rung **in the board's build** (`fft-extern`, no `fft-rustfft`: the faithful ladder's blind-CQ step is not there), the sibling of
//! `mfsk-core/tests/cells_ap.rs` (which builds with `fft-rustfft` and so runs the blind-CQ pass before the rung; section 24 of `docs/notes/PI3_JT9_GAP.md`).
//!
//! **Fails if** a weak reply to the operator (`MyCall DxCall RR73`, -20 dB, AWGN, 12 seeds) is not decoded with the context far more often than without it; the context puts a message
//! with the locked calls out of 100 noise-only slots (more than one); or the reply is decoded with the partner put 200 Hz or 1.5 s away from it. (12 seeds and 100 noise slots: the test is the board build's smoke, `cells_ap.rs` has the sizes.)
//!
//! Run by package: `cargo test --release -p embedded-host-hosttest --features fixed-point` (a workspace-wide run unifies `fft-rustfft` into mfsk-core and the test says so).
#![cfg(feature = "fixed-point")]

use embedded_host_hosttest::{fft_shim, resample::resample};
use mfsk_core::engine::scalar::Cmplx;
use mfsk_core::engine::source::SliceSource;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::Ft8;
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsWorker, Ft8BpScratch, Ft8Rate, GatedSearch,
    coarse_sync_gated_cells,
};
use mfsk_core::msg::wsjt77::{pack77, unpack77};

/// The operator's call: a standard one, and a `/P` (the flag bit and i3 = 010, #792 step 1: the same passes and the same 32 / 61 / 77 locked bits, a different pattern).
/// A `/digit` call (the usual one in Japan) has no 28 bits: its messages hold it as a hash (#792 step 3.2), `JA1ABC/2 <HA0DU> RR73` as type 4.
const MYCALLS: [&str; 3] = ["K1JT", "JA1ABC/P", "JA1ABC/2"];
const PARTNER: &str = "HA0DU";
const F0: f32 = 1_500.0;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f32 {
        let (u, v) = (self.unit(), self.unit());
        ((-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()) as f32
    }
}

fn slot(clean: Option<&[i16]>, snr_db: f32, seed: u64) -> Vec<i16> {
    let amp = 6_000.0f32;
    let mut audio = vec![0f32; 180_000];
    if let Some(c) = clean {
        for (i, &v) in c.iter().enumerate() {
            audio[6_000 + i] = f32::from(v);
        }
    }
    let sigma = ((amp * amp / 2.0) / (10f32.powf(snr_db / 10.0) * 2500.0 / 6000.0)).sqrt();
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for v in audio.iter_mut() {
        *v += sigma * rng.gauss();
    }
    audio
        .iter()
        .map(|v| v.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// The window path (`p0_window`'s staircase and the capped OSD), then the partner's candidates, as the board would run them.
fn window(audio12: &[i16], ctx: Option<ApContext>) -> Vec<String> {
    let a = resample(audio12, 12_000, 8_000);
    let opts = CellsOptions::p0_window();
    let (cands, cells) = coarse_sync_gated_cells(
        &mut SliceSource(&a),
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, 30),
        1,
    )
    .expect("8 kHz");
    let tables = CellTables::new();
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables)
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
    w.decode_partner(&cells, opts.depth(), 0.25, &mut known);
    known
        .iter()
        .filter_map(|f| unpack77(f.res.message77()))
        .collect()
}

fn reply(my: &str) -> Vec<i16> {
    reply_from(my, PARTNER)
}

/// `partner`'s RR73 to `my`: types 1 and 2 when both calls have 28 bits, else type 4 (`<M> H RR73` for a hashed partner, `M <H> RR73` for a hashed MyCall).
fn reply_from(my: &str, partner: &str) -> Vec<i16> {
    let bits = match pack77(my, partner, "RR73") {
        Some(b) => b,
        None => {
            mfsk_core::msg::wsjt77::pack77_message(
                &if mfsk_core::msg::ap::ApCall::parse(my).is_some() {
                    format!("<{my}> {partner} RR73")
                } else {
                    format!("{my} <{partner}> RR73")
                },
                &mfsk_core::msg::wsjt77::Pack77Options::new(),
            )
            .expect("pack")
            .bits
        }
    };
    synthesize_i16::<Ft8>(&message_to_tones::<Ft8>(&bits), 12_000, F0, 6_000)
}

fn hits(my: &str, clean: &[i16], ctx: Option<ApContext>) -> u32 {
    hits_from(my, PARTNER, clean, ctx)
}

fn hits_from(my: &str, partner: &str, clean: &[i16], ctx: Option<ApContext>) -> u32 {
    // a type 4 message's hashed call reads `<...>` to a decoder with no table
    let msg = format!("{my} {partner} RR73");
    let hashed = format!("{my} <...> RR73");
    let hashed_partner = format!("<...> {partner} RR73");
    (1..=12u64)
        .map(|seed| {
            u32::from(
                window(&slot(Some(clean), -20.0, seed), ctx)
                    .iter()
                    .any(|m| *m == msg || *m == hashed || *m == hashed_partner),
            )
        })
        .sum()
}

#[test]
fn the_ap_rung_works_in_the_boards_build() {
    for my in MYCALLS {
        let clean = reply(my);
        let ctx = ApContext::new(my, PARTNER, ApStage::Rogers, F0 + 1.0, 0.02);
        assert!(ctx.is_some(), "{my}: no context");
        let (with, without) = (hits(my, &clean, ctx), hits(my, &clean, None));
        assert!(
            fft_shim::factory_calls() > 0,
            "built with fft-rustfft: this ran the host driver (run `-p embedded-host-hosttest` alone)"
        );
        println!(
            "board build, {my} RR73 at -20 dB, 12 seeds: with the context {with}, without {without}"
        );
        assert!(with >= 9, "{my}: with the context {with} of 12");
        assert!(without <= 2, "{my}: without {without} of 12");
        // the partner put far from where the reply is: the rung does not run on it
        for far in [
            ApContext::new(my, PARTNER, ApStage::Rogers, F0 + 200.0, 0.02),
            ApContext::new(my, PARTNER, ApStage::Rogers, F0 + 1.0, 1.5),
        ] {
            let n = hits(my, &clean, far);
            assert!(n <= 2, "{my} {far:?}: {n} of 12");
        }
    }
}

/// Noise slots a stage: 50 as the board build's smoke; `EMBEDDED_AP_NOISE=500` for a measurement (the figure goes in the CHANGELOG, not in this test).
fn noise_slots() -> u64 {
    std::env::var("EMBEDDED_AP_NOISE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(50)
}

#[test]
fn the_ap_rung_puts_no_locked_message_out_of_noise_in_the_boards_build() {
    let slots = noise_slots();
    for my in MYCALLS {
        let mut n = 0;
        for stage in [ApStage::Rogers, ApStage::Replying] {
            let ctx = ApContext::new(my, PARTNER, stage, F0, 0.0);
            assert!(ctx.is_some(), "{my}: no context");
            for seed in 1..=slots {
                for text in window(&slot(None, -20.0, 90_000 + seed), ctx) {
                    if text.contains(my) || text.contains(PARTNER) {
                        n += 1;
                        eprintln!("noise {my} {stage:?} {seed}: {text}");
                    }
                }
            }
        }
        println!(
            "board build, {my}: {n} messages with the locked calls out of {} noise slots",
            2 * slots
        );
        // 1 in 100 at the smoke's size; the same rate at a measurement's
        assert!(
            n <= (slots / 50).max(1),
            "{my}: {n} messages with the locked calls out of {} noise slots",
            2 * slots
        );
    }
}

/// A hashed *partner* (a `/digit` station answering a standard MyCall, #792 step 3.2): its `<MYCALL> JA1ABC/2 RR73` is type 4. **Fails if** the rung does not find it at -20 dB with the context (12 seeds) or finds it
/// without, or puts a message holding the locked calls out of noise (the bound for 0 in N slots is about 3/N: a measurement).
#[test]
fn a_hashed_partner_is_decoded_by_the_ap_rung_in_the_boards_build() {
    let (my, partner) = ("K1JT", "JA1ABC/2");
    let clean = reply_from(my, partner);
    let ctx = ApContext::new(my, partner, ApStage::Rogers, F0 + 1.0, 0.02);
    assert!(ctx.is_some(), "no context");
    let (with, without) = (
        hits_from(my, partner, &clean, ctx),
        hits_from(my, partner, &clean, None),
    );
    println!(
        "board build, {partner} -> {my} RR73 at -20 dB, 12 seeds: with the context {with}, without {without}"
    );
    assert!(with >= 9, "with the context {with} of 12");
    assert!(without <= 2, "without {without} of 12");
    let slots = noise_slots();
    let mut n = 0;
    for stage in [ApStage::Rogers, ApStage::Replying] {
        let ctx = ApContext::new(my, partner, stage, F0, 0.0);
        for seed in 1..=slots {
            for text in window(&slot(None, -20.0, 90_000 + seed), ctx) {
                if text.contains(partner) || text.contains(&format!("<{my}>")) {
                    n += 1;
                    eprintln!("noise {stage:?} {seed}: {text}");
                }
            }
        }
    }
    println!(
        "board build, hashed partner: {n} messages with the locked calls out of {} noise slots",
        2 * slots
    );
    assert!(
        n <= (slots / 50).max(1),
        "{n} messages out of {} noise slots",
        2 * slots
    );
}

/// `qso3_busy` (a real busy band) with `text` mixed in at `freq`, `dt`, `amp`; 12 kHz.
fn busy_with(text: &str, freq: f32, dt: f32, amp: i16) -> Vec<i16> {
    let mut x = embedded_host_hosttest::wav::load_i16(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../embedded-poc/assets/qso3_busy.wav"
    ));
    let bits =
        mfsk_core::msg::wsjt77::pack77_message(text, &mfsk_core::msg::wsjt77::Pack77Options::new())
            .expect("pack")
            .bits;
    let pcm = synthesize_i16::<Ft8>(&message_to_tones::<Ft8>(&bits), 12_000, freq, amp);
    let start = ((dt + 0.5) * 12_000.0) as usize;
    for (d, &p) in x[start..].iter_mut().zip(pcm.iter()) {
        *d = d.saturating_add(p);
    }
    x
}

/// The window path, then the partner pass: the decodes and the partner pass's BP calls.
fn window_and_partner(audio12: &[i16], ctx: Option<ApContext>) -> (Vec<String>, u32) {
    let a = resample(audio12, 12_000, 8_000);
    let opts = CellsOptions::p0_window();
    let (cands, cells) = coarse_sync_gated_cells(
        &mut SliceSource(&a),
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, 30),
        1,
    )
    .expect("8 kHz");
    let tables = CellTables::new();
    let mut cs: Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables)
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
    let _ = w.take_bp_stats();
    w.decode_partner(&cells, opts.depth(), 0.25, &mut known);
    let calls = w.take_bp_stats().calls;
    (
        known
            .iter()
            .filter_map(|f| unpack77(f.res.message77()))
            .collect(),
        calls,
    )
}

/// **Fails if** the partner pass is dear again, or loses the weak replies it exists for (#792, `docs/notes/ACTIVATION_AP_DESIGN.md` section 6). With four candidates the pass on the CoreS3's
/// `/P` slot of `qso3_busy` took 37-46 BP calls (1.2 s on a core of the board, which then ended the slot's window path 0.45 s late); with one it takes 1. The weak replies (36 cases: three
/// places, three DTs, four levels, `/P`) decoded 18 with the context and 9 without, with four candidates and with one alike.
#[test]
fn the_partner_pass_is_cheap_and_still_finds_the_weak_reply_in_a_busy_slot() {
    let my = "K1JT/P";
    let text = format!("{my} W9ABC -10");
    for dt in [-0.03f32, -0.34] {
        let ctx = ApContext::new(my, "W9ABC", ApStage::Rogers, 1100.0, dt);
        let (m, calls) = window_and_partner(&busy_with(&text, 1100.0, 0.0, 120), ctx);
        assert!(
            m.iter().any(|s| s.contains("W9ABC")),
            "dt {dt}: not decoded"
        );
        assert!(
            fft_shim::factory_calls() > 0,
            "built with fft-rustfft: this ran the host driver (run `-p embedded-host-hosttest` alone)"
        );
        assert!(
            calls <= 19,
            "dt {dt}: the partner pass took {calls} BP calls"
        );
    }
    let (mut with, mut without) = (0, 0);
    for amp in [5i16, 7, 9, 12] {
        for dt in [-0.2f32, 0.0, 0.2] {
            for f in [1100.0f32, 1290.0, 1750.0] {
                let audio = busy_with(&text, f, dt, amp);
                let ctx = ApContext::new(my, "W9ABC", ApStage::Rogers, f, dt);
                with += u32::from(
                    window_and_partner(&audio, ctx)
                        .0
                        .iter()
                        .any(|s| s.contains("W9ABC")),
                );
                without += u32::from(
                    window_and_partner(&audio, None)
                        .0
                        .iter()
                        .any(|s| s.contains("W9ABC")),
                );
            }
        }
    }
    println!("busy slot, 36 weak {my} replies: with the context {with}, without {without}");
    assert!(with >= 16, "with the context {with} of 36");
    assert!(without <= 12, "without {without} of 36");
}

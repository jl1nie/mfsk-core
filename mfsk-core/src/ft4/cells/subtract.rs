// SPDX-License-Identifier: GPL-3.0-only
//! A decoded FT4 signal subtracted from the audio without a sine or cosine a sample: the cells flow's second pass
//! (`FT4_CELLS_DESIGN.md` section 15). The same fit as `ft4::subtract::subtract_signal` (`engine::dsp::subtract::subtract_tones`: the
//! frame's GFSK reference, one constant complex amplitude by least squares over the frame, subtracted), the reference made differently:
//! that one fills two 60 480-sample tables with `cos` and `sin` of the phase (a libm call each, ~121 k a station); this one turns a
//! phasor by the carrier's step and the GFSK deviation's (at most 0.033 rad a sample, so a short series), renormalised every
//! symbol, twice (the fit, then the subtraction), and holds no table but the pulse. A divergence from WSJT-X's `subtractft4.f90` (which
//! low-pass filters a time-varying amplitude), as the reference it replaces already was.
//!
//! The f32 subtractions take the slot's rate from [`GfskPulse::at`] (12 or 8 kHz); the fixed-point one is 12 kHz only. The MCU presets run
//! no subtraction (FT4 section 17); `mfsk-serve` runs [`subtract_symbols_linear_refined`] (section 23, 24).

use crate::engine::trig;
use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use crate::engine::frame::DecodeResult;
use crate::ft4::Ft4;

use super::{Ft4Rate, NSPS, SAMPLE_RATE_HZ};

/// What the subtraction keeps between calls: FT4's GFSK frequency pulse (BT 1.0) over three symbols (`engine::dsp::gfsk`'s), the
/// frame ramp's first symbol, and one symbol's deviation (the inner loop's input). Made once; `&mut` because of the last.
pub struct GfskPulse {
    /// The slot's sample rate, and a symbol's samples at it
    rate: Ft4Rate,
    nsps: usize,
    pulse: Vec<f32>,
    /// `(1 - cos(pi i / 576)) / 2`: the lead symbol's ramp; the tail's is `1 - ramp`.
    ramp: Vec<f32>,
    dev: Vec<f32>,
}

impl Default for GfskPulse {
    fn default() -> Self {
        Self::new()
    }
}

impl GfskPulse {
    /// For 12 kHz audio.
    pub fn new() -> Self {
        Self::at(Ft4Rate::Hz12000)
    }

    /// For audio at `rate` (a decode's `dt_sec` is read at it, and the pulse is made at it).
    pub fn at(rate: Ft4Rate) -> Self {
        let nsps = rate.nsps();
        Self {
            rate,
            nsps,
            pulse: crate::engine::dsp::gfsk::pulse_table(1.0, nsps),
            ramp: (0..nsps)
                .map(|i| (1.0 - trig::cosf(core::f32::consts::PI * i as f32 / nsps as f32)) / 2.0)
                .collect(),
            dev: alloc::vec![0.0; nsps],
        }
    }
}

/// Subtract the decode `r` from `audio` (sample 0 = the slot's start) in place: [`subtract_signal`](crate::ft4::subtract::subtract_signal)'s fit with the
/// reference of this module (one complex amplitude for the whole frame).
pub fn subtract_cheap(audio: &mut [i16], r: &DecodeResult, pulse: &mut GfskPulse) {
    subtract_cheap_blocks(audio, r, pulse, usize::MAX);
}

/// [`subtract_cheap`] with one complex amplitude every `block_syms` symbols of the frame (`usize::MAX`: one for the frame). A frame-long
/// constant amplitude subtracts nothing once the carrier is 0.5 Hz off (the phase turns 2.5 times over the 5 s frame, measured on the
/// WSJT-X sample: -0.0 dB at the station's own tones for 10 of its 12 decodes); `subtractft4.f90` low-pass filters a time-varying
/// amplitude for this (an FFT, `subtract_signal_lpf`); a piecewise-constant one is the FFT-free version.
pub fn subtract_cheap_blocks(
    audio: &mut [i16],
    r: &DecodeResult,
    pulse: &mut GfskPulse,
    block_syms: usize,
) {
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    // `FT4_SUBTRACT.frame_start`: the tones from 0.5 s + DT, the lead symbol before them
    let start = ((0.5 + r.dt_sec) * pulse.rate.hz() as f32).round() as i64 - pulse.nsps as i64;
    let nfs = tones.len() + 2;
    let bs = block_syms.clamp(1, nfs);
    let mut acc = alloc::vec![[0.0f32; 4]; nfs.div_ceil(bs)];
    reference_pass::<ACCUMULATE>(audio, &tones, r.freq_hz, pulse, start, bs, false, &mut acc);
    for a in acc.iter_mut() {
        let ra = if a[2] > f32::EPSILON {
            a[0] / a[2]
        } else {
            0.0
        };
        let rb = if a[3] > f32::EPSILON {
            a[1] / a[3]
        } else {
            0.0
        };
        *a = [ra, rb, 0.0, 0.0];
    }
    reference_pass::<SUBTRACT>(audio, &tones, r.freq_hz, pulse, start, bs, false, &mut acc);
}

/// One complex amplitude a symbol of the frame (the fit of [`subtract_cheap_blocks`] with `block_syms` 1), and the subtraction's
/// amplitude **linear between the symbols' centres** instead of held for each: the channel's fading (CCIR, 0.1-1 Hz of Doppler
/// spread) moves the amplitude within a symbol, and a carrier a fraction of a hertz off turns the phase by ~10 degrees in one; the
/// held value leaves that as a sawtooth residual. Measured on one station a slot at +50 dB (`ft4_faded_subtract_depth`, 20 slots a class,
/// the decoder's own carrier and DT): the residual of the frame's power, mean of the dB, held per symbol -30.7 / -28.7 / -27.3 / -23.0 on
/// AWGN / good / moderate / poor, linear -34.6 / -32.3 / -30.5 / -25.8; blocks of four symbols (the board's) -20.2 / -17.5 / -15.8 /
/// -11.5; `subtract_signal_lpf` -26.8 / -26.0 / -25.5 / -22.6. On the crowd (`FT4_CELLS_DESIGN.md` section 23) it recovers what the
/// low-pass filter does and 44-51 stations of 552 more than the blocks of four.
pub fn subtract_symbols_linear(audio: &mut [i16], r: &DecodeResult, pulse: &mut GfskPulse) {
    subtract_symbols_linear_at(audio, r, pulse, 0);
}

/// [`subtract_symbols_linear`] with the frame's start refined first when the decode is at least `min_snr_db` (its `snr_db`): the
/// decoder's DT is 0.5-1.5 ms off, and a station's transitions subtracted that far from their place leave a residual the amplitude a
/// symbol cannot take; that residual is above the noise in the station's own band only when the station is loud, which is where a weak one
/// under it is lost. The fitted power (the sum over the symbols of `|x . w|^2 / |w|^2`) is taken at the decoder's start and 0.5 ms either
/// side, the parabola's vertex through the three (within 1 ms) at one more, and the best of the four is subtracted: four more fit passes
/// for such a station, none for the others. Measured (`ft4_faded_crowd_sic` on `gen_ft4_faded_mult_wavs.py --pairs 4`: four pairs a slot of a
/// station at +10..+25 dB and one at -18..-8 dB 5-50 Hz from it, 30 slots, 552 messages, two passes), at +10 dB: 417 -> 430 (12 kHz) and
/// 394 -> 404 (8 kHz) on AWGN, 361 -> 368 and 331 -> 335 faded, of the 101 weak stations under a loud one 39 -> 49 / 37 -> 44 / 19 -> 25 /
/// 19 -> 24, no extra decode; a search of every sample of +-1 ms (25 fits) finds the same, and the generator's own carrier and DT no more (414, 45 at
/// 12 kHz on AWGN); `FT4_CELLS_DESIGN.md` section 24.
pub fn subtract_symbols_linear_refined(
    audio: &mut [i16],
    r: &DecodeResult,
    pulse: &mut GfskPulse,
    min_snr_db: f32,
) {
    if r.snr_db < min_snr_db {
        subtract_symbols_linear_at(audio, r, pulse, 0);
        return;
    }
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    let start = ((0.5 + r.dt_sec) * pulse.rate.hz() as f32).round() as i64 - pulse.nsps as i64;
    let nfs = tones.len() + 2;
    let mut acc = alloc::vec![[0.0f32; 4]; nfs];
    // 0.5 ms at the slot's rate (1 ms the furthest the vertex goes)
    let h = i64::from(pulse.rate.hz() / 2000);
    let mut power = |d: i64, acc: &mut [[f32; 4]]| -> f32 {
        acc.fill([0.0; 4]);
        reference_pass::<ACCUMULATE>(audio, &tones, r.freq_hz, pulse, start + d, 1, false, acc);
        acc.iter()
            .map(|a| {
                let p = if a[2] > f32::EPSILON {
                    a[0] * a[0] / a[2]
                } else {
                    0.0
                };
                let q = if a[3] > f32::EPSILON {
                    a[1] * a[1] / a[3]
                } else {
                    0.0
                };
                p + q
            })
            .sum()
    };
    let (em, e0, ep) = (power(-h, &mut acc), power(0, &mut acc), power(h, &mut acc));
    let curv = em - 2.0 * e0 + ep;
    let mut best = [(-h, em), (0, e0), (h, ep)]
        .into_iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, e0));
    if curv < 0.0 {
        let v = (0.5 * (em - ep) / curv * h as f32).round() as i64;
        let v = v.clamp(-2 * h, 2 * h);
        if v != -h && v != 0 && v != h {
            let ev = power(v, &mut acc);
            if ev > best.1 {
                best = (v, ev);
            }
        }
    }
    drop(power);
    subtract_symbols_linear_at(audio, r, pulse, best.0);
}

fn subtract_symbols_linear_at(
    audio: &mut [i16],
    r: &DecodeResult,
    pulse: &mut GfskPulse,
    shift: i64,
) {
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    let start =
        ((0.5 + r.dt_sec) * pulse.rate.hz() as f32).round() as i64 - pulse.nsps as i64 + shift;
    let nfs = tones.len() + 2;
    let mut acc = alloc::vec![[0.0f32; 4]; nfs];
    reference_pass::<ACCUMULATE>(audio, &tones, r.freq_hz, pulse, start, 1, false, &mut acc);
    for a in acc.iter_mut() {
        let ra = if a[2] > f32::EPSILON {
            a[0] / a[2]
        } else {
            0.0
        };
        let rb = if a[3] > f32::EPSILON {
            a[1] / a[3]
        } else {
            0.0
        };
        *a = [ra, rb, 0.0, 0.0];
    }
    reference_pass::<SUBTRACT>(audio, &tones, r.freq_hz, pulse, start, 1, true, &mut acc);
}

const GENERATE: u8 = 0;
const ACCUMULATE: u8 = 1;
const SUBTRACT: u8 = 2;

/// The time of one pass of [`subtract_cheap_blocks`] by stage, for a board's profile: `stage` 0 makes the reference only, 1 also
/// accumulates the fit's sums over the audio, 2 subtracts (from `audio`, with the amplitudes left from stage 1's sums: a measurement,
/// not a subtraction). Returns `acc`'s first sum, so the work cannot be optimised away.
#[doc(hidden)]
pub fn subtract_stage(
    audio: &mut [i16],
    r: &DecodeResult,
    pulse: &mut GfskPulse,
    stage: u8,
) -> f32 {
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    let start = ((0.5 + r.dt_sec) * pulse.rate.hz() as f32).round() as i64 - pulse.nsps as i64;
    let mut acc = alloc::vec![[0.0f32; 4]; (tones.len() + 2).div_ceil(4)];
    match stage {
        0 => reference_pass::<GENERATE>(audio, &tones, r.freq_hz, pulse, start, 4, false, &mut acc),
        1 => {
            reference_pass::<ACCUMULATE>(audio, &tones, r.freq_hz, pulse, start, 4, false, &mut acc)
        }
        _ => reference_pass::<SUBTRACT>(audio, &tones, r.freq_hz, pulse, start, 4, false, &mut acc),
    }
    acc[0][0]
}

/// The phasor's state through a symbol, and the symbol's sums.
struct Run {
    zr: f32,
    zi: f32,
    s: [f32; 4],
}

/// One frame symbol's samples `i` of `from..to` (of `0..dev.len()`): `w = z x g_i` (`g` the ramp, or 1 without one), then `z <- z x c x m(dev_i)`.
/// `seg` holds the audio of samples `lo..lo + seg.len()` (the others are outside the slot: the phasor only turns). `MODE`:
/// [`GENERATE`] sums `w` only (a profile), [`ACCUMULATE`] the fit's four sums, [`SUBTRACT`] takes `a w.re + b w.im` off the audio, with
/// `ab = [a, b, da, db]` the amplitude at sample `from` and its step a sample (`da = db = 0`: held).
///
/// The loop is what the CoreS3 build (`opt-level = 3`) spends a station's 42 ms in (ESP32-S3, 2026-11-29: 96 instructions and 163 cycles a
/// sample in the first version, with the constants reloaded every sample (`l32r` + `wfr`, 14 instructions) and floats spilled to the
/// stack (12)): the deviation is read from a table the caller filled, the ramp is a table and only in the lead and tail symbols, the
/// sample range is checked outside, and the series is second order in the cosine (its error is the phasor's length, which the
/// per-symbol renormalisation removes) and third in the sine.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn run_symbol<const MODE: u8, const RAMP: u8>(
    st: &mut Run,
    dev: &[f32],
    ramp: &[f32],
    c: (f32, f32),
    seg: &mut [i16],
    lo: usize,
    ab: [f32; 4],
    from: usize,
    to: usize,
) {
    let (cr, ci) = c;
    let [mut a, mut b, da, db] = ab;
    let (mut zr, mut zi) = (st.zr, st.zi);
    let [mut s0, mut s1, mut s2, mut s3] = st.s;
    let hi = lo + seg.len();
    for i in from..to {
        let d = dev[i];
        let g = match RAMP {
            0 => 1.0,
            1 => ramp[i],
            _ => 1.0 - ramp[i],
        };
        if MODE == GENERATE {
            s0 += zr * g + zi;
        } else if i >= lo && i < hi {
            let (wr, wi) = if RAMP == 0 {
                (zr, zi)
            } else {
                (zr * g, zi * g)
            };
            let x = &mut seg[i - lo];
            let xf = f32::from(*x);
            if MODE == SUBTRACT {
                let v = xf - (a * wr + b * wi);
                *x = v.clamp(-32_768.0, 32_767.0) as i16;
            } else {
                s0 += xf * wr;
                s1 += xf * wi;
                s2 += wr * wr;
                s3 += wi * wi;
            }
        }
        if MODE == SUBTRACT {
            a += da;
            b += db;
        }
        // m = exp(j d): cos to second order, sin to third
        let d2 = d * d;
        let mr = 1.0 - 0.5 * d2;
        let mi = d - d * d2 * (1.0 / 6.0);
        let (ur, ui) = (zr * cr - zi * ci, zr * ci + zi * cr);
        zr = ur * mr - ui * mi;
        zi = ur * mi + ui * mr;
    }
    st.zr = zr;
    st.zi = zi;
    st.s = [s0, s1, s2, s3];
}

/// One pass over the frame's reference `w_k = exp(j phi_k) x ramp_k` (lead and tail symbols included), frame sample `k` at audio
/// sample `start + k`: [`ACCUMULATE`] sums each `bs`-symbol block's least-squares terms into `acc` (`[sum x w.re, sum x w.im, sum
/// w.re^2, sum w.im^2]`), [`SUBTRACT`] takes `acc[block][0] w.re + acc[block][1] w.im` off the audio (`lin`, with one symbol a block:
/// the amplitude linear between the symbols' centres instead of held).
#[allow(clippy::too_many_arguments)]
fn reference_pass<const MODE: u8>(
    audio: &mut [i16],
    tones: &[u8],
    f_hz: f32,
    tab: &mut GfskPulse,
    start: i64,
    bs: usize,
    lin: bool,
    acc: &mut [[f32; 4]],
) {
    let nsym = tones.len();
    let nfs = nsym + 2;
    let nsps = tab.nsps;
    let w0 = core::f32::consts::TAU * f_hz / tab.rate.hz() as f32;
    let c = (trig::cosf(w0), trig::sinf(w0));
    let peak = core::f32::consts::TAU / nsps as f32;
    let tone = |j: isize| -> f32 {
        if j >= 0 && (j as usize) < nsym {
            f32::from(tones[j as usize]) * peak
        } else {
            0.0
        }
    };
    let len = audio.len() as i64;
    let mut st = Run {
        zr: 1.0,
        zi: 0.0,
        s: [0.0; 4],
    };
    for sym in 0..nfs {
        // frame symbol `sym` is tones' `sym`'s first third, `sym - 1`'s second, `sym - 2`'s last
        let (t0, t1, t2) = (
            tone(sym as isize),
            tone(sym as isize - 1),
            tone(sym as isize - 2),
        );
        {
            let (p0, rest) = tab.pulse[..3 * nsps].split_at(nsps);
            let (p1, p2) = rest.split_at(nsps);
            for (((d, &a0), &a1), &a2) in tab
                .dev
                .iter_mut()
                .zip(p0.iter())
                .zip(p1.iter())
                .zip(p2.iter())
            {
                *d = a0 * t0 + a1 * t1 + a2 * t2;
            }
        }
        let base = start + (sym * nsps) as i64;
        let lo = (-base).clamp(0, nsps as i64) as usize;
        let hi = (len - base).clamp(0, nsps as i64) as usize;
        let seg: &mut [i16] = if hi > lo {
            // `base + lo` is the first audio sample in the slot (`lo` skips those before it when `base < 0`)
            let at = (base + lo as i64) as usize;
            &mut audio[at..at + (hi - lo)]
        } else {
            &mut []
        };
        let (a, b) = (acc[sym / bs][0], acc[sym / bs][1]);
        st.s = [0.0; 4];
        let (dev, ramp) = (&tab.dev[..], &tab.ramp[..]);
        // the amplitude over the symbol's two halves: held, or the line from the previous symbol's centre through this one's to the
        // next's (a missing neighbour is the symbol itself); sample `i` is `i + 1/2` into the symbol
        let n = nsps as f32;
        let halves: [([f32; 4], usize, usize); 2] = if lin {
            let (pa, pb) = (acc[sym.saturating_sub(1)][0], acc[sym.saturating_sub(1)][1]);
            let (na, nb) = (
                acc[(sym + 1).min(nfs - 1)][0],
                acc[(sym + 1).min(nfs - 1)][1],
            );
            let (s1a, s1b) = ((a - pa) / n, (b - pb) / n);
            let (s2a, s2b) = ((na - a) / n, (nb - b) / n);
            let h = nsps / 2;
            let first = 0.5 + h as f32;
            [
                ([pa + s1a * first, pb + s1b * first, s1a, s1b], 0, h),
                ([a + s2a * 0.5, b + s2b * 0.5, s2a, s2b], h, nsps),
            ]
        } else {
            [([a, b, 0.0, 0.0], 0, nsps), ([0.0; 4], nsps, nsps)]
        };
        for (ab, from, to) in halves {
            if sym == 0 {
                run_symbol::<MODE, 1>(&mut st, dev, ramp, c, seg, lo, ab, from, to);
            } else if sym == nfs - 1 {
                run_symbol::<MODE, 2>(&mut st, dev, ramp, c, seg, lo, ab, from, to);
            } else {
                run_symbol::<MODE, 0>(&mut st, dev, ramp, c, seg, lo, ab, from, to);
            }
        }
        if MODE != SUBTRACT {
            let blk = &mut acc[sym / bs];
            for (b, s) in blk.iter_mut().zip(st.s) {
                *b += s;
            }
        }
        let n = (st.zr * st.zr + st.zi * st.zi).sqrt();
        st.zr /= n;
        st.zi /= n;
    }
}

/// Entries in [`FixedTables`]'s sine table (a phase in `u32` turns indexes it by its top 12 bits: 0.0015 rad a step, a residual floor
/// near -56 dB).
const SIN_BITS: u32 = 12;
const SIN_LEN: usize = 1 << SIN_BITS;

/// The fixed-point subtraction's tables ([`subtract_fixed_blocks`]): a Q15 sine over one turn, the GFSK pulse in `u32` turns a
/// sample per unit tone (`p / 576 x 2^32`), the lead symbol's ramp in Q15, and one symbol's deviation in turns. Made once.
pub struct FixedTables {
    // fixed-length arrays, so the inner loop's indexing needs no bounds check (with `Vec`s each lookup carried one, 2026-11-29)
    sin: alloc::boxed::Box<[i16; SIN_LEN]>,
    /// The pulse's three symbol thirds, each its own allocation: as three slices of one table, the Xtensa LLVM folded the third's
    /// address into the first's plus 4 608 and could not select that immediate (`Cannot select: Constant<-4608>`, 2026-11-29).
    pulse_turns: [alloc::boxed::Box<[u32; NSPS]>; 3],
    ramp: alloc::boxed::Box<[i16; NSPS]>,
    dev: alloc::boxed::Box<[u32; NSPS]>,
    /// One symbol's reference written out, for the profile of [`subtract_fixed_stage`]'s stages 3 and 4 (the scalar half of a SIMD
    /// shape that was measured and dropped, `FT4_CELLS_DESIGN.md` section 15).
    wr: alloc::boxed::Box<[i16; NSPS]>,
    wi: alloc::boxed::Box<[i16; NSPS]>,
}

fn boxed_array<T: Copy, const N: usize>(v: Vec<T>) -> alloc::boxed::Box<[T; N]> {
    v.into_boxed_slice()
        .try_into()
        .unwrap_or_else(|_| unreachable!("the length is N"))
}

impl Default for FixedTables {
    fn default() -> Self {
        Self::new()
    }
}

impl FixedTables {
    pub fn new() -> Self {
        let pulse = crate::engine::dsp::gfsk::pulse_table(1.0, NSPS);
        Self {
            sin: boxed_array(
                (0..SIN_LEN)
                    .map(|i| {
                        ((core::f64::consts::TAU * i as f64 / SIN_LEN as f64).sin() * 32_767.0)
                            .round() as i16
                    })
                    .collect(),
            ),
            pulse_turns: core::array::from_fn(|t| {
                boxed_array(
                    pulse[t * NSPS..(t + 1) * NSPS]
                        .iter()
                        .map(|&p| (f64::from(p) / NSPS as f64 * 4_294_967_296.0).round() as u32)
                        .collect(),
                )
            }),
            ramp: boxed_array(
                (0..NSPS)
                    .map(|i| {
                        ((1.0 - (core::f64::consts::PI * i as f64 / NSPS as f64).cos()) / 2.0
                            * 32_767.0)
                            .round() as i16
                    })
                    .collect(),
            ),
            dev: boxed_array(alloc::vec![0; NSPS]),
            wr: boxed_array(alloc::vec![0; NSPS]),
            wi: boxed_array(alloc::vec![0; NSPS]),
        }
    }
}

/// [`subtract_cheap_blocks`] in fixed point: the phase a `u32` turn count advanced by the carrier's step and the deviation's (an
/// integer add, where the float version's phasor recurrence is a chain of dependent multiplies: 141 cycles a sample on the CoreS3,
/// 2026-11-29), the reference a Q15 sine-table lookup, the fit's sums `i16 x Q15` products in `i64` a symbol, the amplitudes from
/// those in float once a block, the subtraction in integers.
pub fn subtract_fixed_blocks(
    audio: &mut [i16],
    r: &DecodeResult,
    tab: &mut FixedTables,
    block_syms: usize,
) {
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    let start = ((0.5 + r.dt_sec) * SAMPLE_RATE_HZ as f32).round() as i64 - NSPS as i64;
    let nfs = tones.len() + 2;
    let bs = block_syms.clamp(1, nfs);
    let mut acc = alloc::vec![[0i64; 4]; nfs.div_ceil(bs)];
    let w0 = (f64::from(r.freq_hz) / SAMPLE_RATE_HZ as f64 * 4_294_967_296.0).round() as i64 as u32;
    fixed_pass::<ACCUMULATE>(audio, &tones, w0, tab, start, bs, &mut acc, &[]);
    // each block's amplitudes `A = sum x w / sum w^2` (w in Q15 units), as `(A x 2^S, B x 2^S, S)` with `S` the most that keeps
    // `|A 2^S|, |B 2^S| < 2^15` (the product with a Q15 sample then fits an `i32`)
    let amps: Vec<(i32, i32, u32)> = acc
        .iter()
        .map(|a| {
            let fa = if a[2] > 0 {
                a[0] as f64 / a[2] as f64
            } else {
                0.0
            };
            let fb = if a[3] > 0 {
                a[1] as f64 / a[3] as f64
            } else {
                0.0
            };
            let m = fa.abs().max(fb.abs());
            let mut sh = 0u32;
            while sh < 30 && m * f64::from(1u32 << (sh + 1)) < 32_767.0 {
                sh += 1;
            }
            (
                (fa * f64::from(1u32 << sh)).round() as i32,
                (fb * f64::from(1u32 << sh)).round() as i32,
                sh,
            )
        })
        .collect();
    fixed_pass::<SUBTRACT>(audio, &tones, w0, tab, start, bs, &mut acc, &amps);
}

/// [`subtract_fixed_blocks`]'s one pass by stage, for a board's profile (as [`subtract_stage`]).
#[doc(hidden)]
pub fn subtract_fixed_stage(
    audio: &mut [i16],
    r: &DecodeResult,
    tab: &mut FixedTables,
    stage: u8,
) -> i64 {
    let tones = crate::engine::tx::message_to_tones::<Ft4>(r.message77());
    let start = ((0.5 + r.dt_sec) * SAMPLE_RATE_HZ as f32).round() as i64 - NSPS as i64;
    let mut acc = alloc::vec![[0i64; 4]; (tones.len() + 2).div_ceil(4)];
    let amps = alloc::vec![(100i32, 100i32, 16u32); acc.len()];
    let w0 = (f64::from(r.freq_hz) / SAMPLE_RATE_HZ as f64 * 4_294_967_296.0).round() as i64 as u32;
    match stage {
        0 => fixed_pass::<GENERATE>(audio, &tones, w0, tab, start, 4, &mut acc, &amps),
        1 => fixed_pass::<ACCUMULATE>(audio, &tones, w0, tab, start, 4, &mut acc, &amps),
        2 => fixed_pass::<SUBTRACT>(audio, &tones, w0, tab, start, 4, &mut acc, &amps),
        _ => return fixed_write_ref(&tones, w0, tab, stage == 3),
    }
    acc[0][0]
}

/// The scalar half of the SIMD shape that was measured and dropped (`FT4_CELLS_DESIGN.md` section 15), timed alone: every frame symbol's reference written to the tables' buffers, `both` the fit's
/// `wr, wi` (two lookups a sample), else the subtraction's `R sin(phi + theta)` (one lookup and a multiply, `R`, `theta` fixed here).
fn fixed_write_ref(tones: &[u8], w0: u32, tab: &mut FixedTables, both: bool) -> i64 {
    const SHIFT: u32 = 32 - SIN_BITS;
    const QUARTER: u32 = 1 << (SIN_BITS - 2);
    const MASK: u32 = (SIN_LEN - 1) as u32;
    let nsym = tones.len();
    let tone = |j: isize| -> u32 {
        if j >= 0 && (j as usize) < nsym {
            u32::from(tones[j as usize])
        } else {
            0
        }
    };
    let (rr, theta) = (12_345i32, 0x2345_6789u32);
    let mut ph = 0u32;
    let mut sink = 0i64;
    for sym in 0..nsym + 2 {
        let (t0, t1, t2) = (
            tone(sym as isize),
            tone(sym as isize - 1),
            tone(sym as isize - 2),
        );
        {
            let [p0, p1, p2] = &tab.pulse_turns;
            for (((d, &a0), &a1), &a2) in tab
                .dev
                .iter_mut()
                .zip(p0.iter())
                .zip(p1.iter())
                .zip(p2.iter())
            {
                *d = a0
                    .wrapping_mul(t0)
                    .wrapping_add(a1.wrapping_mul(t1))
                    .wrapping_add(a2.wrapping_mul(t2));
            }
        }
        let (dev, sin) = (&*tab.dev, &*tab.sin);
        if both {
            let (wr, wi) = (&mut *tab.wr, &mut *tab.wi);
            for i in 0..NSPS {
                let k = ph >> SHIFT;
                wi[i] = sin[(k & MASK) as usize];
                wr[i] = sin[((k + QUARTER) & MASK) as usize];
                ph = ph.wrapping_add(w0).wrapping_add(dev[i]);
            }
        } else {
            let wr = &mut *tab.wr;
            for i in 0..NSPS {
                let k = (ph.wrapping_add(theta)) >> SHIFT;
                wr[i] = ((rr * i32::from(sin[(k & MASK) as usize])) >> 15) as i16;
                ph = ph.wrapping_add(w0).wrapping_add(dev[i]);
            }
        }
        sink += i64::from(tab.wr[NSPS - 1]);
    }
    sink
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn fixed_symbol<const MODE: u8, const RAMP: u8>(
    phase: &mut u32,
    w0: u32,
    dev: &[u32; NSPS],
    sin: &[i16; SIN_LEN],
    ramp: &[i16; NSPS],
    seg: &mut [i16],
    lo: usize,
    amp: (i32, i32, u32),
    sums: &mut [i64; 4],
) {
    const SHIFT: u32 = 32 - SIN_BITS;
    const QUARTER: u32 = 1 << (SIN_BITS - 2);
    const MASK: u32 = (SIN_LEN - 1) as u32;
    let (a, b, sh) = amp;
    let hi = lo + seg.len();
    let mut ph = *phase;
    // the sums in `i32` within the symbol, each product shifted by 9 (|x w| < 2^30, so 576 of them < 2^31; a product of a weak
    // station's sample is still thousands, the truncation's bias nothing), widened once a symbol: four `i64` sums held the loop at
    // 147 cycles a sample, their carries branched and the registers spilled (2026-11-29)
    let (mut s0, mut s1, mut s2, mut s3) = (0i32, 0i32, 0i32, 0i32);
    for (i, &d) in dev.iter().enumerate() {
        let k = ph >> SHIFT;
        let mut wi = i32::from(sin[(k & MASK) as usize]);
        let mut wr = i32::from(sin[((k + QUARTER) & MASK) as usize]);
        if RAMP != 0 {
            let g = if RAMP == 1 {
                i32::from(ramp[i])
            } else {
                32_767 - i32::from(ramp[i])
            };
            wr = (wr * g) >> 15;
            wi = (wi * g) >> 15;
        }
        if MODE == GENERATE {
            s0 += wr + wi;
        } else if i >= lo && i < hi {
            let x = &mut seg[i - lo];
            let xi = i32::from(*x);
            if MODE == SUBTRACT {
                let v = xi - ((a * wr + b * wi) >> sh);
                *x = v.clamp(-32_768, 32_767) as i16;
            } else {
                s0 += (xi * wr) >> 9;
                s1 += (xi * wi) >> 9;
                s2 += (wr * wr) >> 9;
                s3 += (wi * wi) >> 9;
            }
        }
        ph = ph.wrapping_add(w0).wrapping_add(d);
    }
    *phase = ph;
    *sums = [i64::from(s0), i64::from(s1), i64::from(s2), i64::from(s3)];
}

#[allow(clippy::too_many_arguments)]
fn fixed_pass<const MODE: u8>(
    audio: &mut [i16],
    tones: &[u8],
    w0: u32,
    tab: &mut FixedTables,
    start: i64,
    bs: usize,
    acc: &mut [[i64; 4]],
    amps: &[(i32, i32, u32)],
) {
    let nsym = tones.len();
    let nfs = nsym + 2;
    let tone = |j: isize| -> u32 {
        if j >= 0 && (j as usize) < nsym {
            u32::from(tones[j as usize])
        } else {
            0
        }
    };
    let len = audio.len() as i64;
    let mut phase = 0u32;
    for sym in 0..nfs {
        let (t0, t1, t2) = (
            tone(sym as isize),
            tone(sym as isize - 1),
            tone(sym as isize - 2),
        );
        {
            let [p0, p1, p2] = &tab.pulse_turns;
            for (((d, &a0), &a1), &a2) in tab
                .dev
                .iter_mut()
                .zip(p0.iter())
                .zip(p1.iter())
                .zip(p2.iter())
            {
                *d = a0
                    .wrapping_mul(t0)
                    .wrapping_add(a1.wrapping_mul(t1))
                    .wrapping_add(a2.wrapping_mul(t2));
            }
        }
        let base = start + (sym * NSPS) as i64;
        let lo = (-base).clamp(0, NSPS as i64) as usize;
        let hi = (len - base).clamp(0, NSPS as i64) as usize;
        let seg: &mut [i16] = if hi > lo {
            let at = (base + lo as i64) as usize;
            &mut audio[at..at + (hi - lo)]
        } else {
            &mut []
        };
        let amp = amps.get(sym / bs).copied().unwrap_or((0, 0, 0));
        let mut sums = [0i64; 4];
        let (dev, sin, ramp) = (&*tab.dev, &*tab.sin, &*tab.ramp);
        if sym == 0 {
            fixed_symbol::<MODE, 1>(&mut phase, w0, dev, sin, ramp, seg, lo, amp, &mut sums);
        } else if sym == nfs - 1 {
            fixed_symbol::<MODE, 2>(&mut phase, w0, dev, sin, ramp, seg, lo, amp, &mut sums);
        } else {
            fixed_symbol::<MODE, 0>(&mut phase, w0, dev, sin, ramp, seg, lo, amp, &mut sums);
        }
        if MODE != SUBTRACT {
            for (b, s) in acc[sym / bs].iter_mut().zip(sums) {
                *b += s;
            }
        }
    }
}

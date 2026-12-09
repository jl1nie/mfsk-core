//! `wspr::demod::fading_bit_metrics` against WSJT-X's own `wspr_fading_soft_metrics` (lib/wsprd/wspr_noncoherent.c, v3.3.0-beta11, the fifth demodulation trial of
//! `b7cf7fdf7` / `184381a6f`; #767 class A): the same 162 soft symbols on every record, and the tones they are made from (`tone_amplitudes_into` against
//! `wspr_noncoherent_prepare_tones`) to the rounding of a 256-term single-precision sum.
//!
//! The records (`tests/fixtures/wspr_fading/in.bin`, written by [`write_inputs`], `-- --ignored`) are 375 Hz baseband I/Q as **integers** (`i16`: no FFT's last bit decides
//! the input on another machine), 42 240 samples each: noise only, a clean signal, signals at two low levels, a faded one, one with drift at another lag, and **all zeros** (the degenerate branch
//! of the C: no tone power, `noise` is 0, every symbol 128). The outputs (`out.bin`) are the C's, from `scripts/wsprd/build_fading_oracle.sh` (beta11, built from `git archive`) and
//! `wspr_fading_oracle in.bin out.bin`. **Fails if** the kernel, the window placement, the Gray-order update, the `exp` / `ln` combination, the noise estimate or the
//! scaling differs from the C's.

use mfsk_core::fec::conv::fano::wsprd_quantised_symbols;
use mfsk_core::wspr::WSPR_SYNC_VECTOR;
use mfsk_core::wspr::demod::{IsQs, fading_bit_metrics, tone_amplitudes};

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/wspr_fading");
const SAMPLES: usize = 42_240;
const SYMFAC: i32 = 50;

/// One record: (baseband frequency Hz the tones are made at, start sample, drift Hz, signal amplitude over the noise sigma, fading depth, data seed, frequency error Hz: the
/// signal sits this far from the frequency the tones are made at, further error Hz from the middle of the frame on: a step, so that the three segments disagree).
type Record = (f32, i32, f32, f64, f64, u64, f64, f64);
const RECORDS: [Record; 10] = [
    (12.3, 300, 0.0, 0.0, 0.0, 1, 0.0, 0.0),
    (-20.7, 256, 0.0, 2.0, 0.0, 2, 0.0, 0.0),
    (31.1, 311, 0.2, 0.40, 0.0, 3, 0.0, 0.0),
    (4.4, 280, -0.3, 0.30, 0.0, 4, 0.0, 0.0),
    (-48.0, 290, 0.5, 0.55, 0.7, 5, 0.0, 0.0),
    // all zeros: `amp < 0`
    (0.0, 300, 0.0, -1.0, 0.0, 6, 0.0, 0.0),
    // beta13's `refine_fading_phase`: a residual frequency error, either sign; a faded frame with one; a step of it mid-frame (the segments disagree)
    (8.0, 280, 0.0, 1.0, 0.0, 7, 0.10, 0.0),
    (-15.0, 300, 0.0, 0.8, 0.0, 8, -0.12, 0.0),
    (-30.0, 290, 0.0, 0.7, 0.7, 9, 0.08, 0.0),
    (22.0, 290, 0.0, 0.9, 0.0, 10, 0.05, 0.14),
];

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn unit(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.unit(), self.unit());
        (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
    }
}

/// The baseband of one record: a WSPR-shaped frame (the sync vector, random data bits) at `freq` Hz from `lag`, drifting by `drift` Hz over the frame, on complex
/// Gaussian noise of sigma 1500, the signal possibly multiplied by a slowly varying complex gain (`fading` deep).
// `6.28` is what the committed `in.bin` was made with: the generator keeps it, so that running it again gives the same file
#[allow(clippy::approx_constant)]
fn baseband(record: Record) -> (Vec<i16>, Vec<i16>) {
    let (freq, lag, drift, amp, fading, seed, error, step) = record;
    if amp < 0.0 {
        return (vec![0; SAMPLES], vec![0; SAMPLES]);
    }
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let sigma = 1500.0;
    let df = 375.0 / 256.0;
    let (mut re, mut im) = (vec![0f64; SAMPLES], vec![0f64; SAMPLES]);
    for i in 0..SAMPLES {
        re[i] = sigma * rng.gauss();
        im[i] = sigma * rng.gauss();
    }
    if amp > 0.0 {
        let mut phase = 0f64;
        let (p1, p2) = (rng.unit() * 6.28, rng.unit() * 6.28);
        for (sym, &sync) in WSPR_SYNC_VECTOR.iter().enumerate() {
            let tone = sync as usize + 2 * (rng.next() & 1) as usize;
            let f = f64::from(freq)
                + error
                + if sym >= 81 { step } else { 0.0 }
                + f64::from(drift) / 2.0 * (sym as f64 - 81.0) / 81.0
                + (tone as f64 - 1.5) * df;
            for k in 0..256 {
                let n = lag as usize + sym * 256 + k;
                if n >= SAMPLES {
                    break;
                }
                let t = n as f64 / 375.0;
                // a slow complex gain: amplitude 1 +- fading, phase wandering
                let g = 1.0 + fading * (2.0 * std::f64::consts::PI * 0.09 * t + p1).cos();
                let gp = fading * 1.2 * (2.0 * std::f64::consts::PI * 0.06 * t + p2).sin();
                let (c, s) = (phase + gp).sin_cos();
                re[n] += amp * sigma * g * s;
                im[n] += amp * sigma * g * c;
                phase += 2.0 * std::f64::consts::PI * f / 375.0;
            }
        }
    }
    let q = |v: &[f64]| {
        v.iter()
            .map(|x| x.round().clamp(-32768.0, 32767.0) as i16)
            .collect::<Vec<_>>()
    };
    (q(&re), q(&im))
}

/// Writes `tests/fixtures/wspr_fading/in.bin` (the format of `scripts/wsprd/wspr_fading_oracle.c`).
#[test]
#[ignore = "writes the fixture's input: run by hand, then run wspr_fading_oracle on it (module docs)"]
fn write_inputs() {
    let mut out = Vec::new();
    out.extend_from_slice(&(RECORDS.len() as i32).to_le_bytes());
    for &record in &RECORDS {
        let (freq, lag, drift, ..) = record;
        let (re, im) = baseband(record);
        out.extend_from_slice(&(SAMPLES as i32).to_le_bytes());
        out.extend_from_slice(&freq.to_le_bytes());
        out.extend_from_slice(&lag.to_le_bytes());
        out.extend_from_slice(&drift.to_le_bytes());
        out.extend_from_slice(&SYMFAC.to_le_bytes());
        out.extend_from_slice(&WSPR_SYNC_VECTOR);
        for v in re.iter().chain(im.iter()) {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    let dir = std::env::var("WSPR_FADING_OUT").unwrap_or_else(|_| DIR.into());
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(format!("{dir}/in.bin"), out).unwrap();
}

#[test]
fn fading_soft_symbols_match_upstream() {
    let d = std::fs::read(format!("{DIR}/in.bin")).unwrap();
    let o = std::fs::read(format!("{DIR}/out.bin")).unwrap();
    let count = i32::from_le_bytes(d[0..4].try_into().unwrap()) as usize;
    assert_eq!(count, RECORDS.len());
    let tone_bytes = 4 * 4 * 162 * 4;
    // the tones, the 162 soft symbols, and tone 0's phasors after the refinement
    let ro = tone_bytes + 162 + 2 * 162 * 4;
    assert_eq!(o.len(), count * ro);
    let mut at = 4usize;
    let mut not_degenerate = 0;
    let mut refinements = 0;
    for r in 0..count {
        let n = i32::from_le_bytes(d[at..at + 4].try_into().unwrap()) as usize;
        let freq = f32::from_le_bytes(d[at + 4..at + 8].try_into().unwrap());
        let lag = i32::from_le_bytes(d[at + 8..at + 12].try_into().unwrap());
        let drift = f32::from_le_bytes(d[at + 12..at + 16].try_into().unwrap());
        let scale = i32::from_le_bytes(d[at + 16..at + 20].try_into().unwrap());
        assert_eq!(scale, SYMFAC);
        assert_eq!(
            &d[at + 20..at + 20 + 162],
            &WSPR_SYNC_VECTOR[..],
            "the sync vector of the record"
        );
        at += 20 + 162;
        let take = |from: usize| -> Vec<f32> {
            d[from..from + 2 * n]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| f32::from(i16::from_le_bytes(*c)))
                .collect()
        };
        let (re, im) = (take(at), take(at + 2 * n));
        at += 4 * n;

        let mine = tone_amplitudes(&re, &im, freq, lag, drift);
        let q = &o[r * ro..(r + 1) * ro];
        // the C's tones, as the oracle wrote them
        let read = |k: usize| -> [[f32; 162]; 4] {
            let mut t = [[0f32; 162]; 4];
            for (tone, row) in t.iter_mut().enumerate() {
                for (s, v) in row.iter_mut().enumerate() {
                    let off = (k * 4 * 162 + tone * 162 + s) * 4;
                    *v = f32::from_le_bytes(q[off..off + 4].try_into().unwrap());
                }
            }
            t
        };
        let theirs = IsQs {
            is: read(0),
            qs: read(1),
            cf: read(2),
            sf: read(3),
        };
        // (1) the tones of this crate against the C's: the same up to about 1e-5 of their size, not bit for bit. Both run the same 256-step oscillator recurrence, but the C
        // takes the step's `cos` / `sin` in `double` (`cos(dphi)` of a `float`, rounded once to `float`) and this crate in `f32`; one ulp there grows over the recurrence.
        // Every rung of the ladder lives with it (their goldens are decode-level); a `double` step would bring the tones closer, a change of its own, not made here
        let mut worst = 0f32;
        for (mine_t, their_t) in [
            (&mine.is, &theirs.is),
            (&mine.qs, &theirs.qs),
            (&mine.cf, &theirs.cf),
            (&mine.sf, &theirs.sf),
        ] {
            for tone in 0..4 {
                for s in 0..162 {
                    let (a, b) = (mine_t[tone][s], their_t[tone][s]);
                    worst = worst.max((a - b).abs() / b.abs().max(1.0e4));
                }
            }
        }
        assert!(
            worst < 1.0e-4,
            "record {r}: tones differ by {worst} relative to the larger of the value and 1e4"
        );
        // (2) THE comparison: the fading metric on the C's own tones, 162 symbols exactly
        let want = &q[tone_bytes..tone_bytes + 162];
        // the refinement is not the identity on these records (the new ones): the oracle's refined phasors differ from the prepared ones
        let refined = &q[tone_bytes + 162..];
        let changed = (0..162).any(|s| {
            let at = s * 4;
            refined[at..at + 4] != q[(2 * 4 * 162 + s) * 4..(2 * 4 * 162 + s) * 4 + 4]
        });
        refinements += usize::from(changed);
        let got: Vec<u8> = wsprd_quantised_symbols(&fading_bit_metrics(&theirs)).collect();
        for s in 0..162 {
            assert_eq!(
                got[s], want[s],
                "record {r}: soft symbol {s}: {} against {}",
                got[s], want[s]
            );
        }
        if want.iter().any(|&v| v != 128) {
            not_degenerate += 1;
        }
        // (3) and on this crate's tones: within one step of the C's (their sums differ in the last bits)
        let mine_sym: Vec<u8> = wsprd_quantised_symbols(&fading_bit_metrics(&mine)).collect();
        for s in 0..162 {
            assert!(
                mine_sym[s].abs_diff(want[s]) <= 1,
                "record {r}: symbol {s} from this crate's tones: {} against {}",
                mine_sym[s],
                want[s]
            );
        }
    }
    // the four records made with a frequency error are refined (a refined record whose symbols are the same as before would test nothing)
    assert!(
        refinements >= 4,
        "{refinements} records refined by `refine_fading_phase`: the new ones must be"
    );
    assert!(
        not_degenerate == RECORDS.len() - 1,
        "{not_degenerate} records with symbols other than 128 (all but the all-zero one)"
    );
}

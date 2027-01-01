//! Cross-period soft combining for binary codes. Each demodulator supplies
//! blind, deinterleaved channel metrics, before AP locks or FEC feedback.
//! JT65 and Q65 keep their native symbol/spectrum averagers.

use crate::engine::protocol::{FecCodec, FecOpts, FecResult, ProtocolId};
use alloc::{boxed::Box, vec, vec::Vec};
#[cfg(not(feature = "std"))]
use num_traits::Float;

// NOTE: Bound storage even on busy bands and when the same slot is scanned
// repeatedly by SIC. One observation at most per period enters a sum.
const CANDIDATES: usize = 32;
const PERIODS: usize = 8;

/// Diagnostic pass for the frame family. Other modes retain their native pass.
pub(crate) const PASS: u8 = 32;

#[derive(Default)]
pub(crate) struct History {
    slots: Vec<Slot>,
    last: Option<(i64, (f32, f32))>,
}

struct Slot {
    index: i64,
    signals: Vec<Signal>,
}

struct Signal {
    freq: f32,
    dt: f32,
    score: f32,
    llr: Box<[f32]>,
}

pub(crate) struct Round {
    previous: Vec<Slot>,
    #[cfg(feature = "std")]
    current: std::sync::Mutex<Vec<Signal>>,
    #[cfg(not(feature = "std"))]
    current: core::cell::RefCell<Vec<Signal>>,
    index: i64,
    beacon: bool,
    convolutional: bool,
    df: f32,
    dt: f32,
}

impl History {
    /// Freeze earlier observations for the duration of a candidate search.
    /// The caller must return the round to `finish` after the workers join.
    pub(crate) fn begin(
        &mut self,
        id: ProtocolId,
        index: i64,
        band_hz: (f32, f32),
        tone_spacing_hz: f32,
        symbol_dt: f32,
    ) -> Option<Round> {
        let beacon = match id {
            ProtocolId::Ft8 | ProtocolId::Ft4 | ProtocolId::Fst4 | ProtocolId::Jt9 => false,
            ProtocolId::Wspr | ProtocolId::Fst4w => true,
            _ => return None,
        };
        // NOTE: WSPR has its own frequency window and ignores the common band.
        if self
            .last
            .is_some_and(|(n, band)| n > index || (id != ProtocolId::Wspr && band != band_hz))
        {
            self.slots.clear();
        }
        self.last = Some((index, band_hz));
        // NOTE: Allow missed beacon transmissions. QSO transmitters normally
        // occupy alternate slots. Replaying an index replaces that slot.
        let lifetime = if beacon { 32 } else { 2 * (PERIODS - 1) as u64 };
        self.slots
            .retain(|s| s.index < index && index.abs_diff(s.index) <= lifetime);
        Some(Round {
            previous: core::mem::take(&mut self.slots),
            current: Default::default(),
            index,
            beacon,
            convolutional: matches!(id, ProtocolId::Jt9 | ProtocolId::Wspr),
            df: (0.65 * tone_spacing_hz).min(4.0),
            dt: symbol_dt.clamp(0.10, 1.0),
        })
    }

    /// Retire both old evidence and failed sidelobes of a signal resolved
    /// this period. Keep the opposite T/R direction intact.
    pub(crate) fn finish(
        &mut self,
        mut round: Round,
        decoded: impl Iterator<Item = (f32, f32)> + Clone,
    ) {
        let index = round.index;
        let beacon = round.beacon;
        let unresolved = |s: &Signal| {
            !decoded.clone().any(|(freq, dt)| {
                (s.freq - freq).abs() <= round.df && (s.dt - dt).abs() <= round.dt
            })
        };
        for slot in &mut round.previous {
            if beacon || index.abs_diff(slot.index).is_multiple_of(2) {
                slot.signals.retain(unresolved);
            }
        }
        #[cfg(feature = "std")]
        let mut signals = round.current.into_inner().unwrap();
        #[cfg(not(feature = "std"))]
        let mut signals = round.current.into_inner();
        signals.retain(unresolved);
        self.slots = round.previous;
        self.slots.retain(|s| !s.signals.is_empty());
        if !signals.is_empty() {
            self.slots.push(Slot { index, signals });
        }
        if beacon && self.slots.len() > PERIODS {
            self.slots.remove(0);
        }
    }
}

fn energy(x: &[f32]) -> f32 {
    x.iter().map(|v| v * v).sum()
}

fn similarity(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b).map(|(x, y)| x * y).sum::<f32>() / (energy(a) * energy(b)).sqrt()
}

fn support(llr: &[f32], word: &[u8], one_positive: bool) -> f32 {
    let agreement: f32 = llr
        .iter()
        .zip(word)
        .map(|(x, &b)| if (b == 1) == one_positive { *x } else { -*x })
        .sum();
    agreement / (llr.len() as f32 * energy(llr)).sqrt()
}

impl Round {
    fn remember(&self, freq: f32, dt: f32, score: f32, llr: &[f32]) {
        #[cfg(feature = "std")]
        let mut signals = self.current.lock().unwrap();
        #[cfg(not(feature = "std"))]
        let mut signals = self.current.borrow_mut();
        let at = signals.partition_point(|s| {
            s.score
                .total_cmp(&score)
                .reverse()
                .then(s.freq.total_cmp(&freq))
                .then(s.dt.total_cmp(&dt))
                .is_le()
        });
        if at == CANDIDATES {
            return;
        }
        if let Some(i) = signals
            .iter()
            .position(|s| (s.freq - freq).abs() <= self.df && (s.dt - dt).abs() <= self.dt)
        {
            if i < at {
                return;
            }
            signals.remove(i);
        } else if signals.len() == CANDIDATES {
            signals.pop();
        }
        signals.insert(
            at,
            Signal {
                freq,
                dt,
                score,
                llr: llr.into(),
            },
        );
    }

    pub(crate) fn candidate(&self, freq: f32, dt: f32, score: f32) -> Candidate<'_> {
        Candidate {
            round: self,
            freq,
            dt,
            score,
        }
    }
}

/// Measurements of the candidate in the current period, in output coordinates.
#[derive(Clone, Copy)]
pub(crate) struct Candidate<'a> {
    round: &'a Round,
    freq: f32,
    dt: f32,
    score: f32,
}

impl Candidate<'_> {
    /// Retry only after the single-period ladder failed. The decode closure
    /// must not commit side effects until every observation backs the word.
    pub(crate) fn retry<C: FecCodec, T>(
        self,
        llr: &[f32],
        mut decode: impl FnMut(&[f32]) -> Option<T>,
        info: impl Fn(&T) -> &[u8],
    ) -> Option<(T, u8)> {
        let Self {
            round,
            freq,
            dt,
            score,
        } = self;
        let power = energy(llr);
        if llr.len() != C::N
            || !freq.is_finite()
            || !dt.is_finite()
            || !score.is_finite()
            || !power.is_finite()
            || power <= 0.0
        {
            return None;
        }
        round.remember(freq, dt, score, llr);
        let mut observations = [llr; PERIODS];
        let mut count = 1;
        let mut sum = Vec::new();
        for slot in round.previous.iter().rev() {
            if !round.beacon && !round.index.abs_diff(slot.index).is_multiple_of(2) {
                continue;
            }
            let Some((other, _)) = slot
                .signals
                .iter()
                .filter(|s| (freq - s.freq).abs() <= round.df && (dt - s.dt).abs() <= round.dt)
                .map(|s| (&*s.llr, similarity(llr, &s.llr)))
                .filter(|&(_, c)| c >= 0.12)
                .max_by(|a, b| a.1.total_cmp(&b.1))
            else {
                continue;
            };
            observations[count] = other;
            count += 1;
            // NOTE: Preserve the scale of the demodulator's noise metrics,
            // including the Fano branch-table calibration.
            let scale = (count as f32).sqrt().recip();
            sum.clear();
            sum.extend(
                (0..C::N).map(|i| observations[..count].iter().map(|v| v[i]).sum::<f32>() * scale),
            );
            if let Some(result) = decode(&sum) {
                let mut word = vec![0; C::N];
                C::default().encode(info(&result), &mut word);
                // NOTE: A matching callsign alone can correlate strongly when
                // the grid/report changes. Check parity separately for LDPC.
                // Scale the full-word floor with length: for independent
                // noise the cosine has standard deviation 1/sqrt(N).
                // The convolutional modes have no CRC and opposite LLR sign.
                if observations[..count].iter().all(|v| {
                    if round.convolutional {
                        // NOTE: JT9 and WSPR terminate their rate-1/2 codes
                        // with 31 zero input bits. The final 62 symbols depend
                        // on the end of the payload (grid, report or power).
                        // An unchanged callsign can mask a different suffix
                        // in a whole-word score. Require local support as well.
                        let tail = 2 * C::K;
                        support(v, &word, false) >= 0.45
                            && support(&v[..C::K], &word[..C::K], false) >= 0.32
                            && support(&v[tail..], &word[tail..], false) >= 0.32
                    } else {
                        support(v, &word, true) * (C::N as f32).sqrt() >= 4.2
                            && support(&v[C::K..], &word[C::K..], true) >= 0.24
                    }
                }) {
                    return Some((result, count as u8));
                }
            }
            if count == PERIODS {
                break;
            }
        }
        None
    }

    pub(crate) fn retry_fec<C: FecCodec>(
        self,
        llr: &[f32],
        opts: &FecOpts<'_>,
    ) -> Option<(FecResult, u8)> {
        self.retry::<C, _>(llr, |v| C::default().decode_soft(v, opts), |r| &r.info)
    }
}

#[cfg(all(test, feature = "ft8"))]
mod tests {
    use super::*;
    use crate::fec::Ldpc174_91;

    fn round() -> Round {
        Round {
            previous: Vec::new(),
            current: Default::default(),
            index: 10,
            beacon: false,
            convolutional: false,
            df: 4.0,
            dt: 0.16,
        }
    }

    fn observation(r: &Round, freq: f32, dt: f32, llr: &[f32]) -> Option<u8> {
        r.candidate(freq, dt, 1.0)
            .retry::<Ldpc174_91, _>(llr, |_| Some([0u8; Ldpc174_91::K]), |info| info)
            .map(|(_, n)| n)
    }

    #[test]
    fn every_period_must_back_the_parity_bits() {
        let mut r = round();
        let valid = [-1.0; Ldpc174_91::N];
        r.previous.push(Slot {
            index: 8,
            signals: vec![Signal {
                freq: 1500.,
                dt: 0.,
                score: 1.,
                llr: valid.into(),
            }],
        });
        assert_eq!(observation(&r, 1502., 0.08, &valid), Some(2));
        assert_eq!(observation(&r, 1505., 0., &valid), None);
        assert_eq!(observation(&r, 1500., 0.3, &valid), None);

        // Agreement in the information bits and overall is high enough
        // to pass the first two gates, but the parity is unrelated.
        let mut changed = valid;
        for x in changed[Ldpc174_91::K..].iter_mut().step_by(2) {
            *x = 1.;
        }
        assert!(similarity(&valid, &changed) > 0.5);
        assert_eq!(observation(&r, 1500., 0., &changed), None);
        r.previous[0].signals[0].llr = changed.into();
        assert_eq!(observation(&r, 1500., 0., &valid), None);
    }

    #[test]
    fn sic_duplicates_and_invalid_metrics_do_not_fill_history() {
        let r = round();
        let x = [-1.0; Ldpc174_91::N];
        for score in 0..50 {
            r.remember(1500., 0., score as f32, &x);
        }
        assert_eq!(observation(&r, 1000., 0., &[f32::NAN; Ldpc174_91::N]), None);
        assert_eq!(observation(&r, 1100., 0., &[0.; Ldpc174_91::N]), None);
        for i in 0..CANDIDATES + 4 {
            r.remember(i as f32 * 10., 0., i as f32, &x);
        }
        #[cfg(feature = "std")]
        let kept = r.current.into_inner().unwrap();
        #[cfg(not(feature = "std"))]
        let kept = r.current.into_inner();
        assert_eq!(kept.len(), CANDIDATES);
        assert_eq!(kept[0].score, 49.);
        assert_eq!(kept[1].score, (CANDIDATES + 3) as f32);
        assert!(kept.windows(2).all(|w| w[0].score > w[1].score));
    }
}

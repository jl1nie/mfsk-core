// SPDX-License-Identifier: GPL-3.0-only
//! The QSO context of the cells flow's AP rung: what the operator's own QSO says about the message that is about to arrive, as a **fixed-size, `Copy`** value (no `String`, no `Vec`),
//! so a board can hold one and the cells flow can carry it in its pass context.
//!
//! **Ported from** `lib/ft8/ft8b.f90` (the `ipass` 5..12 AP hypotheses, `iaptype` 2..6) through this crate's own [`crate::msg::ap::ApHint::build_bits`] and
//! `msg::pipeline_ap::ap_passes`: the lock of each pass is the same 174 `(mask, value)` bits, built here without allocating (`tests::the_locks_are_the_faithful_hypotheses`
//! compares them bit for bit). Only the passes that need a known partner are here (5 `MyCall ??? ???`, 8 `MyCall DxCall ???`, 9 / 10 / 11 `MyCall DxCall RRR | RR73 | 73`); the blind-CQ
//! pass 12 is the staircase's own, and a station that is *calling CQ* has no partner's frequency to aim at (`ApStage::Calling` gives no pass here: pass 5 on every candidate failed
//! by BP would cost 2-3x the round, for +0.3 dB measured, `docs/notes/PI3_JT9_GAP.md` section 22).
//!
//! **Divergences from WSJT-X** (the rung is off unless the application sets a context):
//! - it runs only on a candidate within [`ApContext::WINDOW_HZ`] of the partner's frequency **and** [`ApContext::WINDOW_DT_S`] of its DT, for every pass (upstream runs `iaptype` 2 on every
//!   candidate and only 3.. near `nfqso`, with no DT window): to bound its time on a board, and its false accepts (section 24);
//! - it locks the bits in the one-symbol LLRs `a` and `d` that the staircase has already made (`ft8b.f90` starts each pass from `llra` and `llrc`; `c` is the nsym = 3 metric that
//!   `LlrEffort::Minimal` does not compute);
//! - the passes of a stage are tried in `[9, 10, 11, 8]` order (the deepest lock first, as `msg::pipeline_ap::ap_passes` does), not upstream's `iaptype` 3, 4, 5, 6.
//!
//! The lock bits are *derived* from `msg::ap::ApHint::build_bits` by test, not shared with it: that function allocates (`Vec`), this one is `Copy` and fixed-size for a board.

use crate::msg::wsjt77::{has_rp_suffix, pack28};

/// A trailing `/R` or `/P` on a call: in a type 1 (`/R`) or type 2 (`/P`) message it is the flag bit after the call's 28 bits and the message type, not part of the 28 bits
/// (`pack77`'s `stdcall_suffix`; `msg::ap::ApHint::build_bits` locks it the same way).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Suffix {
    None,
    R,
    P,
}

/// `call` without its `/R` or `/P` (one, on a call longer than 3 characters: [`has_rp_suffix`]), and which it was.
fn split_suffix(call: &str) -> (&str, Suffix) {
    let c = call.trim();
    if has_rp_suffix(c) {
        let (base, tail) = c.split_at(c.len() - 2);
        return (base, if tail == "/R" { Suffix::R } else { Suffix::P });
    }
    (c, Suffix::None)
}

/// Codeword length (`Ldpc174_91Params::N`).
const N: usize = 174;

/// Where the QSO stands, as far as the AP is concerned: the message the partner is expected to send (`ft8b.f90`'s `naptypes(nQSOProgress, ..)`, `decoder::frame::iaptypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ApStage {
    /// The operator called CQ: a reply can come from anywhere, so there is no partner to aim at. No pass.
    Calling,
    /// The operator answered the partner (or the partner a CQ): `MyCall DxCall <report or grid>`. Passes 5 and 8.
    Replying,
    /// The operator sent a report and waits for the roger: `MyCall DxCall` and `RRR`, `RR73` or `73`. Passes 8, 9, 10, 11 (upstream's `iaptype` 3..6).
    Rogers,
    /// The QSO is closing. Passes 8 and 5.
    Signoff,
}

impl ApStage {
    /// The passes of this stage, in the order they are tried (the deepest lock first, as `msg::pipeline_ap::ap_passes` does).
    const fn passes(self) -> &'static [u8] {
        match self {
            ApStage::Calling => &[],
            ApStage::Replying => &[8, 5],
            ApStage::Rogers => &[9, 10, 11, 8],
            ApStage::Signoff => &[8, 5],
        }
    }

    /// Whether the blind-CQ hypothesis (`iaptype 1`, pass 12; [`ApLock::blind_cq`]) belongs to this stage: `ft8b.f90:77-82`'s `naptypes` has it in rows 0 (the operator called CQ) and 5
    /// (the QSO is closing) only; in a QSO's middle stages a `CQ` is not what is expected, and upstream does not try it.
    pub const fn allows_blind_cq(self) -> bool {
        matches!(self, ApStage::Calling | ApStage::Signoff)
    }
}

/// An [`ApStage`] name that is none of `calling`, `replying`, `rogers`, `signoff`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UnknownApStage;

impl core::fmt::Display for UnknownApStage {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("the QSO stage is one of calling, replying, rogers, signoff")
    }
}

/// A stage by its name (`calling`, `replying`, `rogers`, `signoff`, any case), so that an unknown name is an error instead of a stage chosen silently (the RP2350
/// boards' build strings mapped every unknown name to `Signoff`). `mfsk-serve`'s JSON has its own match, which refuses `calling` (no pass to run).
impl core::str::FromStr for ApStage {
    type Err = UnknownApStage;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let s = s.trim();
        [
            ("calling", ApStage::Calling),
            ("replying", ApStage::Replying),
            ("rogers", ApStage::Rogers),
            ("signoff", ApStage::Signoff),
        ]
        .into_iter()
        .find(|(n, _)| s.eq_ignore_ascii_case(n))
        .map(|(_, st)| st)
        .ok_or(UnknownApStage)
    }
}

/// The two callsigns of a QSO, the stage it is in and where the partner is: the cells flow's AP rung runs the stage's passes on the candidates near that frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ApContext {
    /// `pack28` of the operator's call.
    my: u32,
    /// `pack28` of the partner's call.
    his: u32,
    /// The `/R` or `/P` of each call (operator's, partner's): the flag bit after its 28 bits and the message type.
    my_sfx: Suffix,
    his_sfx: Suffix,
    stage: ApStage,
    /// The partner's frequency, Hz, as `f32::to_bits` (so the context is `Eq`).
    freq_bits: u32,
    /// The partner's DT, s, as `f32::to_bits`: where its last message sat (a partner's clock does not move between two periods).
    dt_bits: u32,
}

/// The lock of one pass: which of the 174 codeword bits the hypothesis fixes, and to what.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct ApLock {
    pub mask: [bool; N],
    pub value: [bool; N],
    /// How many bits are locked (32, 61 or 77).
    pub locked: usize,
}

impl ApLock {
    /// The blind-CQ hypothesis, `ft8b.f90`'s `iaptype 1` (`mcq`: the `CQ` token's c28 and the flag bit after it, and i3 = 001): 32 bits, with no call known. Pass 12 of the
    /// faithful ladder (`msg::ap::ApHint::blind_cq`), here fixed-size for a board's rung (`CellsWorker::with_blind_cq`).
    pub fn blind_cq() -> Self {
        let mut mask = [false; N];
        let mut value = [false; N];
        // `pack28("CQ")` is the special token 2
        let cq: u32 = 2;
        for (i, (m, v)) in mask.iter_mut().zip(value.iter_mut()).take(28).enumerate() {
            *m = true;
            *v = (cq >> (27 - i)) & 1 == 1;
        }
        mask[28] = true;
        mask[74] = true;
        mask[75] = true;
        mask[76] = true;
        value[76] = true;
        Self {
            mask,
            value,
            locked: 32,
        }
    }
}

impl ApContext {
    /// A candidate is **near** when its frequency is within this of the partner's: `engine::pipeline::QSO_WINDOW_HZ`, `ft8b.f90`'s `napwid`.
    pub const WINDOW_HZ: f32 = 50.0;
    /// ... and its DT within this of the partner's, s. **Not upstream's**: a false accept of the AP rung (a lock of 32 or 61 bits and a CRC that happens to pass) does not depend on where a candidate
    /// is, so the window the rung is allowed to run in is what its false accepts scale with (`docs/notes/PI3_JT9_GAP.md` section 24).
    pub const WINDOW_DT_S: f32 = 0.4;

    /// The context of a QSO with `his_call` (the operator's own call `my_call`) in `stage`, the partner last heard at `freq_hz` and `dt_sec` (a decode's `freq_hz` and `dt_sec`). `None` if
    /// either call is not a standard one `pack28` can lock, with or without one `/R` or `/P` (a `/1`, a compound or a hashed call has no fixed 28 bits), is one of the tokens `CQ`, `DE`,
    /// `QRZ` (which `pack28` also packs, but which are no station's call), or the two carry different suffixes (`/R` on one and `/P` on the other: no type 1 or 2 message holds
    /// both, so there is nothing to lock). A `/P` (`JA1ABC/P`, the usual call on a SOTA / POTA summit) is the flag bit and i3 = 010; a divergence from WSJT-X's standard decoder,
    /// which counts a suffixed MyCall as non-standard and skips AP types 2.. for it (`ft8apset.f90`, `ft8b.f90:296`); the multithreaded decoder builds the template
    /// (`ft8apsetvar.f90`). Mind the order: the **operator's call first, the partner's second**, then the frequency, then the DT.
    pub fn new(
        my_call: &str,
        his_call: &str,
        stage: ApStage,
        freq_hz: f32,
        dt_sec: f32,
    ) -> Option<Self> {
        let is_token = |c: &str| {
            ["CQ", "DE", "QRZ"]
                .iter()
                .any(|t| c.trim().eq_ignore_ascii_case(t))
        };
        if is_token(my_call) || is_token(his_call) {
            return None;
        }
        let ((my, my_sfx), (his, his_sfx)) = (split_suffix(my_call), split_suffix(his_call));
        if matches!(
            (my_sfx, his_sfx),
            (Suffix::R, Suffix::P) | (Suffix::P, Suffix::R)
        ) {
            return None;
        }
        Some(Self {
            my: pack28(my)?,
            his: pack28(his)?,
            my_sfx,
            his_sfx,
            stage,
            freq_bits: freq_hz.to_bits(),
            dt_bits: dt_sec.to_bits(),
        })
    }

    /// The partner's frequency, Hz.
    pub fn freq_hz(&self) -> f32 {
        f32::from_bits(self.freq_bits)
    }

    /// The partner's DT, s.
    pub fn dt_sec(&self) -> f32 {
        f32::from_bits(self.dt_bits)
    }

    /// The stage of the QSO this context is for.
    pub fn stage(&self) -> ApStage {
        self.stage
    }

    /// This context with the partner at `freq_hz` and `dt_sec` (the partner moved, or was heard again).
    #[must_use]
    pub fn at(self, freq_hz: f32, dt_sec: f32) -> Self {
        Self {
            freq_bits: freq_hz.to_bits(),
            dt_bits: dt_sec.to_bits(),
            ..self
        }
    }

    /// Whether a candidate at `freq_hz` and `dt_sec` is within [`Self::WINDOW_HZ`] and [`Self::WINDOW_DT_S`] of the partner.
    pub fn is_near(&self, freq_hz: f32, dt_sec: f32) -> bool {
        (freq_hz - self.freq_hz()).abs() <= Self::WINDOW_HZ
            && (dt_sec - self.dt_sec()).abs() <= Self::WINDOW_DT_S
    }

    /// Whether the blind-CQ rung may run while this context is set ([`ApStage::allows_blind_cq`] of its stage).
    pub fn allows_blind_cq(&self) -> bool {
        self.stage.allows_blind_cq()
    }

    /// The rows of the store the partner pass needs written before it can read every candidate the context admits ([`Self::WINDOW_DT_S`] past the partner's DT):
    /// [`rows_for_dt`](super::rows_for_dt) at that DT and one row more, the CoreS3's count (`ap_rows_needed`, the board this was set on: the margin is its).
    pub fn rows_needed(&self, rate: super::Ft8Rate) -> usize {
        super::rows_for_dt(rate, self.dt_sec() + Self::WINDOW_DT_S) + 1
    }

    /// The pass ids of this context's stage, in the order they are tried.
    pub fn passes(&self) -> &'static [u8] {
        self.stage.passes()
    }

    /// The lock of `pass` (5, 8, 9, 10 or 11); `None` for any other id.
    pub fn lock(&self, pass: u8) -> Option<ApLock> {
        let mut mask = [false; N];
        let mut value = [false; N];
        let call =
            |mask: &mut [bool; N], value: &mut [bool; N], n28: u32, sfx: Suffix, start: usize| {
                for i in 0..28 {
                    mask[start + i] = true;
                    value[start + i] = (n28 >> (27 - i)) & 1 == 1;
                }
                // the flag bit after the call (`ipa` / `ipb`): 1 for a `/R` or `/P`, 0 for a call without one
                mask[start + 28] = true;
                value[start + 28] = sfx != Suffix::None;
            };
        // the message type is that of the calls the pass locks: type 2 if one is `/P` (`new` refuses `/R` beside `/P`)
        let type2 = match pass {
            5 => {
                call(&mut mask, &mut value, self.my, self.my_sfx, 0);
                self.my_sfx == Suffix::P
            }
            8..=11 => {
                call(&mut mask, &mut value, self.my, self.my_sfx, 0);
                call(&mut mask, &mut value, self.his, self.his_sfx, 29);
                self.my_sfx == Suffix::P || self.his_sfx == Suffix::P
            }
            _ => return None,
        };
        if (9..=11).contains(&pass) {
            // RRR, RR73, 73 are `MAXGRID4 + 2`, `+ 3`, `+ 4`, with the `ir` flag (bit 58) 0
            let igrid: u32 = 32_400 + u32::from(pass - 7);
            mask[58] = true;
            for i in 0..15 {
                mask[59 + i] = true;
                value[59 + i] = (igrid >> (14 - i)) & 1 == 1;
            }
        }
        // i3 = 001 (type 1) or 010 (type 2), locked whenever a call is known
        mask[74] = true;
        mask[75] = true;
        mask[76] = true;
        value[75] = type2;
        value[76] = !type2;
        let locked = mask.iter().filter(|&&m| m).count();
        Some(ApLock {
            mask,
            value,
            locked,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msg::ap::ApHint;

    /// **Fails if** a lock differs, in any of the 174 bits, from what `ApHint::build_bits` (the faithful pipeline's hypothesis for the same pass) makes: the bit positions, the `pack28` flag, the i3 lock, the
    /// RRR / RR73 / 73 constants, or the locked count (32, 61, 77).
    #[test]
    fn the_locks_are_the_faithful_hypotheses() {
        for (mine, his) in [
            ("K1JT", "HA0DU"),
            ("JA1ZZZ", "VK3YYY"),
            ("W9XYZ", "3Y0Z"),
            ("JA1ZZZ/P", "W9XYZ"),
            ("JA1ZZZ", "W9XYZ/P"),
            ("JA1ZZZ/P", "W9XYZ/P"),
            ("JA1ZZZ/R", "W9XYZ"),
            ("K1JT", "HA0DU/R"),
        ] {
            let ctx = ApContext::new(mine, his, ApStage::Rogers, 1500.0, 0.0).unwrap();
            let want = |hint: ApHint| {
                let (m, v) = hint.build_bits(N);
                (m, v)
            };
            for (pass, hint, locked) in [
                (5u8, ApHint::new().with_call1(mine), 32usize),
                (8, ApHint::new().with_call1(mine).with_call2(his), 61),
                (
                    9,
                    ApHint::new()
                        .with_call1(mine)
                        .with_call2(his)
                        .with_report("RRR"),
                    77,
                ),
                (
                    10,
                    ApHint::new()
                        .with_call1(mine)
                        .with_call2(his)
                        .with_report("RR73"),
                    77,
                ),
                (
                    11,
                    ApHint::new()
                        .with_call1(mine)
                        .with_call2(his)
                        .with_report("73"),
                    77,
                ),
            ] {
                let lock = ctx.lock(pass).unwrap();
                let (m, v) = want(hint);
                assert_eq!(lock.locked, locked, "{mine} {his} pass {pass}");
                for i in 0..N {
                    assert_eq!(lock.mask[i], m[i] != 0, "{mine} {his} pass {pass} mask {i}");
                    if lock.mask[i] {
                        assert_eq!(
                            lock.value[i],
                            v[i] != 0,
                            "{mine} {his} pass {pass} value {i}"
                        );
                    }
                }
            }
        }
    }

    /// **Fails if** a `/P` or `/R` context locks other than what `pack77` sends for the partner's messages (`pack77_message`, not `ApHint`, as the second reference): the flag bit
    /// after each call and the message type (`JA1ZZZ/P` makes every message of the QSO a type 2 one, `/R` a type 1 one); or if a context is made for a pair no message
    /// holds (`/R` beside `/P`) or a call with no 28 bits (`/1`, compound).
    #[test]
    fn a_suffixed_call_locks_what_pack77_sends() {
        use crate::msg::wsjt77::{Pack77Options, pack77_message};
        for (mine, his) in [
            ("JA1ZZZ/P", "W9XYZ"),
            ("JA1ZZZ", "W9XYZ/P"),
            ("JA1ZZZ/R", "W9XYZ"),
        ] {
            let ctx = ApContext::new(mine, his, ApStage::Rogers, 1500.0, 0.0).unwrap();
            for (pass, tail) in [(8u8, "R-12"), (9, "RRR"), (10, "RR73"), (11, "73")] {
                let sent = pack77_message(
                    &alloc::format!("{mine} {his} {tail}"),
                    &Pack77Options::new(),
                )
                .unwrap()
                .bits;
                let lock = ctx.lock(pass).unwrap();
                for i in 0..77 {
                    if lock.mask[i] {
                        assert_eq!(lock.value[i], sent[i] == 1, "{mine} {his} {tail}: bit {i}");
                    }
                }
            }
        }
        assert!(ApContext::new("JA1ZZZ/R", "W9XYZ/P", ApStage::Rogers, 1500.0, 0.0).is_none());
        assert!(ApContext::new("JA1ZZZ/1", "W9XYZ", ApStage::Rogers, 1500.0, 0.0).is_none());
        assert!(ApContext::new("JA1ZZZ", "PJ4/K1ABC", ApStage::Rogers, 1500.0, 0.0).is_none());
    }

    /// **Fails if** the blind-CQ lock differs, in any of the 174 bits, from the faithful pipeline's pass 12 (`ApHint::blind_cq(None)`): the token's c28, the flag bit, the i3
    /// lock or the locked count (32).
    #[test]
    fn the_blind_cq_lock_is_the_faithful_hypothesis() {
        let lock = ApLock::blind_cq();
        let (m, v) = ApHint::blind_cq(None).unwrap().build_bits(N);
        assert_eq!(lock.locked, 32);
        assert_eq!(lock.mask.iter().filter(|&&b| b).count(), 32);
        for i in 0..N {
            assert_eq!(lock.mask[i], m[i] != 0, "mask {i}");
            if lock.mask[i] {
                assert_eq!(lock.value[i], v[i] != 0, "value {i}");
            }
        }
        assert_eq!(pack28("CQ"), Some(2));
    }

    /// **Fails if** a stage other than upstream's rows 0 and 5 of `naptypes` (`ft8b.f90:77-82`: Tx6 `(1,2,0,0)`, Tx5 `(3,1,2,0)`; Tx1-Tx4 have no 1) allows the blind-CQ pass.
    #[test]
    fn blind_cq_belongs_to_the_stages_upstream_tries_it_in() {
        assert!(ApStage::Calling.allows_blind_cq());
        assert!(ApStage::Signoff.allows_blind_cq());
        assert!(!ApStage::Replying.allows_blind_cq());
        assert!(!ApStage::Rogers.allows_blind_cq());
        let ctx = |st| ApContext::new("K1JT", "HA0DU", st, 1500.0, 0.0).unwrap();
        assert!(ctx(ApStage::Signoff).allows_blind_cq() && !ctx(ApStage::Rogers).allows_blind_cq());
    }

    #[test]
    fn a_context_is_a_small_copy_value_and_knows_who_is_near() {
        assert!(core::mem::size_of::<ApContext>() <= 24);
        let ctx = ApContext::new("K1JT", "HA0DU", ApStage::Rogers, 1500.0, 0.1).unwrap();
        let moved = ctx.at(1620.0, 0.5);
        assert!(ctx.is_near(1549.0, 0.1) && !ctx.is_near(1551.0, 0.1));
        // the DT is part of "near": 0.4 s either side of the partner's
        assert!(ctx.is_near(1500.0, 0.49) && !ctx.is_near(1500.0, 0.51));
        assert!(ctx.is_near(1500.0, -0.29) && !ctx.is_near(1500.0, -0.31));
        assert!(moved.is_near(1600.0, 0.5) && !moved.is_near(1500.0, 0.5));
        assert_eq!(ctx.passes(), &[9, 10, 11, 8]);
        assert_eq!(
            ApContext::new("K1JT", "HA0DU", ApStage::Calling, 1500.0, 0.0)
                .unwrap()
                .passes(),
            &[] as &[u8]
        );
        // a call `pack28` cannot lock (a hash) makes no context
        assert!(ApContext::new("K1JT", "<...>", ApStage::Rogers, 1500.0, 0.0).is_none());
        // ... nor the tokens `pack28` also packs
        for token in ["CQ", "de", "QRZ"] {
            assert!(ApContext::new(token, "HA0DU", ApStage::Rogers, 1500.0, 0.0).is_none());
            assert!(ApContext::new("K1JT", token, ApStage::Rogers, 1500.0, 0.0).is_none());
        }
        assert!(ctx.lock(6).is_none() && ctx.lock(12).is_none());
    }

    /// The partner pass's rows are the CoreS3's `ap_rows_needed` (at 8 kHz `round((dt + 0.4 + 0.5) / 0.08) + 159`: a candidate at the latest DT the context admits, and
    /// one row of margin). **Fails if** the window, the row step, the rows read or the margin move.
    #[test]
    fn the_partner_pass_waits_for_the_latest_candidate_it_admits() {
        for dt in [-0.5f32, 0.0, 0.17, 0.6, 1.2] {
            let ctx = ApContext::new("K1JT", "HA0DU", ApStage::Rogers, 1500.0, dt).unwrap();
            let cores3 = num_traits::Float::round((dt + ApContext::WINDOW_DT_S + 0.5) / 0.08)
                .max(0.0) as usize
                + 2 * 78
                + 3;
            assert_eq!(
                ctx.rows_needed(super::super::Ft8Rate::Hz8000),
                cores3,
                "dt {dt}"
            );
        }
    }

    /// **Fails if** a stage's name does not parse to it, or a name that is no stage parses (the boards' parsers mapped every unknown name to `Signoff`).
    #[test]
    fn a_stage_parses_from_its_name_and_nothing_else_does() {
        use core::str::FromStr;
        for (n, st) in [
            ("calling", ApStage::Calling),
            ("Replying", ApStage::Replying),
            ("ROGERS", ApStage::Rogers),
            (" signoff ", ApStage::Signoff),
        ] {
            assert_eq!(ApStage::from_str(n), Ok(st), "{n}");
        }
        for n in ["", "roger", "73", "cq", "sign off"] {
            assert_eq!(ApStage::from_str(n), Err(UnknownApStage), "{n:?}");
        }
    }
}

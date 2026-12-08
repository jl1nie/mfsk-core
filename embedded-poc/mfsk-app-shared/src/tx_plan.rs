//! When an FT8 or FT4 transmission happens, from the slot grid: which slots are this station's, which slot a decision is for, when its audio is sent into a
//! transmitter that buffers it, and how much of a late frame is cut. Pure integer arithmetic over UTC nanoseconds, so the host tests every case.
//!
//! The protocol's figures (`docs/notes/FT8_REPLY_TIMELINE.md` sections 2-4): a period is 15 s, the audio starts 0.5 s after its boundary (DT = 0,
//! `mfsk-core/src/ft8/mod.rs` `TX_START_OFFSET_S`) and lasts 79 x 0.16 = 12.64 s. A transmitter that plays its audio `buffer_ns` after it receives it (the
//! IC-705's network remote: its TX buffer, 150 ms as asked for) is sent each sample that much earlier.
//!
//! A frame whose audio cannot start on time starts **cut**: the samples that should already have played are skipped and the rest keeps its place (DT
//! stays 0), as WSJT-X's `Modulator.cpp` (94-97) starts a late transmission. Cut by more than [`MAX_CUT_NS`] it is not sent. *That limit is a choice, not
//! a measurement*: 1 s is 6 of the 79 symbols, the first Costas array and part of the data; how far a cut frame still decodes has not been measured.

/// The figures of one protocol's slot grid. FT8's are measured / WSJT-X's (`docs/notes/FT8_REPLY_TIMELINE.md`); FT4's are WSJT-X's for the frame and **chosen** for the two limits
/// (see [`FT4`]). A slot is named by its start in UTC **milliseconds** (a multiple of `period_ms`): FT4's 7.5 s slots are not whole seconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// One slot (period) in ms: the alternation of the two stations' slots is of these.
    pub period_ms: i64,
    /// The audio's start after the slot's boundary.
    pub audio_start_ns: i64,
    /// The frame's length.
    pub frame_ns: i64,
    /// The most of a frame's start that may be cut (see the module's note).
    pub max_cut_ns: i64,
    /// The key is held at most this long after the slot's boundary, whatever happens to the audio.
    pub key_limit_ns: i64,
}

/// FT8: a 15 s period, the audio from 0.5 s, 79 symbols of 160 ms = 12.64 s, ends at 13.14 s; the key limit 14.0 s.
pub const FT8: Timing = Timing {
    period_ms: 15_000,
    audio_start_ns: 500_000_000,
    frame_ns: 12_640_000_000,
    max_cut_ns: 1_000_000_000,
    key_limit_ns: 14_000_000_000,
};

/// FT4: a 7.5 s slot, the audio from 0.5 s (WSJT-X), 105 symbols of 48 ms = 5.04 s, ends at 5.54 s. **The two limits are choices, not measurements**: the cut is 0.4 s (about 8 symbols, the
/// share of the frame FT8's 1 s is, 8 %) and the key limit 6.5 s (about 0.96 s of slack to the next slot, as FT8's 14.0 s leaves 0.86 s of 15).
pub const FT4: Timing = Timing {
    period_ms: 7_500,
    audio_start_ns: 500_000_000,
    frame_ns: 5_040_000_000,
    max_cut_ns: 400_000_000,
    key_limit_ns: 6_500_000_000,
};

impl Timing {
    /// The parity of the slot starting at `slot_ms`: 0 for the even slots of the grid, 1 for the odd (FT8: :00 and :30 are 0; FT4: :00, :15, :30, :45 are 0).
    pub fn parity(&self, slot_ms: i64) -> u8 {
        slot_ms.div_euclid(self.period_ms).rem_euclid(2) as u8
    }

    /// The own-period counter of a transmit slot (one every two slots, in either parity): what the QSO machines' `decide` takes.
    pub fn own_period(&self, slot_ms: i64) -> u32 {
        slot_ms.div_euclid(2 * self.period_ms) as u32
    }

    /// The slot a decision made after slot `slot_ms` is for: the next one, when it is this station's (`tx_parity`); `None` when the next slot is the partner's.
    pub fn decision_for(&self, slot_ms: i64, tx_parity: u8) -> Option<i64> {
        let next = slot_ms + self.period_ms;
        (self.parity(next) == tx_parity).then_some(next)
    }

    /// When the frame of slot `tx_slot_ms` is to be sent (UTC ns), into a transmitter that plays it `buffer_ns` later: so that it plays from boundary + the audio start.
    pub fn send_start_ns(&self, tx_slot_ms: i64, buffer_ns: i64) -> i64 {
        tx_slot_ms * 1_000_000 + self.audio_start_ns - buffer_ns
    }

    /// The frame's samples (at `rate` Hz) to skip when its first sample is sent at `now_ns` instead of [`Timing::send_start_ns`]: 0 on time or early, `None` when more than
    /// `max_cut_ns` late (not sent).
    pub fn cut_samples(
        &self,
        tx_slot_ms: i64,
        buffer_ns: i64,
        now_ns: i64,
        rate: u32,
    ) -> Option<usize> {
        let late = now_ns - self.send_start_ns(tx_slot_ms, buffer_ns);
        if late <= 0 {
            return Some(0);
        }
        if late > self.max_cut_ns {
            return None;
        }
        Some((late as i128 * rate as i128 / 1_000_000_000) as usize)
    }

    /// The moment (UTC ns) the key must be released for slot `tx_slot_ms`, whatever the audio did.
    pub fn key_limit_ns(&self, tx_slot_ms: i64) -> i64 {
        tx_slot_ms * 1_000_000 + self.key_limit_ns
    }
}

// The FT8 functions below are the board's (`rp2350-wifi`): whole seconds, FT8's grid. They are the `Timing` methods at `FT8`.

/// One FT8 period.
pub const PERIOD_NS: i64 = 15_000_000_000;
/// The audio's start after the period's boundary.
pub const AUDIO_START_NS: i64 = FT8.audio_start_ns;
/// 79 symbols of 160 ms.
pub const FRAME_NS: i64 = FT8.frame_ns;
/// The most of a frame's start that may be cut (see the module's note).
pub const MAX_CUT_NS: i64 = FT8.max_cut_ns;
/// The key is held at most this long after the period's boundary, whatever happens to the audio: the frame ends at 13.14 s.
pub const KEY_LIMIT_NS: i64 = FT8.key_limit_ns;

/// The parity of the slot starting at `slot_s` (UTC seconds, a multiple of 15): 0 for :00 and :30, 1 for :15 and :45.
pub fn parity(slot_s: i64) -> u8 {
    FT8.parity(slot_s * 1000)
}

/// The own-period counter of a transmit slot (one a minute in either parity): what the QSO machines' `decide` takes.
pub fn own_period(slot_s: i64) -> u32 {
    FT8.own_period(slot_s * 1000)
}

/// The slot a decision made after slot `slot_s` is for: the next one, when it is this station's (`tx_parity`); `None` when the next slot is the other
/// parity (the partner's).
pub fn decision_for(slot_s: i64, tx_parity: u8) -> Option<i64> {
    FT8.decision_for(slot_s * 1000, tx_parity)
        .map(|ms| ms / 1000)
}

/// When the frame of slot `tx_slot_s` is to be sent (UTC ns), into a transmitter that plays it `buffer_ns` later: so that it plays from boundary + 0.5 s.
pub fn send_start_ns(tx_slot_s: i64, buffer_ns: i64) -> i64 {
    FT8.send_start_ns(tx_slot_s * 1000, buffer_ns)
}

/// The frame's samples (at `rate` Hz) to skip when its first sample is sent at `now_ns` instead of [`send_start_ns`]: 0 on time or early, `None` when more
/// than [`MAX_CUT_NS`] late (not sent).
pub fn cut_samples(tx_slot_s: i64, buffer_ns: i64, now_ns: i64, rate: u32) -> Option<usize> {
    FT8.cut_samples(tx_slot_s * 1000, buffer_ns, now_ns, rate)
}

/// The moment (UTC ns) the key must be released for slot `tx_slot_s`, whatever the audio did.
pub fn key_limit_ns(tx_slot_s: i64) -> i64 {
    FT8.key_limit_ns(tx_slot_s * 1000)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2026-12-06 12:00:00 UTC.
    const NOON: i64 = 1_796_558_400;

    #[test]
    fn parities_follow_the_quarter_minutes() {
        assert_eq!([0, 15, 30, 45].map(|s| parity(NOON + s)), [0, 1, 0, 1]);
        // before the epoch too (negative seconds are not expected, but the arithmetic holds)
        assert_eq!([-30, -15].map(parity), [0, 1]);
    }

    #[test]
    fn a_decision_is_for_the_next_slot_only_when_it_is_ours() {
        assert_eq!(decision_for(NOON, 1), Some(NOON + 15));
        assert_eq!(decision_for(NOON, 0), None);
        assert_eq!(decision_for(NOON + 15, 0), Some(NOON + 30));
        // the day's wrap: 23:59:45 to 00:00:00
        let midnight = NOON + 12 * 3600;
        assert_eq!(decision_for(midnight - 15, 0), Some(midnight));
    }

    #[test]
    fn own_periods_count_one_a_minute_in_either_parity() {
        assert_eq!(own_period(NOON + 30) - own_period(NOON), 1);
        assert_eq!(own_period(NOON + 45) - own_period(NOON + 15), 1);
        assert_eq!(own_period(NOON + 15), own_period(NOON));
    }

    #[test]
    fn the_frame_is_sent_the_buffer_ahead_of_its_audio_start() {
        assert_eq!(
            send_start_ns(NOON, 150_000_000),
            NOON * 1_000_000_000 + 350_000_000
        );
        assert_eq!(key_limit_ns(NOON) - NOON * 1_000_000_000, 14_000_000_000);
        // the frame ends before the key limit: 0.5 + 12.64 = 13.14 s
        const { assert!(AUDIO_START_NS + FRAME_NS < KEY_LIMIT_NS) };
    }

    #[test]
    fn a_late_frame_is_cut_and_a_very_late_one_not_sent() {
        let s0 = send_start_ns(NOON, 150_000_000);
        assert_eq!(cut_samples(NOON, 150_000_000, s0 - 1, 8_000), Some(0));
        assert_eq!(cut_samples(NOON, 150_000_000, s0, 8_000), Some(0));
        assert_eq!(
            cut_samples(NOON, 150_000_000, s0 + 100_000_000, 8_000),
            Some(800)
        );
        assert_eq!(
            cut_samples(NOON, 150_000_000, s0 + MAX_CUT_NS, 8_000),
            Some(8_000)
        );
        assert_eq!(
            cut_samples(NOON, 150_000_000, s0 + MAX_CUT_NS + 1, 8_000),
            None
        );
    }

    /// FT4's slots are 7.5 s: not whole seconds, so a slot is named in ms. Parity alternates every slot, an own period is two slots (15 s), the day wraps.
    #[test]
    fn ft4_slots_are_7_5_seconds_named_in_ms() {
        let noon_ms = NOON * 1000;
        let slots: Vec<i64> = (0..6).map(|i| noon_ms + i * 7_500).collect();
        assert_eq!(
            slots.iter().map(|&s| FT4.parity(s)).collect::<Vec<_>>(),
            [0, 1, 0, 1, 0, 1]
        );
        // an own period is every second slot of one parity: the odd slots at :07.5, :22.5 are periods 2k and 2k+1 minutes apart by 15 s
        assert_eq!(FT4.own_period(slots[1]) + 1, FT4.own_period(slots[3]));
        assert_eq!(FT4.own_period(slots[1]), FT4.own_period(slots[0]));
        // a decision is for the next slot only when it is ours
        assert_eq!(FT4.decision_for(slots[0], 1), Some(slots[1]));
        assert_eq!(FT4.decision_for(slots[0], 0), None);
        let midnight_ms = (NOON + 12 * 3600) * 1000;
        assert_eq!(FT4.decision_for(midnight_ms - 7_500, 0), Some(midnight_ms));
        // FT8's grid through the same code is the old one
        assert_eq!(
            FT8.decision_for(NOON * 1000, 1),
            decision_for(NOON, 1).map(|s| s * 1000)
        );
    }

    /// The frame starts 0.5 s into the slot, a transmitter's buffer earlier; cut by more than FT4's 0.4 s it is not sent (a choice, see [`FT4`]).
    #[test]
    fn ft4_cut_is_bounded_by_its_own_limit() {
        let slot = NOON * 1000 + 7_500;
        let buffer = 150_000_000;
        let start = FT4.send_start_ns(slot, buffer);
        assert_eq!(start, slot * 1_000_000 + 500_000_000 - buffer);
        assert_eq!(FT4.cut_samples(slot, buffer, start, 8_000), Some(0));
        assert_eq!(
            FT4.cut_samples(slot, buffer, start + 250_000_000, 8_000),
            Some(2_000)
        );
        assert_eq!(
            FT4.cut_samples(slot, buffer, start + 400_000_001, 8_000),
            None
        );
        // FT8 would still send it
        assert!(
            FT8.cut_samples(slot, buffer, start + 400_000_001, 8_000)
                .is_some()
        );
        // the key is released before the next slot, and after the frame ends
        const { assert!(FT4.key_limit_ns > FT4.audio_start_ns + FT4.frame_ns) };
        const { assert!(FT4.key_limit_ns < FT4.period_ms * 1_000_000) };
    }
}

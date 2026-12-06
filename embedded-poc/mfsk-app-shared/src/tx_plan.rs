//! When an FT8 transmission happens, from the slot grid: which slots are this station's, which slot a decision is for, when its audio is sent into a
//! transmitter that buffers it, and how much of a late frame is cut. Pure integer arithmetic over UTC nanoseconds, so the host tests every case.
//!
//! The protocol's figures (`docs/notes/FT8_REPLY_TIMELINE.md` sections 2-4): a period is 15 s, the audio starts 0.5 s after its boundary (DT = 0,
//! `mfsk-core/src/ft8/mod.rs` `TX_START_OFFSET_S`) and lasts 79 x 0.16 = 12.64 s. A transmitter that plays its audio `buffer_ns` after it receives it (the
//! IC-705's network remote: its TX buffer, 150 ms as asked for) is sent each sample that much earlier.
//!
//! A frame whose audio cannot start on time starts **cut**: the samples that should already have played are skipped and the rest keeps its place (DT
//! stays 0), as WSJT-X's `Modulator.cpp` (94-97) starts a late transmission. Cut by more than [`MAX_CUT_NS`] it is not sent. *That limit is a choice, not
//! a measurement*: 1 s is 6 of the 79 symbols, the first Costas array and part of the data; how far a cut frame still decodes has not been measured.

/// One FT8 period.
pub const PERIOD_NS: i64 = 15_000_000_000;
/// The audio's start after the period's boundary.
pub const AUDIO_START_NS: i64 = 500_000_000;
/// 79 symbols of 160 ms.
pub const FRAME_NS: i64 = 12_640_000_000;
/// The most of a frame's start that may be cut (see the module's note).
pub const MAX_CUT_NS: i64 = 1_000_000_000;
/// The key is held at most this long after the period's boundary, whatever happens to the audio: the frame ends at 13.14 s.
pub const KEY_LIMIT_NS: i64 = 14_000_000_000;

/// The parity of the slot starting at `slot_s` (UTC seconds, a multiple of 15): 0 for :00 and :30, 1 for :15 and :45.
pub fn parity(slot_s: i64) -> u8 {
    (slot_s.div_euclid(15)).rem_euclid(2) as u8
}

/// The own-period counter of a transmit slot (one a minute in either parity): what the QSO machines' `decide` takes.
pub fn own_period(slot_s: i64) -> u32 {
    slot_s.div_euclid(30) as u32
}

/// The slot a decision made after slot `slot_s` is for: the next one, when it is this station's (`tx_parity`); `None` when the next slot is the other
/// parity (the partner's).
pub fn decision_for(slot_s: i64, tx_parity: u8) -> Option<i64> {
    let next = slot_s + 15;
    (parity(next) == tx_parity).then_some(next)
}

/// When the frame of slot `tx_slot_s` is to be sent (UTC ns), into a transmitter that plays it `buffer_ns` later: so that it plays from boundary + 0.5 s.
pub fn send_start_ns(tx_slot_s: i64, buffer_ns: i64) -> i64 {
    tx_slot_s * 1_000_000_000 + AUDIO_START_NS - buffer_ns
}

/// The frame's samples (at `rate` Hz) to skip when its first sample is sent at `now_ns` instead of [`send_start_ns`]: 0 on time or early, `None` when more
/// than [`MAX_CUT_NS`] late (not sent).
pub fn cut_samples(tx_slot_s: i64, buffer_ns: i64, now_ns: i64, rate: u32) -> Option<usize> {
    let late = now_ns - send_start_ns(tx_slot_s, buffer_ns);
    if late <= 0 {
        return Some(0);
    }
    if late > MAX_CUT_NS {
        return None;
    }
    Some((late as i128 * rate as i128 / 1_000_000_000) as usize)
}

/// The moment (UTC ns) the key must be released for slot `tx_slot_s`, whatever the audio did.
pub fn key_limit_ns(tx_slot_s: i64) -> i64 {
    tx_slot_s * 1_000_000_000 + KEY_LIMIT_NS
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
}

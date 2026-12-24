// SPDX-License-Identifier: GPL-3.0-only
//! What an activation's contacts are worth to the two programmes: **different stations** for SOTA, **this UTC day's contacts without repeats** for POTA. The running count of
//! `Session` is of contacts, repeats included, so it can say 10 where POTA sees 9.
//!
//! The rules read 2026-12-24 (`docs/notes/ZERO2W_WEB_UI.md` section 8): a SOTA activation needs four contacts, each with a different station; a POTA activation ten within one UTC day
//! (by the contact's start), where the same station again counts on another band or in another mode only.
//!
//! **Counted under the reference that is set**: a contact belongs to the reference written to its ADIF record, so a contact made before `ref` was given does not count for it (the
//! upload would not see it either), and the numbers come back after a restart from the log on the card, once `me` and the same `ref` are given again.
//!
//! **What it cannot know**: a contact with a station inside the same SOTA activation zone does not count there; the programmes' own databases decide in the end. Where two rules are
//! possible the lower count is shown: `JA1ABC` and `JA1ABC/1` are one station.

use std::collections::HashSet;
use std::path::Path;

/// Different stations a SOTA activation needs.
pub const SOTA_NEED: u16 = 4;
/// Contacts in one UTC day a POTA activation needs.
pub const POTA_NEED: u16 = 10;
/// How far back a contact still belongs to the SOTA activation that is running, s: one outing, over the midnight too.
const SOTA_WINDOW: i64 = 12 * 3_600;

/// One contact, as far as the counts need it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Contact {
    pub call: String,
    /// The ADIF band (`40m`); empty when the dial was not known.
    pub band: String,
    pub mode: String,
    pub on_unix: i64,
    pub my_call: String,
    /// `("SOTA" | "POTA", the reference)`.
    pub reference: Option<(String, String)>,
}

/// The two counts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub sota: u16,
    pub pota: u16,
}

#[derive(Default)]
pub struct Tally {
    contacts: Vec<Contact>,
}

/// The station behind a call: `JA1ABC/P`, `JA1ABC/1` and `VK3/JA1ABC` are `JA1ABC`.
fn station(call: &str) -> &str {
    call.trim_matches(['<', '>'])
        .split('/')
        .filter(|p| p.bytes().any(|b| b.is_ascii_digit()))
        .max_by_key(|p| p.len())
        .unwrap_or(call)
}

fn unix(date: &str, time: &str) -> Option<i64> {
    let n = |s: &str, a: usize, b: usize| s.get(a..b)?.parse::<i64>().ok();
    let (y, m, d) = (n(date, 0, 4)?, n(date, 4, 6)?, n(date, 6, 8)?);
    // days from the civil date (Howard Hinnant's algorithm)
    let y = if m <= 2 { y - 1 } else { y };
    let (era, yoe) = (y.div_euclid(400), y.rem_euclid(400));
    let doy = (153 * ((m + 9) % 12) + 2) / 5 + d - 1;
    let days = era * 146_097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719_468;
    Some(days * 86_400 + n(time, 0, 2)? * 3_600 + n(time, 2, 4)? * 60 + n(time, 4, 6).unwrap_or(0))
}

/// The contacts of an ADIF file. A record that was cut (no `<eor>`: the power went) or has no call or time is left out.
pub fn parse_adif(text: &str) -> Vec<Contact> {
    let lower = text.to_ascii_lowercase();
    let mut at = lower.find("<eoh>").map_or(0, |i| i + 5);
    let mut out = vec![];
    while let Some(end) = lower[at..].find("<eor>") {
        let (rec, low) = (&text[at..at + end], &lower[at..at + end]);
        at += end + 5;
        let field = |name: &str| -> Option<&str> {
            let i = low.find(&format!("<{name}:"))? + name.len() + 2;
            let close = i + low[i..].find('>')?;
            let len: usize = low[i..close].split(':').next()?.parse().ok()?;
            rec.get(close + 1..close + 1 + len)
        };
        let (Some(call), Some(on_unix)) = (
            field("call"),
            field("qso_date").and_then(|d| unix(d, field("time_on")?)),
        ) else {
            continue;
        };
        let reference = [("SOTA", "my_sota_ref"), ("POTA", "my_pota_ref")]
            .into_iter()
            .find_map(|(k, f)| Some((k.to_string(), field(f)?.to_string())));
        out.push(Contact {
            call: call.into(),
            band: field("band").unwrap_or("").into(),
            mode: field("submode").or(field("mode")).unwrap_or("").into(),
            on_unix,
            my_call: field("station_callsign").unwrap_or("").into(),
            reference,
        });
    }
    out
}

impl Tally {
    /// What the logs in `dir` hold; a file that cannot be read counts as empty (the counts are a display, never a reason not to start).
    pub fn from_logs(dir: &Path) -> Self {
        let contacts = crate::logbook::list_files(dir)
            .into_iter()
            .filter(|(n, _)| n.ends_with(".adi"))
            .filter_map(|(n, _)| std::fs::read(dir.join(n)).ok())
            .flat_map(|b| parse_adif(&String::from_utf8_lossy(&b)))
            .collect();
        Self { contacts }
    }

    pub fn push(&mut self, c: Contact) {
        self.contacts.push(c);
    }

    /// The counts at `now` (UTC, unix seconds) for `my_call` under `reference`.
    pub fn counts(&self, now: i64, my_call: &str, reference: Option<(&str, &str)>) -> Counts {
        let me = station(my_call);
        let mine = self.contacts.iter().filter(|c| {
            station(&c.my_call) == me
                && c.reference.as_ref().map(|(k, r)| (k.as_str(), r.as_str())) == reference
        });
        let (mut sota, mut pota) = (HashSet::new(), HashSet::new());
        for c in mine {
            if (now - c.on_unix).abs() < SOTA_WINDOW {
                sota.insert(station(&c.call));
            }
            if c.on_unix.div_euclid(86_400) == now.div_euclid(86_400) {
                pota.insert((station(&c.call), c.band.as_str(), c.mode.as_str()));
            }
        }
        let n = |n: usize| u16::try_from(n).unwrap_or(u16::MAX);
        Counts {
            sota: n(sota.len()),
            pota: n(pota.len()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2026-12-08 23:50:00 UTC.
    const T: i64 = 1_796_731_200 + 11 * 3_600 + 50 * 60;
    const PARK: Option<(&str, &str)> = Some(("POTA", "JP-0001"));

    fn at(t: i64, call: &str, band: &str, mode: &str) -> Contact {
        Contact {
            call: call.into(),
            band: band.into(),
            mode: mode.into(),
            on_unix: t,
            my_call: "JL1NIE/P".into(),
            reference: Some(("POTA".into(), "JP-0001".into())),
        }
    }
    fn tally(c: &[Contact]) -> Tally {
        Tally {
            contacts: c.to_vec(),
        }
    }
    fn counts(sota: u16, pota: u16) -> Counts {
        Counts { sota, pota }
    }

    #[test]
    fn a_repeat_counts_for_neither() {
        let t = tally(&[
            at(T, "JA1ABC", "40m", "FT8"),
            at(T + 60, "JA1ABC", "40m", "FT8"),
            at(T + 120, "JA1ABC/1", "40m", "FT8"),
            at(T + 180, "JH2XYZ", "40m", "FT8"),
        ]);
        assert_eq!(t.counts(T + 200, "JL1NIE/P", PARK), counts(2, 2));
    }

    #[test]
    fn another_band_or_mode_counts_for_pota_and_not_for_sota() {
        let t = tally(&[
            at(T, "JA1ABC", "40m", "FT8"),
            at(T + 60, "JA1ABC", "20m", "FT8"),
            at(T + 120, "JA1ABC", "40m", "FT4"),
        ]);
        assert_eq!(t.counts(T + 200, "JL1NIE/P", PARK), counts(1, 3));
    }

    /// The POTA day ends at 00:00 UTC, by the contact's start; the SOTA activation goes on. The same station counts again on the new day.
    #[test]
    fn the_utc_midnight_starts_a_new_pota_day() {
        let midnight = T + 600;
        let mut t = tally(&[
            at(T, "JA1ABC", "40m", "FT8"),
            at(midnight - 15, "JH2XYZ", "40m", "FT8"),
        ]);
        assert_eq!(t.counts(midnight - 1, "JL1NIE/P", PARK), counts(2, 2));
        assert_eq!(t.counts(midnight, "JL1NIE/P", PARK), counts(2, 0));
        t.push(at(midnight + 15, "JA1ABC", "40m", "FT8"));
        assert_eq!(t.counts(midnight + 60, "JL1NIE/P", PARK), counts(2, 1));
        // the next day's outing at the same place starts from nothing
        assert_eq!(t.counts(midnight + 86_400, "JL1NIE/P", PARK), counts(0, 0));
    }

    #[test]
    fn only_the_reference_and_the_station_that_are_set_count() {
        let mut other = at(T, "JH2XYZ", "40m", "FT8");
        other.reference = Some(("SOTA".into(), "JA/TK-001".into()));
        let mut none = at(T, "JF3QQQ", "40m", "FT8");
        none.reference = None;
        let mut guest = at(T, "JE1AAA", "40m", "FT8");
        guest.my_call = "JH1ZZZ".into();
        let t = tally(&[at(T, "JA1ABC", "40m", "FT8"), other, none, guest]);
        for r in [PARK, Some(("SOTA", "JA/TK-001")), None] {
            assert_eq!(t.counts(T, "JL1NIE", r), counts(1, 1), "{r:?}");
        }
        assert_eq!(
            t.counts(T, "JL1NIE", Some(("SOTA", "JP-0001"))),
            counts(0, 0)
        );
    }

    /// What `adif::record` writes is read back, field by field, and a record the power cut off is not taken.
    #[test]
    fn the_log_is_read_back() {
        use mfsk_app_shared_hosttest::adif::{Qso, header, record};
        let q = |call, mode, on_unix| Qso {
            call,
            grid: "PM95",
            mode,
            rst_sent: -10,
            rst_rcvd: None,
            on_unix,
            off_unix: on_unix + 60,
            dial_hz: Some(7_041_000),
            my_call: "JL1NIE/P",
            my_grid: "PM95",
            my_sota_ref: None,
            my_pota_ref: Some("JP-0001"),
        };
        let whole = record(&q("JA1ABC", "FT8", T)) + &record(&q("JH2XYZ", "FT4", T + 900));
        let cut = record(&q("JF3QQQ", "FT8", T + 960));
        let text = header(T) + &whole + &cut[..cut.len() - 7];
        assert_eq!(
            parse_adif(&text),
            [
                at(T, "JA1ABC", "40m", "FT8"),
                at(T + 900, "JH2XYZ", "40m", "FT4")
            ]
        );
    }

    #[test]
    fn the_station_behind_a_call() {
        for (c, s) in [
            ("JA1ABC", "JA1ABC"),
            ("JA1ABC/P", "JA1ABC"),
            ("JA1ABC/1", "JA1ABC"),
            ("VK3/JA1ABC", "JA1ABC"),
            ("<PJ4/K1ABC>", "K1ABC"),
        ] {
            assert_eq!(station(c), s);
        }
    }
}

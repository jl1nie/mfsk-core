// SPDX-License-Identifier: GPL-3.0-only
//! A `/digit` (hashed) call in the QSO machines (#792 step 3.1): which call needs a hash, and the messages the machines hand to the packer, against WSJT-X's forms (`genStdMsgs`, `genCQMsg`,
//! `mainwindow.cpp`) and the codec's own verdict.
//!
//! **Fails if** `needs_hash` disagrees with `msg::ap::ApCall::parse` (the codec side's idea of a call a type 1 / 2 message holds); a message the machines build does not pack, packs as another
//! type than WSJT-X's, or reads back as another text; `me` refuses a `/digit` call; or `cq` lets a modifier through for it.
use mfsk_app_shared_hosttest::activator::{Config, CqModifier, TxMsg, needs_hash};
use mfsk_core::msg::ap::ApCall;
use mfsk_core::msg::wsjt77::{Pack77Options, pack77_free_text, pack77_message, unpack77};

fn std_msg(to: &str, x: &str) -> TxMsg {
    TxMsg::Std {
        to: to.try_into().unwrap(),
        exchange: x.try_into().unwrap(),
    }
}

/// The 77 bits the board would pack for `m` (`rp2350-wifi/src/qso.rs` `tones_of`), and the i3 field.
fn pack(m: &TxMsg, cfg: &Config) -> Option<([u8; 77], u8)> {
    let (a, b, _) = m.fields(cfg);
    let bits = if b.is_empty() {
        pack77_free_text(&a)?
    } else {
        pack77_message(m.text(cfg).as_str(), &Pack77Options::new())
            .ok()?
            .bits
    };
    let i3 = bits[74] * 4 + bits[75] * 2 + bits[76];
    Some((bits, i3))
}

#[test]
fn needs_hash_agrees_with_the_codec_over_a_corpus() {
    for c in [
        "JL1NIE",
        "JA1ABC",
        "K1ABC",
        "W1AW",
        "3Y0Z",
        "JL1NIE/P",
        "JA1ABC/R",
        "K1ABC/P", // a type 1 / 2 message holds these
        "JA1ABC/1",
        "JA1ABC/2",
        "JL1NIE/8",
        "K1ABC/QRP",
        "PJ4/K1ABC",
        "VE3/W1AW",
        "JA1ABC/MM", // these go out as a hash
    ] {
        assert_eq!(
            needs_hash(c),
            ApCall::parse(c).is_none(),
            "{c}: needs_hash {} but ApCall::parse {:?}",
            needs_hash(c),
            ApCall::parse(c)
        );
    }
}

/// Ours is `/digit`, theirs standard: WSJT-X sends `CQ MY`, `<HIS> MY` (Tx1, no grid), `HIS <MY> -10` / `R-10` (type 1), `<HIS> MY RRR | RR73 | 73` (type 4).
#[test]
fn our_hashed_call_sends_the_forms_wsjtx_sends() {
    let cfg = Config::new("JA1ABC/2", "PM95");
    assert!(cfg.my_hashed);
    for (m, text, i3) in [
        (TxMsg::Cq, "CQ JA1ABC/2", 4),
        (std_msg("K1ABC", "FN31"), "<K1ABC> JA1ABC/2", 4),
        (std_msg("K1ABC", "-10"), "K1ABC <JA1ABC/2> -10", 1),
        (std_msg("K1ABC", "R-10"), "K1ABC <JA1ABC/2> R-10", 1),
        (std_msg("K1ABC", "RRR"), "<K1ABC> JA1ABC/2 RRR", 4),
        (std_msg("K1ABC", "RR73"), "<K1ABC> JA1ABC/2 RR73", 4),
        (std_msg("K1ABC", "73"), "<K1ABC> JA1ABC/2 73", 4),
    ] {
        assert_eq!(m.text(&cfg).as_str(), text);
        let (bits, got) = pack(&m, &cfg).unwrap_or_else(|| panic!("{text}: does not pack"));
        assert_eq!(got, i3, "{text}: i3");
        // read back: the hash shows as `<...>` with no table; the rest is as sent
        let back = unpack77(&bits).unwrap();
        assert_eq!(
            back.replace("<...>", "<X>").split(' ').count(),
            text.split(' ').count(),
            "{text} -> {back}"
        );
    }
}

/// Theirs is `/digit`, ours standard (the other half of the same QSO, seen from the station that answers): `<HIS> MY -10` (type 1, hashed first call), `HIS <MY> RR73` (type 4, flipped).
#[test]
fn their_hashed_call_is_sent_to_in_the_forms_wsjtx_sends() {
    let cfg = Config::new("K1ABC", "FN31");
    assert!(!cfg.my_hashed);
    for (m, text, i3) in [
        (std_msg("JA1ABC/2", "FN31"), "<JA1ABC/2> K1ABC FN31", 1),
        (std_msg("JA1ABC/2", "-10"), "<JA1ABC/2> K1ABC -10", 1),
        (std_msg("JA1ABC/2", "R-10"), "<JA1ABC/2> K1ABC R-10", 1),
        (std_msg("JA1ABC/2", "RR73"), "JA1ABC/2 <K1ABC> RR73", 4),
        (std_msg("JA1ABC/2", "73"), "JA1ABC/2 <K1ABC> 73", 4),
    ] {
        assert_eq!(m.text(&cfg).as_str(), text);
        let (_, got) = pack(&m, &cfg).unwrap_or_else(|| panic!("{text}: does not pack"));
        assert_eq!(got, i3, "{text}: i3");
    }
}

/// A standard pair is what it was: the machines' messages do not change for a call that needs no hash.
#[test]
fn a_standard_pair_is_unchanged() {
    for me in ["JL1NIE", "JL1NIE/P"] {
        let cfg = Config::new(me, "PM95");
        assert!(!cfg.my_hashed);
        assert_eq!(TxMsg::Cq.text(&cfg).as_str(), format!("CQ {me} PM95"));
        assert_eq!(
            std_msg("K1ABC", "-10").text(&cfg).as_str(),
            format!("K1ABC {me} -10")
        );
        assert_eq!(
            std_msg("K1ABC", "RR73").text(&cfg).as_str(),
            format!("K1ABC {me} RR73")
        );
    }
    let mut cfg = Config::new("JL1NIE", "PM95");
    cfg.cq = CqModifier::Token("POTA".try_into().unwrap());
    assert_eq!(TxMsg::Cq.text(&cfg).as_str(), "CQ POTA JL1NIE PM95");
}

/// `me` takes a `/digit` call (its messages carry no grid, `CQ CALL` packs) and `cq` refuses a modifier for it; a standard call keeps both.
#[test]
fn me_and_cq_for_a_hashed_call() {
    use mfsk_app_shared_hosttest::session::Session;
    // what the boards pass (`apps/portable/src/engine.rs`, `rp2350-wifi/src/qso.rs`): the codec's verdict on `CQ CALL GRID`, by the general packer
    fn packs(call: &str, grid: &str) -> bool {
        pack77_message(
            format!("CQ {call} {grid}").trim_end(),
            &Pack77Options::new(),
        )
        .is_ok()
    }
    let now = 1_796_731_200_000;
    let run = |me: &str, cq: &str| {
        let mut s = Session::new();
        let a = s.command(&format!("me {me} PM95"), now, packs).unwrap();
        let b = s.command(cq, now, packs).map(|r| r.map(|_| ()));
        (a.map(|_| ()), b)
    };
    let (me, cq) = run("JA1ABC/2", "cq");
    assert!(me.is_ok(), "me JA1ABC/2: {me:?}");
    assert!(cq.unwrap().is_ok());
    let (_, cq) = run("JA1ABC/2", "cq POTA");
    assert!(cq.unwrap().is_err(), "a modifier for a /digit call");
    let (_, cq) = run("JA1ABC/2", "cq 123");
    assert!(cq.unwrap().is_err());
    let (me, cq) = run("JL1NIE", "cq POTA");
    assert!(
        me.is_ok() && cq.unwrap().is_ok(),
        "a standard call keeps its modifier"
    );
    let (me, _) = run("JL1NIE/P", "cq");
    assert!(me.is_ok());
}

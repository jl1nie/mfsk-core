// SPDX-License-Identifier: GPL-3.0-only
//! `msg::wspr::pack_message` against WSJT-X v3.3.0-beta13's own `wspr_pack_message` (tier A: bit-exact parity on a
//! vendored fixture; a missing fixture is a failure; #767 B3; #786: beta13 upper-cases the call field first, `76207a835`).
//!
//! `tests/fixtures/wspr_pack_beta13.tsv` is made by `scripts/wspr/gen_cases_c.sh` from `scripts/wspr/wspr_pack_c_oracle.c`, which calls
//! beta13's `lib/wsprd/wspr_pack.c` (built from the tag's `git archive` by `scripts/wspr/build_pack_c_oracle.sh`) on the messages of
//! `scripts/wspr/corpus.py` (`messages_beta13()`: the 2 226 of `messages()` and lower-case spellings of the call). Each row records what upstream does with one message: packs it (`ok`, with `ntype` and the 50 bits) or refuses it
//! (`reject`). Since `f28bd7b43` there is one packer, which refuses a malformed message: the Fortran aborts and the reads of uninitialised
//! memory of rc1's `wqencode` (215 + 66 of these messages) are gone, and so are the 292 messages rc1 packed that beta11 refuses.

#![cfg(feature = "wspr")]

use mfsk_core::msg::wspr::{WsprMessage, WsprPackError, pack_message, unpack};

struct Row {
    msg: String,
    status: String,
    ntype: i32,
    bits: String,
}

fn unescape(s: &str) -> String {
    let mut out = String::new();
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c == '\\' {
            match it.next() {
                Some('t') => out.push('\t'),
                Some(o) => out.push(o),
                None => out.push('\\'),
            }
        } else {
            out.push(c);
        }
    }
    out
}

fn fixture_text() -> String {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/wspr_pack_beta13.tsv"
    );
    std::fs::read_to_string(path).expect("tests/fixtures/wspr_pack_beta13.tsv is vendored")
}

fn rows() -> Vec<Row> {
    fixture_text()
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(|line| {
            let f: Vec<&str> = line.split('\t').collect();
            // The message holds no raw tab (escaped), so four columns.
            assert_eq!(f.len(), 4, "malformed fixture row: {line:?}");
            Row {
                msg: unescape(f[0]),
                status: f[1].to_string(),
                ntype: f[2].parse().unwrap(),
                bits: f[3].to_string(),
            }
        })
        .collect()
}

fn bit_string(bits: &[u8; 50]) -> String {
    bits.iter().map(|&b| char::from(b'0' + b)).collect()
}

#[test]
fn fixture_is_the_one_documented() {
    let text = fixture_text();
    let header: Vec<&str> = text.lines().take_while(|l| l.starts_with('#')).collect();
    assert!(
        header[0].contains("v3.3.0-beta13 (4f5ace673a93a90f91bd1cafe03e2eca001e1cb0)"),
        "{}",
        header[0]
    );
    let rows = rows();
    assert!(rows.len() > 2000, "{}", rows.len());
    for status in ["ok", "reject"] {
        assert!(rows.iter().any(|r| r.status == status), "{status}");
    }
}

/// **Fails if** `pack_message` packs a message `wspr_pack_message` refuses, refuses one it packs, or packs it to other bits or another `ntype`.
#[test]
fn pack_message_matches_wspr_pack_message() {
    let mut failures = Vec::new();
    let mut compared = 0;
    for r in rows() {
        let got = pack_message(&r.msg);
        match (r.status.as_str(), got) {
            ("ok", Ok(p)) => {
                compared += 1;
                if bit_string(&p.bits) != r.bits || p.ntype != r.ntype {
                    failures.push(format!(
                        "{:?}: want ntype {} {}, got {} {}",
                        r.msg,
                        r.ntype,
                        r.bits,
                        p.ntype,
                        bit_string(&p.bits)
                    ));
                }
            }
            ("reject", Err(_)) => {}
            (status, got) => failures.push(format!("{:?}: upstream {status}, got {got:?}", r.msg)),
        }
    }
    assert!(compared > 1000, "{compared}");
    assert!(
        failures.is_empty(),
        "{} mismatches:\n{}",
        failures.len(),
        failures
            .iter()
            .take(40)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

/// The `wsprd` oracle's answer (`tests/fixtures/wsprd_unpack_beta13.tsv`, see `tests/wsprd_unpack.rs`)
/// for a payload with an empty hash table: `Some(text)`, or `None` when `wsprd` prints nothing.
fn wsprd_prints(bits: &str) -> Option<String> {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/wsprd_unpack_beta13.tsv"
    );
    let text =
        std::fs::read_to_string(path).expect("tests/fixtures/wsprd_unpack_beta13.tsv is vendored");
    let line = text
        .lines()
        .filter(|l| !l.starts_with('#'))
        .find(|l| l.starts_with(bits) && l[50..].starts_with("\t-\t"))
        .unwrap_or_else(|| panic!("{bits} is not in the wsprd fixture"));
    let f: Vec<&str> = line.splitn(4, '\t').collect();
    (f[2] == "0").then(|| f[3].to_string())
}

/// Every accepted row reads back as `wsprd` prints it: `unpack` is the port of `wsprd`'s `unpk_`, compared row by row in `tests/wsprd_unpack.rs`; here the payloads `pack_message`
/// makes from the corpus are the inputs. (Until v3.3.0-beta11 this test also compared
/// the text with `wqdecode`'s; that encoder / decoder pair is gone from the decoder's path, and the differences it documented were `wsprd`'s own.)
#[test]
fn accepted_rows_unpack_to_what_wsprd_prints() {
    let (mut printed, mut unreadable) = (0, 0);
    let mut failures = Vec::new();
    for r in rows().into_iter().filter(|r| r.status == "ok") {
        let p = pack_message(&r.msg).unwrap();
        let oracle = wsprd_prints(&bit_string(&p.bits));
        let got = unpack(&p.bits).map(|m| {
            if let WsprMessage::Type3 { .. } = m {
                assert!(p.hashed_call.is_some());
            }
            m.to_string()
        });
        if got != oracle {
            failures.push(format!("{:?}: wsprd {oracle:?}, unpack {got:?}", r.msg));
        }
        match got {
            Some(_) => printed += 1,
            None => unreadable += 1,
        }
    }
    assert!(
        failures.is_empty(),
        "{}",
        failures[..failures.len().min(30)].join("\n")
    );
    // beta11's packer refuses what `unpk_` would refuse (a report in the grid slot, `CQ` as the call): every payload it makes reads back
    assert!(printed > 1000 && unreadable == 0, "{printed} {unreadable}");
}

#[test]
fn power_is_rounded_not_refused() {
    // 38 is sent as 37, 58 as 57, 61 as 60 (wqencode.f90:27-29).
    let a = pack_message("K1ABC FN42 37").unwrap();
    assert_eq!(pack_message("K1ABC FN42 38").unwrap(), a);
    assert_eq!(a.ntype, 37);
    assert_eq!(pack_message("K1ABC FN42 58").unwrap().ntype, 57);
    assert_eq!(pack_message("K1ABC FN42 61").unwrap().ntype, 60);
    assert_eq!(pack_message("K1ABC FN42 -5").unwrap().ntype, 0);
}

#[test]
fn error_variants() {
    use WsprPackError::*;
    let e = |t: &str| pack_message(t).unwrap_err();
    assert_eq!(e("K1ABC fn42 37"), BadGrid);
    // a call of 7 characters does not pack (`pack_base_call`: 3 to 6)
    assert_eq!(e("K1ABC.. FN42 37"), BadCall);
    assert_eq!(e("K1ABC FN42 xx"), BadPower);
    assert_eq!(e("K1ABC FN42"), BadPower);
    // one field is not a message (`count < 2`)
    assert_eq!(e("ONE"), NotWsprMessage);
    assert_eq!(e(""), NotWsprMessage);
    assert_eq!(e("<K1ABC FN42LX 37"), UnclosedHashedCall);
    // a hashed call of 13 characters (`<..>` is 15 of the 22 the message may have): `pack_hashed` takes at most 14 with the brackets
    assert_eq!(e("<ABCDEFGHIJKLM> FN42 3"), CallTooLong);
    // and a whole text of 23 characters or more is refused before any field is read
    assert_eq!(e("<ABCDEFGHIJKLM> FN42LX 37"), NotWsprMessage);
    assert_eq!(e("PJ4/ABC 37"), BadCall);
    assert_eq!(e("<K1ABC> ZZ 37"), BadGrid);
    let t3 = pack_message("<K1ABC> FN42LX 27").unwrap();
    assert_eq!(t3.ntype, -28);
    assert_eq!(t3.hashed_call.as_deref(), Some("K1ABC"));
    assert!(!BadPower.to_string().is_empty());
}

//! `Rs63_12::decode_native_erasures` against WSJT-X's own `decode_rs_int` (lib/ftrsd/decode_rs.c, v3.3.0-beta11; #767 class B, `8bda56e12` / `039429674`): the same accept / refuse
//! decision, and on accept the same corrected information symbols and error count, for valid and invalid erasure lists.
//!
//! beta11 validates its arguments before the syndromes: `nroots` outside `0..=51`, `no_eras` outside `0..=nroots`, a null `eras_pos` with `no_eras > 0`, or an erasure position
//! outside `0..NN` returns `-1`; beta6 read `eras_pos` unchecked. So an out-of-range erasure on an **error-free** word is a refusal now (beta6: the syndrome was zero, success), and with errors it
//! no longer reaches `NN - 1 - pos` (a negative index in C, a `u32` underflow here). Duplicates are not refused (only the range is), nor are positions that make `2 * errors + erasures` too large: those
//! fail in the Berlekamp-Massey / Chien stages as before.
//!
//! The records (`tests/fixtures/rs_erasures/in.bin`, written by [`write_inputs`], `-- --ignored`) are codewords of random messages with errors and erasure lists of eight kinds (clean, errors up to
//! and past the bound, valid erasures with errors, out-of-range positions on clean and on damaged words, too many erasures, duplicates); the outputs (`out.bin`) are the C's, from
//! `scripts/rs/build_oracle.sh` (beta11, built from `git archive`) and `rs_erasure_oracle in.bin out.bin`. **Fails if** the port's decision differs on any record.

use mfsk_core::fec::Rs63_12;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/rs_erasures");
const COUNT: usize = 800;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    /// `k` distinct positions in `0..63`.
    fn distinct(&mut self, k: usize) -> Vec<usize> {
        let mut all: Vec<usize> = (0..63).collect();
        for i in 0..k {
            let j = i + self.below(63 - i);
            all.swap(i, j);
        }
        all.truncate(k);
        all
    }
}

/// One record: the received word and the erasure list.
fn record(rng: &mut Rng, rs: &Rs63_12, i: usize) -> ([u8; 63], Vec<u32>) {
    let mut info = [0u8; 12];
    for s in info.iter_mut() {
        *s = rng.below(64) as u8;
    }
    let mut word = rs.encode_native(&info);
    let damage = |rng: &mut Rng, word: &mut [u8; 63], avoid: &[usize], e: usize| {
        let mut done = 0;
        while done < e {
            let p = rng.below(63);
            if avoid.contains(&p) {
                continue;
            }
            word[p] ^= 1 + rng.below(63) as u8;
            done += 1;
        }
    };
    let mut eras: Vec<u32> = Vec::new();
    match i % 8 {
        // clean, no erasures
        0 => {}
        // errors within the bound
        1 => {
            let e = 1 + rng.below(25);
            damage(rng, &mut word, &[], e);
        }
        // errors up to and past the bound (uncorrectable or miscorrected)
        2 => {
            let e = 20 + rng.below(20);
            damage(rng, &mut word, &[], e);
        }
        // valid erasures (the erased symbols are damaged too) with errors elsewhere
        3 => {
            let k = 1 + rng.below(30);
            let pos = rng.distinct(k);
            for &p in &pos {
                word[p] ^= 1 + rng.below(63) as u8;
            }
            let e = rng.below((51 - k) / 2 + 1);
            damage(rng, &mut word, &pos, e);
            eras = pos.iter().map(|&p| p as u32).collect();
        }
        // out-of-range positions on a clean word, alone or after valid ones
        4 => {
            let valid = rng.below(4);
            eras = rng.distinct(valid).iter().map(|&p| p as u32).collect();
            eras.push([63, 64, 100, 1000, 65_535][rng.below(5)]);
        }
        // out-of-range on a damaged word
        5 => {
            let e = 1 + rng.below(10);
            damage(rng, &mut word, &[], e);
            let valid = rng.below(4);
            eras = rng.distinct(valid).iter().map(|&p| p as u32).collect();
            let at = rng.below(eras.len() + 1);
            let bad = [63, 70, 200, 4096][rng.below(4)];
            eras.insert(at, bad);
        }
        // more erasures than the code has parity, and just under
        6 => {
            let k = 45 + rng.below(19);
            let pos = rng.distinct(k);
            for &p in pos.iter().take(5) {
                word[p] ^= 1 + rng.below(63) as u8;
            }
            eras = pos.iter().map(|&p| p as u32).collect();
        }
        // duplicates
        _ => {
            let e = rng.below(6);
            damage(rng, &mut word, &[], e);
            let p = rng.below(63) as u32;
            eras = vec![p, p];
            if rng.below(2) == 0 {
                eras.push(rng.below(63) as u32);
            }
        }
    }
    (word, eras)
}

/// Writes `tests/fixtures/rs_erasures/in.bin` (the format of `scripts/rs/rs_erasure_oracle.c`).
#[test]
#[ignore = "writes the fixture's input: run by hand, then run rs_erasure_oracle on it (module docs)"]
fn write_inputs() {
    let rs = Rs63_12::new();
    let mut rng = Rng(0x5eed_0063_0012_0051);
    let mut out = Vec::new();
    out.extend_from_slice(&(COUNT as i32).to_le_bytes());
    for i in 0..COUNT {
        let (word, eras) = record(&mut rng, &rs, i);
        assert!(eras.len() <= 64);
        for &s in &word {
            out.extend_from_slice(&i32::from(s).to_le_bytes());
        }
        out.extend_from_slice(&(eras.len() as i32).to_le_bytes());
        for k in 0..64 {
            out.extend_from_slice(&(eras.get(k).copied().unwrap_or(0) as i32).to_le_bytes());
        }
    }
    let dir = std::env::var("RS_ERASURES_OUT").unwrap_or_else(|_| DIR.into());
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(format!("{dir}/in.bin"), out).unwrap();
}

fn i32_at(b: &[u8], at: usize) -> i32 {
    i32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}

#[test]
fn erasure_decisions_match_upstream() {
    let d = std::fs::read(format!("{DIR}/in.bin")).unwrap();
    let o = std::fs::read(format!("{DIR}/out.bin")).unwrap();
    assert_eq!(i32_at(&d, 0) as usize, COUNT);
    let (ri, ro) = (4 * (63 + 1 + 64), 4 * (1 + 63));
    assert_eq!(d.len(), 4 + COUNT * ri);
    assert_eq!(o.len(), COUNT * ro);
    let rs = Rs63_12::new();
    let (mut accepted, mut refused, mut refused_by_validation, mut mismatches) =
        (0, 0, 0, Vec::new());
    for r in 0..COUNT {
        let q = &d[4 + r * ri..4 + (r + 1) * ri];
        let mut word = [0u8; 63];
        for (k, w) in word.iter_mut().enumerate() {
            *w = i32_at(q, 4 * k) as u8;
        }
        let no_eras = i32_at(q, 4 * 63) as usize;
        let eras: Vec<u32> = (0..no_eras)
            .map(|k| i32_at(q, 4 * (64 + k)) as u32)
            .collect();
        let want_ret = i32_at(&o[r * ro..], 0);
        let got = rs.decode_native_erasures(&word, &eras);
        let ok = match (&got, want_ret) {
            (None, -1) => true,
            (Some((info, n)), ret) if ret >= 0 => {
                *n as i32 == ret
                    && (0..12).all(|k| i32::from(info[k]) == i32_at(&o[r * ro..], 4 * (1 + k)))
            }
            _ => false,
        };
        if want_ret < 0 {
            refused += 1;
            if eras.iter().any(|&p| p >= 63) {
                refused_by_validation += 1;
            }
        } else {
            accepted += 1;
        }
        if !ok {
            mismatches.push(format!(
                "record {r} (kind {}): C returned {want_ret}, port {:?}, erasures {eras:?}",
                r % 8,
                got.map(|(_, n)| n)
            ));
        }
    }
    assert!(
        mismatches.is_empty(),
        "{} of {COUNT} records differ from beta11's decode_rs_int; first: {:?}",
        mismatches.len(),
        &mismatches[..mismatches.len().min(4)]
    );
    // the fixture exercises what it is for: both outcomes, and the validation refusals among them
    assert!(
        accepted > 150 && refused > 150,
        "{accepted} accepted, {refused} refused"
    );
    assert!(refused_by_validation > 80, "{refused_by_validation}");
}

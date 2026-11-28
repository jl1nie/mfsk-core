//! Generator of the OSD inputs that **miss a pivot** (WSJT-X v3.3.0-beta11's `08534063d` / `fd0fe8fc6`, issue #767, class B): `#[ignore]`d, run by hand to write
//! `osd174_91_pivot_in.bin` and `osd240_101_pivot_in.bin` (the format of `scripts/osd-upstream/run.sh`), whose oracle outputs (`..._pivot_out.bin`, from beta11's own
//! Fortran) `tests/osd_upstream_fixture.rs` pins.
//!
//! Why these inputs: the OSD's pivot search looks only in columns `id..k+20` of the reliability order. A codeword of weight `w <= N - (k + 20)` whose support is
//! the **least reliable** `w` positions vanishes on the `k + 20` most reliable columns, so those columns do not span the `k`-dimensional message space and some row finds
//! no pivot: the basis is nonsystematic and the distance shortcut (`d1 + sum(e2 * absrx(k+1:N))`, which charges only for the intended flips) misstates it. Real LLRs
//! almost never do this; a low-weight codeword is the way to make them. The sign pattern follows a random valid codeword with a few flips, so the order-0 word is
//! near a codeword and the candidates have something to be better than.
//!
//! Run: `OSD_PIVOT_OUT=<dir> cargo test -p mfsk-core --release --test osd_pivot_gen -- --ignored --nocapture`, then
//! `scripts/osd-upstream/run.sh <beta11 lib> 174 <dir>/osd174_91_pivot_in.bin <out>` (and `240`), and the same on rc1 to see which records the fix changes.

use mfsk_core::fec::ldpc::bp::append_crc14;
use mfsk_core::fec::ldpc::bp::check_crc14;
use mfsk_core::fec::ldpc::osd::{PartialCrc, ldpc_encode_generic};
use mfsk_core::fec::ldpc::osd_npre::{NDEEP2_174_91, NDEEP3_174_91, NpreDepth, osd_npre};
use mfsk_core::fec::ldpc::params::LdpcParams;
use mfsk_core::fec::ldpc::{Ldpc174_91Params, Ldpc240_101Params};
use mfsk_core::fec::ldpc240_101::append_crc24;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn unit(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

/// `count` records for the code `P` at message dimension `kdim` (OSD's `k`: 91 for both), with the low-weight codewords `rows` (message-bit positions whose unit vector is a
/// codeword of the subcode) as the missed-pivot cases, and one in five plain records as the control.
fn records<P: LdpcParams>(
    kdim: usize,
    rows: std::ops::Range<usize>,
    count: usize,
    seed: u64,
    with_crc: fn(&[u8; 77]) -> Vec<u8>,
) -> Vec<u8> {
    let (n, kfull) = (P::N, P::K);
    let mut rng = Rng(seed);
    // the low-weight codewords: unit message vectors of the subcode
    let mut low: Vec<Vec<u8>> = Vec::new();
    for r in rows {
        let mut info = vec![0u8; kfull];
        info[r] = 1;
        let mut cw = vec![0u8; n];
        ldpc_encode_generic::<P>(&info, &mut cw);
        let w = cw.iter().filter(|&&b| b == 1).count();
        if w <= n - (kdim + 20) {
            low.push(cw);
        }
    }
    assert!(
        !low.is_empty(),
        "no codeword light enough: window n-(k+20) = {}",
        n - (kdim + 20)
    );
    println!(
        "code N={n}: {} light codewords, weights {:?}",
        low.len(),
        low.iter()
            .map(|c| c.iter().filter(|&&b| b == 1).count())
            .collect::<Vec<_>>()
    );
    let mut out = Vec::new();
    out.extend_from_slice(&(count as i32).to_le_bytes());
    for i in 0..count {
        let control = i % 5 == 4;
        // a random **message with its CRC** to take the signs from: its codeword is one the CRC accepts, so a winner that is that codeword decodes
        let mut msg = [0u8; 77];
        for b in msg.iter_mut() {
            *b = (rng.next() & 1) as u8;
        }
        let info = with_crc(&msg);
        let mut x = vec![0u8; n];
        ldpc_encode_generic::<P>(&info, &mut x);
        let support: Vec<bool> = if control {
            vec![false; n]
        } else {
            low[rng.below(low.len())].iter().map(|&b| b == 1).collect()
        };
        let mut llr = vec![0f32; n];
        for j in 0..n {
            let mag = if support[j] {
                0.05 + 0.95 * rng.unit()
            } else {
                1.0 + 11.0 * rng.unit()
            };
            let flip = rng.below(40) == 0 || support[j] && rng.below(2) == 0;
            // the library's convention: a set bit is a positive LLR (`hd = llr >= 0`)
            let bit = x[j] ^ u8::from(flip);
            llr[j] = if bit == 1 { mag } else { -mag };
        }
        let ndeep: i32 = if i % 2 == 0 { 2 } else { 3 };
        let mut mask = vec![0i8; n];
        if i % 4 == 3 {
            for _ in 0..3 {
                mask[rng.below(kdim)] = 1;
            }
        }
        out.extend_from_slice(&ndeep.to_le_bytes());
        out.extend(mask.iter().map(|&b| b as u8));
        for v in &llr {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out
}

#[test]
#[ignore = "writes fixtures: run by hand (module docs)"]
fn write_pivot_inputs() {
    let dir = std::env::var("OSD_PIVOT_OUT").unwrap_or_else(|_| "/tmp".into());
    // (174,91): every one of the 91 message bits is a unit vector of the subcode (k = 91: no CRC cascaded)
    let a = records::<Ldpc174_91Params>(91, 0..91, 300, 0x1741_9100_0001, |m| {
        append_crc14(m).to_vec()
    });
    std::fs::write(format!("{dir}/osd174_91_pivot_in.bin"), a).unwrap();
    // (240,101) at Keff = 91: message bits 77..91 are free (their unit vectors have zeros at the cascaded CRC bits 91..101)
    let b = records::<Ldpc240_101Params>(91, 77..91, 200, 0x2401_0100_0001, |m| {
        append_crc24(m).to_vec()
    });
    std::fs::write(format!("{dir}/osd240_101_pivot_in.bin"), b).unwrap();
}

/// Sanity of the generator itself (not a fixture check): the control records (one in five, no light codeword) must be decodable by the port, or the signs are wrong.
#[test]
#[ignore = "reads the files write_pivot_inputs wrote"]
fn controls_decode() {
    let dir = std::env::var("OSD_PIVOT_OUT").unwrap_or_else(|_| "/tmp".into());
    for (name, n) in [("osd174_91", 174usize), ("osd240_101", 240)] {
        let d = std::fs::read(format!("{dir}/{name}_pivot_in.bin")).unwrap();
        let count = i32::from_le_bytes(d[0..4].try_into().unwrap()) as usize;
        let ri = 4 + n + 4 * n;
        let (mut dec_ctrl, mut n_ctrl, mut dec_low, mut n_low) = (0, 0, 0, 0);
        for i in 0..count {
            let r = &d[4 + i * ri..4 + (i + 1) * ri];
            let ndeep = i32::from_le_bytes(r[0..4].try_into().unwrap());
            let mask: Vec<bool> = r[4..4 + n].iter().map(|&b| b != 0).collect();
            let llr: Vec<f32> = r[4 + n..]
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| f32::from_le_bytes(*c))
                .collect();
            let mask = mask.iter().any(|&b| b).then_some(&mask[..]);
            let got = if n == 174 {
                let depth = if ndeep == 3 {
                    NDEEP3_174_91
                } else {
                    NDEEP2_174_91
                };
                osd_npre::<Ldpc174_91Params>(&llr, depth, None, mask, Some(check_crc14)).is_some()
            } else {
                let depth = NpreDepth {
                    ntheta: 12,
                    npre2: ndeep == 3,
                    ntau: 14,
                };
                let pc = PartialCrc {
                    keff: 91,
                    with_crc: append_crc24,
                };
                let ok = |info: &[u8]| {
                    let mut m = [0u8; 77];
                    m.copy_from_slice(&info[..77]);
                    append_crc24(&m)[..] == info[..101]
                };
                osd_npre::<Ldpc240_101Params>(&llr, depth, Some(pc), mask, Some(ok)).is_some()
            };
            if i % 5 == 4 {
                n_ctrl += 1;
                dec_ctrl += usize::from(got);
            } else {
                n_low += 1;
                dec_low += usize::from(got);
            }
        }
        println!(
            "{name}: controls decode {dec_ctrl}/{n_ctrl}, light-codeword records {dec_low}/{n_low}"
        );
    }
}

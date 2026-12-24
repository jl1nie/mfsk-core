// SPDX-License-Identifier: GPL-3.0-only
//! The clock trimmed from the band's own DTs, over the mock IC-705 in real time. Its own test binary: the clock offset is one value for the process, and this sets it.

mod common;
use common::{engine_over_the_network_with, load, next_boundary, reference};
use mfsk_portable::air::{Proto, WavAir, to_8k};
use mfsk_portable::clock::{offset_ns, set_offset_ns};
use mfsk_portable::mockradio::{MockRadio, World};

/// The machine's clock is set 0.45 s behind (the offset starts at -0.45 s). A recorded slot of 20 stations repeats every 15 s; each round the median DT of the decodes moves the
/// offset, until the DTs are what the recording has on a clock that is right.
#[test]
#[ignore = "real time: about 2 minutes"]
fn a_clock_that_is_wrong_is_walked_back_by_the_dts_of_what_is_decoded() {
    let a12 = load("191111_110615.wav");
    let want = reference(&a12);
    let mut ref_dt: Vec<f32> = want.iter().map(|(_, d)| *d).collect();
    ref_dt.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let ref_median = ref_dt[ref_dt.len() / 2];
    let world = World {
        air: Box::new(WavAir::from_slots(vec![to_8k(&a12)])),
        proto: Proto::Ft8,
    };
    let mock = MockRadio::start_with_world("user", "secret", world);
    // a radio without a GPS to ask: nothing holds the trim
    let mut e = engine_over_the_network_with(&mock, false);
    e.dt_trim = true;
    set_offset_ns(-450_000_000);
    let mut slot = next_boundary(15_000, 2_000);
    let mut seen = vec![];
    for _ in 0..5 {
        let before = e.decode_dt.len();
        e.step_slot(slot);
        slot += 15_000;
        let mut d: Vec<f32> = e.decode_dt[before..].to_vec();
        d.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let m = d.get(d.len() / 2).copied().unwrap_or(f32::NAN);
        seen.push((m, offset_ns() as f64 / 1e9));
        println!(
            "slot: {} decodes, median DT {m:+.3} s offset {:+.3} s",
            d.len(),
            offset_ns() as f64 / 1e9
        );
    }
    // the recording is a real WSJT-X slot whose stations sit about +0.95 s in our grid (its own median DT, `reference`): the trim takes the median to where an exactly placed frame
    // reads (the decoder's -0.025 s for FT8), whatever the offset it has to reach, and stops there
    let (last, _) = *seen.last().unwrap();
    assert!(
        (last - Proto::Ft8.dt_bias()).abs() < 0.05,
        "the last slot's median DT {last} s, not the bias {}",
        Proto::Ft8.dt_bias()
    );
    // two rounds are not a step into the stops: the offset changed by what the first slot's median said, and then by less
    let first = seen[0].1;
    assert!(
        first < -0.45,
        "the first correction went the wrong way: {first}"
    );
    let _ = ref_median;
}

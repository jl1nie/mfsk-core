// SPDX-License-Identifier: GPL-3.0-only
//! `dt_scatter FILE.wav...`: how the stations of a recorded FT8 slot scatter in DT around the slot's median, and how far the median of three of them can lie from it: what the
//! clock guard's limits (`clock::Discipline`) are judged against. The faithful decoder at 12 kHz; prints one line per slot and the pooled percentiles.
use mfsk_core::decoder::{AnyDecoder, Audio, SlotInput};
use mfsk_core::registry::Mode;
use mfsk_portable::air::{Rng, read_wav_12k};

fn pct(v: &[f32], p: f64) -> f32 {
    v[((v.len() - 1) as f64 * p).round() as usize]
}

fn main() {
    let (mut dev, mut med3) = (vec![], vec![]);
    let mut slots: Vec<Vec<f32>> = vec![];
    for f in std::env::args().skip(1) {
        let Some(a) = std::fs::read(&f).ok().and_then(|b| read_wav_12k(&b)) else {
            eprintln!("{f}: not 12 kHz mono 16-bit");
            continue;
        };
        let mut d = AnyDecoder::with_defaults(Mode::Ft8);
        let r = d.decode(&SlotInput::new(Audio::I16(&a)));
        let mut dt: Vec<f32> = r.rows.iter().map(|r| r.decoded.dt_sec).collect();
        if dt.len() < 8 {
            continue;
        }
        dt.sort_by(f32::total_cmp);
        let m = dt[dt.len() / 2];
        println!(
            "{:3} decodes, median {m:+.2}, min {:+.2}, max {:+.2}  {}",
            dt.len(),
            dt[0],
            dt[dt.len() - 1],
            f.rsplit('/').next().unwrap_or("")
        );
        dev.extend(dt.iter().map(|x| (x - m).abs()));
        slots.push(dt.clone());
        for i in 0..dt.len() {
            for j in i + 1..dt.len() {
                for k in j + 1..dt.len() {
                    // sorted: the middle one is the median of the three
                    med3.push((dt[j] - m).abs());
                    let _ = k;
                }
            }
        }
    }
    dev.sort_by(f32::total_cmp);
    med3.sort_by(f32::total_cmp);
    for (name, v) in [("one station", &dev), ("median of three", &med3)] {
        if !v.is_empty() {
            println!(
                "{name}: |DT - slot median| 50 % {:.2}, 90 % {:.2}, 95 % {:.2}, 99 % {:.2}, max {:.2} s (n {})",
                pct(v, 0.5),
                pct(v, 0.9),
                pct(v, 0.95),
                pct(v, 0.99),
                pct(v, 1.0),
                v.len()
            );
        }
    }
    // an agreement rule on `n` stations drawn from a slot: the median is taken only if `need` of them lie within `w` of it
    let mut rng = Rng::new(7);
    for n in [3usize, 4, 5, 6, 8, 12, 16] {
        for (w, share) in [(9.0f32, 0.0f32), (0.15, 0.501), (0.15, 0.601), (0.15, 0.75)] {
            let need = (share * n as f32).ceil() as usize;
            let (mut kept, mut all) = (vec![], 0usize);
            for s in slots.iter().filter(|s| s.len() >= n) {
                let m = s[s.len() / 2];
                for _ in 0..4_000 {
                    let mut x = s.clone();
                    for i in 0..n {
                        let j = i + ((rng.gauss().abs() * 1e6) as usize) % (x.len() - i);
                        x.swap(i, j);
                    }
                    let mut t = x[..n].to_vec();
                    t.sort_by(f32::total_cmp);
                    let med = t[n / 2];
                    all += 1;
                    if t.iter().filter(|d| (**d - med).abs() <= w).count() >= need {
                        kept.push((med - m).abs());
                    }
                }
            }
            kept.sort_by(f32::total_cmp);
            println!(
                "{n} stations, {need} within {w:.2} s: taken {:.0} %, off by 90 % {:.2}, 99 % {:.2}, max {:.2} s",
                100.0 * kept.len() as f64 / all as f64,
                pct(&kept, 0.9),
                pct(&kept, 0.99),
                pct(&kept, 1.0)
            );
        }
    }
}

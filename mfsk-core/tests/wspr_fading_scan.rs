//! A scan for the decode-level effect of WSJT-X v3.3.0-beta11's fifth demodulation trial (the seven-symbol fading likelihood; #767 A2): `#[ignore]`d, run by hand.
//!
//! `write_wavs` writes `s<seed>_m<-snr>.wav` into `$WSPR_FADE_DIR` (`WSPR_FADE_SEEDS`, default 16 seeds; `WSPR_FADE_SNRS`, default `-24,-26,-28,-30`; **`-90` makes noise-only slots**; the
//! 200 recordings of `docs/notes/WSJTX_BETA11_PORT.md` are 40 seeds at `-29,-30,-31,-32,-33`, its noise-only ones 60 seeds at `-90`): 120 s at 12 kHz, noise (sigma 3000, `i16` units) and one `K1ABC FN42 37` at 1500 Hz from 1 s in,
//! at `snr` dB in 2500 Hz, **multiplied by a slowly varying complex gain** (Rayleigh-like: two lowpass Gaussian processes of six sinusoids each, below 0.3 Hz), the
//! channel the trial is built for. `decode_wavs` decodes every `*.wav` of the directory and writes `<name>.port.txt` (wsprd's stdout lines): as `wsprd` with no options does
//! (`WsprExtras::wsprd()`, the default here), or, with `WSPR_FADE_EXTRAS=default`, **through this crate's default extras** (its own OSD and float RMS gate), and with
//! `WSPR_FADE_TABLE=1` from a callsign table that holds `K1ABC`, `W1AW` and `JA1ZZZ` (an OSD codeword is accepted only for a call the table has). Run `wsprd` of beta6 and of
//! beta11 on the same files, as `docs/notes/WSJTX_BETA11_PORT.md` shows, and count the decodes of each.
//! The generator uses `f64` `sin` / `cos`: the files are for this scan, not fixtures.

use std::path::PathBuf;

use mfsk_core::Wspr;
use mfsk_core::decoder::{DecodeParams, Decoder, SlotInput, WsprExtras};
use mfsk_core::msg::wspr::pack_message;
use mfsk_core::wspr::encode_channel_symbols;
use mfsk_core::wspr::wsprd_fmt;

const RATE: usize = 12_000;
const SECONDS: usize = 120;
const SIGMA: f64 = 3000.0;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn unit(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u, v) = (self.unit(), self.unit());
        (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
    }
}

/// Six random sinusoids below 0.3 Hz, unit variance: a slowly varying Gaussian process.
fn slow(rng: &mut Rng) -> impl Fn(f64) -> f64 + use<> {
    let parts: Vec<(f64, f64, f64)> = (0..6)
        .map(|_| {
            (
                0.03 + 0.27 * rng.unit(),
                rng.unit() * std::f64::consts::TAU,
                1.0,
            )
        })
        .collect();
    move |t| {
        parts
            .iter()
            .map(|&(f, p, a)| a * (2.0 * std::f64::consts::PI * f * t + p).cos())
            .sum::<f64>()
            / 3.0f64.sqrt()
    }
}

fn wav(seed: u64, snr_db: f64) -> Vec<i16> {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let tones = encode_channel_symbols(&pack_message("K1ABC FN42 37").expect("pack").bits);
    let amp = (2.0 * 10f64.powf(snr_db / 10.0) * SIGMA * SIGMA * 2500.0 / 6000.0).sqrt();
    let (gx, gy) = (slow(&mut rng), slow(&mut rng));
    let n = RATE * SECONDS;
    let mut out = vec![0f64; n];
    let (sps, df) = (8192usize, 12_000.0 / 8192.0);
    let start = RATE;
    let mut phase = 0f64;
    for (sym, &t) in tones.iter().enumerate() {
        let f = 1500.0 + (f64::from(t) - 1.5) * df;
        for k in 0..sps {
            let i = start + sym * sps + k;
            if i >= n {
                break;
            }
            let time = i as f64 / RATE as f64;
            let (x, y) = (gx(time), gy(time));
            let (mag, arg) = ((x * x + y * y).sqrt(), y.atan2(x));
            out[i] += amp * mag * (phase + arg).cos();
            phase += 2.0 * std::f64::consts::PI * f / RATE as f64;
        }
    }
    out.iter()
        .map(|&s| (s + SIGMA * rng.gauss()).round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

fn wav_bytes(samples: &[i16]) -> Vec<u8> {
    let n = (samples.len() * 2) as u32;
    let mut b = Vec::with_capacity(44 + n as usize);
    b.extend_from_slice(b"RIFF");
    b.extend_from_slice(&(36 + n).to_le_bytes());
    b.extend_from_slice(b"WAVEfmt ");
    b.extend_from_slice(&16u32.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&(RATE as u32).to_le_bytes());
    b.extend_from_slice(&(RATE as u32 * 2).to_le_bytes());
    b.extend_from_slice(&2u16.to_le_bytes());
    b.extend_from_slice(&16u16.to_le_bytes());
    b.extend_from_slice(b"data");
    b.extend_from_slice(&n.to_le_bytes());
    for s in samples {
        b.extend_from_slice(&s.to_le_bytes());
    }
    b
}

fn dir() -> PathBuf {
    PathBuf::from(std::env::var("WSPR_FADE_DIR").expect("WSPR_FADE_DIR"))
}

#[test]
#[ignore = "writes files: run by hand (module docs)"]
fn write_wavs() {
    let seeds: u64 = std::env::var("WSPR_FADE_SEEDS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(16);
    std::fs::create_dir_all(dir()).unwrap();
    let snrs: Vec<i32> = std::env::var("WSPR_FADE_SNRS")
        .ok()
        .map_or(vec![-24, -26, -28, -30], |v| {
            v.split(',').map(|x| x.parse().unwrap()).collect()
        });
    for snr in snrs {
        for seed in 1..=seeds {
            let name = format!("s{seed}_m{}.wav", -snr);
            std::fs::write(
                dir().join(name),
                wav_bytes(&wav(seed * 7 + 1000, f64::from(snr))),
            )
            .unwrap();
        }
    }
}

#[test]
#[ignore = "reads the files write_wavs wrote"]
fn decode_wavs() {
    let mut names: Vec<_> = std::fs::read_dir(dir())
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == "wav"))
        .collect();
    names.sort();
    for p in names {
        let bytes = std::fs::read(&p).unwrap();
        let samples: Vec<i16> = bytes[44..]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| i16::from_le_bytes(*c))
            .collect();
        let mut d = Decoder::<Wspr>::new(DecodeParams::for_band((1400.0, 1620.0)));
        if std::env::var("WSPR_FADE_EXTRAS").as_deref() != Ok("default") {
            d = d.with_extras(WsprExtras::wsprd());
        }
        if std::env::var("WSPR_FADE_TABLE").is_ok() {
            for (callsign, grid, power_dbm) in [
                ("K1ABC", "FN42", 37i32),
                ("W1AW", "FN31", 30),
                ("JA1ZZZ", "PM95", 20),
            ] {
                d.state_mut()
                    .table_mut()
                    .record(&mfsk_core::msg::WsprMessage::Type1 {
                        callsign: callsign.into(),
                        grid: grid.into(),
                        power_dbm,
                    });
            }
        }
        let rows = d.decode(&SlotInput::i16(&samples)).rows;
        let results: Vec<_> = rows.into_iter().map(|r| r.native).collect();
        let mut out = String::new();
        for r in wsprd_fmt::in_wsprd_order(&results, 0.0) {
            out += &wsprd_fmt::stdout_line(r, "0000", 0.0);
        }
        std::fs::write(p.with_extension("port.txt"), out).unwrap();
    }
}

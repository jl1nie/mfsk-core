//! `truth.tsv` of the per-use tier-C corpora: what each file holds. Two layouts, told apart by the header:
//! `scripts/gen_q65_usecase_wavs.py` (Q65, one row a file, a trailing `others` column) and `scripts/gen_usecase_wavs.py` (every
//! other protocol, one row per (file, station): `file station msg freq_hz dt_s snr_db ...`). A sequence's periods
//! (`..._p<k>`) share their base's rows.

use std::collections::HashMap;
use std::path::Path;

#[derive(Clone, Debug)]
pub struct Truth {
    pub msg: String,
    pub freq_hz: f32,
    /// How far a decode's frequency may be from `freq_hz` and still be this signal (a drift moves the tones).
    pub tol_hz: f32,
    /// The station's SNR in 2500 Hz as injected (0 in the Q65 layout, whose file name carries it).
    pub snr_db: f32,
    pub my: String,
    pub his: String,
    pub grid: String,
    /// The other stations of the file: their messages are not unexpected decodes.
    pub others: Vec<String>,
}

fn rows(dir: &Path) -> HashMap<String, Vec<Truth>> {
    let text = std::fs::read_to_string(dir.join("truth.tsv")).unwrap_or_else(|e| {
        panic!("{dir:?}/truth.tsv: {e} (scripts/gen_usecase_wavs.py or gen_q65_usecase_wavs.py)")
    });
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap_or("").split('\t').collect();
    let col = |n: &str| head.iter().position(|h| *h == n);
    let (c_file, c_msg, c_freq, c_tol) = (
        col("file").unwrap(),
        col("msg").unwrap(),
        col("freq_hz").unwrap(),
        col("tol_hz").unwrap(),
    );
    let (c_snr, c_my, c_his, c_grid, c_others) = (
        col("snr_db"),
        col("mycall").or(col("my")),
        col("hiscall").or(col("his")),
        col("grid"),
        col("others"),
    );
    let mut out: HashMap<String, Vec<Truth>> = HashMap::new();
    for l in lines {
        let c: Vec<&str> = l.split('\t').collect();
        if c.len() <= c_tol {
            continue;
        }
        let at = |i: Option<usize>| i.and_then(|i| c.get(i)).copied().unwrap_or("");
        out.entry(c[c_file].to_string()).or_default().push(Truth {
            msg: c[c_msg].to_string(),
            freq_hz: c[c_freq].parse().unwrap(),
            tol_hz: c[c_tol].parse().unwrap(),
            snr_db: at(c_snr).parse().unwrap_or(0.0),
            my: at(c_my).to_string(),
            his: at(c_his).to_string(),
            grid: at(c_grid).to_string(),
            others: at(c_others)
                .split(';')
                .filter(|o| !o.is_empty())
                .map(|o| o.split('@').next().unwrap().to_string())
                .collect(),
        });
    }
    out
}

/// One station a file (the Q65 layout, and the single-station tasks of the others): `others` holds the file's other stations.
pub fn load(dir: &Path) -> HashMap<String, Truth> {
    rows(dir)
        .into_iter()
        .map(|(f, v)| {
            let mut t = v[0].clone();
            t.others.extend(v[1..].iter().map(|r| r.msg.clone()));
            (f, t)
        })
        .collect()
}

/// Every station of a file, in `station` order (a crowded or beacon file).
pub fn load_stations(dir: &Path) -> HashMap<String, Vec<Truth>> {
    rows(dir)
}

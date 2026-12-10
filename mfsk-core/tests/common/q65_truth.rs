//! `truth.tsv` of the Q65 use-case corpora (`scripts/gen_q65_usecase_wavs.py`): what each file holds. A sequence's row is named
//! by its base (`..._s<NN>`), the periods `..._p<k>` share it.

use std::collections::HashMap;
use std::path::Path;

pub struct Truth {
    pub msg: String,
    pub freq_hz: f32,
    /// How far a decode's frequency may be from `freq_hz` and still be this signal (a drift moves the tones).
    pub tol_hz: f32,
    pub my: String,
    pub his: String,
    pub grid: String,
    /// The other stations of a crowded file: their messages are not unexpected decodes.
    pub others: Vec<String>,
}

pub fn load(dir: &Path) -> HashMap<String, Truth> {
    let text = std::fs::read_to_string(dir.join("truth.tsv"))
        .unwrap_or_else(|e| panic!("{dir:?}/truth.tsv: {e} (scripts/gen_q65_usecase_wavs.py)"));
    text.lines()
        .skip(1)
        .filter_map(|l| {
            let c: Vec<&str> = l.split('\t').collect();
            // file msg freq dt spread drift tol my his grid others
            (c.len() == 11).then(|| {
                (
                    c[0].to_string(),
                    Truth {
                        msg: c[1].to_string(),
                        freq_hz: c[2].parse().unwrap(),
                        tol_hz: c[6].parse().unwrap(),
                        my: c[7].to_string(),
                        his: c[8].to_string(),
                        grid: c[9].to_string(),
                        others: c[10]
                            .split(';')
                            .filter(|o| !o.is_empty())
                            .map(|o| o.split('@').next().unwrap().to_string())
                            .collect(),
                    },
                )
            })
        })
        .collect()
}

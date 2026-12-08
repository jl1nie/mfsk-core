// SPDX-License-Identifier: GPL-3.0-only
//! The log on disk (the SD card on the board): one ADIF file per activation and one `ALL.TXT` per UTC day, appended record by record and synced, so a cut of power
//! loses at most the record being written. The formats are `mfsk-app-shared`'s `adif.rs` and `all_txt.rs` (WSJT-X's layouts), the same pure code the Pico's firmware will use.
//!
//! **A missing, full or pulled card must not stop the radio**: every write that fails is counted in [`Logbook::errors`] and reported, and the decoding and the QSO machines go
//! on. The directory is created at the first write, not at start, so a card that is not there yet is not an error until something is to be written.
//!
//! Files: `activation-YYYYMMDD-HHMMSS-CALL.adi` (named by the first contact's start; `/` in the call becomes `_`) and `ALL-YYYYMMDD.TXT`. Both match what `GET /logs/<name>`
//! serves, and nothing else in the directory does.

use std::fs::{self, OpenOptions};
use std::io::Write as _;
use std::path::{Path, PathBuf};

use mfsk_app_shared_hosttest::adif::{self, Qso};
use mfsk_app_shared_hosttest::civil_time::civil_from_unix;

pub struct Logbook {
    dir: PathBuf,
    /// The current activation's file name; `None` until its first contact (and again after [`Logbook::new_activation`]).
    activation: Option<String>,
    errors: u32,
}

/// Is `name` one of the files a logbook writes (and so one `GET /logs/<name>` may serve)?
pub fn is_log_file(name: &str) -> bool {
    let ok = |s: &str| {
        s.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
    };
    ok(name)
        && ((name.starts_with("activation-") && name.ends_with(".adi"))
            || (name.starts_with("ALL-") && name.ends_with(".TXT")))
}

impl Logbook {
    pub fn open(dir: impl Into<PathBuf>) -> Self {
        Self {
            dir: dir.into(),
            activation: None,
            errors: 0,
        }
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Writes that failed since start.
    pub fn errors(&self) -> u32 {
        self.errors
    }

    /// The next contact starts a new ADIF file.
    pub fn new_activation(&mut self) {
        self.activation = None;
    }

    /// The current activation's file name, once it has a contact.
    pub fn activation_file(&self) -> Option<&str> {
        self.activation.as_deref()
    }

    fn append(&mut self, name: &str, header: Option<String>, text: &str) {
        let r = (|| -> std::io::Result<()> {
            fs::create_dir_all(&self.dir)?;
            let mut f = OpenOptions::new()
                .create(true)
                .append(true)
                .open(self.dir.join(name))?;
            if let Some(h) = header
                && f.metadata()?.len() == 0
            {
                f.write_all(h.as_bytes())?;
            }
            f.write_all(text.as_bytes())?;
            f.sync_data()
        })();
        if let Err(e) = r {
            self.errors = self.errors.saturating_add(1);
            eprintln!("logbook: {name}: {e}");
        }
    }

    /// One contact, into the activation's file (made at the first).
    pub fn contact(&mut self, q: &Qso) {
        let name = match &self.activation {
            Some(n) => n.clone(),
            None => {
                let (y, mo, d, h, mi, s) = civil_from_unix(q.on_unix);
                let call: String = q
                    .my_call
                    .chars()
                    .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
                    .collect();
                let n = format!("activation-{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}-{call}.adi");
                self.activation = Some(n.clone());
                n
            }
        };
        self.append(&name, Some(adif::header(q.off_unix)), &adif::record(q));
    }

    /// One `ALL.TXT` line (from `all_txt`), into the file of the UTC day `unix` falls in.
    pub fn all_txt(&mut self, unix: i64, line: &str) {
        let (y, mo, d, ..) = civil_from_unix(unix);
        self.append(&format!("ALL-{y:04}{mo:02}{d:02}.TXT"), None, line);
    }

    /// The files this logbook keeps, `(name, bytes)`, by name.
    pub fn files(&self) -> Vec<(String, u64)> {
        list_files(&self.dir)
    }
}

/// The log files in `dir`, `(name, bytes)`, by name; an unreadable or missing directory is an empty list.
pub fn list_files(dir: &Path) -> Vec<(String, u64)> {
    let mut v: Vec<(String, u64)> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let n = e.file_name().into_string().ok()?;
            let m = e.metadata().ok()?;
            (is_log_file(&n) && m.is_file()).then_some((n, m.len()))
        })
        .collect();
    v.sort();
    v
}

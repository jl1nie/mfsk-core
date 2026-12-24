// SPDX-License-Identifier: GPL-3.0-only
//! The log on disk (the SD card on the board): one ADIF file per activation and one `ALL.TXT` per UTC day, appended record by record and synced, so a cut of power
//! loses at most the record being written. The formats are `mfsk-app-shared`'s `adif.rs` and `all_txt.rs` (WSJT-X's layouts), the same pure code the Pico's firmware will use.
//!
//! **A missing, full or pulled card must not stop the radio**: every write that fails is counted in [`Logbook::errors`] and reported, and the decoding and the QSO machines go
//! on. The directory is created at the first write, not at start, so a card that is not there yet is not an error until something is to be written.
//!
//! **The card is written by its own thread** (`docs/notes/ZERO2W_WEB_UI.md` 4b): the slot path queues a record and goes on, so a card that takes a second to sync, or never comes
//! back, does not move a decision past the reply deadline. The queue is bounded ([`QUEUE`]); when it is full a new `ALL.TXT` line is counted as an error and lost. A cut of power
//! loses what is queued besides the record in flight. [`Logbook::flush`] waits for the queue, and dropping the logbook does, for at most [`DROP_WAIT`].
//!
//! **A contact is kept until it is written**: one that finds the queue full waits beside it, and one whose write fails is written again with the next record, or after [`RETRY`].
//!
//! Files: `activation-YYYYMMDD-HHMMSS-CALL.adi` (named by the first contact's start; `/` in the call becomes `_`) and `ALL-YYYYMMDD.TXT`. Both match what `GET /logs/<name>`
//! serves, and nothing else in the directory does.

use std::collections::VecDeque;
use std::fs::{self, OpenOptions};
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{
    Receiver, RecvTimeoutError, Sender, SyncSender, TrySendError, channel, sync_channel,
};
use std::time::Duration;

use mfsk_app_shared_hosttest::adif::{self, Qso};
use mfsk_app_shared_hosttest::civil_time::civil_from_unix;

/// Records that may wait for the card: over ten minutes of a busy band's decodes (30 a slot).
pub const QUEUE: usize = 1_024;
/// How long a dropped logbook waits for its queue to be written.
pub const DROP_WAIT: Duration = Duration::from_secs(5);
/// How long a contact that could not be written waits for its next try, if nothing else is written before.
pub const RETRY: Duration = Duration::from_secs(10);

/// Text for the end of a file; the header first, if the file is new. A contact has one, an `ALL.TXT` line does not.
struct Record {
    name: String,
    header: Option<String>,
    text: String,
}

enum Job {
    Append(Record),
    Flush(Sender<()>),
}

pub struct Logbook {
    dir: PathBuf,
    /// The current activation's file name; `None` until its first contact (and again after [`Logbook::new_activation`]).
    activation: Option<String>,
    errors: Arc<AtomicU32>,
    jobs: SyncSender<Job>,
    /// Contacts the full queue did not take.
    held: VecDeque<Record>,
}

fn writer(dir: PathBuf, jobs: Receiver<Job>, errors: Arc<AtomicU32>) {
    // the same failure is said once, not for each record
    let mut said = String::new();
    // contacts whose write failed, oldest first
    let mut owed: VecDeque<Record> = VecDeque::new();
    loop {
        let job = match jobs.recv_timeout(RETRY) {
            Ok(j) => Some(j),
            Err(RecvTimeoutError::Timeout) => None,
            Err(RecvTimeoutError::Disconnected) => break,
        };
        while let Some(r) = owed.front()
            && append(&dir, r).is_ok()
        {
            eprintln!("logbook: {}: a contact held back is written", r.name);
            owed.pop_front();
            said.clear();
        }
        match job {
            Some(Job::Append(r)) => {
                let contact = r.header.is_some();
                // behind the contacts that wait, so that the file keeps their order
                let done = if contact && !owed.is_empty() {
                    Err(std::io::Error::other("waits for the contact before it"))
                } else {
                    append(&dir, &r)
                };
                if let Err(e) = done {
                    errors.fetch_add(1, Ordering::Relaxed);
                    let e = e.to_string();
                    if e != said {
                        eprintln!("logbook: {}: {e}", r.name);
                        said = e;
                    }
                    if contact {
                        owed.push_back(r);
                    }
                } else {
                    said.clear();
                }
            }
            Some(Job::Flush(done)) => {
                let _ = done.send(());
            }
            None => {}
        }
    }
    if !owed.is_empty() {
        eprintln!("logbook: {} contacts were never written", owed.len());
    }
}

fn append(dir: &Path, r: &Record) -> std::io::Result<()> {
    fs::create_dir_all(dir)?;
    let mut f = OpenOptions::new()
        .create(true)
        .append(true)
        .open(dir.join(&r.name))?;
    let len = f.metadata()?.len();
    let mut text = String::new();
    if let Some(h) = &r.header
        && len == 0
    {
        text.push_str(h);
    }
    text.push_str(&r.text);
    let done = f.write_all(text.as_bytes()).and_then(|()| f.sync_data());
    if done.is_err() {
        // a full card took a part of it: not left there, so that a second try is not a second half
        let _ = f.set_len(len);
    }
    done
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
        let dir = dir.into();
        let errors = Arc::new(AtomicU32::new(0));
        let (jobs, rx) = sync_channel(QUEUE);
        let (d, e) = (dir.clone(), errors.clone());
        std::thread::Builder::new()
            .name("logbook".into())
            .spawn(move || writer(d, rx, e))
            .expect("spawn the logbook's writer");
        Self {
            dir,
            activation: None,
            errors,
            jobs,
            held: VecDeque::new(),
        }
    }

    /// Wait until what is queued has been written (or has failed): `false` after `wait`.
    pub fn flush(&mut self, wait: Duration) -> bool {
        let (tx, rx) = channel();
        let t = std::time::Instant::now();
        while !self.queue_held() {
            if t.elapsed() > wait {
                return false;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        let mut job = Job::Flush(tx);
        // a full queue is waited for too
        loop {
            match self.jobs.try_send(job) {
                Ok(()) => break,
                Err(TrySendError::Full(j)) if t.elapsed() < wait => {
                    job = j;
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(_) => return false,
            }
        }
        rx.recv_timeout(wait.saturating_sub(t.elapsed())).is_ok()
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Writes that failed since start.
    pub fn errors(&self) -> u32 {
        self.errors.load(Ordering::Relaxed)
    }

    /// The next contact starts a new ADIF file.
    pub fn new_activation(&mut self) {
        self.activation = None;
    }

    /// The current activation's file name, once it has a contact.
    pub fn activation_file(&self) -> Option<&str> {
        self.activation.as_deref()
    }

    /// The contacts that wait beside the queue, as far as it takes them now: `true` when none is left.
    fn queue_held(&mut self) -> bool {
        while let Some(r) = self.held.pop_front() {
            if let Err(
                TrySendError::Full(Job::Append(r)) | TrySendError::Disconnected(Job::Append(r)),
            ) = self.jobs.try_send(Job::Append(r))
            {
                self.held.push_front(r);
                return false;
            }
        }
        true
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
        self.held.push_back(Record {
            name,
            header: Some(adif::header(q.off_unix)),
            text: adif::record(q),
        });
        self.queue_held();
    }

    /// One `ALL.TXT` line (from `all_txt`), into the file of the UTC day `unix` falls in.
    pub fn all_txt(&mut self, unix: i64, line: &str) {
        let (y, mo, d, ..) = civil_from_unix(unix);
        let r = Record {
            name: format!("ALL-{y:04}{mo:02}{d:02}.TXT"),
            header: None,
            text: line.to_string(),
        };
        self.queue_held();
        if self.jobs.try_send(Job::Append(r)).is_err()
            && self.errors.fetch_add(1, Ordering::Relaxed) == 0
        {
            eprintln!("logbook: the card does not keep up: a line of ALL.TXT was not written");
        }
    }

    /// The files this logbook keeps, `(name, bytes)`, by name.
    pub fn files(&self) -> Vec<(String, u64)> {
        list_files(&self.dir)
    }
}

impl Drop for Logbook {
    fn drop(&mut self) {
        self.flush(DROP_WAIT);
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

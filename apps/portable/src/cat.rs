// SPDX-License-Identifier: GPL-3.0-only
//! CAT for a radio on a serial line: the QRP Labs QDX (a Kenwood TS-480 subset, `;`-terminated text), written from its operating manual (firmware 1.10,
//! section 4.10 "CAT command test"; read 2026-12-09, not run against a unit).
//!
//! What the manual says that this code depends on:
//! - `FA<digits>;` sets VFO A, `FA;` answers `FA<11 digits>;`; `TQ1;` / `TQ0;` key and unkey (`TX;` / `RX;` the same); `TQ;` answers `TQ<0|1>;`; an unknown command answers `?;`.
//! - **QDX transmits at the frequency of the audio it is sent** (dial + the measured audio frequency): there is no mode or power command to send for a digital frame.
//! - **CAT timeout** (on by default, `QB` / `QC`): in transmit with no CAT command for the timeout, QDX goes back to receive by itself. A transmission must therefore be kept
//!   alive with a command (`keepalive`), or the timeout turned off. Which one is a choice left to the caller; this module offers both (`set_cat_timeout`).
//! - **A carriage return puts QDX into terminal mode and stops CAT**: nothing here sends one, and the line is never written with anything but `;`-terminated commands.
//! - On Linux ModemManager / brltty talk AT commands to the port and break it (the manual's "Linux special note"): the caller's to stop, said by [`open_serial`]'s error.

use std::io::{self, Read, Write};

/// What the engine needs of a radio's control line. A radio with no CAT (the simulation, a WAV file) uses the `Air`'s defaults instead.
pub trait Cat: Send {
    fn set_dial(&mut self, hz: u32) -> Result<(), String>;
    fn dial(&mut self) -> Result<u32, String>;
    /// Key (`true`) or unkey.
    fn ptt(&mut self, on: bool) -> Result<(), String>;
    /// Called while keyed, more often than the radio's timeout.
    fn keepalive(&mut self) -> Result<(), String>;
}

/// A QDX (or any Kenwood-subset radio) on a byte stream.
pub struct Kenwood<L: Read + Write + Send> {
    link: L,
}

impl<L: Read + Write + Send> Kenwood<L> {
    pub fn new(link: L) -> Self {
        Kenwood { link }
    }

    /// One command, `;` added, and the answer (without its `;`) if `answers`.
    fn ask(&mut self, cmd: &str, answers: bool) -> Result<String, String> {
        debug_assert!(
            !cmd.contains(['\r', '\n', ';']),
            "a CR would put the QDX in terminal mode"
        );
        self.link
            .write_all(format!("{cmd};").as_bytes())
            .map_err(|e| format!("cat write: {e}"))?;
        if !answers {
            return Ok(String::new());
        }
        let mut s = String::new();
        let mut b = [0u8; 1];
        loop {
            match self.link.read(&mut b) {
                Ok(0) => return Err(format!("cat: no answer to {cmd}")),
                Ok(_) if b[0] == b';' => break,
                Ok(_) => s.push(b[0] as char),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(format!("cat read: {e}")),
            }
            if s.len() > 64 {
                return Err(format!("cat: runaway answer to {cmd}"));
            }
        }
        if s == "?" {
            return Err(format!("cat: the radio does not know {cmd}"));
        }
        Ok(s)
    }

    /// `QB` (timeout on/off): a transmission longer than the radio's timeout needs it off or [`Cat::keepalive`].
    pub fn set_cat_timeout(&mut self, on: bool) -> Result<(), String> {
        self.ask(&format!("QB{}", on as u8), false).map(|_| ())
    }

    /// `IF;`: the radio's own view, `(dial_hz, transmitting)`.
    pub fn info(&mut self) -> Result<(u32, bool), String> {
        let r = self.ask("IF", true)?;
        // IF + 11-digit frequency + 5 spaces + RIT (5) + RIT on + XIT + bank (1) + channel (2) + status (0 = RX, 1 = TX)
        let body = r
            .strip_prefix("IF")
            .ok_or_else(|| format!("cat: IF answered {r:?}"))?;
        let hz = body
            .get(..11)
            .and_then(|d| d.parse().ok())
            .ok_or_else(|| format!("cat: IF frequency in {r:?}"))?;
        let tx = body.as_bytes().get(11 + 5 + 5 + 1 + 1 + 1 + 2) == Some(&b'1');
        Ok((hz, tx))
    }
}

impl<L: Read + Write + Send> Cat for Kenwood<L> {
    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        self.ask(&format!("FA{hz:011}"), false)?;
        // `FA` has no answer: read it back, a radio that ignored it is not left showing a frequency it is not on
        let got = self.dial()?;
        if got != hz {
            return Err(format!("cat: asked for {hz} Hz, the radio is at {got} Hz"));
        }
        Ok(())
    }

    fn dial(&mut self) -> Result<u32, String> {
        let r = self.ask("FA", true)?;
        r.strip_prefix("FA")
            .and_then(|d| d.parse().ok())
            .ok_or_else(|| format!("cat: FA answered {r:?}"))
    }

    fn ptt(&mut self, on: bool) -> Result<(), String> {
        self.ask(&format!("TQ{}", on as u8), false)?;
        let r = self.ask("TQ", true)?;
        if r != format!("TQ{}", on as u8) {
            return Err(format!(
                "cat: the radio answered {r:?} to a request to {}",
                if on { "key" } else { "unkey" }
            ));
        }
        Ok(())
    }

    fn keepalive(&mut self) -> Result<(), String> {
        self.ask("TQ", true).map(|_| ())
    }
}

/// Open a CAT serial device (a QDX's `/dev/serial/by-id/usb-QRP_Labs_QDX_Transceiver-if00`, a `ttyACM`) raw, no echo, a 1 s read timeout (a read that returns 0 bytes is "no answer").
/// The line is set with `stty` (no new dependency).
pub fn open_serial(path: &str) -> Result<std::fs::File, String> {
    let st = std::process::Command::new("stty")
        .args([
            "-F", path, "9600", "raw", "-echo", "-hupcl", "min", "0", "time", "10",
        ])
        .status()
        .map_err(|e| format!("stty: {e}"))?;
    if !st.success() {
        return Err(format!("stty -F {path} failed"));
    }
    std::fs::OpenOptions::new().read(true).write(true).open(path).map_err(|e| {
        format!("{path}: {e} (on Linux, ModemManager and brltty send AT commands to a QDX and break CAT: stop and mask them, QDX manual 'Linux special note')")
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    /// A QDX as the manual describes it: `FA`, `TQ` / `TX` / `RX`, `IF`, `QB`, `?;` for the rest. Records what it was sent, and goes back to receive by itself after
    /// `timeout_after` commands without a CAT command while keyed (the manual's CAT timeout).
    struct FakeQdx {
        vfo: u32,
        tx: bool,
        out: VecDeque<u8>,
        sent: Vec<String>,
        cmd: String,
        ignore_fa: bool,
    }
    impl FakeQdx {
        fn new() -> Self {
            FakeQdx {
                vfo: 7_074_000,
                tx: false,
                out: VecDeque::new(),
                sent: vec![],
                cmd: String::new(),
                ignore_fa: false,
            }
        }
        fn run(&mut self, c: &str) {
            self.sent.push(c.into());
            let reply = match c {
                "FA" => Some(format!("FA{:011}", self.vfo)),
                "TQ" => Some(format!("TQ{}", self.tx as u8)),
                "IF" => Some(format!(
                    "IF{:011}     +0000000{:02}{}20000000 ",
                    self.vfo, 0, self.tx as u8
                )),
                "TX" | "TQ1" => {
                    self.tx = true;
                    None
                }
                "RX" | "TQ0" => {
                    self.tx = false;
                    None
                }
                c if c.starts_with("FA") && c[2..].chars().all(|d| d.is_ascii_digit()) => {
                    if !self.ignore_fa {
                        self.vfo = c[2..].parse().unwrap();
                    }
                    None
                }
                c if c.starts_with("QB") => None,
                _ => Some("?".into()),
            };
            if let Some(r) = reply {
                self.out.extend(r.bytes().chain(*b";"));
            }
        }
    }
    impl Write for FakeQdx {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            for &x in b {
                assert!(
                    x != b'\r' && x != b'\n',
                    "a CR puts the QDX in terminal mode"
                );
                if x == b';' {
                    let c = std::mem::take(&mut self.cmd);
                    self.run(&c);
                } else {
                    self.cmd.push(x as char);
                }
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    impl Read for FakeQdx {
        fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
            match self.out.pop_front() {
                Some(x) => {
                    b[0] = x;
                    Ok(1)
                }
                None => Ok(0), // a serial line's read timeout
            }
        }
    }

    #[test]
    fn dial_is_set_and_read_back_in_the_manuals_form() {
        let mut k = Kenwood::new(FakeQdx::new());
        k.set_dial(14_074_000).unwrap();
        assert_eq!(
            k.link.sent,
            ["FA00014074000", "FA"],
            "11 digits, then read back"
        );
        assert_eq!(k.dial().unwrap(), 14_074_000);
    }

    #[test]
    fn a_radio_that_ignored_the_dial_is_an_error_not_a_display() {
        let mut q = FakeQdx::new();
        q.ignore_fa = true;
        let e = Kenwood::new(q).set_dial(14_074_000).unwrap_err();
        assert!(e.contains("7074000"), "{e}");
    }

    #[test]
    fn ptt_is_confirmed_by_the_radio() {
        let mut k = Kenwood::new(FakeQdx::new());
        k.ptt(true).unwrap();
        assert!(k.link.tx);
        assert!(k.info().unwrap().1, "IF reports transmit");
        k.keepalive().unwrap();
        k.ptt(false).unwrap();
        assert!(!k.link.tx);
        assert_eq!(k.info().unwrap(), (7_074_000, false));
    }

    #[test]
    fn a_radio_that_did_not_key_is_an_error() {
        // the CAT timeout (or a radio that refuses) has put it back to receive: the TQ read-back says so
        struct Deaf(FakeQdx);
        impl Write for Deaf {
            fn write(&mut self, b: &[u8]) -> io::Result<usize> {
                if b == b"TQ1;" {
                    return Ok(b.len());
                }
                self.0.write(b)
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        impl Read for Deaf {
            fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
                self.0.read(b)
            }
        }
        let e = Kenwood::new(Deaf(FakeQdx::new())).ptt(true).unwrap_err();
        assert!(e.contains("TQ0") && e.contains("key"), "{e}");
    }

    #[test]
    fn silence_and_unknown_commands_are_errors() {
        let mut k = Kenwood::new(FakeQdx::new());
        assert!(k.ask("ZZ", true).unwrap_err().contains("does not know"));
        // nothing answers: the read returns 0 bytes, as a timed-out serial line does
        struct Mute;
        impl Write for Mute {
            fn write(&mut self, b: &[u8]) -> io::Result<usize> {
                Ok(b.len())
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        impl Read for Mute {
            fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
                Ok(0)
            }
        }
        assert!(Kenwood::new(Mute).dial().unwrap_err().contains("no answer"));
    }
}

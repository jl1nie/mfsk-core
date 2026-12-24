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
    /// The radio's GPS clock: UTC as Unix seconds, `Ok(None)` when the radio has none or no fix. Only the IC-705 has one.
    fn gps_utc(&mut self) -> Result<Option<i64>, String> {
        Ok(None)
    }
}

/// UTC (Unix seconds) from the radio's answer to `23 00`, "MY position data" (IC-705 CI-V reference, 2020-07-21, p. 25): after the command and sub-command, 27 bytes of
/// BCD: latitude 5, longitude 6, altitude 4, course 2, speed 3, and the date `yyyymmddHHMMSS` 7. `None` for a frame that is not that, or a date that is not a date
/// (a radio with no fix is not described in the reference: what it sends is to be seen on one).
pub fn gps_utc_of(frame: &[u8]) -> Option<i64> {
    let n = frame.len();
    if n != 6 + 27 + 1 || frame[4] != 0x23 || frame[5] != 0x00 || frame[n - 1] != 0xfd {
        return None;
    }
    let d = &frame[6 + 20..n - 1];
    let bcd = |b: u8| (b >> 4 <= 9 && b & 15 <= 9).then(|| (b >> 4) as i64 * 10 + (b & 15) as i64);
    let (year, mon, day) = (bcd(d[0])? * 100 + bcd(d[1])?, bcd(d[2])?, bcd(d[3])?);
    let (h, m, sec) = (bcd(d[4])?, bcd(d[5])?, bcd(d[6])?);
    if !(2000..=2099).contains(&year)
        || !(1..=12).contains(&mon)
        || !(1..=31).contains(&day)
        || h > 23
        || m > 59
        || sec > 60
    {
        return None;
    }
    // days from the civil date (H. Hinnant's algorithm)
    let y = year - (mon <= 2) as i64;
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (mon + if mon > 2 { -3 } else { 9 }) + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    Some(days * 86_400 + h * 3600 + m * 60 + sec)
}

/// The body of the radio's answer to `23 00` for a clock at `utc` (Unix seconds; `None`: the date bytes zero, which [`gps_utc_of`] does not take for a date). For a mock radio and
/// the tests: the position is 35°N 139°E, the rest zero. The layout is [`gps_utc_of`]'s.
pub fn gps_body(utc: Option<i64>) -> Vec<u8> {
    let mut b = vec![0x23, 0x00];
    // latitude dd mm mm mm N, longitude ddd mm mm mm E (the reference gives the digits, not their packing: not read by anything here)
    b.extend_from_slice(&[
        0x35, 0x00, 0x00, 0x00, 0x01, 0x01, 0x39, 0x00, 0x00, 0x00, 0x01,
    ]);
    b.extend_from_slice(&[0; 4 + 2 + 3]);
    match utc {
        None => b.extend_from_slice(&[0; 7]),
        Some(t) => {
            let (days, rem) = (t.div_euclid(86_400), t.rem_euclid(86_400));
            // civil date from days (H. Hinnant's algorithm)
            let z = days + 719_468;
            let era = z.div_euclid(146_097);
            let doe = z - era * 146_097;
            let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
            let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
            let mp = (5 * doy + 2) / 153;
            let day = doy - (153 * mp + 2) / 5 + 1;
            let mon = if mp < 10 { mp + 3 } else { mp - 9 };
            let year = yoe + era * 400 + (mon <= 2) as i64;
            let bcd = |v: i64| (((v / 10) << 4) | (v % 10)) as u8;
            b.extend_from_slice(&[
                bcd(year / 100),
                bcd(year % 100),
                bcd(mon),
                bcd(day),
                bcd(rem / 3600),
                bcd(rem / 60 % 60),
                bcd(rem % 60),
            ]);
        }
    }
    b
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

/// An Icom radio's CI-V on a serial line (the IC-705's USB virtual COM port: `/dev/serial/by-id/usb-Icom_Inc._IC-705_<serial>-if00` is port A, the CI-V one; `-if02` is B).
/// The frames and opcodes are `mfsk-app-shared`'s `civ_frame` (the CoreS3's, built from hamlib's Icom backend and tried on an IC-705 over USB there); this is the std reader / writer.
///
/// The radio may echo our frames back (the menu's "USB Echo Back"): `civ_frame::parse` ignores frames that are not from the radio, so either setting works. Frames the radio sends
/// on its own (the transceive announcements of the dial) are skipped while an answer is awaited. **Not run on a radio**: tested against a simulated IC-705.
///
/// **A line that failed (the cable was pulled) starts over with PTT off**: the radio may have been keyed when it went, and stays so ([`SerialLine`] opens the port again at the next command).
pub struct CivSerial<L: Read + Write + Send> {
    link: L,
    addr: u8,
    reader: civ_frame::Reader,
    /// The line failed since the last answer: unkey before anything else.
    failed: bool,
}

use mfsk_app_shared_hosttest::civ_frame;

impl<L: Read + Write + Send> CivSerial<L> {
    pub fn new(link: L) -> Self {
        CivSerial {
            link,
            addr: civ_frame::IC705_ADDR,
            reader: civ_frame::Reader::new(),
            failed: false,
        }
    }

    /// One command (`body` after `FE FE <radio> E0`) and the radio's answer event: its own reply to that command, or `FB` / `FA`.
    fn ask(&mut self, body: &[u8]) -> Result<civ_frame::Event, String> {
        let f = self.ask_frame(body)?;
        civ_frame::parse(&f, self.addr).ok_or_else(|| "CI-V: unreadable answer".to_string())
    }

    /// [`CivSerial::ask`], the answer as the frame.
    fn ask_frame(&mut self, body: &[u8]) -> Result<Vec<u8>, String> {
        if self.failed {
            self.exchange(&[0x1c, 0x00, 0x00])?;
        }
        self.exchange(body)
    }

    fn exchange(&mut self, body: &[u8]) -> Result<Vec<u8>, String> {
        let r = self.exchange_once(body);
        self.failed = r.is_err();
        if self.failed {
            // half a frame of the old conversation is not the start of the next answer
            self.reader = civ_frame::Reader::new();
        }
        r
    }

    fn exchange_once(&mut self, body: &[u8]) -> Result<Vec<u8>, String> {
        self.link
            .write_all(&civ_frame::build(self.addr, body))
            .map_err(|e| format!("CI-V write: {e}"))?;
        let mut b = [0u8; 1];
        // frames seen while waiting: the echo, the radio's announcements; bounded, so a chatty line is an error, not a hang
        let mut frames = 0;
        loop {
            match self.link.read(&mut b) {
                Ok(0) => return Err(format!("CI-V: no answer to {body:02x?}")),
                Ok(_) => {}
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(format!("CI-V read: {e}")),
            }
            let Some(f) = self.reader.push(b[0]) else {
                continue;
            };
            frames += 1;
            if frames > 100 {
                return Err("CI-V: too many frames and no answer".into());
            }
            if civ_frame::parse(&f, self.addr).is_some()
                && (f[4] == civ_frame::OK || f[4] == civ_frame::NG || f[4] == body[0])
            {
                return Ok(f.to_vec());
            }
        }
    }

    fn ask_ok(&mut self, body: &[u8]) -> Result<(), String> {
        match self.ask(body)? {
            civ_frame::Event::Ok => Ok(()),
            other => Err(format!("CI-V: the radio refused {body:02x?} ({other:?})")),
        }
    }

    /// USB with the data flag, as a digital mode wants (`civ_frame::set_mode_usb_data`).
    pub fn set_usb_data(&mut self) -> Result<(), String> {
        let f = civ_frame::set_mode_usb_data(self.addr);
        self.ask_ok(&f[4..f.len() - 1])
    }
}

impl<L: Read + Write + Send> Cat for CivSerial<L> {
    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        let mut c = vec![0x05];
        c.extend_from_slice(&civ_frame::freq_to_bcd_le(hz));
        self.ask_ok(&c)?;
        let got = self.dial()?;
        if got != hz {
            return Err(format!("CI-V: asked for {hz} Hz, the radio is at {got} Hz"));
        }
        Ok(())
    }

    fn dial(&mut self) -> Result<u32, String> {
        match self.ask(&[0x03])? {
            civ_frame::Event::Freq(hz) => Ok(hz),
            other => Err(format!("CI-V: frequency answered {other:?}")),
        }
    }

    fn ptt(&mut self, on: bool) -> Result<(), String> {
        self.ask_ok(&[0x1c, 0x00, on as u8])?;
        // `FB` says understood; the read-back says keyed
        match self.ask(&[0x1c, 0x00])? {
            civ_frame::Event::Ptt(p) if p == on => Ok(()),
            other => Err(format!(
                "CI-V: asked to {}, the radio says {other:?}",
                if on { "key" } else { "unkey" }
            )),
        }
    }

    fn keepalive(&mut self) -> Result<(), String> {
        self.ask(&[0x1c, 0x00]).map(|_| ())
    }

    fn gps_utc(&mut self) -> Result<Option<i64>, String> {
        let f = self.ask_frame(&[0x23, 0x00])?;
        Ok(gps_utc_of(&f))
    }
}

/// A serial port that is opened again after it failed (a USB cable that was pulled and put back: the old handle never works again, the device node comes back under the same
/// `/dev/serial/by-id` name). Opening is tried once at each `write`; while the port is away, reads give nothing, which is "no answer".
pub struct SerialLine {
    open: Box<dyn FnMut() -> Result<Box<dyn Port>, String> + Send>,
    port: Option<Box<dyn Port>>,
}

/// What a line is read from and written to: a tty's file, a socket in the tests.
pub trait Port: Read + Write + Send {}
impl<T: Read + Write + Send> Port for T {}

impl SerialLine {
    /// `open` is called now, and again after each failure.
    pub fn new(
        mut open: impl FnMut() -> Result<Box<dyn Port>, String> + Send + 'static,
    ) -> Result<Self, String> {
        let port = Some(open()?);
        Ok(Self {
            open: Box::new(open),
            port,
        })
    }

    /// The tty at `path` ([`open_serial_baud`]).
    pub fn tty(path: &str, baud: u32) -> Result<Self, String> {
        let path = path.to_string();
        Self::new(move || Ok(Box::new(open_serial_baud(&path, baud)?) as Box<dyn Port>))
    }
}

impl Write for SerialLine {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        if let Some(p) = &mut self.port {
            match p.write(b) {
                Ok(n) if n > 0 => return Ok(n),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => return Err(e),
                _ => self.port = None,
            }
        }
        let p = (self.open)().map_err(io::Error::other)?;
        self.port.insert(p).write(b)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.port.as_mut().map_or(Ok(()), |p| p.flush())
    }
}

impl Read for SerialLine {
    fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
        let Some(p) = &mut self.port else {
            return Ok(0);
        };
        match p.read(b) {
            Err(e) if e.kind() == io::ErrorKind::Interrupted => Err(e),
            // a socket's timeout is a tty's empty read
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                Ok(0)
            }
            Err(e) => {
                self.port = None;
                Err(e)
            }
            ok => ok,
        }
    }
}

/// Open a CAT serial device (a QDX's `/dev/serial/by-id/usb-QRP_Labs_QDX_Transceiver-if00`, a `ttyACM`) raw, no echo, a 1 s read timeout (a read that returns 0 bytes is "no answer").
/// The line is set with `stty` (no new dependency).
pub fn open_serial(path: &str) -> Result<std::fs::File, String> {
    open_serial_baud(path, 9600)
}

/// [`open_serial`] at `baud` (the IC-705's "CI-V USB baud rate" menu: 115200 by default; a QDX ignores it).
pub fn open_serial_baud(path: &str, baud: u32) -> Result<std::fs::File, String> {
    let st = std::process::Command::new("stty")
        .args([
            "-F",
            path,
            &baud.to_string(),
            "raw",
            "-echo",
            "-hupcl",
            // (no waiting for a carrier that a virtual port may not report)
            "clocal",
            "min",
            "0",
            "time",
            "10",
        ])
        .output()
        .map_err(|e| format!("stty: {e}"))?;
    if !st.status.success() {
        // (its own words are in the error, not on our stderr: a port that is away is tried again and again)
        return Err(String::from_utf8_lossy(&st.stderr).trim().to_string());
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

    /// A simulated IC-705 on a serial line: answers `03`, `05`, `1C 00`, `26`, FB for the rest; optionally echoes every frame it is sent (the menu's USB Echo Back) and
    /// announces the dial on its own before an answer (transceive, `00`).
    struct FakeIcom {
        freq: u32,
        ptt: bool,
        echo: bool,
        chatty: bool,
        out: VecDeque<u8>,
        inp: Vec<u8>,
        sent: Vec<Vec<u8>>,
        ignore_ptt: bool,
        gps: Option<i64>,
    }
    impl FakeIcom {
        fn new(echo: bool, chatty: bool) -> Self {
            FakeIcom {
                freq: 7_074_000,
                ptt: false,
                echo,
                chatty,
                out: VecDeque::new(),
                inp: vec![],
                sent: vec![],
                ignore_ptt: false,
                gps: None,
            }
        }
        fn reply(&mut self, body: Vec<u8>) {
            let mut f = vec![0xfe, 0xfe, 0xe0, 0xa4];
            f.extend(body);
            f.push(0xfd);
            self.out.extend(f);
        }
        fn handle(&mut self, f: &[u8]) {
            if self.echo {
                self.out.extend(f.iter().copied());
            }
            let cmd = &f[4..f.len() - 1];
            self.sent.push(cmd.to_vec());
            if self.chatty {
                // an announcement of the dial, in the middle of the conversation
                let mut a = vec![0x00];
                a.extend_from_slice(&civ_frame::freq_to_bcd_le(self.freq));
                self.reply(a);
            }
            match cmd {
                [0x03] => {
                    let mut r = vec![0x03];
                    r.extend_from_slice(&civ_frame::freq_to_bcd_le(self.freq));
                    self.reply(r);
                }
                [0x05, rest @ ..] => {
                    self.freq = civ_frame::bcd_le_to_freq(rest).unwrap();
                    self.reply(vec![0xfb]);
                }
                [0x1c, 0x00, f] => {
                    if !self.ignore_ptt {
                        self.ptt = *f != 0;
                    }
                    self.reply(vec![0xfb]);
                }
                [0x1c, 0x00] => {
                    let p = self.ptt as u8;
                    self.reply(vec![0x1c, 0x00, p]);
                }
                [0x23, 0x00] => self.reply(gps_body(self.gps)),
                _ => self.reply(vec![0xfb]),
            }
        }
    }
    impl Write for FakeIcom {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            self.inp.extend_from_slice(b);
            while let Some(e) = self.inp.iter().position(|&x| x == 0xfd) {
                let f: Vec<u8> = self.inp.drain(..=e).collect();
                self.handle(&f);
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    impl Read for FakeIcom {
        fn read(&mut self, b: &mut [u8]) -> io::Result<usize> {
            match self.out.pop_front() {
                Some(x) => {
                    b[0] = x;
                    Ok(1)
                }
                None => Ok(0),
            }
        }
    }

    /// 2026-12-09 12:34:56 UTC is 1 796 819 696 s: the date arithmetic against a figure worked out by `date -u -d @1796819696`.
    #[test]
    fn the_gps_date_is_read_and_written_back() {
        let t = 1_796_819_696i64;
        let mut frame = vec![0xfe, 0xfe, 0xe0, 0xa4];
        frame.extend(gps_body(Some(t)));
        frame.push(0xfd);
        assert_eq!(
            &frame[frame.len() - 8..frame.len() - 1],
            &[0x20, 0x26, 0x12, 0x09, 0x12, 0x34, 0x56]
        );
        assert_eq!(gps_utc_of(&frame), Some(t));
        // a leap day, and the end of a year
        for t in [
            951_782_400i64 + 86_399,
            1_709_164_800,
            4_102_444_799 - 86_400 * 366,
        ] {
            let mut f = vec![0xfe, 0xfe, 0xe0, 0xa4];
            f.extend(gps_body(Some(t)));
            f.push(0xfd);
            assert_eq!(gps_utc_of(&f), Some(t), "{t}");
        }
        // no fix (zeros), a month 13, a short frame, another command
        let mut f = vec![0xfe, 0xfe, 0xe0, 0xa4];
        f.extend(gps_body(None));
        f.push(0xfd);
        assert_eq!(gps_utc_of(&f), None);
        let mut g = vec![0xfe, 0xfe, 0xe0, 0xa4];
        g.extend(gps_body(Some(t)));
        g.push(0xfd);
        let n = g.len();
        g[n - 6] = 0x13;
        assert_eq!(gps_utc_of(&g), None);
        assert_eq!(gps_utc_of(&frame[..frame.len() - 3]), None);
        frame[4] = 0x03;
        assert_eq!(gps_utc_of(&frame), None);
    }

    #[test]
    fn civ_serial_reads_the_gps_clock_and_a_radio_without_a_fix() {
        let mut r = FakeIcom::new(false, false);
        r.gps = Some(1_796_819_696);
        let mut c = CivSerial::new(r);
        assert_eq!(c.gps_utc().unwrap(), Some(1_796_819_696));
        let mut c = CivSerial::new(FakeIcom::new(true, true));
        assert_eq!(c.gps_utc().unwrap(), None);
    }

    /// With the echo off or on, and the radio chattering its own announcements: the dial is set and read back, the radio is keyed and confirmed.
    #[test]
    fn icom_civ_serial_in_every_line_condition() {
        for (echo, chatty) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut c = CivSerial::new(FakeIcom::new(echo, chatty));
            assert_eq!(c.dial().unwrap(), 7_074_000, "echo {echo} chatty {chatty}");
            c.set_dial(14_074_000).unwrap();
            assert_eq!(c.link.freq, 14_074_000);
            c.ptt(true).unwrap();
            assert!(c.link.ptt);
            c.keepalive().unwrap();
            c.ptt(false).unwrap();
            assert!(!c.link.ptt);
            c.set_usb_data().unwrap();
            assert_eq!(
                c.link.sent.last().unwrap(),
                &[0x26, 0x00, 0x01, 0x01, 0x01],
                "USB, data on"
            );
        }
    }

    /// A radio that acknowledged the key but is not keyed (it would not) is an error: `FB` only says understood.
    #[test]
    fn icom_ptt_that_did_not_take_is_an_error() {
        let mut r = FakeIcom::new(false, false);
        r.ignore_ptt = true;
        let e = CivSerial::new(r).ptt(true).unwrap_err();
        assert!(e.contains("key"), "{e}");
    }

    /// Silence is an error, not a hang.
    #[test]
    fn icom_civ_silence_is_an_error() {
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
        assert!(
            CivSerial::new(Mute)
                .dial()
                .unwrap_err()
                .contains("no answer")
        );
    }
}

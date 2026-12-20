// SPDX-License-Identifier: GPL-3.0-only
//! The settings the host may change while the board runs (`pico.sh`, a line at a time over the USB serial: `cmd_task`): the dial, the SpyServer, the QSO context,
//! its parity, the blind-CQ rung, the audio dump. The build-time values (`DIAL_HZ`, `SPY_ADDR`, `QSO`, `QSO_PARITY`, `BLIND_CQ`, `DUMP`) are their defaults at boot,
//! so a build that gives them runs as before. What stays at build time, and why: the heap arena (`HEAP_KB`: a static array), the bench's slots (`BENCH`: in flash),
//! the Wi-Fi credentials (secret, `.wifi.env`), `RATE_OFFSET` (a 167 KB development knob), `NTP_HOST`.
//!
//! Both cores read the settings (core 1 the QSO context each slot, core 0 the dial at a connect): a copy under the critical section, no heap. The QSO context is
//! made once, when the line arrives, not on every candidate (`core0_help` parsed the build string for each one before).

use core::cell::Cell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::CriticalSectionMutex;
use mfsk_core::ft8::decode_block::{ApContext, ApStage};

/// A callsign as the operator typed it (at most 12 characters), kept without the heap.
#[derive(Clone, Copy)]
pub struct Call {
    b: [u8; 12],
    n: u8,
}
impl Call {
    pub fn new(s: &str) -> Option<Self> {
        if s.is_empty() || s.len() > 12 || !s.is_ascii() {
            return None;
        }
        let mut b = [0u8; 12];
        b[..s.len()].copy_from_slice(s.as_bytes());
        Some(Self { b, n: s.len() as u8 })
    }
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.b[..self.n as usize]).unwrap_or("")
    }
}

/// The operator's QSO: the context the decoders get, and the two calls (`partner_heard` looks for `MY HIS ...`).
#[derive(Clone, Copy)]
pub struct Qso {
    pub ctx: ApContext,
    pub my: Call,
    pub his: Call,
}

/// The protocol the board decodes (`proto ft8|ft4`): one at a time, the other's memory freed (`rx.rs`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Proto {
    Ft8,
    Ft4,
}

/// Where the audio comes from: a SpyServer's IQ (`spy`, the dial set there) or an Icom radio's own audio over its network remote (`icom`, the radio's frequency).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Spy,
    Icom,
}

#[derive(Clone, Copy)]
pub struct Config {
    pub source: Source,
    /// The Icom radio's address (`icom`); its account is the build's (`ICOM_USER`, `ICOM_PASS` from `.icom.env`).
    pub icom: [u8; 4],
    /// The FT8 dial frequency, Hz (the IQ is asked for 5 kHz under it).
    pub dial: u32,
    pub spy: ([u8; 4], u16),
    pub qso: Option<Qso>,
    /// The slots the QSO context applies in (the partner's), by `(slot_s / 15) mod 2`; `None` every slot.
    pub parity: Option<u8>,
    /// The blind-CQ rung: 0 off, 1 the tail only, 2 the emit and the tail.
    pub blind: u8,
    /// The dial was asked for (a `dial` line, or `DIAL_HZ` at build time): with `icom` the radio is tuned to it; otherwise the radio keeps its own.
    pub dial_set: bool,
    /// The radio's mode (`icom`, CI-V 0x06 and the data mode 0x1A 06), when asked for: `None` leaves the radio's own.
    pub mode: Option<Mode>,
    pub proto: Proto,
}

/// A radio mode as CI-V 0x06 names it (`code`), with the data mode (`-D`) on or off.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    pub code: u8,
    pub data: bool,
}
const MODE_NAMES: [(&str, u8); 9] = [("lsb", 0x00), ("usb", 0x01), ("am", 0x02), ("cw", 0x03), ("rtty", 0x04), ("fm", 0x05), ("cw-r", 0x07), ("rtty-r", 0x08), ("dv", 0x17)];
impl Mode {
    pub fn parse(s: &str) -> Option<Self> {
        let (name, data) = match s.strip_suffix("-d") {
            Some(n) => (n, true),
            None => (s, false),
        };
        MODE_NAMES.iter().find(|(n, _)| *n == name).map(|&(_, code)| Mode { code, data })
    }
    pub fn name(code: u8) -> &'static str {
        MODE_NAMES.iter().find(|(_, c)| *c == code).map_or("?", |(n, _)| n)
    }
}

static CFG: CriticalSectionMutex<Cell<Option<Config>>> = CriticalSectionMutex::new(Cell::new(None));
/// Bumped on every change: the SpyServer loop reconnects when it moves and the dial or the server changed.
pub static GEN: AtomicU32 = AtomicU32::new(0);
/// The slots' audio as `A` lines (`dump_audio`), read on every block: an atomic of its own.
pub static DUMP: AtomicBool = AtomicBool::new(false);

fn parse_addr(a: &str) -> Option<([u8; 4], u16)> {
    let (ip, port) = a.split_once(':')?;
    let mut o = [0u8; 4];
    let mut i = 0;
    for p in ip.split('.') {
        if i == 4 {
            return None;
        }
        o[i] = p.parse().ok()?;
        i += 1;
    }
    (i == 4).then_some(())?;
    Some((o, port.parse().ok()?))
}

fn parse_qso(s: &str) -> Result<Qso, &'static str> {
    let f: heapless_words::Words = heapless_words::Words::new(s);
    if f.len() != 5 {
        return Err("qso: MYCALL PARTNER stage freq dt");
    }
    let stage: ApStage = f.get(2).parse().map_err(|_| "qso: the stage is calling, replying, report, rogers or signoff")?;
    let freq: f32 = f.get(3).parse().map_err(|_| "qso: freq (Hz)")?;
    let dt: f32 = f.get(4).parse().map_err(|_| "qso: dt (s)")?;
    let (my, his) = (Call::new(f.get(0)).ok_or("qso: MYCALL")?, Call::new(f.get(1)).ok_or("qso: PARTNER")?);
    let ctx = ApContext::new(f.get(0), f.get(1), stage, freq, dt).ok_or("qso: a call that does not pack")?;
    Ok(Qso { ctx, my, his })
}

/// The defaults from the build (`DIAL_HZ`, `SPY_ADDR`, `QSO`, `QSO_PARITY`, `BLIND_CQ`, `DUMP`). Called once at boot, before anything reads the settings.
pub fn init() {
    let blind = match option_env!("BLIND_CQ") {
        Some("all") => 2,
        Some("tail") => 1,
        _ => 0,
    };
    let c = Config {
        source: if option_env!("SOURCE") == Some("icom") { Source::Icom } else { Source::Spy },
        icom: parse_addr(&{
            let mut a: heapless_words::Line = heapless_words::Line::new();
            let _ = write!(a, "{}:0", option_env!("ICOM_ADDR").unwrap_or("0.0.0.0"));
            a
        }.as_str()).map_or([0; 4], |(o, _)| o),
        dial: option_env!("DIAL_HZ").map_or(7_074_000, |s| s.parse().expect("DIAL_HZ")),
        spy: parse_addr(option_env!("SPY_ADDR").unwrap_or("192.168.1.26:5555")).expect("SPY_ADDR a.b.c.d:port"),
        qso: option_env!("QSO").map(|s| parse_qso(s).expect("QSO")),
        parity: option_env!("QSO_PARITY").and_then(|p| p.parse().ok()),
        blind,
        dial_set: option_env!("DIAL_HZ").is_some(),
        mode: None,
        proto: if option_env!("PROTO") == Some("ft4") { Proto::Ft4 } else { Proto::Ft8 },
    };
    DUMP.store(option_env!("DUMP").is_some(), Ordering::Relaxed);
    CFG.lock(|v| v.set(Some(c)));
}

/// The settings now (a copy).
pub fn get() -> Config {
    CFG.lock(|v| v.get()).expect("config::init at boot")
}

/// One command line from the host. On success the settings are changed (and `GEN` bumped); on an error nothing is.
pub fn apply(line: &str) -> Result<(), &'static str> {
    let line = line.trim();
    let (cmd, arg) = line.split_once(' ').map_or((line, ""), |(c, a)| (c, a.trim()));
    let mut c = get();
    match cmd {
        "show" | "" => return Ok(()),
        "dial" => {
            c.dial = arg.parse().map_err(|_| "dial: Hz, e.g. dial 7041000")?;
            c.dial_set = true;
        }
        "mode" => c.mode = Some(Mode::parse(arg).ok_or("mode: usb, usb-d, lsb, lsb-d, cw, am, fm, rtty ...")?),
        "source" => {
            c.source = match arg {
                "spy" => Source::Spy,
                "icom" => Source::Icom,
                _ => return Err("source: spy or icom"),
            }
        }
        "icom" => {
            let mut a: heapless_words::Line = heapless_words::Line::new();
            let _ = write!(a, "{}:0", arg);
            c.icom = parse_addr(a.as_str()).ok_or("icom: a.b.c.d")?.0;
        }
        "spy" => c.spy = parse_addr(arg).ok_or("spy: a.b.c.d:port")?,
        "ft4cand" => {
            let n: usize = arg.parse().map_err(|_| "ft4cand: candidates a slot, 1-30")?;
            if !(1..=30).contains(&n) {
                return Err("ft4cand: candidates a slot, 1-30");
            }
            crate::ft4::MAX_CAND.store(n, Ordering::Relaxed);
        }
        "proto" => {
            c.proto = match arg {
                "ft8" => Proto::Ft8,
                "ft4" => Proto::Ft4,
                _ => return Err("proto: ft8 or ft4"),
            }
        }
        "qso" if arg == "off" => c.qso = None,
        "qso" => c.qso = Some(parse_qso(arg)?),
        "parity" => {
            c.parity = match arg {
                "any" => None,
                "0" => Some(0),
                "1" => Some(1),
                _ => return Err("parity: 0, 1 or any"),
            }
        }
        "blind" => {
            c.blind = match arg {
                "off" => 0,
                "tail" => 1,
                "all" => 2,
                _ => return Err("blind: off, tail or all"),
            }
        }
        "dump" => {
            DUMP.store(
                match arg {
                    "on" => true,
                    "off" => false,
                    _ => return Err("dump: on or off"),
                },
                Ordering::Relaxed,
            );
        }
        _ => return Err("commands: proto, ft4cand, source, dial, mode, spy, icom, qso, parity, blind, dump, show"),
    }
    CFG.lock(|v| v.set(Some(c)));
    GEN.fetch_add(1, Ordering::Release);
    Ok(())
}

/// The settings as one report line (`config: ...`): every capture records what it ran with.
pub fn show() {
    let c = get();
    let mut q: heapless_words::Line = heapless_words::Line::new();
    match c.qso {
        Some(s) => {
            let _ = write!(q, "{} {} {:?} {:.0} Hz {:+.2} s", s.my.as_str(), s.his.as_str(), s.ctx.stage(), s.ctx.freq_hz(), s.ctx.dt_sec());
        }
        None => {
            let _ = write!(q, "off");
        }
    }
    let (o, port) = c.spy;
    crate::info!(
        "config: proto={} ft4cand={} source={} dial={}{} mode={}{} spy={}.{}.{}.{}:{} icom={}.{}.{}.{} qso={} parity={} blind={} dump={}",
        if c.proto == Proto::Ft4 { "ft4" } else { "ft8" },
        crate::ft4::MAX_CAND.load(Ordering::Relaxed),
        if c.source == Source::Icom { "icom" } else { "spy" },
        c.dial,
        if c.dial_set { "" } else { " (the radio's own with icom)" },
        c.mode.map_or("the radio's own", |m| Mode::name(m.code)),
        if c.mode.is_some_and(|m| m.data) { "-d" } else { "" },
        o[0],
        o[1],
        o[2],
        o[3],
        port,
        c.icom[0],
        c.icom[1],
        c.icom[2],
        c.icom[3],
        q.as_str(),
        c.parity.map_or("any", |p| if p == 0 { "0" } else { "1" }),
        ["off", "tail", "all"][c.blind as usize],
        if DUMP.load(Ordering::Relaxed) { "on" } else { "off" }
    );
}

/// The QSO machines' context (`qso.rs`, after each decision): the partner and the stage, in the partner's `parity`; `None` clears it. Not a host's change: no
/// `GEN` bump, no line.
pub fn set_auto_qso(q: Option<(Qso, u8)>) {
    CFG.lock(|v| {
        let Some(mut c) = v.get() else { return };
        (c.qso, c.parity) = match q {
            Some((q, p)) => (Some(q), Some(p)),
            None => (None, None),
        };
        v.set(Some(c));
    });
}

/// The operator's own call and a counter that moves when it changes (`qso::command`, at `me`): the decoders' hash tables are theirs (core 1), so they take it from here, once a slot
/// (`take_my_call`). A reply from a station whose call goes out as a hash (`/digit`) addresses us as `<MYCALL>`, which reads `<...>` unless the table knows the call (#792 step 3.1).
static MY_CALL: CriticalSectionMutex<Cell<(u32, Option<Call>)>> = CriticalSectionMutex::new(Cell::new((0, None)));

/// `me CALL`: hand the call to the decoders.
pub fn set_my_call(call: &str) {
    if let Some(c) = Call::new(call) {
        MY_CALL.lock(|v| v.set((v.get().0.wrapping_add(1), Some(c))));
    }
}

/// The operator's call if it changed since `seen` (a decoder's last counter); updates `seen`.
pub fn take_my_call(seen: &mut u32) -> Option<Call> {
    let (g, c) = MY_CALL.lock(|v| v.get());
    if g == *seen {
        return None;
    }
    *seen = g;
    c
}

/// The QSO context for a slot (`None` outside the partner's parity).
pub fn qso_for(slot_s: i64) -> Option<Qso> {
    let c = get();
    let q = c.qso?;
    if let Some(p) = c.parity
        && (slot_s / 15).rem_euclid(2) != p as i64
    {
        return None;
    }
    Some(q)
}

mod heapless_words {
    /// The words of a short line, without the heap.
    pub struct Words<'a> {
        w: [&'a str; 8],
        n: usize,
    }
    impl<'a> Words<'a> {
        pub fn new(s: &'a str) -> Self {
            let mut w = [""; 8];
            let mut n = 0;
            for t in s.split_whitespace() {
                if n == 8 {
                    n += 1;
                    break;
                }
                w[n] = t;
                n += 1;
            }
            Self { w, n }
        }
        pub fn len(&self) -> usize {
            self.n
        }
        pub fn get(&self, i: usize) -> &'a str {
            self.w[i]
        }
    }

    /// A short text made with `write!`, without the heap (cut at 64 bytes).
    pub struct Line {
        b: [u8; 64],
        n: usize,
    }
    impl Line {
        pub fn new() -> Self {
            Self { b: [0; 64], n: 0 }
        }
        pub fn as_str(&self) -> &str {
            core::str::from_utf8(&self.b[..self.n]).unwrap_or("")
        }
    }
    impl core::fmt::Write for Line {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let k = s.len().min(self.b.len() - self.n);
            self.b[self.n..self.n + k].copy_from_slice(&s.as_bytes()[..k]);
            self.n += k;
            Ok(())
        }
    }
}

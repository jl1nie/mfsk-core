//! A long activation against the mock IC-705: the program itself (`mfsk-portable`, its own process), over the network remote and over USB, driven as the page drives it (`POST
//! /cmd`, `GET /state.json`), a pile-up of simulated stations ([`mfsk_portable::air::Crowd`]) that starts before the UTC midnight and ends after it, and a link that fails: packets
//! lost all the time, the network gone for seconds, for minutes and in the middle of a frame; the cable pulled for the same times.
//!
//! What must hold at the end: every station that logged us is in the ADIF file, no station is in it that was not there, none twice (but for one that asked again), one ADIF file
//! and one `ALL.TXT` a day; the radio was never keyed longer than a frame while the link was up and is unkeyed at the end; the memory does not grow.
//!
//! **A mock, not a radio**: written from the same reading of the protocol as the client. Real time: `SOAK_MIN` minutes (12 when not set, 6 at least), one test per link and mode:
//! `SOAK_MIN=60 cargo test --release -p mfsk-portable --test soak -- --ignored --nocapture`. `SOAK_DIR`: keep the logs there. `SOAK_SEED`: another crowd.
#![cfg(target_os = "linux")]
use std::collections::HashMap;
use std::io::{BufRead, Read, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use mfsk_portable::air::{Crowd, Proto};
use mfsk_portable::mockradio::{MockRadio, MockState, MockUsb, Options, World};

#[derive(Clone, Copy, PartialEq, Debug)]
enum Link {
    Net,
    Usb,
}

/// The radio, whichever cable it is on.
enum Radio {
    Net(MockRadio),
    Usb(MockUsb),
}

impl Radio {
    fn st(&self) -> &Arc<Mutex<MockState>> {
        match self {
            Radio::Net(m) => &m.st,
            Radio::Usb(m) => &m.st,
        }
    }
    fn link(&self, up: bool) {
        match (self, up) {
            (Radio::Net(m), _) => m.set_link(up),
            (Radio::Usb(m), true) => m.plug(),
            (Radio::Usb(m), false) => m.pull(),
        }
    }
}

/// The program, killed when the test ends however it ends.
struct App {
    child: Child,
    addr: String,
}

impl Drop for App {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl App {
    fn http(&self, req: &str) -> Option<String> {
        let mut s = TcpStream::connect(&self.addr).ok()?;
        s.set_read_timeout(Some(Duration::from_secs(20))).ok()?;
        s.write_all(req.as_bytes()).ok()?;
        let mut o = String::new();
        s.read_to_string(&mut o).ok()?;
        Some(o)
    }
    fn state(&self) -> Option<serde_json::Value> {
        let r = self.http("GET /state.json HTTP/1.1\r\nHost: x\r\n\r\n")?;
        serde_json::from_str(r.split_once("\r\n\r\n")?.1).ok()
    }
    /// An operator's line; the account is `u:p`.
    fn cmd(&self, line: &str) -> String {
        self.http(&format!(
            "POST /cmd HTTP/1.1\r\nHost: x\r\nAuthorization: Basic dTpw\r\nContent-Length: {}\r\n\r\n{line}",
            line.len()
        ))
        .unwrap_or_else(|| "no answer".into())
        .lines()
        .next()
        .unwrap_or("")
        .to_string()
    }
    fn rss_kb(&self) -> u64 {
        std::fs::read_to_string(format!("/proc/{}/status", self.child.id()))
            .unwrap_or_default()
            .lines()
            .find_map(|l| {
                l.strip_prefix("VmRSS:")?
                    .split_whitespace()
                    .next()?
                    .parse()
                    .ok()
            })
            .unwrap_or(0)
    }
}

fn machine_ms() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_millis() as i64
}

/// `(call, record)` of every contact in an ADIF file.
fn contacts(adi: &str) -> Vec<(String, String)> {
    adi.split("<eoh>")
        .last()
        .unwrap_or("")
        .split("<eor>")
        .filter_map(|r| {
            let (n, rest) = r.split_once("<call:")?.1.split_once('>')?;
            Some((
                rest.get(..n.parse().ok()?)?.to_string(),
                r.trim().to_string(),
            ))
        })
        .collect()
}

fn start(link: Link, proto: Proto, skew_ms: i64, dir: &Path, crowd: Crowd) -> (Radio, App) {
    let world = World {
        air: Box::new(crowd),
        proto,
    };
    let mut c = Command::new(env!("CARGO_BIN_EXE_mfsk-portable"));
    let radio = match link {
        Link::Net => {
            let o = Options {
                skew_ms,
                // a radio that still has the client that vanished: the IC-705 serves one
                hold_ms: 20_000,
                ..Default::default()
            };
            let m = MockRadio::start_with("user", "secret", world, o);
            m.set_loss(0.02);
            c.args(["--radio", "ic705", "--icom-addr", &m.addr.to_string()])
                .env("ICOM_USER", "user")
                .env("ICOM_PASS", "secret");
            Radio::Net(m)
        }
        Link::Usb => {
            let m = MockUsb::start(world, dir, true, skew_ms);
            let bin = dir.join("bin");
            m.programs(&bin, env!("CARGO_BIN_EXE_mock_ic705")).unwrap();
            c.args(["--radio", "ic705-usb", "--serial"])
                .arg(&m.serial)
                .args(["--audio-in", "plughw:CARD=CODEC"])
                .args(["--audio-out", "plughw:CARD=CODEC"])
                .env(
                    "PATH",
                    format!("{}:{}", bin.display(), std::env::var("PATH").unwrap()),
                );
            Radio::Usb(m)
        }
    };
    c.args(["--me", "JL1NIE/P PM95", "--proto", proto.name()])
        .args(["--http", "127.0.0.1:0", "--account", "u:p", "--timing"])
        .arg("--log-dir")
        .arg(dir.join("logs"))
        .stdout(std::fs::File::create(dir.join("stdout.txt")).unwrap())
        .stderr(Stdio::piped());
    let mut child = c.spawn().unwrap();
    // its stderr goes to a file, and says where it serves
    let err = std::io::BufReader::new(child.stderr.take().unwrap());
    let mut keep = std::fs::File::create(dir.join("stderr.txt")).unwrap();
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        for l in err.lines().map_while(Result::ok) {
            let _ = writeln!(keep, "{} {l}", machine_ms() / 1000);
            if let Some(a) = l.strip_prefix("serving http://") {
                let _ = tx.send(a.split(' ').next().unwrap().to_string());
            }
        }
    });
    let addr = rx
        .recv_timeout(Duration::from_secs(90))
        .unwrap_or_else(|_| {
            let _ = child.kill();
            panic!(
                "the program does not serve: {}",
                std::fs::read_to_string(dir.join("stderr.txt")).unwrap()
            )
        });
    (radio, App { child, addr })
}

/// When the link goes, for how long, and whether it waits for our transmitter to be keyed.
struct Outage {
    at_s: u64,
    for_s: u64,
    keyed: bool,
}

/// Six in the first 70 % of the run: a blink, half a minute, one longer than the radio's own patience (90 s), two in the middle of a frame.
fn outages(total_s: u64) -> Vec<Outage> {
    [
        (0.12, 3, false),
        (0.20, 8, true),
        (0.30, 30, false),
        (0.45, 100, false),
        (0.62, 40, true),
        (0.72, 2, true),
    ]
    .map(|(f, for_s, keyed)| Outage {
        at_s: (total_s as f64 * f) as u64,
        for_s,
        keyed,
    })
    .into()
}

fn soak(link: Link, proto: Proto, seed: u64) {
    let min: u64 = std::env::var("SOAK_MIN")
        .ok()
        .and_then(|m| m.parse().ok())
        .unwrap_or(12);
    let total_s = min.max(6) * 60;
    let seed = std::env::var("SOAK_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(seed);
    let name = format!("{link:?}-{}", proto.name()).to_lowercase();
    let keep = std::env::var("SOAK_DIR").ok();
    let dir: PathBuf = keep
        .as_ref()
        .map_or_else(std::env::temp_dir, PathBuf::from)
        .join(format!("mfskp-soak-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // the machine's clock is wrong by hours: true UTC, which only the radio's GPS knows, passes midnight after half the run
    let day = 86_400_000;
    let skew_ms = day - (machine_ms() + total_s as i64 * 500).rem_euclid(day);
    let crowd = Crowd::new(seed);
    let callers = crowd.callers();
    let (radio, app) = start(link, proto, skew_ms, &dir, crowd);
    let first = 8;
    for l in [
        "ref POTA JP-0001",
        &format!("target {first}"),
        "cq 1 POTA",
        "arm 40",
    ] {
        let r = app.cmd(l);
        assert!(r.contains(" 200 "), "{l}: {r}");
    }

    let t0 = Instant::now();
    let period_s = proto.timing().period_ms as f32 / 1000.0;
    let mut plan = outages(total_s);
    let mut down: Option<Instant> = None;
    let mut keyed: Option<Instant> = None;
    // the longest the radio was keyed: with the link up all the time, and at all
    let (mut longest, mut longest_down, mut link_fell) = (0f32, 0f32, false);
    let mut rss: Vec<(u64, u64)> = vec![];
    let mut next_look = Instant::now();
    // true UTC, ms
    let (mut stopped_at, mut resumed_at) = (None::<i64>, None::<i64>);
    let mut deaf = vec![];
    let mut up_at: Option<Instant> = None;
    let mut seen_down = 0;
    let mut told = 0;
    while t0.elapsed().as_secs() < total_s {
        std::thread::sleep(Duration::from_millis(20));
        let ptt = radio.st().lock().unwrap().ptt;
        // the faults
        if down.is_none()
            && let Some(o) = plan.first()
            && t0.elapsed().as_secs() >= o.at_s
            && (!o.keyed || (ptt && keyed.is_some_and(|k| k.elapsed().as_secs_f32() > 1.0)))
        {
            radio.link(false);
            down = Some(Instant::now());
        }
        if let Some(d) = down
            && d.elapsed().as_secs() >= plan[0].for_s
        {
            radio.link(true);
            down = None;
            up_at = Some(Instant::now());
            plan.remove(0);
        }
        // the key
        match (ptt, keyed) {
            (true, None) => (keyed, link_fell) = (Some(Instant::now()), false),
            (false, Some(k)) => {
                let s = k.elapsed().as_secs_f32();
                if link_fell {
                    longest_down = longest_down.max(s);
                } else {
                    longest = longest.max(s);
                }
                keyed = None;
            }
            _ => {}
        }
        link_fell |= down.is_some();
        // the operator looks every two seconds
        if next_look > Instant::now() {
            continue;
        }
        next_look = Instant::now() + Duration::from_secs(2);
        // said as it happens
        let h = radio.st().lock().unwrap().heard.clone();
        for h in h.iter().skip(told).filter(|h| h.text.is_none()) {
            println!(
                "{name}: {:.0?}: a frame not readable: slot {}, keyed {:.1} s",
                t0.elapsed(),
                h.slot_ms,
                h.keyed_s
            );
        }
        told = h.len();
        let Some(s) = app.state() else {
            panic!("{name}: the page does not answer at {:.0?}", t0.elapsed())
        };
        let no_link = s["source"] == "no link";
        seen_down += no_link as u32;
        if !no_link
            && down.is_none()
            && let Some(u) = up_at.take()
        {
            deaf.push(u.elapsed().as_secs());
        }
        let q = &s["qso"];
        let logged = q["logged"].as_u64().unwrap();
        if resumed_at.is_none() && logged >= first {
            // the target: it stops by itself, and is left alone for six slots; what it sent in them is judged at the end
            let now = machine_ms() + skew_ms;
            match stopped_at {
                None if q["role"] == "off" => stopped_at = Some(now),
                Some(t) if now - t > 6 * proto.timing().period_ms => {
                    resumed_at = Some(now);
                    for l in ["target 9999", "cq 1 POTA", "arm 40"] {
                        let r = app.cmd(l);
                        assert!(r.contains(" 200 "), "{l}: {r}");
                    }
                }
                _ => {}
            }
        } else if q["armed_left"].as_u64().unwrap() < 5 {
            app.cmd("arm 40");
        }
        let t = t0.elapsed().as_secs();
        if t / 60 >= rss.len() as u64 {
            rss.push((t / 60, app.rss_kb()));
        }
    }
    // the contact that is running ends, and the radio is left alone
    app.cmd("stop");
    std::thread::sleep(Duration::from_secs_f32(period_s * 2.0 + 3.0));
    let st = radio.st().clone();
    let ptt = st.lock().unwrap().ptt;
    let heard = st.lock().unwrap().heard.clone();
    let logins = st.lock().unwrap().logins;
    let gaps = st.lock().unwrap().tx_gaps.clone();
    for (t, g) in &gaps {
        println!(
            "{name}: audio gap at {:.2} s of slot {}: {g:+.0} ms",
            t.rem_euclid(proto.timing().period_ms as f64) / 1000.0,
            (*t as i64).div_euclid(proto.timing().period_ms) * proto.timing().period_ms
        );
    }
    drop(app);
    drop(radio);

    // the log against what the stations have
    let logs = dir.join("logs");
    let files: Vec<String> = mfsk_portable::logbook::list_files(&logs)
        .into_iter()
        .map(|(n, b)| format!("{n} ({b} B)"))
        .collect();
    let of = |ext: &str| -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = std::fs::read_dir(&logs)
            .unwrap()
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|e| e == ext))
            .collect();
        v.sort();
        v
    };
    let adi: Vec<(String, String)> = of("adi")
        .iter()
        .flat_map(|p| contacts(&std::fs::read_to_string(p).unwrap()))
        .collect();
    let callers = callers.lock().unwrap().clone();
    let mut times: HashMap<&str, usize> = HashMap::new();
    for (c, _) in &adi {
        *times.entry(c).or_default() += 1;
    }
    let theirs = callers.iter().filter(|c| c.logged).count();
    let not_in_ours: Vec<&str> = callers
        .iter()
        .filter(|c| c.logged && !times.contains_key(c.call.as_str()))
        .map(|c| c.call.as_str())
        .collect();
    // in our log and not in theirs: the station had gone before our RR73, the RR73 was not readable on the air (the link fell in it), or the station did not
    // copy it and its repeated report did not get through to us; nothing else may be the reason
    let (mut gone, mut cut, mut again, mut other) = (vec![], vec![], vec![], vec![]);
    for c in times.keys() {
        let Some(x) = callers.iter().find(|x| x.call == *c && !x.logged) else {
            continue;
        };
        let rr73 = |h: &mfsk_portable::mockradio::TxHeard| {
            h.text
                .as_ref()
                .is_some_and(|t| t.starts_with(&x.call) && t.ends_with("RR73"))
        };
        if x.left {
            gone.push(*c);
        } else if !heard.iter().any(rr73) {
            cut.push(*c);
        } else if x.missed_rr73 {
            again.push(*c);
        } else {
            other.push(*c);
        }
    }
    let twice: Vec<&str> = times
        .iter()
        .filter(|(_, n)| **n > 1)
        .map(|(c, _)| *c)
        .collect();
    let nobody: Vec<&str> = times
        .keys()
        .filter(|c| !callers.iter().any(|x| x.call == **c))
        .copied()
        .collect();
    let mut dt: Vec<f32> = heard
        .iter()
        .filter_map(|h| Some(h.dt? - proto.dt_bias()))
        .collect();
    dt.sort_by(f32::total_cmp);
    // frames after the target, but for the last contact's RR73, which goes out in the slot after the decision
    let after_target = stopped_at.zip(resumed_at).map(|(a, b)| {
        let a = a + proto.timing().period_ms;
        heard
            .iter()
            .filter(|h| h.slot_ms > a && h.slot_ms < b)
            .count()
    });
    let q = |f: f32| dt[((dt.len() - 1) as f32 * f) as usize];
    let mute = heard.iter().filter(|h| h.text.is_none()).count();
    println!(
        "{name}: {min} min, {} contacts in the ADIF, {theirs} of {} stations logged us; we sent {} frames ({mute} not readable), DT median {:+.3} (5 % {:+.3}, 95 % {:+.3})\n\
         {name}: in theirs and not in ours {not_in_ours:?}; in ours and not in theirs: {} had gone, {} whose RR73 the outage cut, {} that did not copy it and asked again in vain, others {other:?}; twice {twice:?}\n\
         {name}: frames in the slots after the target of {first}: {after_target:?}; keyed at most {longest:.1} s, {longest_down:.1} s with the link lost, {logins} logins\n\
         {name}: \"no link\" seen {seen_down} times; heard again after {deaf:?} s\n\
         {name}: files {files:?}\n\
         {name}: RSS KB by minute {:?}",
        adi.len(),
        callers.len(),
        heard.len(),
        q(0.5),
        q(0.05),
        q(0.95),
        gone.len(),
        cut.len(),
        again.len(),
        rss.iter().map(|r| r.1).collect::<Vec<_>>()
    );
    assert!(nobody.is_empty(), "contacts with nobody: {nobody:?}");
    assert!(not_in_ours.is_empty(), "lost contacts: {not_in_ours:?}");
    assert!(other.is_empty(), "never completed: {other:?}");
    for c in &twice {
        let asked = callers.iter().find(|x| x.call == *c).unwrap().missed_rr73;
        assert!(asked, "{c} is logged twice and did not ask again");
    }
    assert!(!ptt, "the radio is left keyed");
    // our clock, as the others hear it: the stations' own errors (up to 0.3 s) do not become ours
    assert!(q(0.05) > -0.25 && q(0.95) < 0.25, "our frames are off");
    assert!(longest < period_s, "keyed for {longest} s with the link up");
    assert_eq!(of("adi").len(), 1, "one activation, one file: {files:?}");
    assert_eq!(of("TXT").len(), 2, "one ALL.TXT a day: {files:?}");
    assert_eq!(after_target, Some(0), "the target");
    assert!(adi.len() as u64 > first, "{} contacts", adi.len());
    if keep.is_none() {
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[test]
#[ignore = "real time: SOAK_MIN minutes"]
fn an_ft8_activation_over_the_network() {
    soak(Link::Net, Proto::Ft8, 1);
}

#[test]
#[ignore = "real time: SOAK_MIN minutes"]
fn an_ft4_activation_over_the_network() {
    soak(Link::Net, Proto::Ft4, 2);
}

#[test]
#[ignore = "real time: SOAK_MIN minutes"]
fn an_ft8_activation_over_usb() {
    soak(Link::Usb, Proto::Ft8, 3);
}

#[test]
#[ignore = "real time: SOAK_MIN minutes"]
fn an_ft4_activation_over_usb() {
    soak(Link::Usb, Proto::Ft4, 4);
}

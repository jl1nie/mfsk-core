// SPDX-License-Identifier: GPL-3.0-only
//! `mfsk-portable --sim cq|call [--snr -10] [--slots 40] [--http 127.0.0.1:8080] [--account user:pass] [--speed 1]` or `--wav DIR`.
//!
//! A simulated activation: our station on one slot parity and a far station on the other, a noise floor between, every message through the library's encoder and the
//! cells flow. With `--http` the page and `/events` are served while it runs (paced at `--speed` times real time; without `--http` it runs as fast as the decoding goes).

use std::net::TcpListener;
use std::sync::mpsc::sync_channel;

use mfsk_portable::air::{Air, Far, SimAir, WavAir};
use mfsk_portable::clock::{Clock, PacedClock, VirtualClock};
use mfsk_portable::engine::Engine;
use mfsk_portable::logbook::Logbook;
use mfsk_portable::server::{Account, Hub, Server};

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

/// The IC-705's GPS clock sets this machine's UTC offset (`clock::sync_gps`), unless `--no-gps`. A radio with no fix, or no answer, leaves the machine's clock as it is, said on stderr.
fn gps_sync(cat: &mut dyn mfsk_portable::cat::Cat, args: &[String]) {
    if args.iter().any(|a| a == "--no-gps") {
        return;
    }
    match mfsk_portable::clock::sync_gps(cat) {
        Ok(Some(g)) => {
            mfsk_portable::clock::set_offset_ns(g.offset_ns);
            eprintln!(
                "clock: the radio's GPS says this machine is {:+.3} s from UTC ({}, {} reads)",
                -g.offset_ns as f64 / 1e9,
                if g.sharp {
                    "at the radio's second tick, about +-0.05 s"
                } else {
                    "no tick seen: +-0.5 s"
                },
                g.reads
            );
        }
        Ok(None) => eprintln!(
            "clock: the radio has no GPS time (no fix, or not enabled); the machine's clock is used"
        ),
        Err(e) => eprintln!("clock: GPS time not read: {e}; the machine's clock is used"),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let snr: f64 = arg(&args, "--snr")
        .and_then(|s| s.parse().ok())
        .unwrap_or(-10.0);
    let slots: Option<usize> = arg(&args, "--slots").and_then(|s| s.parse().ok());
    let speed: Option<f64> = arg(&args, "--speed").and_then(|s| s.parse().ok());
    let http = arg(&args, "--http");
    // the log (ADIF per activation, ALL.TXT per day) and its downloads: `--log-dir DIR`
    let log_dir: Option<std::path::PathBuf> = arg(&args, "--log-dir").map(Into::into);
    let account = arg(&args, "--account").and_then(|a| {
        a.split_once(':').map(|(u, p)| Account {
            user: u.into(),
            pass: p.into(),
        })
    });
    // 2026-12-08 12:00:00 UTC: a fixed start so a run is reproducible
    let start_s: i64 = 1_796_731_200;

    // a radio: `--radio ic705 --icom-addr 192.168.1.53 --me "JL1NIE/P PM95"` (account in ICOM_USER / ICOM_PASS), or `--radio ic705-usb --serial /dev/serial/by-id/usb-Icom_Inc._IC-705_*-if00 --audio-in plughw:CARD=CODEC --audio-out plughw:CARD=CODEC --me ...`, or `--radio qdx --serial /dev/serial/by-id/usb-QRP_Labs_QDX_Transceiver-if00 --audio-in plughw:CARD=QDX --audio-out plughw:CARD=QDX --me "JL1NIE/P PM95" [--dial HZ] [--amp 4000]`
    let radio = arg(&args, "--radio");
    let (air, script): (Box<dyn Air>, Vec<String>) = if let Some(kind) = &radio {
        let need = |n: &str| arg(&args, n).unwrap_or_else(|| panic!("--radio {kind} needs {n}"));
        // the radio's own dial, read at the start: the log's frequency is what the radio is on unless `--dial` retunes it
        let radio_hz = std::cell::Cell::new(None::<u32>);
        let mut r = match kind.as_str() {
            "qdx" => {
                let line = mfsk_portable::cat::open_serial(&need("--serial"))
                    .unwrap_or_else(|e| panic!("{e}"));
                let mut cat = mfsk_portable::cat::Kenwood::new(line);
                // the radio's own state first: a QDX that does not answer is found here, not in the first slot
                let (hz, tx) = cat
                    .info()
                    .unwrap_or_else(|e| panic!("the radio does not answer CAT: {e}"));
                eprintln!("radio: dial {hz} Hz, transmitting: {tx}");
                radio_hz.set(Some(hz));
                mfsk_portable::radio::RadioAir::from_alsa(
                    "qdx",
                    &mfsk_portable::audio::Command::arecord(&need("--audio-in")),
                    &mfsk_portable::audio::Command::aplay(&need("--audio-out")),
                    Box::new(cat),
                )
            }
            "ic705-usb" => {
                // the radio's USB: port A's CI-V (`/dev/serial/by-id/usb-Icom_Inc._IC-705_*-if00`) at the menu's CI-V USB baud rate (115200 by default), and its sound card
                let baud = arg(&args, "--baud")
                    .and_then(|b| b.parse().ok())
                    .unwrap_or(115_200);
                let line = mfsk_portable::cat::open_serial_baud(&need("--serial"), baud)
                    .unwrap_or_else(|e| panic!("{e}"));
                let mut cat = mfsk_portable::cat::CivSerial::new(line);
                let hz = mfsk_portable::cat::Cat::dial(&mut cat)
                    .unwrap_or_else(|e| panic!("the radio does not answer CI-V: {e}"));
                eprintln!("radio: dial {hz} Hz");
                radio_hz.set(Some(hz));
                // USB with the data flag, as a digital mode wants
                cat.set_usb_data().unwrap_or_else(|e| panic!("{e}"));
                gps_sync(&mut cat, &args);
                mfsk_portable::radio::RadioAir::from_alsa(
                    "ic705",
                    &mfsk_portable::audio::Command::arecord(&need("--audio-in")),
                    &mfsk_portable::audio::Command::aplay(&need("--audio-out")),
                    Box::new(cat),
                )
            }
            "ic705" => {
                // the radio's network remote (LAN / Wi-Fi): `--icom-addr HOST[:PORT]`, the account in ICOM_USER / ICOM_PASS (not on the command line: `ps` shows it)
                let (user, pass) = (
                    std::env::var("ICOM_USER").unwrap_or_default(),
                    std::env::var("ICOM_PASS").unwrap_or_default(),
                );
                if user.is_empty() {
                    panic!(
                        "--radio ic705 needs the radio's network account in ICOM_USER and ICOM_PASS"
                    );
                }
                let cfg = mfsk_portable::icomnet::Config::new(&need("--icom-addr"), &user, &pass)
                    .unwrap_or_else(|e| panic!("{e}"));
                let parts = mfsk_portable::icomnet::connect(cfg).unwrap_or_else(|e| panic!("{e}"));
                // up when its audio flows; a refused login or a busy radio says so
                let t = std::time::Instant::now();
                while !parts.health.up.load(std::sync::atomic::Ordering::Relaxed) {
                    if t.elapsed() > std::time::Duration::from_secs(60) {
                        panic!(
                            "the radio did not stream in 60 s: {}",
                            parts
                                .health
                                .last
                                .lock()
                                .map(|l| l.clone())
                                .unwrap_or_default()
                        );
                    }
                    std::thread::sleep(std::time::Duration::from_millis(200));
                }
                let mut cat = parts.cat;
                // USB with the data flag, as a digital mode wants
                cat.set_usb_data().unwrap_or_else(|e| panic!("{e}"));
                gps_sync(&mut cat, &args);
                let hz = mfsk_portable::cat::Cat::dial(&mut cat);
                eprintln!("radio: connected, dial {hz:?}");
                radio_hz.set(hz.ok());
                mfsk_portable::radio::RadioAir::new(
                    "ic705",
                    Box::new(parts.audio_in),
                    Box::new(parts.audio_out),
                    Box::new(cat),
                )
            }
            k => panic!("--radio qdx|ic705|ic705-usb, not {k}"),
        }
        .unwrap_or_else(|e| panic!("{e}"));
        if let Some(a) = arg(&args, "--amp").and_then(|a| a.parse().ok()) {
            r = r.with_amplitude(a);
        }
        let mut script = vec![format!("me {}", need("--me"))];
        if let Some(d) = arg(&args, "--dial") {
            script.push(format!("dial {d}"));
        } else if let Some(hz) = radio_hz.get() {
            script.push(format!("dial {hz}"));
        }
        (Box::new(r), script)
    } else if let Some(dir) = arg(&args, "--wav") {
        (
            Box::new(
                WavAir::from_dir(std::path::Path::new(&dir))
                    .unwrap_or_else(|e| panic!("--wav {dir}: {e}")),
            ),
            vec!["me JL1NIE/P PM95".into()],
        )
    } else {
        let mode = arg(&args, "--sim").unwrap_or_else(|| "cq".into());
        // far on parity 0, us on parity 1: the slots from `start_s` (a multiple of 30) alternate 0, 1, 0, ...
        match mode.as_str() {
            "cq" => (
                Box::new(SimAir::new(1, snr, Far::hunter("W1AW", "FN31", 0, 1_000.0))),
                vec![
                    "me JL1NIE/P PM95".into(),
                    "target 3".into(),
                    "ref POTA JA-0001".into(),
                    "cq 1 POTA".into(),
                    "arm 40".into(),
                ],
            ),
            "call" => (
                Box::new(SimAir::new(1, snr, Far::cq("W1AW", "FN31", 0, 1_000.0))),
                // the far CQ must be heard first; `call` is sent once its CQ is in the decodes (see the loop below)
                vec!["me JL1NIE/P PM95".into(), "arm 40".into()],
            ),
            m => panic!("--sim cq|call, not {m}"),
        }
    };
    let clock: Box<dyn Clock> = match (&http, speed) {
        _ if radio.is_some() => Box::new(PacedClock::utc(1.0)),
        (_, Some(s)) => Box::new(PacedClock::from(start_s * 1_000_000_000, s)),
        (Some(_), None) => Box::new(PacedClock::from(start_s * 1_000_000_000, 1.0)),
        (None, None) => Box::new(VirtualClock::new(start_s * 1_000_000_000)),
    };

    let mut engine = Engine::new(clock, air);
    // a radio's clock is trimmed by the DTs of what it decodes (`clock::DtTrim`), unless `--no-trim`
    engine.dt_trim = radio.is_some() && !args.iter().any(|a| a == "--no-trim");
    if let Some(d) = &log_dir {
        engine = engine.with_logbook(Logbook::open(d));
    }
    let (hub, events) = Hub::spawn();
    let (cmd_tx, cmd_rx) = sync_channel(16);
    engine.attach(cmd_rx, events);
    let _server = http.as_ref().map(|addr| {
        let l = TcpListener::bind(addr).unwrap_or_else(|e| panic!("--http {addr}: {e}"));
        eprintln!(
            "serving http://{} (commands need --account user:pass)",
            l.local_addr().unwrap()
        );
        Server::spawn(
            l,
            hub.clone(),
            cmd_tx.clone(),
            account.clone(),
            log_dir.clone(),
        )
    });
    // `--proto ft4`: the protocol is set before anything else, while the machines are off
    if let Some(p) = arg(&args, "--proto") {
        println!("> proto {p}: {:?}", engine.command(&format!("proto {p}")));
    }
    for l in &script {
        println!("> {l}: {:?}", engine.command(l));
    }
    let calling = arg(&args, "--sim").as_deref() == Some("call");
    // a radio runs until it is stopped; a simulation for 40 slots unless told
    let n = slots.unwrap_or(if radio.is_some() { usize::MAX } else { 40 });
    let period_ms = engine.proto().timing().period_ms;
    // the far station's CQ must be in the decodes first: 60 s in, as the FT8 slot 4 is
    let call_at = 60_000 / period_ms;
    let mut s = start_s * 1000;
    if radio.is_some() {
        // the next slot boundary at least 2 s away (the sound card's stream and the first CAT answers are up by then)
        let now_ms = mfsk_portable::clock::utc_ns().div_euclid(1_000_000);
        s = (now_ms + 2_000).div_euclid(period_ms) * period_ms + period_ms;
    }
    for i in 0..n {
        let before = engine.decodes.len();
        engine.step_slot(s);
        for (slot, t) in &engine.decodes[before..] {
            println!("{:.1} RX {t}", *slot as f64 / 1000.0);
        }
        if calling && i as i64 == call_at {
            println!("> call W1AW: {:?}", engine.command("call W1AW"));
        }
        s += period_ms;
    }
    for t in &engine.tx_log {
        println!("{:.1} TX {}", t.slot_ms as f64 / 1000.0, t.text);
    }
    for l in &engine.logged {
        println!(
            "LOGGED {} sent {:+03} rcvd {:?} by {:?}",
            l.rec.call, l.rec.rst_sent, l.rec.rst_rcvd, l.by
        );
    }
    println!(
        "activation: {:?}, dropped events {}",
        engine.session.activation(),
        engine.dropped()
    );
}

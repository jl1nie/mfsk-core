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

    let (air, script): (Box<dyn Air>, Vec<String>) = if let Some(dir) = arg(&args, "--wav") {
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
        (_, Some(s)) => Box::new(PacedClock::from(start_s * 1_000_000_000, s)),
        (Some(_), None) => Box::new(PacedClock::from(start_s * 1_000_000_000, 1.0)),
        (None, None) => Box::new(VirtualClock::new(start_s * 1_000_000_000)),
    };

    let mut engine = Engine::new(clock, air);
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
    let n = slots.unwrap_or(40);
    let period_ms = engine.proto().timing().period_ms;
    // the far station's CQ must be in the decodes first: 60 s in, as the FT8 slot 4 is
    let call_at = 60_000 / period_ms;
    let mut s = start_s * 1000;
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

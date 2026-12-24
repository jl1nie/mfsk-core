// SPDX-License-Identifier: GPL-3.0-only
//! `mock_ic705 [--bind 127.0.0.1:50001] [--sim cq|call|crowd | --wav DIR] [--proto ft8|ft4] [--snr -10]`: a mock IC-705 network remote (`mockradio`) with a simulated far station or
//! a recording behind it, in real time. The account is `ICOM_USER` / `ICOM_PASS` (default `user` / `secret`). Point the app at it:
//!
//! ```text
//! mock_ic705 --sim cq --proto ft4 &
//! ICOM_USER=user ICOM_PASS=secret mfsk-portable --radio ic705 --icom-addr 127.0.0.1:50001 --me "JL1NIE/P PM95" --proto ft4 --http 127.0.0.1:8080
//! ```
//! then press START CQ on the page: the far station answers through the radio's audio stream and the QSO runs in real time. `--sim call`: the far station calls CQ.

use mfsk_portable::air::{Crowd, Far, Proto, SimAir, WavAir};
use mfsk_portable::mockradio::{MockRadio, Options, World};

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .cloned()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // the USB mock's sound card: this program in the place of `arecord` / `aplay` (`MockUsb::programs`)
    for (name, run) in [
        (
            "--arecord",
            mfsk_portable::mockradio::stand_in_arecord as fn(u16, &[String]) -> std::io::Result<()>,
        ),
        ("--aplay", mfsk_portable::mockradio::stand_in_aplay),
    ] {
        if let Some(port) = arg(&args, name).and_then(|p| p.parse().ok()) {
            if let Err(e) = run(port, &args) {
                eprintln!("{}: {e}", &name[2..]);
                std::process::exit(1);
            }
            return;
        }
    }
    let proto = Proto::parse(&arg(&args, "--proto").unwrap_or_else(|| "ft8".into()))
        .unwrap_or_else(|| panic!("--proto ft8|ft4"));
    let snr: f64 = arg(&args, "--snr")
        .and_then(|s| s.parse().ok())
        .unwrap_or(-10.0);
    let bind = arg(&args, "--bind").unwrap_or_else(|| "127.0.0.1:50001".into());
    let air: Box<dyn mfsk_portable::air::Air> = if let Some(dir) = arg(&args, "--wav") {
        Box::new(
            WavAir::from_dir(std::path::Path::new(&dir))
                .unwrap_or_else(|e| panic!("--wav {dir}: {e}")),
        )
    } else {
        match arg(&args, "--sim").unwrap_or_else(|| "cq".into()).as_str() {
            "cq" => Box::new(SimAir::new(1, snr, Far::hunter("W1AW", "FN31", 0, 1_000.0))),
            "call" => Box::new(SimAir::new(1, snr, Far::cq("W1AW", "FN31", 0, 1_000.0))),
            "crowd" => Box::new(Crowd::new(1)),
            m => panic!("--sim cq|call|crowd, not {m}"),
        }
    };
    let (user, pass) = (
        std::env::var("ICOM_USER").unwrap_or_else(|_| "user".into()),
        std::env::var("ICOM_PASS").unwrap_or_else(|_| "secret".into()),
    );
    let radio = MockRadio::start_with(
        &user,
        &pass,
        World { air, proto },
        Options {
            bind,
            ..Default::default()
        },
    );
    eprintln!(
        "mock IC-705 on {} ({}), account {user}; Ctrl-C to stop",
        radio.addr,
        proto.label()
    );
    loop {
        std::thread::sleep(std::time::Duration::from_secs(5));
        let s = radio.st.lock().unwrap();
        eprintln!(
            "dial {} Hz, ptt {}, slots streamed {}, transmissions heard {}",
            s.freq,
            s.ptt,
            s.rx_slots.len(),
            s.heard.len()
        );
        for h in s.heard.iter().rev().take(1) {
            eprintln!("  last on the air: {:?} (DT {:?})", h.text, h.dt);
        }
    }
}

// SPDX-License-Identifier: GPL-3.0-only
//! Tier A for `mfsk-serve`: the protocol, and the state that is the reason for keeping a process.
//!
//! No test reads a clock or sleeps. The audio is the vendored `qso3_busy.wav` and signals the
//! tests synthesise with a fixed-seed noise; a missing fixture is a failure, not a skip.
//! Run with `--release` (the decodes are slow in a debug build):
//! `cargo test -p mfsk-serve --release`.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};

use mfsk_core::decoder::{AnyDecoder, Depth, default_params};
use mfsk_core::registry::Mode;
use mfsk_serve::Server;
use serde_json::{Value, json};

const QSO3: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../embedded-poc/assets/qso3_busy.wav"
);

fn fixture() -> &'static str {
    assert!(
        Path::new(QSO3).is_file(),
        "vendored fixture missing: {QSO3}"
    );
    QSO3
}

fn tmp(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("mfsk_serve_{}_{name}", std::process::id()))
}

fn ask(server: &mut Server, request: Value) -> Vec<Value> {
    server.handle(&request.to_string())
}

fn texts(lines: &[Value]) -> BTreeSet<String> {
    lines
        .iter()
        .filter(|l| l["type"] == "row")
        .map(|l| l["text"].as_str().unwrap().to_string())
        .collect()
}

fn done(lines: &[Value]) -> &Value {
    let last = lines.last().expect("a response");
    assert_eq!(last["type"], "done", "last line: {last}");
    last
}

/// The 16-bit samples of the vendored recording, read the way a person would (RIFF chunks).
fn qso3_samples() -> Vec<i16> {
    let b = std::fs::read(fixture()).unwrap();
    let mut p = 12;
    while p + 8 <= b.len() {
        let n = u32::from_le_bytes(b[p + 4..p + 8].try_into().unwrap()) as usize;
        if &b[p..p + 4] == b"data" {
            return b[p + 8..p + 8 + n]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| i16::from_le_bytes(*c))
                .collect();
        }
        p += 8 + n + (n & 1);
    }
    panic!("no data chunk");
}

/// One FT8 period: `frame` (what an `encode` request wrote) at the nominal 0.5 s start in
/// fixed-seed noise, as a `.raw` file. A +40 dB signal, so a decode failure is the server's.
fn period_with(frame_raw: &Path, name: &str) -> PathBuf {
    let frame: Vec<i16> = std::fs::read(frame_raw)
        .unwrap()
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| i16::from_le_bytes(*c))
        .collect();
    let mut state = 0x2545_F491_4F6C_DD1Du64; // xorshift; the sum of 12 uniforms is ~N(0, 1)
    let mut gauss = move || {
        let mut a = 0.0f32;
        for _ in 0..12 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            a += (state >> 40) as f32 / (1u64 << 24) as f32;
        }
        a - 6.0
    };
    let start = 6_000;
    let mut bytes = Vec::with_capacity(360_000);
    for i in 0..180_000usize {
        let s = frame.get(i.wrapping_sub(start)).copied().unwrap_or(0) as f32;
        let v = (s * 0.4 + 20.0 * gauss()).round() as i16;
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    let path = tmp(&format!("{name}.raw"));
    std::fs::write(&path, bytes).unwrap();
    path
}

/// `text` as an FT8 period at `f0_hz`, written by an `encode` request on a server of its own
/// (so the decoder under test learns nothing from the encoding).
fn ft8_period(text: &str, f0_hz: f32, name: &str) -> PathBuf {
    let frame = tmp(&format!("{name}.frame.raw"));
    let r = ask(
        &mut Server::new(),
        json!({"op":"encode","mode":"FT8","text":text,"f0_hz":f0_hz,"rate":12000,"amplitude":15000,
               "out":frame}),
    );
    assert_eq!(r[0]["type"], "encoded", "{r:?}");
    period_with(&frame, name)
}

#[test]
fn a_decode_request_returns_what_the_library_returns() {
    let mut server = Server::new();
    let lines = ask(
        &mut server,
        json!({"op":"decode","id":7,"mode":"FT8","wav":fixture(),"depth":"normal"}),
    );
    assert!(
        lines.iter().all(|l| l["id"] == 7),
        "every line carries the id"
    );
    let d = done(&lines);
    assert_eq!(d["rows"].as_u64().unwrap() as usize, lines.len() - 1);

    let mut direct = AnyDecoder::new(Mode::Ft8, default_params(Mode::Ft8).depth(Depth::Normal));
    let want: BTreeSet<String> = direct
        .decode_i16(&qso3_samples(), None)
        .rows
        .iter()
        .map(|r| r.decoded.text.clone())
        .collect();
    assert!(
        want.len() >= 20,
        "the busy band decodes {} messages",
        want.len()
    );
    assert_eq!(texts(&lines), want);
}

#[test]
fn the_checkpoints_end_with_the_period_the_whole_call_gives() {
    let call = |server: &mut Server, samples: usize| {
        ask(
            server,
            json!({"op":"decode","mode":"FT8","wav":fixture(),"depth":"normal",
                   "period":7,"prefix":true,"samples":samples}),
        )
    };
    let mut server = Server::new();
    let a = call(&mut server, 141_696);
    let b = call(&mut server, 162_432);
    let end = call(&mut server, 180_000);

    let whole = ask(
        &mut Server::new(),
        json!({"op":"decode","mode":"FT8","wav":fixture(),"depth":"normal"}),
    );
    assert!(!texts(&a).is_empty(), "checkpoint A already decodes");
    assert!(texts(&b).is_empty(), "checkpoint B only subtracts");
    assert!(
        texts(&a).is_subset(&texts(&end)),
        "the last call holds the whole period"
    );
    assert_eq!(
        texts(&end),
        texts(&whole),
        "and it is what a whole-period call returns"
    );
}

#[test]
fn a_hashed_call_is_resolved_by_what_the_process_has_learned() {
    // `JA1ABC` is sent as a hash beside a compound call: a receiver that has not heard it
    // prints `<...>`.
    let hashed = ft8_period("<JA1ABC> PJ4/K1ABC RR73", 1500.0, "hashed");
    let decode = |server: &mut Server, extra: Value| {
        let mut req = json!({"op":"decode","mode":"FT8","wav":hashed,"depth":"normal"});
        req.as_object_mut()
            .unwrap()
            .extend(extra.as_object().unwrap().clone());
        texts(&ask(server, req))
    };

    let cold = decode(&mut Server::new(), json!({}));
    assert!(
        cold.contains("<...> PJ4/K1ABC RR73"),
        "a fresh process: {cold:?}"
    );

    let told = decode(&mut Server::new(), json!({"learn": ["JA1ABC"]}));
    assert!(
        told.contains("<JA1ABC> PJ4/K1ABC RR73"),
        "after `learn`: {told:?}"
    );

    // Heard in full in an earlier request of the same process.
    let heard = ft8_period("CQ JA1ABC PM95", 1000.0, "heard");
    let mut server = Server::new();
    let first = texts(&ask(
        &mut server,
        json!({"op":"decode","mode":"FT8","wav":heard,"depth":"normal"}),
    ));
    assert!(first.contains("CQ JA1ABC PM95"), "{first:?}");
    let later = decode(&mut server, json!({}));
    assert!(
        later.contains("<JA1ABC> PJ4/K1ABC RR73"),
        "next request, same process: {later:?}"
    );
}

#[test]
fn what_an_encode_request_sends_as_a_hash_is_learned() {
    let reply = ft8_period("<JA1ABC> PJ4/K1ABC RR73", 1500.0, "reply");
    let mut server = Server::new();
    let sent = ask(
        &mut server,
        json!({"op":"encode","id":"tx","mode":"FT8","text":"CQ JA1ABC PM95","f0_hz":1500,
               "rate":48000,"out":tmp("tx.raw")}),
    );
    assert_eq!(sent[0]["id"], "tx");
    assert_eq!(sent[0]["text"], "CQ JA1ABC PM95");
    assert_eq!(sent[0]["hashed_calls"], json!(["JA1ABC"]));
    // 79 symbols of 0.16 s at 48 kHz.
    assert_eq!(sent[0]["samples"], 79 * 7_680);
    let got = texts(&ask(
        &mut server,
        json!({"op":"decode","mode":"FT8","wav":reply,"depth":"normal"}),
    ));
    assert!(got.contains("<JA1ABC> PJ4/K1ABC RR73"), "{got:?}");
}

#[test]
fn an_encoded_message_decodes_back() {
    let period = ft8_period("CQ JA1ABC PM95", 1503.7, "roundtrip");
    let lines = ask(
        &mut Server::new(),
        json!({"op":"decode","mode":"FT8","wav":period,"depth":"fast"}),
    );
    let row = lines
        .iter()
        .find(|l| l["text"] == "CQ JA1ABC PM95")
        .unwrap_or_else(|| panic!("not decoded: {lines:?}"));
    assert!(
        (row["freq_hz"].as_f64().unwrap() - 1503.7).abs() < 1.0,
        "{row}"
    );
    assert!((row["dt_sec"].as_f64().unwrap()).abs() < 0.05, "{row}");
}

#[test]
fn a_request_that_cannot_be_served_gets_one_error_line_and_the_next_is_served() {
    let mut server = Server::new();
    let bad: [(Value, &str); 7] = [
        (json!("not an object"), "bad request"),
        (
            json!({"op":"decode","id":1,"mode":"NOPE","wav":"x"}),
            "unknown mode",
        ),
        (
            json!({"op":"decode","id":"two","mode":"FT8","wav":"/does/not/exist.wav"}),
            "cannot read",
        ),
        (
            json!({"op":"decode","id":3,"mode":"FT8","wav":fixture(),"prefix":true}),
            "`prefix` needs `period`",
        ),
        (
            json!({"op":"decode","id":4,"mode":"FT8","wav":fixture(),"depth":"warp"}),
            "unknown depth",
        ),
        (
            json!({"op":"decode","id":5,"mode":"FT8","wav":fixture(),"bogus":1}),
            "unknown field",
        ),
        (
            json!({"op":"encode","id":6,"mode":"FT8","text":"CQ JA1ABC PM95","f0_hz":1500,"rate":0,"out":tmp("x")}),
            "rate",
        ),
    ];
    for (request, expect) in bad {
        let lines = server.handle(&request.to_string());
        assert_eq!(lines.len(), 1, "{request}: {lines:?}");
        assert_eq!(lines[0]["type"], "error");
        assert!(
            lines[0]["error"].as_str().unwrap().contains(expect),
            "{expect}: {}",
            lines[0]
        );
        assert_eq!(
            lines[0]["id"],
            request.get("id").cloned().unwrap_or(Value::Null)
        );
    }
    let lines = server.handle("this is not JSON");
    assert_eq!((lines.len(), &lines[0]["type"]), (1, &json!("error")));
    assert!(lines[0].get("id").is_none());

    let ok = ask(
        &mut server,
        json!({"op":"decode","mode":"FT8","wav":fixture(),"depth":"fast"}),
    );
    assert!(
        done(&ok)["rows"].as_u64().unwrap() >= 10,
        "still serving after the errors"
    );
}

#[test]
fn a_file_that_is_not_12_khz_mono_is_refused() {
    let mut wav = Vec::new();
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&(36u32 + 8).to_le_bytes());
    wav.extend_from_slice(b"WAVEfmt ");
    wav.extend_from_slice(&16u32.to_le_bytes());
    for v in [1u16, 1] {
        wav.extend_from_slice(&v.to_le_bytes()); // PCM, mono
    }
    wav.extend_from_slice(&48_000u32.to_le_bytes()); // the wrong rate
    wav.extend_from_slice(&96_000u32.to_le_bytes());
    for v in [2u16, 16] {
        wav.extend_from_slice(&v.to_le_bytes());
    }
    wav.extend_from_slice(b"data");
    wav.extend_from_slice(&8u32.to_le_bytes());
    wav.extend_from_slice(&[0u8; 8]);
    let path = tmp("48k.wav");
    std::fs::write(&path, wav).unwrap();
    let lines = ask(
        &mut Server::new(),
        json!({"op":"decode","mode":"FT8","wav":path}),
    );
    assert_eq!(lines[0]["type"], "error");
    assert!(
        lines[0]["error"]
            .as_str()
            .unwrap()
            .contains("12000 Hz expected"),
        "{}",
        lines[0]
    );
}

#[test]
fn a_budget_that_is_spent_before_the_call_cuts_the_search() {
    let lines = ask(
        &mut Server::new(),
        json!({"op":"decode","mode":"FT8","wav":fixture(),"depth":"fast","budget_ms":0}),
    );
    let d = done(&lines);
    assert_eq!(d["budget"]["exhausted"], true, "{d}");
    assert!(
        texts(&lines).len() < 14,
        "the search was cut, so fewer than the whole call's rows"
    );
}

#[test]
fn bench_names_every_call_it_times() {
    let mut out = Vec::new();
    mfsk_serve::bench(Path::new(fixture()), Mode::Ft8, 1, &mut out).unwrap();
    let out = String::from_utf8(out).unwrap();
    for depth in ["Fast", "Normal", "Deep"] {
        assert!(
            out.contains(&format!("depth={depth} whole #0 (cold)")),
            "{out}"
        );
        assert!(
            out.contains(&format!("depth={depth} prefix period 0")),
            "{out}"
        );
    }
    assert!(
        out.contains("@141696:") && out.contains("@180000:"),
        "{out}"
    );
}

/// The cells flow's two MCU presets (P0's window, P1's late path), asked for by `flow`: FT8, the slot at 8 kHz, in the faithful call's lines. On `qso3_busy` the window path's messages are a subset of the late
/// path's, and the late path's of the faithful (`deep`) call's; the `done` line names the flow.
#[test]
fn the_cells_flows_answer_in_the_faithful_calls_lines() {
    let mut server = Server::new();
    let faithful = texts(&ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture()}),
    ));
    let window = ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "window"}),
    );
    let late = ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "late"}),
    );
    assert_eq!(done(&window)["flow"], "window");
    assert_eq!(done(&late)["flow"], "late");
    let (w, l) = (texts(&window), texts(&late));
    assert!(
        w.len() >= 9,
        "the window path decodes the strong signals of the slot: {w:?}"
    );
    assert!(
        w.contains("W1FC F5BZB -08") && w.contains("CQ F5RXL IN94"),
        "{w:?}"
    );
    assert!(
        w.is_subset(&l),
        "the late path keeps what the window path has: {:?}",
        w.difference(&l)
    );
    assert!(
        l.len() > w.len(),
        "the subtraction pass adds decodes on this slot: {} against {}",
        l.len(),
        w.len()
    );
    assert!(
        l.is_subset(&faithful),
        "not in the faithful call: {:?}",
        l.difference(&faithful)
    );
    // the same rows a client of the faithful call reads
    let row = &window[0];
    for key in ["type", "mode", "text", "freq_hz", "dt_sec", "snr_db"] {
        assert!(row.get(key).is_some(), "{key} missing from {row}");
    }
    // `faithful` named is the default
    let named = texts(&ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "faithful"}),
    ));
    assert_eq!(named, faithful);
}

/// What the cells flows do not take is refused, in one `error` line, and the next request is served.
#[test]
fn a_cells_flow_refuses_what_is_the_faithful_calls() {
    let mut server = Server::new();
    let error = |lines: &[Value]| -> String {
        assert_eq!(lines.len(), 1, "{lines:?}");
        assert_eq!(lines[0]["type"], "error", "{lines:?}");
        lines[0]["error"].as_str().unwrap().to_string()
    };
    for (extra, key) in [
        (json!({"depth": "fast"}), "depth"),
        (json!({"prefix": true, "period": 1}), "prefix"),
        (json!({"budget_ms": 100}), "budget_ms"),
        (json!({"learn": ["K1ABC"]}), "learn"),
        (json!({"period": 3}), "period"),
    ] {
        let mut request =
            json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "window"});
        request
            .as_object_mut()
            .unwrap()
            .extend(extra.as_object().unwrap().clone());
        let message = error(&ask(&mut server, request));
        assert!(message.contains(key), "{key}: {message}");
    }
    let message = error(&ask(
        &mut server,
        json!({"op": "decode", "mode": "FT4", "wav": fixture(), "flow": "window"}),
    ));
    assert!(message.contains("FT8"), "{message}");
    let message = error(&ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "bogus"}),
    ));
    assert!(message.contains("unknown flow"), "{message}");
    let ok = ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "window", "band": [300.0, 2500.0]}),
    );
    assert_eq!(done(&ok)["type"], "done");
}

/// The slot steps (`slot_open`, `slot_feed`, `slot_emit`, `slot_sic`, `slot_finish`) over `qso3_busy`, fed in 100 ms chunks of 8 kHz audio, find what the cells flow's late path finds in one call
/// (`flow: late`): **every message of `late` and more**, none twice, from the three places (emit, sic, tail); and the transmit stream's chunks, read in any size, are the samples of the batch
/// `encode` of the same text, bit for bit. **Fails if** a step loses a decode the one-call flow makes, repeats a message, the emit runs before its rows are in, or the stream differs from the batch.
#[test]
fn the_slot_steps_find_what_the_one_call_flow_finds_and_the_transmit_stream_is_the_batch() {
    use mfsk_serve::{base64_decode, base64_encode};
    let mut server = Server::new();
    let raw = tmp("qso3_8k.raw");
    let r = ask(
        &mut server,
        json!({"op": "resample", "wav": fixture(), "out": raw.to_str().unwrap()}),
    );
    assert_eq!(r.last().unwrap()["type"], "resampled", "{r:?}");
    let peak = r.last().unwrap()["peak"].as_i64().unwrap();
    let data = std::fs::read(&raw).unwrap();
    std::fs::remove_file(&raw).ok();

    let late = texts(&ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "flow": "late"}),
    ));
    assert!(late.len() >= 10, "the one-call flow decodes {}", late.len());

    ask(&mut server, json!({"op": "slot_open", "peak": peak}));
    let early = ask(&mut server, json!({"op": "slot_emit"}));
    assert_eq!(
        early.last().unwrap()["type"],
        "error",
        "the emit before its rows are in is an error"
    );
    let mut seen: Vec<String> = Vec::new();
    let chunks: Vec<&[u8]> = data.chunks(800 * 2).take(150).collect();
    for (i, c) in chunks.iter().enumerate() {
        let lines = ask(
            &mut server,
            json!({"op": "slot_feed", "samples": base64_encode(c)}),
        );
        assert_eq!(done(&lines)["step"], "slot_feed");
        let t = (i + 1) as f64 * 0.1;
        if (t - 14.1).abs() < 1e-6 {
            let l = ask(&mut server, json!({"op": "slot_emit"}));
            seen.extend(texts(&l));
        }
        if (t - 14.2).abs() < 1e-6 {
            let l = ask(&mut server, json!({"op": "slot_sic", "staged": true}));
            seen.extend(texts(&l));
        }
    }
    let l = ask(&mut server, json!({"op": "slot_finish"}));
    seen.extend(texts(&l));
    let unique: BTreeSet<&String> = seen.iter().collect();
    assert_eq!(
        unique.len(),
        seen.len(),
        "a message came back twice: {seen:?}"
    );
    let got: BTreeSet<String> = seen.into_iter().collect();
    let lost: Vec<&String> = late.difference(&got).collect();
    assert!(
        lost.len() <= 1,
        "the steps lost {lost:?} of the one-call flow's {late:?}"
    );

    // the drivers' default for FT8 (`slot_driver.py`): no emit, the SIC at 13.4 s (`staged` true with no emit before it starts from nothing), the tail
    ask(&mut server, json!({"op": "slot_open", "peak": peak}));
    let mut seen: Vec<String> = Vec::new();
    for (i, c) in chunks.iter().enumerate() {
        ask(
            &mut server,
            json!({"op": "slot_feed", "samples": base64_encode(c)}),
        );
        if (((i + 1) as f64 * 0.1) - 13.4).abs() < 1e-6 {
            let l = ask(&mut server, json!({"op": "slot_sic", "staged": true}));
            assert_eq!(done(&l)["step"], "slot_sic", "{l:?}");
            seen.extend(texts(&l));
        }
    }
    seen.extend(texts(&ask(&mut server, json!({"op": "slot_finish"}))));
    let unique: BTreeSet<&String> = seen.iter().collect();
    assert_eq!(
        unique.len(),
        seen.len(),
        "with no emit, a message came back twice: {seen:?}"
    );
    let got: BTreeSet<String> = seen.into_iter().collect();
    let lost: Vec<&String> = late.difference(&got).collect();
    assert!(
        lost.len() <= 1,
        "with no emit, the steps lost {lost:?} of the one-call flow's {late:?}"
    );

    // the transmit stream against the library's batch waveform
    use mfsk_core::Ft8;
    use mfsk_core::encoder::encode;
    use mfsk_core::engine::tx::synthesize_i16;
    let want = synthesize_i16::<Ft8>(
        encode(Mode::Ft8, "JA1ABC JL1NIE R-10").unwrap().tones(),
        48_000,
        1_500.0,
        14_000,
    );
    let open = ask(
        &mut server,
        json!({"op": "tx_open", "text": "JA1ABC JL1NIE R-10", "rate": 48000}),
    );
    assert_eq!(
        open.last().unwrap()["samples"].as_u64().unwrap() as usize,
        want.len()
    );
    let mut got: Vec<i16> = Vec::new();
    for n in [960usize, 1, 7, 4_099, 100_000, 1_000_000] {
        let l = ask(&mut server, json!({"op": "tx_read", "n": n}));
        let a = l.last().unwrap();
        let bytes = base64_decode(a["data"].as_str().unwrap()).unwrap();
        got.extend(
            bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|b| i16::from_le_bytes(*b)),
        );
        if a["remaining"] == 0 {
            break;
        }
    }
    assert_eq!(
        got, want,
        "the stream read in chunks of any size is the batch waveform"
    );
}

/// The lanes run at once: a `tx_read` is answered while a `decode` of the same process is still running, and each lane answers in its own order. **Fails if** a long request holds up the
/// transmit lane (the answers come in request order), or a lane's own order is not kept.
#[test]
fn a_transmit_read_is_answered_while_a_decode_runs() {
    let (host, answers) = mfsk_serve::Host::spawn();
    host.send(
        &json!({"op": "decode", "id": "slow", "mode": "FT8", "wav": fixture(), "depth": "deep"})
            .to_string(),
    );
    host.send(&json!({"op": "tx_open", "id": "open", "text": "JA1ABC JL1NIE R-10"}).to_string());
    for k in 0..5 {
        host.send(&json!({"op": "tx_read", "id": format!("read{k}"), "n": 960}).to_string());
    }
    drop(host);
    let order: Vec<String> = answers
        .iter()
        .map(|lines| lines[0]["id"].as_str().unwrap().to_string())
        .collect();
    assert_eq!(order.len(), 7, "{order:?}");
    assert_eq!(
        order.last().unwrap(),
        "slow",
        "the decode answers last, after the transmit lane's six: {order:?}"
    );
    let tx: Vec<&String> = order.iter().filter(|i| i.as_str() != "slow").collect();
    assert_eq!(
        tx,
        ["open", "read0", "read1", "read2", "read3", "read4"],
        "the lane's order"
    );
}

/// FT4 over the slot steps: a frame from `tx_open` (mode FT4, 8 kHz, so the transmit stream is the slot's audio too) placed 0.5 s into a 7.5 s slot, with a fixed-seed noise, is fed in 100 ms chunks;
/// the message comes back once, from the emit or the tail, with the rows' `mode` FT4; `slot_sic` is accepted and finds nothing more. **Fails if** FT4's steps lose the message or repeat it.
#[test]
fn the_ft4_slot_steps_decode_a_frame_from_the_transmit_stream() {
    use mfsk_serve::{base64_decode, base64_encode};
    let mut server = Server::new();
    let text = "CQ JL1NIE PM95";
    let open = ask(
        &mut server,
        json!({"op": "tx_open", "mode": "FT4", "text": text, "rate": 8000, "f0_hz": 1200.0, "amplitude": 3000}),
    );
    let total = open.last().unwrap()["samples"].as_u64().unwrap() as usize;
    let l = ask(&mut server, json!({"op": "tx_read", "n": total}));
    let bytes = base64_decode(l.last().unwrap()["data"].as_str().unwrap()).unwrap();
    let frame: Vec<i16> = bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| i16::from_le_bytes(*b))
        .collect();
    let mut audio = vec![0i16; 60_000];
    let mut seed = 0x1234_5678u32;
    for (i, a) in audio.iter_mut().enumerate() {
        seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let noise = ((seed >> 16) as i32 % 200) - 100;
        let s = frame.get(i.wrapping_sub(4_000)).copied().unwrap_or(0) as i32;
        *a = (s + noise).clamp(-32768, 32767) as i16;
    }
    let peak = audio.iter().map(|&x| i32::from(x).abs()).max().unwrap();
    ask(
        &mut server,
        json!({"op": "slot_open", "mode": "FT4", "peak": peak}),
    );
    let mut seen: Vec<(String, String)> = Vec::new();
    let mut take = |lines: Vec<Value>| {
        for l in lines.iter().filter(|l| l["type"] == "row") {
            seen.push((
                l["text"].as_str().unwrap().to_string(),
                l["mode"].as_str().unwrap().to_string(),
            ));
        }
    };
    for (i, c) in audio.chunks(800).enumerate() {
        let bytes: Vec<u8> = c.iter().flat_map(|x| x.to_le_bytes()).collect();
        let l = ask(
            &mut server,
            json!({"op": "slot_feed", "samples": base64_encode(&bytes)}),
        );
        assert_eq!(l.last().unwrap()["type"], "done");
        if i == 60 {
            take(ask(&mut server, json!({"op": "slot_emit"})));
        }
    }
    let sic = ask(&mut server, json!({"op": "slot_sic"}));
    assert_eq!(
        sic.last().unwrap()["type"],
        "done",
        "a SIC step is accepted"
    );
    take(sic);
    take(ask(&mut server, json!({"op": "slot_finish"})));
    assert_eq!(
        seen,
        [(text.to_string(), "FT4".to_string())],
        "once, as FT4"
    );
}

/// A crowded FT4 slot at 8 kHz, made here (a clean checkout has no generated corpus): `n` stations (`CQ <call> FN42`, a call each), carriers 300-2700 Hz and DTs
/// -0.2..+0.3 s from a fixed seed, amplitudes 40-2 000 (log-uniform) with every fourth station loud (4 000) and the next one weak (60) 10-40 Hz from it, in Gaussian
/// noise of rms 300. Returns the audio (60 000 samples) and the messages it holds.
fn crowded_ft4_slot(seed: u64, n: usize) -> (Vec<i16>, BTreeSet<String>) {
    use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
    use mfsk_core::msg::wsjt77::pack77;
    let mut st = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut uni = move || {
        st ^= st << 13;
        st ^= st >> 7;
        st ^= st << 17;
        (st >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut mix = vec![0f64; 60_000];
    let mut truth = BTreeSet::new();
    let mut loud_f = 0.0;
    for k in 0..n {
        let letters: String = (0..3)
            .map(|_| (b'A' + (uni() * 26.0) as u8) as char)
            .collect();
        let call = format!("K{}{letters}", (uni() * 10.0) as u32);
        let text = format!("CQ {call} FN42");
        let (f0, amp) = match k % 4 {
            0 => {
                loud_f = 400.0 + uni() * 2200.0;
                (loud_f, 4_000.0)
            }
            1 => (
                loud_f + if uni() < 0.5 { -1.0 } else { 1.0 } * (10.0 + uni() * 30.0),
                60.0,
            ),
            _ => (300.0 + uni() * 2400.0, 40.0 * 50f64.powf(uni())),
        };
        let dt = -0.2 + uni() * 0.5;
        let tones = message_to_tones::<mfsk_core::Ft4>(&pack77("CQ", &call, "FN42").unwrap());
        let frame = synthesize_i16::<mfsk_core::Ft4>(&tones, 8_000, f0 as f32, 16_000);
        // the lead symbol starts one symbol (384 samples) before 0.5 s + DT
        let start = ((0.5 + dt) * 8_000.0) as i64 - 384;
        for (i, &v) in frame.iter().enumerate() {
            let j = start + i as i64;
            if (0..60_000).contains(&j) {
                mix[j as usize] += f64::from(v) * amp / 16_000.0;
            }
        }
        truth.insert(text);
    }
    let audio = mix
        .iter()
        .map(|&v| {
            // Box-Muller
            let (u1, u2) = (uni().max(1e-12), uni());
            let g = (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos();
            (v + 300.0 * g).round().clamp(-32_768.0, 32_767.0) as i16
        })
        .collect();
    (audio, truth)
}

/// FT4's SIC steps on crowded slots (ten made by [`crowded_ft4_slot`], 20 stations each), fed in 100 ms chunks, with and without `slot_sic` (the emit at 5.9 s, the SIC at
/// 6.0 s, the finish). **Fails if** the SIC finds fewer messages than the flow without it, finds one the slot does not hold (a phantom), or gains nothing on the ten slots
/// (82 messages without, 130 with of 200, no phantom: 2026-12-04; on `ft4_mult` n30, which is generated and not vendored, 126 and 196: `FT4_CELLS_DESIGN.md` section 23).
#[test]
fn the_ft4_sic_steps_find_more_on_crowded_slots_and_nothing_that_is_not_there() {
    use mfsk_serve::base64_encode;
    let (mut without, mut with, mut phantoms) = (0usize, 0usize, Vec::new());
    for n in 1..=10u64 {
        let name = format!("slot {n}");
        let (audio, truth) = crowded_ft4_slot(n, 20);
        let peak = audio.iter().map(|&x| i32::from(x).abs()).max().unwrap();
        let mut found = [BTreeSet::new(), BTreeSet::new()];
        for (k, sic) in [false, true].into_iter().enumerate() {
            let mut server = Server::new();
            ask(
                &mut server,
                json!({"op": "slot_open", "mode": "FT4", "peak": peak}),
            );
            for (i, c) in audio.chunks(800).enumerate() {
                let b: Vec<u8> = c.iter().flat_map(|x| x.to_le_bytes()).collect();
                ask(
                    &mut server,
                    json!({"op": "slot_feed", "samples": base64_encode(&b)}),
                );
                if i == 58 {
                    found[k].extend(texts(&ask(&mut server, json!({"op": "slot_emit"}))));
                }
                if sic && i == 59 {
                    found[k].extend(texts(&ask(&mut server, json!({"op": "slot_sic"}))));
                }
            }
            found[k].extend(texts(&ask(&mut server, json!({"op": "slot_finish"}))));
        }
        assert!(
            found[0].is_subset(&found[1]),
            "{name}: the SIC lost {:?}",
            found[0].difference(&found[1]).collect::<Vec<_>>()
        );
        phantoms.extend(found[1].iter().filter(|t| !truth.contains(*t)).cloned());
        without += found[0].len();
        with += found[1].len();
    }
    eprintln!("ten crowded slots: {without} messages without the SIC steps, {with} with");
    assert!(phantoms.is_empty(), "not in the slots: {phantoms:?}");
    assert!(with > without, "the SIC gained nothing: {without} / {with}");
}

/// The QSO context on `slot_open` (`qso`): refused for FT4, for an unknown stage and for a call with no fixed bits; and on `qso3_busy`, with a station of the slot as the
/// partner (its `TO` the operator, its frequency and DT where it was heard), the steps still return that station's message and nothing the faithful Deep decode of the
/// slot lacks (a phantom of the AP would be a message with the two calls). **Fails if** `qso` is not passed to the worker (the plumbing errors would not be raised), or
/// the AP pass returns a message the slot does not hold.
#[test]
fn the_qso_context_reaches_the_slot_and_adds_no_phantom() {
    use mfsk_serve::base64_encode;
    let mut server = Server::new();
    let qso = json!({"mycall": "K1JT", "call": "W9XYZ", "stage": "rogers", "freq_hz": 1500.0, "dt_sec": 0.1});
    let err = |lines: Vec<Value>| lines.last().unwrap()["type"] == "error";
    assert!(err(ask(
        &mut server,
        json!({"op": "slot_open", "peak": 8000, "mode": "FT4", "qso": qso})
    )));
    let mut bad = qso.clone();
    bad["stage"] = json!("calling-cq");
    assert!(err(ask(
        &mut server,
        json!({"op": "slot_open", "peak": 8000, "qso": bad})
    )));
    let mut hashed = qso.clone();
    hashed["call"] = json!("<W9XYZ>");
    assert!(err(ask(
        &mut server,
        json!({"op": "slot_open", "peak": 8000, "qso": hashed})
    )));

    // a station of the slot as the partner: the faithful Deep decode's first `TO FROM x` with two standard calls
    let deep_lines = ask(
        &mut server,
        json!({"op": "decode", "mode": "FT8", "wav": fixture(), "depth": "deep"}),
    );
    let deep = texts(&deep_lines);
    let partner = deep_lines
        .iter()
        .filter(|l| l["type"] == "row")
        .find_map(|l| {
            let t: Vec<&str> = l["text"].as_str()?.split_whitespace().collect();
            let std_call = |c: &str| {
                c.len() >= 3
                    && c.chars().all(|ch| ch.is_ascii_alphanumeric())
                    && c.chars().any(|ch| ch.is_ascii_digit())
            };
            if !(t.len() == 3 && t[0] != "CQ" && std_call(t[0]) && std_call(t[1])) {
                return None;
            }
            Some((
                t[0].to_string(),
                t[1].to_string(),
                l["freq_hz"].as_f64()?,
                l["dt_sec"].as_f64()?,
                l["text"].as_str()?.to_string(),
            ))
        })
        .expect("a QSO message in qso3_busy");
    let raw = tmp("qso3_8k_ap.raw");
    let r = ask(
        &mut server,
        json!({"op": "resample", "wav": fixture(), "out": raw.to_str().unwrap()}),
    );
    let peak = r.last().unwrap()["peak"].as_i64().unwrap();
    let data = std::fs::read(&raw).unwrap();
    std::fs::remove_file(&raw).ok();
    let open = ask(
        &mut server,
        json!({"op": "slot_open", "peak": peak, "qso": {"mycall": partner.0, "call": partner.1, "stage": "replying", "freq_hz": partner.2, "dt_sec": partner.3}}),
    );
    assert_eq!(done(&open)["step"], "slot_open", "{open:?}");
    let mut seen: BTreeSet<String> = BTreeSet::new();
    let mut partner_found = 0;
    for (i, c) in data.chunks(800 * 2).take(150).enumerate() {
        ask(
            &mut server,
            json!({"op": "slot_feed", "samples": base64_encode(c)}),
        );
        if (((i + 1) as f64 * 0.1) - 13.4).abs() < 1e-6 {
            let l = ask(&mut server, json!({"op": "slot_sic"}));
            partner_found += done(&l)["partner"].as_u64().expect("a QSO is set");
            seen.extend(texts(&l));
        }
    }
    let l = ask(&mut server, json!({"op": "slot_finish"}));
    partner_found += done(&l)["partner"].as_u64().expect("a QSO is set");
    seen.extend(texts(&l));
    assert!(
        partner_found >= 1,
        "the partner pass decoded nothing: the QSO did not reach the worker"
    );
    assert!(
        seen.contains(&partner.4),
        "the partner's own message {:?} is lost",
        partner.4
    );
    let beyond: Vec<&String> = seen.difference(&deep).collect();
    assert!(
        beyond.is_empty(),
        "the slot steps with a QSO set decode what the slot does not hold: {beyond:?}"
    );
}

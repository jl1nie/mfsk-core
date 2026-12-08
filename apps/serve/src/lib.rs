// SPDX-License-Identifier: GPL-3.0-only
//! `mfsk-serve`: one resident process that decodes and encodes through `mfsk-core`.
//!
//! A host program that handles one slot at a time can start a process per slot or keep one.
//! This is the second: it holds one [`AnyDecoder`] per mode for as long as it runs, so what a
//! decoder keeps between calls (the callsign hash table, the two latest periods, a period's
//! checkpoint state) is kept, and `learn` / [`Encoded::hashed_calls`](mfsk_core::encoder::Encoded)
//! reach it.
//!
//! The protocol is JSON lines: one request per line in, one or more response lines out, every
//! line one JSON object carrying the request's `id` (whatever JSON value it was, or absent).
//! A line that cannot be served gets one `{"type":"error"}` line and the next request is served
//! as usual. See `README.md`.
//!
//! **Requests are served in order within a *lane*, and the three lanes run at once** ([`Host`]):
//! `batch` (`decode`, `encode`, `resample`), `slot` (`slot_*`: the cells flow as it runs in a slot) and
//! `tx` (`tx_open`, `tx_read`: a reply's waveform as a stream). A response's lines are written together, so
//! they are never interleaved with another's; responses of different lanes arrive in the order they finish, and
//! `id` says which request one answers. This is what lets a `tx_read` every 20 ms be answered while a
//! `slot_sic` takes 335 ms (a Raspberry Pi Zero 2 W, one core: 549 ms late in one lane, 4.5 ms in two; measured with 2 passes, the 3 passes of now take 720 ms at the median).
//! [`Server::handle`] is the one-lane form (every request in order), which tests and `mfsk-serve decode` use.

mod stream;

/// The cells flow as it runs in a slot, for a host program that calls it directly instead of through the JSON lines (`apps/portable`: no
/// base64 and no parse per 100 ms chunk). The same worker thread and steps `slot_*` requests use.
pub use stream::{EMIT_ROWS, Row, Step, Stream};

use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;
use std::time::{Duration, Instant};

use mfsk_core::decoder::{AnyDecoder, AnySlotResult, Audio, Depth, SlotInput, default_params};
use mfsk_core::encoder::{TxAudio, encode};
use mfsk_core::registry::Mode;
use serde::Deserialize;
use serde_json::{Value, json};

/// The audio rate every decode request takes (WSJT-X's own).
pub const DECODE_RATE: u32 = 12_000;

/// The highest sample rate an `encode` request may ask for. The library's own limit is memory
/// (`Encoded::synthesize` grows with rate times frame length), so a wild rate is refused here.
pub const MAX_ENCODE_RATE: u32 = 192_000;

/// Default peak of an `encode` request, in i16 counts.
pub const DEFAULT_AMPLITUDE: i16 = 14_000;

#[derive(Deserialize)]
#[serde(tag = "op", rename_all = "lowercase")]
enum Request {
    Decode(DecodeReq),
    Encode(EncodeReq),
    /// The cells flow as it runs in a slot (FT8, 8 kHz audio): see the `stream` module.
    #[serde(rename = "slot_open")]
    SlotOpen(SlotOpenReq),
    #[serde(rename = "slot_feed")]
    SlotFeed(SlotFeedReq),
    #[serde(rename = "slot_emit")]
    SlotEmit(IdOnly),
    #[serde(rename = "slot_sic")]
    SlotSic(SlotSicReq),
    #[serde(rename = "slot_finish")]
    SlotFinish(IdOnly),
    /// A reply's waveform as a stream: 16-bit mono, `tx_read` for the chunks.
    #[serde(rename = "tx_open")]
    TxOpen(TxOpenReq),
    #[serde(rename = "tx_read")]
    TxRead(TxReadReq),
    /// A 12 kHz file to the 8 kHz raw the slot steps take.
    Resample(ResampleReq),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct IdOnly {
    id: Option<Value>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SlotOpenReq {
    id: Option<Value>,
    /// The audio's peak in i16 counts (the cells' gain shift): the previous slot's, or a fixed level.
    peak: i32,
    /// `FT8` (the default) or `FT4`: FT4 is a 7.5 s slot, `slot_emit` decodes the candidates whose rows are in, `slot_sic` is an error.
    mode: Option<String>,
    /// FT8: the blind CQ AP step on a candidate the staircase fails (`CellsWorker::with_ladder_ap`), in every step of the slot. Default false: measured 2026-12-05
    /// on a Pi Zero 2 W (the same IQ, 11 busy slots) it made the SIC 0.77 -> 1.20 s for one decode more (`docs/notes/FT8_REPLY_TIMELINE.md` section 8.10).
    ap: Option<bool>,
    /// FT8: the operator's QSO, for the AP of the partner's reply (the slot's rounds near the partner, and a pass on the partner's candidates after `slot_sic` and
    /// `slot_finish`). None: no QSO.
    qso: Option<QsoReq>,
}

/// The operator's QSO as `slot_open` takes it.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct QsoReq {
    /// The operator's call.
    mycall: String,
    /// The partner's call.
    call: String,
    /// What the partner is expected to send next: `replying` (a report or grid), `rogers` (`RRR`, `RR73`, `73`), `signoff`.
    stage: String,
    /// Where the partner was last heard: a decode's `freq_hz` and `dt_sec`.
    freq_hz: f32,
    dt_sec: f32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SlotFeedReq {
    id: Option<Value>,
    /// 8 kHz mono s16le, base64.
    samples: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SlotSicReq {
    id: Option<Value>,
    /// Start from the emit's decodes (the default).
    staged: Option<bool>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TxOpenReq {
    id: Option<Value>,
    /// `FT8` (the default) or `FT4`.
    mode: Option<String>,
    text: String,
    f0_hz: Option<f32>,
    amplitude: Option<i16>,
    /// 48000 by default (a USB audio class output's).
    rate: Option<u32>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TxReadReq {
    id: Option<Value>,
    /// Samples wanted.
    n: usize,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ResampleReq {
    id: Option<Value>,
    wav: String,
    out: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DecodeReq {
    id: Option<Value>,
    mode: String,
    /// A `.wav` (mono, 12 kHz, s16 or f32) or a `.raw` (s16le, mono, 12 kHz).
    wav: String,
    /// `fast`, `normal` or `deep`; the library's default (`deep`) when absent.
    depth: Option<String>,
    /// `[lo, hi]` in Hz; the mode's default band when absent.
    band: Option<[f32; 2]>,
    /// The period's index on the UTC grid; required with `prefix`.
    period: Option<i64>,
    /// Stop after the candidate in hand once this many milliseconds have passed.
    budget_ms: Option<u64>,
    /// Calls handed to `learn_callsign` before decoding.
    #[serde(default)]
    learn: Vec<String>,
    /// The call is `decode_prefix`: `wav` is the period so far.
    #[serde(default)]
    prefix: bool,
    /// Use only the first this many samples of the file.
    samples: Option<usize>,
    /// FT8 only: `faithful` (the default: `Decoder<Ft8>`, the WSJT-X flow, `depth` picks its effort), or the cells flow's two MCU presets (P0's window path, P1's late path) on the slot resampled to 8 kHz: `window`
    /// (the window path: 30 candidates, the BP staircase and a capped OSD; what a board has out before the slot's boundary) and `late` (the same with two subtraction passes: more
    /// decodes, a few times the work). The cells flows take `band` and nothing else of the faithful call (`depth`, `prefix`, `budget_ms`, `learn`, `period` are refused).
    flow: Option<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EncodeReq {
    id: Option<Value>,
    mode: String,
    text: String,
    f0_hz: f32,
    rate: u32,
    /// Peak of the s16 waveform; [`DEFAULT_AMPLITUDE`] when absent.
    amplitude: Option<i16>,
    /// Where the raw s16le samples are written.
    out: String,
}

/// The decoders of one process, one per mode, and what answers a request line.
#[derive(Default)]
pub struct Server {
    decoders: HashMap<Mode, AnyDecoder>,
    stream: Option<stream::Stream>,
    /// the open slot is FT4's (the rows' `mode`)
    ft4_slot: bool,
    tx: Option<mfsk_core::engine::tx::TxI16Stream>,
}

enum Samples {
    I16(Vec<i16>),
    F32(Vec<f32>),
}

impl Samples {
    fn len(&self) -> usize {
        match self {
            Samples::I16(v) => v.len(),
            Samples::F32(v) => v.len(),
        }
    }

    fn truncate(&mut self, n: usize) {
        match self {
            Samples::I16(v) => v.truncate(n),
            Samples::F32(v) => v.truncate(n),
        }
    }

    fn audio(&self) -> Audio<'_> {
        match self {
            Samples::I16(v) => Audio::I16(v),
            Samples::F32(v) => Audio::F32(v),
        }
    }
}

/// The three lanes of the concurrent host.
#[derive(Clone, Copy)]
enum Lane {
    Batch,
    Slot,
    Tx,
}

fn lane_of(line: &str) -> Lane {
    let op = serde_json::from_str::<Value>(line)
        .ok()
        .and_then(|v| v.get("op").and_then(Value::as_str).map(str::to_owned))
        .unwrap_or_default();
    match op.as_str() {
        "slot_open" | "slot_feed" | "slot_emit" | "slot_sic" | "slot_finish" => Lane::Slot,
        "tx_open" | "tx_read" => Lane::Tx,
        _ => Lane::Batch,
    }
}

/// Three [`Server`]s, one per lane, each on its own thread: a request goes to its lane by its `op` and waits only behind the requests of that lane. The answers (a request's lines together)
/// come out of the receiver [`Host::spawn`] returns, in the order they finish.
pub struct Host {
    lanes: [Option<std::sync::mpsc::Sender<String>>; 3],
    joins: Vec<std::thread::JoinHandle<()>>,
}

impl Host {
    /// Start the lanes. The answers arrive on the returned receiver; it ends when the host is dropped and every request has been answered.
    pub fn spawn() -> (Self, std::sync::mpsc::Receiver<Vec<Value>>) {
        let (out_tx, out_rx) = std::sync::mpsc::channel::<Vec<Value>>();
        let mut lanes = [None, None, None];
        let mut joins = Vec::new();
        for (i, name) in ["batch", "slot", "tx"].into_iter().enumerate() {
            let (tx, rx) = std::sync::mpsc::channel::<String>();
            let out = out_tx.clone();
            joins.push(
                std::thread::Builder::new()
                    .name(format!("mfsk-serve-{name}"))
                    .spawn(move || {
                        let mut server = Server::new();
                        for line in rx {
                            if out.send(server.handle(&line)).is_err() {
                                break;
                            }
                        }
                    })
                    .expect("spawn a lane"),
            );
            lanes[i] = Some(tx);
        }
        (Self { lanes, joins }, out_rx)
    }

    /// Hand a request line to its lane.
    pub fn send(&self, line: &str) {
        let i = match lane_of(line) {
            Lane::Batch => 0,
            Lane::Slot => 1,
            Lane::Tx => 2,
        };
        if let Some(tx) = &self.lanes[i] {
            let _ = tx.send(line.to_string());
        }
    }
}

impl Drop for Host {
    /// Close the lanes' inputs and wait for each to answer what it holds.
    fn drop(&mut self) {
        self.lanes = [None, None, None];
        for j in self.joins.drain(..) {
            let _ = j.join();
        }
    }
}

impl Server {
    /// A server with no decoder yet; each is built on its mode's first request.
    pub fn new() -> Self {
        Self::default()
    }

    /// Answer one request line with its response lines. Never panics: a request that does is
    /// answered with an `error` line and the mode's decoder is dropped (rebuilt, empty, on its
    /// next request), because its state is unknown after a panic.
    pub fn handle(&mut self, line: &str) -> Vec<Value> {
        let value: Value = match serde_json::from_str(line) {
            Ok(v) => v,
            Err(e) => return vec![error(None, format!("not JSON: {e}"))],
        };
        let id = value.get("id").cloned();
        let request: Request = match serde_json::from_value(value) {
            Ok(r) => r,
            Err(e) => return vec![error(id, format!("bad request: {e}"))],
        };
        let mode_name = match &request {
            Request::Decode(r) => r.mode.clone(),
            Request::Encode(r) => r.mode.clone(),
            // the slot steps are FT8's
            _ => "FT8".to_string(),
        };
        let Some(mode) = Mode::from_name(&mode_name) else {
            return vec![error(id, format!("unknown mode {mode_name:?}"))];
        };
        let run = catch_unwind(AssertUnwindSafe(|| match request {
            Request::Decode(r) => self.decode(mode, r),
            Request::Encode(r) => self.encode(mode, r),
            other => self.slot_op(other),
        }));
        match run {
            Ok(Ok(lines)) => lines,
            Ok(Err(message)) => vec![error(id, message)],
            Err(_) => {
                self.decoders.remove(&mode);
                vec![error(
                    id,
                    "internal error (a panic); the decoder was reset".into(),
                )]
            }
        }
    }

    /// The slot steps and the transmit stream.
    fn slot_op(&mut self, request: Request) -> Result<Vec<Value>, String> {
        let step_lines =
            |id: &Option<Value>, kind: &str, mode: &str, st: stream::Step| -> Vec<Value> {
                let mut lines: Vec<Value> = st
                    .rows
                    .iter()
                    .map(|r| {
                        with_id(
                            id,
                            json!({
                                "type": "row", "mode": mode, "text": r.text, "freq_hz": r.freq_hz,
                                "dt_sec": r.dt_sec, "snr_db": r.snr_db, "where": r.place,
                            }),
                        )
                    })
                    .collect();
                lines.push(with_id(
                    id,
                    json!({
                        "type": "done", "step": kind, "rows": st.rows.len(),
                        "elapsed_ms": st.elapsed_ms, "filled_rows": st.filled_rows,
                        "partner": st.partner,
                    }),
                ));
                lines
            };
        match request {
            Request::SlotOpen(r) => {
                let ft4 = match r.mode.as_deref().unwrap_or("FT8") {
                    "FT8" => false,
                    "FT4" => true,
                    m => return Err(format!("slot_open: mode {m:?} is FT8 or FT4")),
                };
                use mfsk_core::ft8::decode_block::{ApContext, ApStage};
                if ft4 && r.ap == Some(true) {
                    return Err("slot_open: ap is FT8's only".into());
                }
                let qso = match &r.qso {
                    None => None,
                    Some(_) if ft4 => return Err("slot_open: qso is FT8's only".into()),
                    Some(q) => {
                        let stage = match q.stage.as_str() {
                            "replying" => ApStage::Replying,
                            "rogers" => ApStage::Rogers,
                            "signoff" => ApStage::Signoff,
                            s => {
                                return Err(format!(
                                    "slot_open: qso stage {s:?} is replying, rogers or signoff"
                                ));
                            }
                        };
                        Some(
                            ApContext::new(&q.mycall, &q.call, stage, q.freq_hz, q.dt_sec)
                                .ok_or_else(|| {
                                    format!(
                                        "slot_open: qso calls {:?} and {:?} must both be standard calls (a hashed or compound call has no fixed bits to lock)",
                                        q.mycall, q.call
                                    )
                                })?,
                        )
                    }
                };
                let st = self.stream.get_or_insert_with(stream::Stream::spawn).open(
                    r.peak,
                    ft4,
                    r.ap.unwrap_or(false),
                    qso,
                )?;
                self.ft4_slot = ft4;
                Ok(step_lines(
                    &r.id,
                    "slot_open",
                    if ft4 { "FT4" } else { "FT8" },
                    st,
                ))
            }
            Request::SlotFeed(r) => {
                let bytes = base64_decode(&r.samples)?;
                if bytes.len() % 2 != 0 {
                    return Err("samples: an odd number of bytes".into());
                }
                let samples: Vec<i16> = bytes
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| i16::from_le_bytes(*b))
                    .collect();
                let st = self.open_stream()?.feed(samples)?;
                Ok(step_lines(
                    &r.id,
                    "slot_feed",
                    if self.ft4_slot { "FT4" } else { "FT8" },
                    st,
                ))
            }
            Request::SlotEmit(r) => {
                let st = self.open_stream()?.emit()?;
                Ok(step_lines(
                    &r.id,
                    "slot_emit",
                    if self.ft4_slot { "FT4" } else { "FT8" },
                    st,
                ))
            }
            Request::SlotSic(r) => {
                let st = self.open_stream()?.sic(r.staged.unwrap_or(true))?;
                Ok(step_lines(
                    &r.id,
                    "slot_sic",
                    if self.ft4_slot { "FT4" } else { "FT8" },
                    st,
                ))
            }
            Request::SlotFinish(r) => {
                let st = self.open_stream()?.finish()?;
                Ok(step_lines(
                    &r.id,
                    "slot_finish",
                    if self.ft4_slot { "FT4" } else { "FT8" },
                    st,
                ))
            }
            Request::TxOpen(r) => {
                use mfsk_core::{Ft4, Ft8};
                let ft4 = match r.mode.as_deref().unwrap_or("FT8") {
                    "FT8" => false,
                    "FT4" => true,
                    m => return Err(format!("tx_open: mode {m:?} is FT8 or FT4")),
                };
                let tx = encode(if ft4 { Mode::Ft4 } else { Mode::Ft8 }, &r.text)
                    .map_err(|e| e.to_string())?;
                let rate = r.rate.unwrap_or(48_000);
                if rate == 0 || rate > MAX_ENCODE_RATE {
                    return Err(format!("rate {rate} is out of range"));
                }
                let (f0, amp) = (
                    r.f0_hz.unwrap_or(1500.0),
                    r.amplitude.unwrap_or(DEFAULT_AMPLITUDE),
                );
                let t = Instant::now();
                let stream = if ft4 {
                    mfsk_core::engine::tx::synthesize_i16_stream::<Ft4>(tx.tones(), rate, f0, amp)
                } else {
                    mfsk_core::engine::tx::synthesize_i16_stream::<Ft8>(tx.tones(), rate, f0, amp)
                }
                .ok_or("the protocol has no streamed waveform")?;
                let (len, open_ms) = (stream.len(), t.elapsed().as_secs_f64() * 1e3);
                self.tx = Some(stream);
                Ok(vec![with_id(
                    &r.id,
                    json!({ "type": "tx", "text": tx.text(), "rate": rate, "samples": len, "open_ms": open_ms, "streamed": true }),
                )])
            }
            Request::TxRead(r) => {
                let tx = self
                    .tx
                    .as_mut()
                    .ok_or("no transmit stream: send tx_open first")?;
                let mut buf = vec![0i16; r.n.min(1 << 20)];
                let n = tx.fill(&mut buf);
                let mut bytes = Vec::with_capacity(n * 2);
                for x in &buf[..n] {
                    bytes.extend_from_slice(&x.to_le_bytes());
                }
                Ok(vec![with_id(
                    &r.id,
                    json!({
                        "type": "audio", "samples": n, "remaining": tx.remaining(),
                        "data": base64_encode(&bytes),
                    }),
                )])
            }
            Request::Resample(r) => {
                use mfsk_core::engine::dsp::resample::resample_to_8k;
                let samples = read_audio(Path::new(&r.wav))?;
                let pcm: Vec<i16> = match samples {
                    Samples::I16(v) => v,
                    Samples::F32(v) => v
                        .iter()
                        .map(|x| (x * 32767.0).round().clamp(-32768.0, 32767.0) as i16)
                        .collect(),
                };
                let out = resample_to_8k(&pcm, DECODE_RATE);
                let bytes: Vec<u8> = out.iter().flat_map(|x| x.to_le_bytes()).collect();
                std::fs::write(&r.out, bytes).map_err(|e| format!("{}: {e}", r.out))?;
                let peak = out.iter().map(|&x| i32::from(x).abs()).max().unwrap_or(0);
                Ok(vec![with_id(
                    &r.id,
                    json!({ "type": "resampled", "samples": out.len(), "peak": peak }),
                )])
            }
            Request::Decode(_) | Request::Encode(_) => unreachable!("handled by the caller"),
        }
    }

    fn open_stream(&mut self) -> Result<&mut stream::Stream, String> {
        self.stream
            .as_mut()
            .ok_or_else(|| "no slot is open: send slot_open first".to_string())
    }

    fn decoder(&mut self, mode: Mode) -> &mut AnyDecoder {
        self.decoders
            .entry(mode)
            .or_insert_with(|| AnyDecoder::with_defaults(mode))
    }

    fn decode(&mut self, mode: Mode, r: DecodeReq) -> Result<Vec<Value>, String> {
        if r.prefix && r.period.is_none() {
            return Err("`prefix` needs `period`".into());
        }
        let mut params = default_params(mode);
        let depth = match r.depth.as_deref().map(str::to_ascii_lowercase).as_deref() {
            None => Depth::default(),
            Some("fast") => Depth::Fast,
            Some("normal") => Depth::Normal,
            Some("deep") => Depth::Deep,
            Some(other) => return Err(format!("unknown depth {other:?} (fast, normal, deep)")),
        };
        params = params.depth(depth);
        if let Some([lo, hi]) = r.band {
            if !(lo.is_finite() && hi.is_finite() && lo >= 0.0 && lo < hi) {
                return Err(format!("band [{lo}, {hi}] is not a range"));
            }
            params = params.band(lo, hi);
        }
        let mut samples = read_audio(Path::new(&r.wav))?;
        if let Some(n) = r.samples {
            samples.truncate(n);
        }
        if samples.len() == 0 {
            return Err("no samples".into());
        }

        match r.flow.as_deref().map(str::to_ascii_lowercase).as_deref() {
            None | Some("faithful") => {}
            Some(flow @ ("window" | "late")) => return cells_flow(mode, &r, flow, &samples),
            Some(other) => {
                return Err(format!("unknown flow {other:?} (faithful, window, late)"));
            }
        }
        let decoder = self.decoder(mode);
        *decoder.params_mut() = params;
        for call in &r.learn {
            decoder.learn_callsign(call);
        }

        let started = Instant::now();
        let deadline = r.budget_ms.map(|ms| started + Duration::from_millis(ms));
        let within = move || deadline.is_none_or(|d| Instant::now() < d);
        let mut slot = SlotInput::new(samples.audio());
        slot.period = r.period;
        if deadline.is_some() {
            slot = slot.budget(&within);
        }
        let result: AnySlotResult = if r.prefix {
            decoder.decode_prefix(&slot)
        } else {
            decoder.decode(&slot)
        };
        let elapsed_ms = started.elapsed().as_secs_f64() * 1e3;

        let mut lines = Vec::with_capacity(result.rows.len() + 1);
        for row in &result.rows {
            let d = &row.decoded;
            lines.push(with_id(
                &r.id,
                json!({
                    "type": "row",
                    "mode": mode.name(),
                    "text": d.text,
                    "freq_hz": d.freq_hz,
                    "dt_sec": d.dt_sec,
                    "snr_db": d.snr_db,
                }),
            ));
        }
        let b = &result.budget;
        lines.push(with_id(
            &r.id,
            json!({
                "type": "done",
                "rows": result.rows.len(),
                "candidates": result.candidates,
                "budget": {
                    "exhausted": b.exhausted,
                    "candidates_skipped": b.candidates_skipped,
                    "stages_run": b.stages_run,
                    "cut_at_sync": b.cut_at_sync,
                },
                "elapsed_ms": elapsed_ms,
            }),
        ));
        Ok(lines)
    }

    fn encode(&mut self, mode: Mode, r: EncodeReq) -> Result<Vec<Value>, String> {
        if r.rate == 0 || r.rate > MAX_ENCODE_RATE {
            return Err(format!("rate {} is outside 1..={MAX_ENCODE_RATE}", r.rate));
        }
        if !(r.f0_hz.is_finite() && r.f0_hz > 0.0) {
            return Err(format!("f0_hz {} is not a frequency", r.f0_hz));
        }
        let encoded = encode(mode, &r.text).map_err(|e| e.to_string())?;
        let pcm = encoded.synthesize_i16(
            &TxAudio::new(r.rate, r.f0_hz),
            r.amplitude.unwrap_or(DEFAULT_AMPLITUDE),
        );
        let bytes: Vec<u8> = pcm.iter().flat_map(|s| s.to_le_bytes()).collect();
        std::fs::write(&r.out, bytes).map_err(|e| format!("cannot write {}: {e}", r.out))?;
        // What the message sends as hashes is what the other station's reply will refer to.
        let decoder = self.decoder(mode);
        for call in encoded.hashed_calls() {
            decoder.learn_callsign(call);
        }
        Ok(vec![with_id(
            &r.id,
            json!({
                "type": "encoded",
                "mode": mode.name(),
                "text": encoded.text(),
                "hashed_calls": encoded.hashed_calls(),
                "samples": pcm.len(),
                "out": r.out,
            }),
        )])
    }
}

/// The cells flow's MCU presets (`CellsOptions::p0_window`, P0's / `p1_late`, P1's) on the slot at 8 kHz, answered in the shape of the faithful call's lines. FT8 only: the flow is FT8's.
/// A hashed call in a message shows as `<...>`: this call has no hash table.
fn cells_flow(
    mode: Mode,
    r: &DecodeReq,
    flow: &str,
    samples: &Samples,
) -> Result<Vec<Value>, String> {
    use mfsk_core::engine::dsp::resample::resample_to_8k;
    use mfsk_core::ft8::decode_block::{
        CellsOptions, Ft8Rate, GatedSearch, decode_block_cells_with,
    };
    use mfsk_core::msg::wsjt77::unpack77;
    if mode != Mode::Ft8 {
        return Err(format!(
            "flow {flow:?} is FT8's: the mode is {}",
            mode.name()
        ));
    }
    for (given, name) in [
        (r.depth.is_some(), "depth"),
        (r.prefix, "prefix"),
        (r.budget_ms.is_some(), "budget_ms"),
        (!r.learn.is_empty(), "learn"),
        (r.period.is_some(), "period"),
    ] {
        if given {
            return Err(format!(
                "`{name}` is the faithful call's: flow {flow:?} does not take it"
            ));
        }
    }
    let pcm: Vec<i16> = match samples {
        Samples::I16(v) => v.clone(),
        Samples::F32(v) => v
            .iter()
            .map(|x| (x * 32767.0).round().clamp(-32768.0, 32767.0) as i16)
            .collect(),
    };
    let options = if flow == "late" {
        CellsOptions::p1_late()
    } else {
        CellsOptions::p0_window()
    };
    let [lo, hi] = r.band.unwrap_or([200.0, 3000.0]);
    let started = Instant::now();
    let slot8k = resample_to_8k(&pcm, DECODE_RATE);
    let search = GatedSearch::new(lo, hi, 1.3, options.max_cand);
    let results = decode_block_cells_with(&slot8k, Ft8Rate::Hz8000, &search, &options)
        .ok_or_else(|| "the cells flow is not available in this build".to_string())?;
    let elapsed_ms = started.elapsed().as_secs_f64() * 1e3;
    let mut lines = Vec::with_capacity(results.len() + 1);
    for d in &results {
        let Some(text) = unpack77(d.message77()) else {
            continue;
        };
        lines.push(with_id(
            &r.id,
            json!({
                "type": "row",
                "mode": mode.name(),
                "text": text,
                "freq_hz": d.freq_hz,
                "dt_sec": d.dt_sec,
                "snr_db": d.snr_db,
            }),
        ));
    }
    let rows = lines.len();
    lines.push(with_id(
        &r.id,
        json!({ "type": "done", "flow": flow, "rows": rows, "elapsed_ms": elapsed_ms }),
    ));
    Ok(lines)
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/// Standard base64 (with padding): the audio of the slot steps and of `tx_read` crosses the JSON line as text.
pub fn base64_encode(b: &[u8]) -> String {
    let mut out = String::with_capacity(b.len().div_ceil(3) * 4);
    for c in b.chunks(3) {
        let n = (u32::from(c[0]) << 16)
            | (u32::from(*c.get(1).unwrap_or(&0)) << 8)
            | u32::from(*c.get(2).unwrap_or(&0));
        out.push(B64[(n >> 18) as usize & 63] as char);
        out.push(B64[(n >> 12) as usize & 63] as char);
        out.push(if c.len() > 1 {
            B64[(n >> 6) as usize & 63] as char
        } else {
            '='
        });
        out.push(if c.len() > 2 {
            B64[n as usize & 63] as char
        } else {
            '='
        });
    }
    out
}

pub fn base64_decode(s: &str) -> Result<Vec<u8>, String> {
    let val = |c: u8| -> Result<u32, String> {
        match c {
            b'A'..=b'Z' => Ok(u32::from(c - b'A')),
            b'a'..=b'z' => Ok(u32::from(c - b'a') + 26),
            b'0'..=b'9' => Ok(u32::from(c - b'0') + 52),
            b'+' => Ok(62),
            b'/' => Ok(63),
            _ => Err(format!("base64: byte {c} is not in the alphabet")),
        }
    };
    let b: Vec<u8> = s.bytes().filter(|c| !c.is_ascii_whitespace()).collect();
    if !b.len().is_multiple_of(4) {
        return Err("base64: length is not a multiple of 4".into());
    }
    let mut out = Vec::with_capacity(b.len() / 4 * 3);
    for q in b.chunks(4) {
        let pad = q.iter().rev().take_while(|&&c| c == b'=').count();
        let mut n = 0u32;
        for &c in &q[..4 - pad] {
            n = (n << 6) | val(c)?;
        }
        n <<= 6 * pad as u32;
        out.push((n >> 16) as u8);
        if pad < 2 {
            out.push((n >> 8) as u8);
        }
        if pad < 1 {
            out.push(n as u8);
        }
    }
    Ok(out)
}

fn with_id(id: &Option<Value>, mut v: Value) -> Value {
    if let (Some(id), Some(obj)) = (id, v.as_object_mut()) {
        obj.insert("id".into(), id.clone());
    }
    v
}

fn error(id: Option<Value>, message: String) -> Value {
    with_id(&id, json!({ "type": "error", "error": message }))
}

/// Read a `.raw` (s16le) or `.wav` (PCM s16 or IEEE f32) file, mono at [`DECODE_RATE`].
fn read_audio(path: &Path) -> Result<Samples, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    if path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("raw"))
    {
        return Ok(Samples::I16(
            bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| i16::from_le_bytes(*c))
                .collect(),
        ));
    }
    parse_wav(&bytes)
}

fn parse_wav(b: &[u8]) -> Result<Samples, String> {
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return Err("not a RIFF/WAVE file".into());
    }
    let u16_at = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    let mut fmt: Option<(u16, u16, u32, u16)> = None;
    let mut p = 12;
    while p + 8 <= b.len() {
        let id = &b[p..p + 4];
        let n = u32_at(p + 4) as usize;
        let body = p + 8;
        if id == b"fmt " && body + 16 <= b.len() {
            fmt = Some((
                u16_at(body),
                u16_at(body + 2),
                u32_at(body + 4),
                u16_at(body + 14),
            ));
        } else if id == b"data" {
            let end = (body + n).min(b.len());
            let data = &b[body..end];
            let Some((tag, channels, rate, bits)) = fmt else {
                return Err("`data` before `fmt `".into());
            };
            if channels != 1 {
                return Err(format!("mono expected, the file has {channels} channels"));
            }
            if rate != DECODE_RATE {
                return Err(format!("{DECODE_RATE} Hz expected, the file is {rate} Hz"));
            }
            return match (tag, bits) {
                (1, 16) => Ok(Samples::I16(
                    data.as_chunks::<2>()
                        .0
                        .iter()
                        .map(|c| i16::from_le_bytes(*c))
                        .collect(),
                )),
                (3, 32) => Ok(Samples::F32(
                    data.as_chunks::<4>()
                        .0
                        .iter()
                        .map(|c| f32::from_le_bytes(*c))
                        .collect(),
                )),
                _ => Err(format!(
                    "format tag {tag} with {bits} bits is not s16 PCM or f32"
                )),
            };
        }
        p = body + n + (n & 1);
    }
    Err("no `data` chunk".into())
}

/// Time `mode`'s decoder on one recording, per depth: whole-period calls (the first is cold) and
/// the period fed in at the decoder's checkpoints (`decode_prefix`). One line per call on `out`.
/// Wall-clock figures for a person to read; nothing asserts on them.
pub fn bench(
    path: &Path,
    mode: Mode,
    iters: usize,
    out: &mut dyn std::io::Write,
) -> Result<(), String> {
    let samples = read_audio(path)?;
    let total = samples.len();
    let w = |e: std::io::Error| e.to_string();
    writeln!(
        out,
        "mode={} samples={total} iterations={iters}",
        mode.name()
    )
    .map_err(w)?;
    for depth in [Depth::Fast, Depth::Normal, Depth::Deep] {
        let mut dec = AnyDecoder::new(mode, default_params(mode).depth(depth));
        let points: Vec<usize> = dec.prefix_points().to_vec();
        for i in 0..iters {
            let slot = SlotInput::new(samples.audio());
            let t = Instant::now();
            let r = dec.decode(&slot);
            let ms = t.elapsed().as_secs_f64() * 1e3;
            let cold = if i == 0 { " (cold)" } else { "" };
            writeln!(
                out,
                "depth={depth:?} whole #{i}{cold}: {ms:8.1} ms  rows={} candidates={:?}",
                r.rows.len(),
                r.candidates
            )
            .map_err(w)?;
        }
        let mut dec = AnyDecoder::new(mode, default_params(mode).depth(depth));
        for i in 0..iters {
            let mut line = format!("depth={depth:?} prefix period {i}:");
            for len in points.iter().copied().filter(|&n| n < total).chain([total]) {
                let mut cut = match &samples {
                    Samples::I16(v) => Samples::I16(v[..len].to_vec()),
                    Samples::F32(v) => Samples::F32(v[..len].to_vec()),
                };
                cut.truncate(len);
                let mut slot = SlotInput::new(cut.audio());
                slot.period = Some(i as i64);
                let t = Instant::now();
                let r = dec.decode_prefix(&slot);
                line += &format!(
                    "  @{len}: {:7.1} ms rows={};",
                    t.elapsed().as_secs_f64() * 1e3,
                    r.rows.len()
                );
            }
            writeln!(out, "{line}").map_err(w)?;
        }
    }
    Ok(())
}

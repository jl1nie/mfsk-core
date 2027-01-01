# mfsk-core — Rust API reference

> **日本語版:** [LIBRARY.ja.md](LIBRARY.ja.md)

A pure-Rust reimplementation of the WSJT-X weak-signal decoders — FT8,
FT4, FST4, WSPR, JT9, JT65, Q65, MSK144 and JTTY — plus the
experimental, non-WSJT `uvpacket` mode, behind one generic core. The
core (`engine` / `fec` / `msg`) is protocol-agnostic; each protocol is
a zero-sized type that plugs a FEC codec, a message codec and a sync
mode into it. One receive flow runs for every wired protocol —
`coarse-sync → refine → LLR → FEC decode → message unpack` — with
per-protocol strategy variations layered on top, and one decode API on
WSJT-X's own model drives it: a persistent `Decoder<P>` per mode,
parameterised by WSJT-X's parameter block ([§2](#2-the-decode-api)). MSK144 and JTTY sit
beside that core rather than in it: neither has a slot, so neither has
a `Protocol` type ([§3.1](#31-generic-vs-bespoke-per-protocol)).

This document is the Rust host API. Other audiences:

| you are | read |
|---|---|
| calling from C, C++, Kotlin or Swift | [`BINDINGS.md`](BINDINGS.md) |
| targeting `no_std` / fixed-point / an MCU | [`EMBEDDED.md`](EMBEDDED.md) |
| delivering decodes as they are found | [`STREAMING.md`](STREAMING.md) |
| after the badges and a 20-line quickstart | [`README.md`](../../README.md) |
| asking *why* a design went the way it did | [`../notes/DESIGN_RATIONALE.md`](../notes/DESIGN_RATIONALE.md) |

## Contents

- [1. Quick start](#1-quick-start)
  - [1.1 Use cases: a decoder is something you keep](#11-use-cases-a-decoder-is-something-you-keep)
  - [1.2 Coming from 0.12](#12-coming-from-012)
  - [1.3 Coming from 0.13](#13-coming-from-013)
  - [1.4 Coming from 0.14](#14-coming-from-014)
- [2. The decode API](#2-the-decode-api)
  - [2.1 `Decoder<P>`](#21-decoderp)
  - [2.2 `DecodeParams` and `Depth`](#22-decodeparams-and-depth)
  - [2.3 Early decode and the compute budget](#23-early-decode-and-the-compute-budget)
  - [2.4 Streaming delivery](#24-streaming-delivery)
  - [2.5 Extras, and the protocols outside `Decoder`](#25-extras-and-the-protocols-outside-decoder)
  - [2.6 Message acceptance](#26-message-acceptance)
  - [2.7 Wideband IQ input](#27-wideband-iq-input)
  - [2.8 Non-standard, compound and suffixed callsigns](#28-non-standard-compound-and-suffixed-callsigns)
- [3. Protocols](#3-protocols)
  - [3.1 Generic vs bespoke, per protocol](#31-generic-vs-bespoke-per-protocol)
  - [3.2 Geometry](#32-geometry)
  - [3.3 Per-protocol notes](#33-per-protocol-notes)
  - [3.4 Decoder strategies](#34-decoder-strategies)
- [4. Module and crate map](#4-module-and-crate-map)
- [5. The `Protocol` trait hierarchy](#5-the-protocol-trait-hierarchy)
- [6. Engine primitives](#6-engine-primitives)
- [7. Feature flags](#7-feature-flags)
- [8. Runtime registry and trait-surface verification](#8-runtime-registry-and-trait-surface-verification)
- [License](#license)

---

## 1. Quick start

```toml
[dependencies]
mfsk-core = { version = "0.18", features = ["ft8", "ft4", "wspr"] }
```

Pull in only the protocol features you need; the examples below enable
several for illustration.

**Decode an FT8 slot.** Encode a message, then decode it back (`use mfsk_core::prelude::*;` is the application's
import, [§4](#4-module-and-crate-map)):

```rust
use mfsk_core::ft8::Ft8;
use mfsk_core::prelude::*;

// 1. Encode a message, synthesise it and pad it into a 15-second slot.
let tx = encode(Mode::Ft8, "CQ JA1ABC PM95").unwrap();
let frame = tx.synthesize_i16(&TxAudio::new(12_000, /* freq */ 1500.0), /* amp */ 20_000);

let mut audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let start = tx.tx_buffer_start(12_000); // where this mode's buffer goes: 6000 for FT8
for (i, &s) in frame.iter().enumerate() {
    if start + i < audio.len() { audio[start + i] = s; }
}

// 2. Decode it back. One decoder per mode; the parameter block is
// WSJT-X's own (band, depth, station, ...), and `with_defaults()` starts
// from the block the WSJT-X GUI starts from.
let mut decoder = Decoder::<Ft8>::with_defaults();
let result = decoder.decode(&SlotInput::i16(&audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in &result.rows {
    let d = &row.decoded;
    println!("{:7.1} Hz  dt={:+.2} s  SNR={:+.0} dB  {}",
             d.freq_hz, d.dt_sec, d.snr_db, d.text);
}
```

Real audio arrives as one period at 12 kHz from the nominal start.
`engine::dsp::resample` converts other sample rates; a `SlotInput` takes
`&[i16]` or `&[f32]`. Keep the `Decoder` between periods: it is where the
callsign hash table lives ([§2.1](#21-decoderp)). To name a band and keep the
mode's other defaults, start from them: `Decoder::<Ft8>::new(mfsk_core::decoder::default_params(Mode::Ft8).band(100.0, 3_000.0))`.
`DecodeParams::for_band` is the band alone on the struct's own defaults, not the mode's (its AP mode is `Full`,
FT8's default `Off`; [§2.2](#22-decodeparams-and-depth)).

`Decoder::<Ft8>` is the decoder typed at compile time: the mode's native result on each row and its `Extras`. An
application that picks the mode at run time (a mode menu) holds an `AnyDecoder` instead, `AnyDecoder::with_defaults(Mode::Ft8)`:
the same decoder behind one type, rows as `Row<()>` (README's quick start; [§2.1](#21-decoderp)).

**Transmit.** `encoder::encode` is to sending what `AnyDecoder` is to receiving: the mode is a
value (`registry::Mode`), the text is the message as WSJT-X's Tx box shows it, and the result
carries the channel symbols and what a receiver will print. Hashed calls (`<W9XYZ>`) come back in
`hashed_calls`, to hand to `Decoder::learn_callsign`; a text the mode cannot send is an
`EncodeError`. `Encoded::synthesize` gives `f32` audio at the sample rate you name, `synthesize_i16` 16-bit.
`Encoded` is read through `mode()`, `tones()`, `text()` and `hashed_calls()`: its tones are always the ones `encode` made for
its mode, so synthesis cannot be handed a wrong tone, and the sample rate is not an error (a rate too low for the mode gives degenerate
audio, 0 Hz none; memory grows with rate × frame, FST4-1800 at 192 kHz is about 1.4 GB; #700).
Every message form a mode has is sent, and no mode returns `EncodeError::Unsupported`: WSPR types 1, 2 and 3
(`CALL GRID4 DBM`, `PFX/CALL DBM` or `CALL/SFX DBM`, `<CALL> GRID6 DBM`; a station with a compound call alternates
type 2 and type 3, and that schedule is the application's, as in WSJT-X's GUI; the power is rounded to a value WSPR
sends, 38 dBm goes out as 37, as `wspr_pack_message` does) and JT9 / JT65 standard messages, compound calls and free text
(13 characters). The C ABI has the same call, `mfsk_encode` / `mfsk_encode_info` (`BINDINGS.md` §2.6).

```rust
use mfsk_core::prelude::*;

let tx = encode(Mode::Ft8, "CQ JA1ABC PM95").unwrap();
assert_eq!(tx.tones().len(), 79);
let audio = tx.synthesize(&TxAudio::new(12_000, 1500.0));
assert_eq!(audio.len(), tx.synth_len(12_000));
```

`engine::tx` (`message_to_tones::<P>`, `synthesize::<P>`) is the protocol builder's route, the one `encode` calls for
each mode: use it when you implement a protocol or need a stage `encode` hides.

### 1.1 Use cases: a decoder is something you keep

Before 0.13 a decode was a function call: audio in, rows out, and whatever
had to survive from one period to the next (the callsign hash table, the
previous cycle's decodes, Q65's averages) was the caller's to carry and hand
back. In 0.13 a decoder is an object you create once and keep, the way
WSJT-X keeps one decoder per mode running for the whole session. You change
its settings between periods, as the WSJT-X GUI does, and it remembers what
WSJT-X remembers. The examples below are the common jobs, each with the
reason the API is shaped that way. The rules they follow are listed at the
top of [§2](#2-the-decode-api).

**A live receiver: keep the decoder, number the periods.** This is the
use the API is built around. Create the decoder once, give it each
period as it completes, and number the periods on the UTC grid
(`t / T`). The number tells the decoder which periods are consecutive,
which FT8's a7 and the averaging modes need. The callsign table lives in the
decoder, so a call heard in one period resolves a hashed `<...>` in the
next:

```rust
use mfsk_core::ft8::Ft8;
use mfsk_core::prelude::*;

/// One 15 s period holding one FT8 frame, as a receiver hands it over.
fn period(text: &str) -> Vec<i16> {
    let tx = encode(Mode::Ft8, text).unwrap();
    let frame = tx.synthesize_i16(&TxAudio::new(12_000, 1_500.0), 20_000);
    let mut audio = vec![0i16; 180_000];
    audio[6_000..6_000 + frame.len()].copy_from_slice(&frame);
    audio
}

// Created once, kept for the whole session.
let mut rx = Decoder::<Ft8>::with_defaults();

// Period 0: JA1ABC calls CQ. The decoder learns the call.
let p0 = period("CQ JA1ABC PM95");
rx.decode(&SlotInput::i16(&p0).period(0));

// Period 1: a reply that names JA1ABC only by a 12-bit hash.
let p1 = period("<JA1ABC> JL1NIE/1 RR73");
let heard = rx.decode(&SlotInput::i16(&p1).period(1)).rows;
assert!(heard.iter().any(|r| r.decoded.text.contains("<JA1ABC>")));

// The same audio through a decoder that did not hear period 0.
let mut fresh = Decoder::<Ft8>::with_defaults();
let blind = fresh.decode(&SlotInput::i16(&p1).period(1)).rows;
assert!(blind.iter().all(|r| !r.decoded.text.contains("<JA1ABC>")));
```

*Why:* this is what a `jt9` process does, and keeping the state where
upstream keeps it means a caller cannot lose it or mix it up. In 0.12 every
caller carried the table, and the crate's own IQ receiver never resolved a
`<...>` (0.12.0 was yanked for it).

**Working a QSO: tell the decoder what the operator knows.** Your call, the
station you are working and how far the QSO has got go into the parameter
block, as the GUI fills them in. The decoder derives its a-priori
hypotheses from them, with upstream's tables: `MyCall DxCall ???` while you
wait for a report, `... RRR` / `73` / `RR73` once you have sent one. Update
them between periods with `params_mut()`; the decoder keeps everything else.

```rust
use mfsk_core::decoder::{
    ApMode, DecodeParams, Decoder, QsoContext, QsoProgress, SlotInput,
};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::new(
    DecodeParams::for_band((200.0, 4_000.0))
        .station("JL1NIE", "PM95") // MyCall, MyGrid
        .rx_freq(1_500.0)          // where the DX is
        .tx_freq(1_500.0)          // where you transmit
        .ap(ApMode::Full),         // "Enable AP"
);
let period = vec![0i16; 180_000]; // one period from the radio

// You answered JA1ABC's CQ.
rx.params_mut().qso = QsoContext::new("JA1ABC", "PM95", QsoProgress::Replying);
rx.decode(&SlotInput::i16(&period).period(100));

// Next period: you have sent the report, so expect RRR / 73 / RR73.
rx.params_mut().qso.progress = QsoProgress::RogerReport;
rx.decode(&SlotInput::i16(&period).period(101));
```

*Why:* this is how WSJT-X finds the weak reply it is waiting for. With
the QSO context set, a weak FT8 reply decoded in 20 of 30 trials, against
0 of 30 without AP. Nothing runs until `station` is set, and FT8's default
has AP off, as the GUI's "Enable AP" box starts.

**Several bands or modes at once: one decoder each.** A skimmer, or a
receiver watching FT8 and FT4 together, holds one decoder per channel.
`AnyDecoder` picks the mode at run time, and a decoder is `Send`, so each
can run on its own thread:

```rust
use mfsk_core::Mode;
use mfsk_core::decoder::AnyDecoder;

let channels = [Mode::Ft8, Mode::Ft4];
let workers: Vec<_> = channels
    .into_iter()
    .map(|mode| {
        std::thread::spawn(move || {
            let mut rx = AnyDecoder::with_defaults(mode);
            let slot = vec![0i16; mode.meta().slot_samples_12k as usize];
            rx.decode_i16(&slot, Some(0)).rows.len()
        })
    })
    .collect();
for w in workers {
    w.join().unwrap();
}
```

*Why:* two WSJT-X instances keep two tables, and so do two decoders. A
call heard on 20 m does not resolve a hash on 40 m, and two threads never
contend for one table. To give a new channel a head start, call
`learn_callsign` on it.

**A deadline: decode what fits in the time you have.** The library reads no
clock. You pass a predicate, and it is asked between candidates whether to
go on. The report says whether the deadline cut the search short:

```rust
use std::time::{Duration, Instant};
use mfsk_core::decoder::{Decoder, SlotInput};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000];
let deadline = Instant::now() + Duration::from_millis(500);
let keep_going = || Instant::now() < deadline;

let result = rx.decode(&SlotInput::i16(&period).budget(&keep_going));
if result.budget.exhausted {
    println!("cut short: {} candidates skipped", result.budget.candidates_skipped);
}
```

*Why:* the same code runs on a desktop, in wasm and on an MCU, which have
three different clocks, and a process can be suspended mid-slot. Every mode
polls it, once per candidate ([§2.3](#23-early-decode-and-the-compute-budget)).

**Rows on screen as they are found.** `decode_with` hands each row to a
callback as soon as it is decoded, and still returns them all at the end:

```rust
use mfsk_core::decoder::{Decoder, SlotInput};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000];
let all = rx.decode_with(&SlotInput::i16(&period).period(7), &|row| {
    println!("{:+.1} s {:6.0} Hz  {}", row.decoded.dt_sec, row.decoded.freq_hz, row.decoded.text);
});
println!("{} rows in the period", all.rows.len());
```

*Why:* a deep FT8 search runs for a while, and a GUI should not wait for
all of it. The order and de-duplication contract is in
[`STREAMING.md`](STREAMING.md).

**A search other than the GUI's.** `Depth` gives what WSJT-X's Fast, Normal
and Deep give. For anything else (a microcontroller's budget, a sweep that
pins one knob, or 0.12's search), set the mode's `Tuning` extra. It
overrides only the fields you set:

```rust
use mfsk_core::decoder::{Decoder, Ft8Strategy};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let tuning = &mut rx.extras_mut().tuning;
tuning.sync_min = Some(0.8); // 0.12's FT8 search: a lower sync floor,
tuning.max_cand = Some(60); // fewer candidates,
tuning.strategy = Some(Ft8Strategy::SinglePass); // one pass, no subtraction
```

*Why:* what WSJT-X does lives in `DecodeParams`, and what this crate adds
lives in `Extras`, so a setting that is not WSJT-X's is visible as such in
your code.

**Audio at another rate.** The decoders take 12 kHz audio, as `jt9` does.
`engine::dsp::resample::resample_to_12k` (and its `f32` and streaming
forms) converts other rates. Above 12 kHz it first low-passes at the source
rate so nothing above 6 kHz folds into the band: at 48 kHz with WSJT-X's own
filter, the 49-tap `fil4` that `Detector.cpp` runs on the sound card's
audio, and at other rates with a low-pass built to the same specification.
Then it interpolates linearly. Up to 0.13.0 there was no filter: 48 kHz
went down by plain decimation, and full-band noise (a microphone, a noisy
sound card) cost FT8 about 6 dB (#576).

```rust
use mfsk_core::engine::dsp::resample::resample_to_12k;

let at_48k = vec![0i16; 48_000 * 15]; // 15 s from a 48 kHz sound card
let at_12k = resample_to_12k(&at_48k, 48_000);
assert_eq!(at_12k.len(), 180_000);
```

**One recording: one decoder, one call.** A file is the degenerate case of
a live receiver: `Decoder::new(params)` and one `decode`, as in the quick
start above. There is no separate one-shot API, because there is nothing a
one-shot call could do differently.

A period is the whole period from its nominal start. Shorter and longer
buffers are accepted (`tests/decoder_input_length.rs` drives every mode from
an empty buffer to one and a half periods); a shorter one yields only what it
holds. Up to 0.13.0 a buffer shorter than an FT8 or FT4 frame could panic
(#567).

### 1.2 Coming from 0.12

0.13 replaced the decode API rather than extending it: the per-family
request builders are gone, and one decoder per mode, driven by WSJT-X's own
parameter block, took their place ([§2](#2-the-decode-api)). 0.12.0 is
yanked and there is no 0.12.1. Why the API went this way, and what it gave
up to get there, is [`DESIGN_RATIONALE.md` §4](../notes/DESIGN_RATIONALE.md#4-the-decode-api-is-jt9s-shape).

**What changes in your results, not only in your code.** The defaults are
now the WSJT-X GUI's ([§2.2](#22-decodeparams-and-depth)), so the same audio
with no options set does not come back the same:

| | 0.12 | 0.13 | measured |
|---|---|---|---|
| FT8 search | sync 0.8, 60 candidates | `Depth::Deep`: sync 1.3, 1000 candidates, `SicEarly` | on `qso3_busy.wav` the same 21 messages as `jt9 -8 -d 3`; 3.8–4.0× `jt9`'s speed in the upstream comparison ([`BENCHMARKS.md`](../notes/BENCHMARKS.md)) |
| band | 100–3000 Hz | FT8 / FT4 200–4000 Hz, FST4 600–1400 Hz | — |
| AP | on whenever a hint was given | FT8 and JT65 off, as their "Enable AP" boxes start; QSO-context AP once `station` is set | weak replies on FT8: 0 of 30 decoded with AP off, 20 of 30 on |
| JT9 / JT65 | the all-zero codeword (`000AAA 000AAA RA90`) came back from silence | dropped, as upstream does | — |
| WSPR | close to `wsprd` | `wsprd`'s own numbers | on the WSJT-X golden, SNR within 0.02 dB of an instrumented `wsprd` and DT equal to 3 decimals |

To keep a 0.12 search, set the frame family's `Tuning` extra
([§2.5](#25-extras-and-the-protocols-outside-decoder)); to get AP without a
QSO, set `station`, or the `ap_hint` extra.

**Code.** What a 0.12 caller has to change (the full list is `CHANGELOG.md`,
`## 0.13.0`):

| area | 0.12 | 0.13 |
|---|---|---|
| decode entry, FT8 / FT4 / FST4 | `msg::decode_request::DecodeRequest<P>` / `SniperRequest<P>` and their builders | `Decoder::<P>::new(DecodeParams)` + `decode(&SlotInput)`; options in `P::Extras`. The request types are `pub(crate)` (`internal-testing` re-exports them from `mfsk_core::__internal`) |
| decode entry, WSPR / JT9 / JT65 / Q65 | `wspr::`, `jt9::`, `jt65::`, `q65::DecodeRequest`; Q65 `SniperRequest`, `MultiPeriodRequest` | the same `Decoder<P>`; the wide-band requests are `pub(crate)`. `SniperRequest` (decode at a known alignment) is deprecated: `wspr::`, `jt9::`, `jt65::`, `q65::decode_candidate`, [§2.5](#25-extras-and-the-protocols-outside-decoder). Q65 averaging is `averaging` + `SlotInput::period` |
| options | builder methods per request (`.osd()`, `.strictness()`, `.eq_mode()`, `.ap_hint()`, `.sic_*()`, `.contest()`, `.tx_freq()`, …) | `DecodeParams` (WSJT-X's block: band, `rx_freq_hz`, `tx_freq_hz`, `depth`, `station`, `qso`, `ap`, `contest`, `eme_delay`, …) and per-mode `Extras` (`Tuning`, `ap_hint`, `eq`, `filter`, `a7`, `sniper`, `noise_blanker`, Q65's) |
| cross-period state | `.previous_cycle()`, `.hash_table(Arc)`, WSPR `.table(&mut)` / `.confirmed()`, `MultiPeriodRequest` | decoder state: `Decoder::clear()`, `learn_callsign`, `unpack77`; hash tables per decoder, never shared |
| `wsjtx_depth` | FT8 constructor with `WsjtxDepth::{D1, D2, D3}` | `DecodeParams::depth`, `Depth::{Fast, Normal, Deep}`: **decides every search setting**, per mode, as `ndepth` |
| defaults | FT8 sync 0.8 / 60 candidates; AP on when hinted; band 100-3000 | the depth's: `Deep` (FT8 sync 1.3, 1000 candidates); FT8 and JT65 AP off; FT8 / FT4 band 200–4000, FST4 600–1400 (`default_params`) |
| AP | a free-form `ApHint` only (Q65 alone had QSO codewords) | QSO-context AP for FT8, FT4, FST4 from `station` + `qso` + `ap` and upstream's `naptypes`; `ApHint` stays as the `ap_hint` extra |
| JT9 / JT65 | reported the all-zero codeword | do not |
| return | `DecodeOutcome { results, fft_cache, budget }` | `SlotResult { rows: Vec<Row { decoded, detail, native }>, budget }`; no `fft_cache` |
| streaming | `.on_result(cb)` on each request | `Decoder::decode_with(&slot, on_row)`; rows resolved against the decoder's table |
| budget | `.budget(check)` | `SlotInput::budget(check)` |
| audio | `&[i16]` (frame family), `&[f32]` (others) | `SlotInput::i16` / `SlotInput::f32` for every mode |
| runtime mode | `iq::IqMode` | `registry::Mode` and `AnyDecoder` |
| IQ | `IqReceiver` decoded inside `push_*` with frozen defaults, `on_decode`, `set_time_anchor`, `IqDecode` rows | pull: `push_*(.., &mut Vec<CompletedSlot>)`, `set_time(utc_ns, at_sample)` → `ClockChange`, `retune` → `RetuneReport`; decode with one `AnyDecoder` per channel |
| time | per-receiver slot arithmetic | `slotgrid::{SlotGrid, SampleClock, SlotCutter}` |

**Removed, and what to do instead.**

| 0.12 | instead |
|---|---|
| `.hash_table(Arc)` — one table shared by several requests | each decoder keeps its own, as each upstream process does. Two channels of one mode learn separately; seed one with `learn_callsign` |
| `.previous_cycle()`, `MultiPeriodRequest` — state passed in per call | the decoder keeps it. Number the periods with `SlotInput::period` so it knows which are consecutive |
| `.known(list)` — signals an earlier pass already decoded, subtracted before searching | no counterpart: a second pass over a slot already decoded once (WebFT8's two-phase decode) is not part of the API. Its upstream form is the early decode, [#572](https://github.com/jl1nie/mfsk-core/issues/572) |
| `.message_filter(closure)` / `.also_accept(closure)` | `MessageFilter::Only(f)` / `AlsoAccept(f)` with `f` a function pointer, so the extras stay `Clone + 'static`. A closure that captures nothing coerces; a predicate that needs data reads it from a `static` ([§2.6](#26-message-acceptance)) |
| `.fft_cache()` / the outcome's `fft_cache` — the slot FFT handed to a second pass | no counterpart, for the same reason as `.known()` |
| `wsjtx_depth(WsjtxDepth::D1…D3)` | `Depth::Fast` / `Normal` / `Deep` in `DecodeParams`, now for every mode |

The synthesis API (`engine::tx`), `dt_sec` from the nominal start and
`engine::search` of 0.12 are unchanged.

---

### 1.3 Coming from 0.13

0.14 keeps 0.13's decode API: `Decoder<P>`, `DecodeParams`, the per-mode
`Extras` and `SlotInput` are where they were, and a caller that builds them
with `Default` and assigns fields mostly recompiles. What breaks is narrower:
types marked `#[non_exhaustive]` (most callers meet this), three `RowDetail`
fields that became `Option`s, the traits a protocol implementer writes, and
a few low-level `fec` and `jt9` functions, and the API clean-up (four `ft8` paths, three names, `AnySlotResult`, the
instrumentation counters) listed under "Renamed, moved" below. The full list is `CHANGELOG.md`, `## 0.14.0`;
the design is `docs/notes/API_0_14_DESIGN.md`.

**What changes in your results.** None of these needs a code change:

| | 0.13 | 0.14 | measured |
|---|---|---|---|
| FT8 / FT4 plausibility verdict | refused a callsign whose prefix was not in an 82-entry ITU table, and `A5A` (Bhutan) outright | the grammar check only, as `ft8b.f90` | it had refused 13 of the 100 303 callsigns spotted on PSK Reporter in FT4/FT8 since 2024-06-20, all special-event (`J42A`, `U5WAR`, …); nothing else moved (tier C, the busy-band corpus, 3 000 FT4 noise slots) ([#612](https://github.com/jl1nie/mfsk-core/issues/612)) |
| OSD (FT8, FT4, FST4) | two ports that did not match `osd174_91.f90` / `osd240_101.f90` | one, line for line | the same rows; FT8's `hard_errors` and `pass` move (`K1BZM DK8NE` now has `jt9`'s 18 hard errors); tier C within ±0.2 dB; `qso3_busy` at `Deep` 570 → 504 ms, the FST4-60 golden 951 → 597 ms ([#417](https://github.com/jl1nie/mfsk-core/issues/417)) |
| JT9 at a known carrier (`jt9::SniperRequest`) | no sub-bin correction | corrected through `SymbolFft::mixed` | up to ~3.9 dB had been lost for a carrier half a bin off; JT65 and WSPR move by one part in a million (tier C +0.00 dB) ([#424](https://github.com/jl1nie/mfsk-core/issues/424)) |
| `SlotInput::budget` | honoured by FT8, FT4 and FST4 only; FT8 `SicEarly` polled nothing between checkpoints | every mode polls once per candidate and sets `exhausted`; `SicEarly` polls per row | a 300 ms budget on `SicEarly` ran 641 ms, now 304 ms ([#593](https://github.com/jl1nie/mfsk-core/issues/593), [#587](https://github.com/jl1nie/mfsk-core/issues/587)) |
| `RowDetail::sync_score` / `sync_cv` / `hard_errors` | `0` from WSPR, JT9, JT65 and Q65, a placeholder from FT8's a7 / a8 | `None` there, `Some` where the mode measures it | — ([#594](https://github.com/jl1nie/mfsk-core/issues/594)) |
| `RowDetail::info` | FT8, FT4, FST4 only | every mode (WSPR 50 bits, JT9 / JT65 72, Q65 77) | two JT65 rows with the same text are no longer one ([#592](https://github.com/jl1nie/mfsk-core/issues/592)) |
| `Decoder<Wspr>` and MSK144 on `wasm32-unknown-unknown` | panicked on any input (`Instant::now`) | decode | CI now decodes every mode on that target ([#583](https://github.com/jl1nie/mfsk-core/issues/583)) |
| BP check-node inverse (FT8, FT4, FST4, MSK144) | `atanh` clamped at ±4.6 | WSJT-X's piecewise-linear `platanh` (`lib/platanh.f90`, called by every WSJT-X BP) | FT8 at 100 trials a cell: 2561 vs 2559 decodes, crossings within 0.04 dB, no unexpected decode either way; the other suites ±noise; `hard_errors` and `pass` move in some rows (22 of 53 decode snapshots), messages and order do not ([#658](https://github.com/jl1nie/mfsk-core/issues/658)) |
| `unpack77`: a call WSJT-X's `callok` refuses | decoded (`AB1`, `FN4`, a leading `Q`, a blank inside a call or `CQ` word) | not decoded: `unpack77` returns `None`, as rc1's `ok = .false.` (`packjt77.f90:1013-1096`, `:2438-2485`) | `pack77_wspr` and so FST4W transmit refuse such a call too; JTTY keeps the unchecked text. No golden expectation moved |
| `pack77`, `pack77_type1`, `pack77_type4`, `pack28`, `pack77_free_text` (and the C ABI's `mfsk_encode_ft8` / `_ft4` / `_fst4s60`, `mfsk_pack77*`) | their own packers: a directed CQ (`CQ DX`) left-justified; a type-4 `CQ` with a zero hash; `CQ`+report, `CQ 12`, a `Q` call and a standard call as type 4 accepted; `+50`, `<hash>` and `/R` calls, lower case and the empty text refused | rc1's bits (`pack77_message`'s code; `packjt77.f90:527-627`, `pack28_core` `:882-1001`); what rc1 refuses is `None`; `pack77_type4` always puts the hash first (`iflip = 0`) | `tests/pack77_forms.rs` against the 2 163-row rc1 fixture: 177 divergences in 18 classes before, 0 now; plain CQ / report / RR73 messages are unchanged |
| `unpack77`: telemetry (type 0.5) | printed without leading zeros | all 18 hex digits (`3z6.6`, `packjt77.f90:1640`) | — |
| `unpack77`: a 28-bit field from 532444 up (an out-of-range `CQ` token) | `<?>` | `<...>` (hash22, `packjt77.f90:283`) | — |
| JT9 / JT65: free text and compound calls | `Jt72Message::Unsupported`: the row was dropped (JT9) or printed as `<unsupported …>` (JT65) | printed as `jt9` prints it (`Jt72Message::Compound`, `FreeText`, `packjt.f90:537-741`); the filters are upstream's: `000AAA` for JT9 (`jt9fano.f90:87-88`), `000AAA` and the `0L6MWK` birdie for JT65 (`decode65b.f90:27-28`) | rc1's own `packmsg` / `unpackmsg`, 7 651 rows; the JT65 (4/5) and JT9 (7/7) goldens are identical with extra 0: their references contain no such message |
| WSPR text | a Type 3 call printed as its hash, `<#hhhhh>`; `unpackcall` / `unpackpfx` approximated, so some calls were dropped | as `wsprd` prints it (`wsprd_utils.c:324-405`, `unpk_`): `<...>` for a Type 3 call not heard, `<CALL>` once the decoder has heard it (`WsprResult::hashed_call`); `PFX/CALL` as `wsprd` writes it; `unpackcall` exact, so some calls that were dropped now decode | rc1's own `unpk_`, 26 046 rows; the WSPR golden is 9/9, extra 0, texts and freq / dt / snr identical. One divergence: `ntype == 63` is `None` (`unpk_` prints an empty message); since 0.16 the fixture is beta6's `unpk_`, which refuses it too (#727) |
| FT8 symbol scaling and `nsync` gate | `* (1/1000)`; `nsync` recounted on the coarse spectrogram | `/ 1e3` and the refined spectra, as `ft8b.f90` | no group moved; the gate flips for one candidate in the tier-A/B suite ([#423](https://github.com/jl1nie/mfsk-core/issues/423)) |

**Code.**

| area | 0.13 | 0.14 |
|---|---|---|
| building a public struct or matching a public enum | struct literals, `..Default::default()`, exhaustive `match` | `#[non_exhaustive]`: `Default` and assignment, the new constructors, a `_` arm (below) |
| `RowDetail::{sync_score, sync_cv, hard_errors}` | `f32`, `f32`, `u32` | `Option<…>`; `detail.sync_score.unwrap_or(0.0)` keeps the old reading, but a `None` now means "the mode has no such number" |
| early rows | none; `decode` returns at the end of the period | `Decoder::decode_prefix` / `decode_prefix_with` with the period so far ([§2.3](#23-early-decode-and-the-compute-budget)); `Decoder::prefix_points()` says when, `ChannelSpec::from(&decoder)` (`add_channel`, `update_channel`) cuts there |
| pairing a returned row with a streamed one | by text and frequency | `RowDetail::delivery`; `AnyDecoder::delivery_is_exact()` says which contract a decoder runs ([§2.4](#24-streaming-delivery)) |
| implementing `ModulationParams` | `NFFT_PER_SYMBOL_FACTOR`, `NSTEP_PER_SYMBOL`, `NDOWN`, `SYMBOL_DT`, `N_SYMBOLS` and `TONE_SPACING_HZ` all written out | the first three move to `SyncFrontEnd: Protocol`, which only a protocol decoding through `engine::sync` or the generic pipeline implements (a compile error otherwise); `SYMBOL_DT` and `N_SYMBOLS` default; `TONE_SPACING_HZ = tone_spacing_hz(GFSK_HMOD, NSPS)` for a mode whose tones sit at the modulation index ([§5](#5-the-protocol-trait-hierarchy)) |
| a row's callsign hash | not carried | `Decoded::hash22: Option<u32>`, set on an FST4W `<...>` row; key de-duplication of FST4W rows on `(text, hash22)` ([§3.3](#33-per-protocol-notes)) |
| `msg::wsjt77::is_plausible_callsign` | checked the ITU prefix table | kept, and now the same as `is_valid_callsign` (no code change; see the results table) |
| `msg::jt72::Jt72Message` | `Standard { call1, call2, grid_or_report }` and `Unsupported { nc1, nc2, ng }` | `Standard { .. }`, `Compound(String)` (add-on prefix or suffix, a grid read as a prefix location) and `FreeText(String)`; `Unsupported` is gone, since upstream renders every bit pattern. `Display` is upstream's text. A `match` needs arms for the two new variants |
| `encoder::EncodeError` | `Message { mode, reason }`, `Unsupported { mode, what }` | adds `Wspr { mode, reason: WsprPackError }` and `Jt72 { mode, reason: Jt72PackError }` (the only refusal of `msg::jt72::pack_message` is a non-ASCII character). `#[non_exhaustive]`, so a `_` arm covers them; `Unsupported` stays in the type and no mode produces it |
| WSPR power in `encoder::encode` | a power outside the WSPR set was refused | clamped to 0..60 and rounded to the nearest power WSPR sends (38 → 37), as `wspr_pack_message`; a power that is no number is `WsprPackError::BadPower` |
| the text of a `WsprMessage` | `Display` printed a Type 3 call as `<#hhhhh>` | `WsprMessage::render(resolved)` is `wsprd`'s text (`<CALL>` for `Some`, `<...>` for `None`); `Display` is `render(None)`; `WsprResult::to_decoded()` passes `WsprResult::hashed_call`. `WsprCallsignTable::resolve(hash)` looks a Type 3 hash up |

**Removed, and what to do instead.**

| 0.13 | instead |
|---|---|
| `fec::ldpc::osd_decode(llr)`, `osd_decode_npre1(llr)`, `osd_decode_npre1_masked(llr, mask)` | `fec::ldpc::osd174_91(llr, NDEEP2_174_91, mask)`, the depth from `fec::ldpc::osd_npre`; upstream's `ndeep = 2` |
| `osd_decode_npre1_npre2(llr)` | `osd174_91(llr, NDEEP3_174_91, mask)`; `ndeep = 3` |
| `osd_decode_deep(llr, ndeep, verify)`, `osd_decode_npre_generic::<P>(…)` | `fec::ldpc::osd_npre::osd_npre::<P>(llr, depth, partial_crc, ap_mask, verify)`. The results differ from the removed ports by design: those were the ones that did not match upstream |
| `osd_decode_deep4` | no counterpart: upstream's deeper settings (`nord = 2`) are not ported |
| `jt9::baseband` (`mix_to_baseband`, `NSPS_BB`) | none: nothing called it, and it did not do what `downsam9.f90` does. `jt9::softsym` is the port |

**Renamed, moved, and changed in the API clean-up** (`docs/notes/API_0_14_DESIGN.md`):

| 0.13 | 0.14 |
|---|---|
| `ft8::message::X` | `msg::wsjt77::X` (the `ft8` migration façade is gone) |
| `ft8::ldpc::X` | `fec::ldpc::X` |
| `ft8::resample::X` | `engine::dsp::resample::X` |
| `ft8::hash_table::X` | `msg::hash_table::X` |
| `ft8::llr::GenericLlrSet` | removed; it was an alias of `engine::llr::LlrSet`, beside the different `ft8::llr::LlrSet` |
| `uvpacket::Mode` (`uvpacket::puncture::Mode`) | `uvpacket::UvMode` (it collided with `registry::Mode`) |
| `msk144::decode::Depth` | `decoder::Depth`: the same three levels, the same default, `ndepth` 1/2/3 (the C values are unchanged) |
| `jtty::testsig::Station` | `jtty::testsig::Transmission` (it collided with `decoder::Station`) |
| `wspr::instrument`, `fec::conv::fano::instrument` (22 process-global counters) | exist only with the new `instrument` feature, which `full` does not include; a program that reads them (the WSPR benchmarks) enables `mfsk-core/instrument`, any other program needs nothing |
| `AnySlotResult { rows: Vec<Decoded>, details: Vec<RowDetail>, budget }` | `AnySlotResult = SlotResult<()>`: `rows: Vec<Row<()>>`, so `result.rows[i].decoded` and `.detail`; there is no `details` |
| `AnyDecoder::decode_with(slot, &dyn Fn(&Decoded, &RowDetail))` (and `decode_prefix_with`) | `on_row: OnRow<'_, ()>`, the callback of `Decoder<P>`: `\|row: &Row<()>\| …`, `row.decoded`, `row.detail` |
| `AnyDecoder::wcalls() -> Result<Vec<String>, Unsupported>` | `Result<&[String], Unsupported>`: a borrow, `.to_vec()` for a copy |
| `AnyDecoder::set_wcalls(..) -> Result<(), Unsupported>` (a too-long list read as "unsupported") | `Result<(), WcallsError>`: `Unsupported(Unsupported)` or `TooManyCalls(TooManyCalls)`; both are `Display` + `Error` (the latter needs `fst4w`); the C ABI answers `MFSK_STATUS_INVALID_ARG` for a too-long list |
| `registry::Mode` discriminants | FST4 and FST4W modes inserted before WSPR: `Mode::Wspr as u8` is 13, not 7 (name a mode with its variant, `Mode::ALL` or `meta().name`; see the `CHANGELOG`) |

New, additive: `encoder::{encode, encode_with, Encoded, EncodeOptions, TxAudio, EncodeError}` ([§1](#1-quick-start)),
`msg::wsjt77::pack77_message` (WSJT-X's whole-message `pack77`), `msg::wspr::pack_message` (`wspr_pack_message`: WSPR types 1, 2, 3) and
`msg::jt72::pack_message` (`packmsg`: JT9 / JT65 standard, compound, free text), `prelude`, `Decoder::decode_i16`,
`Decoder::set_ap_hint`, `AnyDecoder::extras()`, and `Debug` on every public type with `Display` + `Error` on every error type.

**`#[non_exhaustive]`.** 0.14 marks the public types that are expected to grow
`#[non_exhaustive]` ([#573](https://github.com/jl1nie/mfsk-core/issues/573)).
It is one break, taken once, so that the growth itself stops being one: a
new protocol is patch-level by this crate's convention, but it adds a
`ProtocolId` variant, and every such addition had technically been
breaking. The same goes for a field on an output row, on `ProtocolMeta`,
or on a mode's `Extras` — the Extras being the likeliest of all to grow,
since they are what this library adds on top of WSJT-X's parameter block.

What it costs a caller is three things:

- **On an enum**, a `match` needs a `_` arm.
- **On a struct**, it can no longer be built by literal, which includes
  `..Default::default()` and the update form `Foo { a, ..base }`.
- **On a struct**, a destructuring pattern needs a trailing `..`:
  `let Row { decoded, detail, native } = row;` stops compiling,
  `let Row { decoded, .. } = row;` does not.

Reading a field and assigning to a field work as before.

| was | now |
|---|---|
| `Ft8Extras { tuning: t, ap_hint: h, ..Default::default() }` | `let mut e = Ft8Extras::default(); e.tuning = t; e.ap_hint = h;` |
| `Tuning { sync_min: Some(1.3), max_cand: Some(50), ..Default::default() }` | assign through the extras: `e.tuning.sync_min = Some(1.3); e.tuning.max_cand = Some(50);` |
| `SearchTuning { max_candidates: Some(100), ..Default::default() }` | `e.search.max_candidates = Some(100);` |
| `Sniper { search_hz: 250.0 }` | `Sniper::new(250.0)` |
| `Station { call, grid }` | `Station::new("JL1NIE", "PM95")` |
| `QsoContext { his_call, his_grid, progress }` | `QsoContext::new("JA1ABC", "PM95", QsoProgress::Replying)` |
| `ApHint { call2: Some(dx), ..Default::default() }` | `ApHint::new().with_call2(dx)` — the builder was already there |
| an exhaustive `match` on `ProtocolId`, `Contest`, `MessageFilter`, `Ft8Strategy`, `EqMode`, `DecodeStrictness`, `SyncScale`, `NoiseBlanker`, `Wsjt77Fields`, `Audio` | add a `_` arm |

The types carrying it are the output rows (`Decoded`, `Row`, `RowDetail`,
`SlotResult`, `AnySlotResult`, `Unsupported`, `BudgetReport`, and each
mode's native result), the registry's metadata (`ProtocolMeta`,
`DecodeProfile`), the search knobs (`Tuning`,
`SearchTuning`, `Sniper`, every `*Extras`), the parameter block's
`Station` / `QsoContext` / `Contest`, and the option enums listed above.

**What stayed exhaustive, and why.** `ApMode`, `Depth` and `QsoProgress`
mirror `lft8apon` / `lapcqonly`, `ndepth` and `nQSOProgress`: fixed sets
upstream, and `mfsk-ffi` maps `ApMode` Rust → C with an exhaustive match,
which is a compile-time guarantee that every variant has a C value —
worth more than the freedom to add one. The `engine` and `fec`
primitives (`SubtractCfg`, `GfskParams`, …) are building blocks that
callers are meant to build by literal, not part of the decode API.

### 1.4 Coming from 0.14

**Unreleased.** This section, like the rest of this reference, describes `main`: a snippet here may use an API added since 0.14 on crates.io (`Encoded::tones()` in §1, `ChannelSpec` in §1.3). What `main` adds is `CHANGELOG.md`'s `## Unreleased`.

0.15 changes what a caller can name, not what the decoder does. `Decoder<P>`, `DecodeParams`, the `Extras`, `SlotInput`, `Row` and `SlotResult` are
where they were, and **no result changes** (tier A+B, same goldens). Most applications recompile unchanged. You are affected if your code
(1) names `engine::pipeline` by path, (2) enables `internal-testing`, (3) builds one of the option structs below by literal, (4) matches
one of the enums below without a wildcard arm, or (5) reads an `Encoded` field. The break is in `CHANGELOG.md`, `## Unreleased` (#693).

**Where each thing went.**

| 0.14 | 0.15 |
|---|---|
| `engine::pipeline::{DecodeResult, DecodeStrictness, DecodeDepth, LlrEffort, FftCache, BudgetCheck, BudgetReport}` | `engine::frame::X`: only the module name changes. The re-exports are as before: `ft8::decode`, `ft4::decode`, `fst4::decode` (`DecodeDepth`, `DecodeStrictness`, `DecodeResult`, `FftCache`; `LlrEffort` from `ft8::decode`) and `decoder` (`BudgetCheck`, `BudgetReport`) |
| `engine::pipeline::{decode_frame, process_candidate_basic, process_candidate_precomputed, refine_candidate_position, osd_escalation_gates, GenericPipelineProtocol, SnrCtx}` (public only with `internal-testing`) | `Decoder<P>` for a decode. A test or bench that needs the function itself: `mfsk_core::__internal::pipeline::X` (`internal-testing`; hidden, no semver promise) |
| `msg::decode_request`, `{wspr, jt9, jt65, q65}::DecodeRequest`, `q65::MultiPeriodRequest`, `q65::decode_request`, `fst4::rung_major`, `wspr::osd::capture` (public only with `internal-testing`) | `mfsk_core::__internal::` followed by the same path, with `msg::decode_request` as `__internal::msg::decode_request` and `DecodeRequest` also at `__internal::{wspr, jt9, jt65, q65}::DecodeRequest` |
| `wspr::decode::{debug_refined_sync, decode_scan_subtract}`, `fec::ldpc240_101::fst4_osd_diag_force_old`, `fec::ldpc::osd::npre1_pattern_counts`, `ft8::decode_block::compute_spectrogram_f32_timed`, `engine::sync2d::{ft4_sync_ref_prep_bench, ft4_aligned_cd0_bench}` (public only with `internal-testing`) | `__internal::wspr::decode::X`, `__internal::fec::ldpc240_101::fst4_osd_diag_force_old`, `__internal::fec::ldpc::npre1_pattern_counts`, `__internal::ft8::decode_block::compute_spectrogram_f32_timed`, `__internal::sync2d::X` |
| `Ft4CoarsePhasors::buffer_addrs()` (with `internal-testing`) | `__internal::sync2d::buffer_addrs(&phasors)`: a method on a public type no longer depends on a feature |
| `internal-testing` | adds `__internal` and nothing else; every other path is the same with or without it. `mfsk-ffi` no longer enables it |
| `Encoded`'s fields `tx.mode`, `tx.tones`, `tx.text`, `tx.hashed_calls` | `tx.mode()`, `tx.tones()` (`&[u8]`), `tx.text()` (`&str`), `tx.hashed_calls()` (`&[String]`). The fields are private so the tones cannot stop matching the mode; tones from elsewhere go to `engine::tx::synthesize::<P>` (#700) |
| `IqReceiver::set_prefix_points(id, points) -> bool` | deprecated (it works as before): `update_channel(id, ChannelSpec::from(&decoder))`, which also refuses another mode and returns an `IqError` for an unknown or audio channel; points that are not a decoder's go in `ChannelSpec { prefix_points, .. }` (`&'static [usize]`) |

The decode entry for an application is `Decoder<P>`. If you were calling `DecodeRequest` or `decode_frame` from your own code, move to `Decoder::<P>::new(DecodeParams)` and `decode(&SlotInput)`; options are in `P::Extras`
([§2](#2-the-decode-api)). The quick examples in the `ft8`, `ft4`, `fst4`, `wspr`, `jt9` and `jt65` module docs now show that form.

**`#[non_exhaustive]`, again.** 0.15 adds it to types that were left open in 0.14. The three costs are those of [§1.3](#13-coming-from-013):

| type | what to change |
|---|---|
| option structs: `jtty::rx::Params`, `jt65::{ChaseParams, HintSpec}`, `uvpacket::rx::AfcOpts`, `uvpacket::rx::MultiChannelOpts`, `iq::RateTrackConfig` | `let mut p = T::default(); p.field = …;` instead of `T { field, ..Default::default() }` or `T { field, ..base }`. Copy a base with `let mut p = base; p.field = …;` |
| result structs: `jtty::rx::{FrameDecode, Subtracted}`, `msk144::decode::{SlotDecode, StreamDecode}`, `msk144::frame_decode::FrameDecodeResult`, `uvpacket::rx::{DecodedFrame, SlotEnergy, SyncStats}`, `jt65::rx::Jt65Demod`, `q65::{Caller, DxFromHistory}` | read fields; destructure with a trailing `..` |
| enums: `decoder::{Depth, ApMode, QsoProgress}`, `jt9::Jt9Depth`, `q65::rx::GridDepth`, `jtty::rx::SideChannels`, `jtty::pack::{ExchangeProfile, PackError}`, `uvpacket::{PackError, UnpackError, DecodeError}` | add a `_` arm to a `match` |

Left exhaustive on purpose: `msg::wspr::WsprMessage` and `msg::jt72::Jt72Message` (their variants are the message formats, so a
`match` over them stays complete), and the types whose fields *are* a format (`uvpacket::framing::FrameHeader`, `iq::ChannelId`,
`wspr::WsprPass2Candidate`).

**Finding it from the compiler.** `unresolved import …engine::pipeline…` or `module … is private`: the first four rows above.
`cannot create non-exhaustive struct using struct expression` (E0639): the option-struct row. `non-exhaustive patterns: `_` not covered`
(E0004): the enum row. `field … of struct Encoded is private` (E0616): the `Encoded` row. Every one of them is a compile error; nothing changes silently.

**C ABI, Kotlin, Swift.** Unchanged: ABI 3, `include/mfsk.h` regenerates byte for byte, and the bindings take no new field. The one
visible effect is `MFSK_AP_OFF` for an `ApMode` this ABI does not know, which cannot occur until a new mode is added.

---

## 2. The decode API

mfsk-core decodes the way WSJT-X does. WSJT-X runs one decoder per mode
(`jt9 -s`); the GUI fills one parameter block (`lib/jt9com.f90`) before
every period and the decoder reads it, keeping across periods only what
its SAVE and module variables hold. `mfsk_core::decoder` is that model:

| WSJT-X | mfsk-core |
|---|---|
| the decoder process of one mode | `Decoder<P>` |
| the `params` block (`nfa`, `nfb`, `nfqso`, `ndepth`, `mycall`, `hiscall`, `lft8apon`, …) | `DecodeParams`, changed between periods with `params_mut()` |
| the audio of one period (`id2`) | `SlotInput` |
| what SAVE variables keep (hash tables, a7, averaged spectra) | `P::State`, per decoder, allocated on first use |
| nothing: upstream has no such options | `P::Extras`, typed per mode, so an option a mode lacks does not compile |

There is no per-call options object and no one-shot API beside it: a
recording is `Decoder::<P>::new(params)` and one `decode`. The engine
functions underneath (`decode_frame`, `process_candidate_basic`, the
`GenericPipelineProtocol` trait, the per-family `DecodeRequest` types) are
`pub(crate)`, so downstream cannot bypass the decoder; the non-default
`internal-testing` feature adds `mfsk_core::__internal`, which re-exports them
for the crate's own tests and the embedded builds (hidden from the docs, no
semver promise). `Decoder<P>` exists for the seven slot-decoded families (FT8, FT4,
FST4, WSPR, JT9, JT65, Q65). uvpacket, MSK144 and JTTY keep their own entry
points ([§2.5](#25-extras-and-the-protocols-outside-decoder)).

**The rules the API follows.** Each one is upstream's behaviour, kept on
purpose; knowing them predicts most of what follows.

1. **One decoder per mode, and it keeps what upstream keeps.** Hash tables,
   FT8's a7 rows, Q65 and JT65 averages live in the `Decoder`, are never
   shared between decoders, and survive until `clear()` ([§2.1](#21-decoderp)).
2. **The parameter block is WSJT-X's, and each mode reads only what its
   upstream decoder reads.** A field a mode does not read is ignored, as
   `jt9` ignores it, not rejected: check the "read by" column of
   [§2.2](#22-decodeparams-and-depth).
3. **`Depth` sets the search, as `ndepth` does.** The library's own knobs
   (`Tuning`) override a setting only when you set them
   ([§2.5](#25-extras-and-the-protocols-outside-decoder)).
4. **What upstream does not have is an `Extras` field, typed per mode.** An
   option a mode lacks does not compile; through `AnyDecoder` or the C ABI it
   is an `Unsupported` error, never a silent no-op.
5. **The defaults are the WSJT-X GUI's**, so an unconfigured decoder does
   what an unconfigured WSJT-X does.
6. **There is no way around the decoder.** The engine underneath is
   `pub(crate)`, so every caller gets the same state handling and the same
   defaults.

### 2.1 `Decoder<P>`

```text
pub struct Decoder<P: Decodable> { params, extras, state }
```

`Decodable` is implemented by every slot-decoded ZST. It binds the mode
(`const MODE: Mode`), `type State` (what upstream keeps across periods),
`type Extras` (what this library adds) and `type Row` (the mode's native
result).

| method | effect |
|---|---|
| `Decoder::new(params)` | a decoder with that block. Allocates nothing until the first decode |
| `Decoder::with_defaults()` | the block the mode starts with in the GUI ([§2.2](#22-decodeparams-and-depth)) |
| `params()` / `params_mut()` | the block, changed between periods as the GUI rewrites it; state is kept |
| `extras()` / `extras_mut()` / `with_extras(e)` | the mode's library options ([§2.5](#25-extras-and-the-protocols-outside-decoder)) |
| `decode(&SlotInput)` | decode one period → `SlotResult<P::Row>` |
| `decode_with(&SlotInput, on_row)` | the same, handing each row to `on_row` as it is found ([§2.4](#24-streaming-delivery)) |
| `decode_prefix(&SlotInput)`, `decode_prefix_with(&SlotInput, on_row)` | the period so far, with its `period`: FT8's checkpoint A returns rows at ~11.8 s, the whole period returns the complete set ([§2.3](#23-early-decode-and-the-compute-budget)) |
| `unpack77(&[u8])` | a packed 77-bit message as text, `<...>` resolved against **this** decoder's table |
| `learn_callsign(&str)` | teach this decoder's table a callsign (`save_hash_call`); `false` for a mode with no hashed calls |
| `clear()` | forget everything carried across periods (WSJT-X's "Clear Avg" and `ndepth & 128`) |

`Decoder<P>` is `Send` (it is not required to be `Sync`): move it to a worker
thread, give each channel its own.

**A period in, rows out.** `SlotInput` is one whole period of audio from
its nominal start:

| field / constructor | meaning |
|---|---|
| `SlotInput::i16(&[i16])`, `SlotInput::f32(&[f32])` | the audio, `Audio::I16` (what `jt9` reads as `id2`) or `Audio::F32`. The frame family (FT8, FT4, FST4) takes 16-bit audio as WSJT-X does, so `F32` is scaled to a fixed RMS (`decoder::F32_TO_I16_RMS`) first; WSPR, JT9, JT65 and Q65 work in `f32`, so `I16` is divided by 32768. A caller never picks a level |
| `.period(n)` | the period's index on the UTC grid (`t / T`). Cross-period state (FT8 a7, averaging) is used only when it is known; without it a lone recording leaves that state untouched |
| `.budget(check)` | a deadline predicate, [§2.3](#23-early-decode-and-the-compute-budget) |

For `decode`, a `SlotInput` is the whole period. `decode_prefix` takes the
period so far instead, for FT8's early decode (WSJT-X's nzhsym 41/47/50,
[§2.3](#23-early-decode-and-the-compute-budget)).

A `SlotResult<R>` is `rows: Vec<Row<R>>`, in the order they were found,
`budget: BudgetReport`, and `candidates: Option<u32>`: how many candidates the coarse search
kept for this call: the **first search the call ran** (every mode but FST4W; per mode in
`docs/notes/CANDIDATES.md`). For FT8's default
`SicEarly` that is checkpoint A's in a call that includes it and checkpoint C's, on what is left
after A's decodes, in the final call of a prefix sequence (`qso3_busy`: 480 whole, 480 at A, none
at B, 338 at the end). `None` for a call that made no search (the prefix at B) and for FST4W. It is
what was searched, not what was missed, and it counts noise candidates (#696, #697). A `Row<R>` carries three views of one decode:

| field | what |
|---|---|
| `decoded: Decoded` | the cross-mode row: `text` (resolved against the decoder's hash table), `freq_hz`, `dt_sec`, `snr_db`, `protocol` (the family, a `ProtocolId`: the FST4, FST4W and Q65 sub-modes share one tag. The exact `Mode` is the decoder's, `AnyDecoder::mode()` or `P`; an application that sends rows on, to a channel or a spot, sends the mode with them, as the skimmer does; #700) |
| `detail: RowDetail` | what the modes share beyond it: `sync_score`, `sync_cv`, `hard_errors`, `method` (how it was decoded: `Bp`, `Osd`, `Ap { iaptype }`, `ListA7`, `ListA8`, `SoftCombined { periods }`. JT65 and Q65 report `None`. WSPR, JT9 and FST4W report only `SoftCombined`), `pass` (the mode's own id, which means something else in every mode: read `method`; the ids are in `docs/notes/PASS_IDS.md`), `info` (the message bits, every mode), `hash_resolved` (the text needed the table for a `<...>`), `delivery` (which `decode_with` delivery the row is, or was: [§2.4](#24-streaming-delivery)), `stage` (`Early` / `Final` from a `decode_prefix` sequence, else `None`), `copied_last_tx` (Q65 Pileup). The three numbers are `Option`s, `None` where the mode measures none: WSPR, JT9, JT65 and Q65, and for the sync pair FT8's a7 / a8 list decodes. `sync_score` is on the mode's own search scale, not comparable between modes |
| `native: R` | the mode's own result: `DecodeResult` (FT8, FT4, FST4), `WsprResult`, `Jt9Result`, `Jt65Result`, `Q65Result` |

**State across periods** belongs to one decoder. Two channels of the same
mode have independent tables and averaging histories.

| mode | `State` | upstream |
|---|---|---|
| FT8, FT4, FST4 | `FrameState`: the callsign hash table; for FT8 with the `a7` extra, the decodes of the last two periods | `packjt77`; `ft8_a7.f90` |
| Q65 | `Q65State`: the hash table, and the running average of the symbol spectra (`s1a`, `navg`) with the last period's index | `packjt77`; `q65.f90` SAVE |
| WSPR | `WsprState`: the callsign table that lets OSD confirm a station Fano already heard (not capped) | wsprd `hashtable.txt` |
| JT9 | `()` — its 72-bit messages carry no hashed calls | — |
| JT65 | `Averager`: the periods `avg65` sums (up to 64, each 63 × 64 symbol powers; 16 KB apiece, allocated as they come) | `jt65_decode.f90` `avg65` |

**Message averaging** is off by default. Keep one decoder per channel and
supply the actual UTC period index, including gaps. JT65 and Q65 use their
own spectral averaging algorithms. For FT8, FT4, FST4, FST4W, JT9 and WSPR
the same switch enables cross-period soft combining, a library extension.

```rust
use mfsk_core::{Ft8, Mode};
use mfsk_core::decoder::{Decoder, DecodeMethod, default_params};

let mut rx = Decoder::<Ft8>::new(default_params(Mode::Ft8).averaging(true));
let mut receive = |pcm: &[i16], utc_seconds: i64| {
    for row in rx.decode_i16(pcm, Some(utc_seconds.div_euclid(15))).rows {
        if let Some(DecodeMethod::SoftCombined { periods }) = row.detail.method {
            println!("{} ({periods})", row.decoded.text);
        }
    }
};
```

When a synchronized candidate fails its ordinary decode, the decoder can
combine up to eight observations of the **same encoded message**. FT8,
FT4, FST4 and JT9 look back 14 slots on the same even/odd sequence.
FST4W and WSPR allow either parity and gaps of up to 32 slots. Each
period contributes at most once, including across SIC passes and prefix
calls. An unnumbered recording leaves this history alone.

The decoder keeps up to 32 unresolved candidates per period. It matches
frequency, time offset and soft-bit correlation, then checks the recovered
codeword against every contributing observation. A new report or grid is
a different message. These checks reduce false matches but cannot prove
that the transmitter stayed the same, especially on JT9 and WSPR, which
lack a CRC. The reported SNR and timing describe the current observation.
A successful decode retires matching evidence. Going backwards in time,
changing the search band or decoding a numbered slot with averaging off
resets the soft history. Call `clear()` when changing RF channels.

Hashes are resolved and learned **after** the candidate loop, single
threaded, in decode order (`unpack77_learn`): a message does not resolve its
own hash against a call it introduces, and a call heard in period *n*
resolves a `<...>` in period *n*+1 of the **same** decoder. Tables are
allocated lazily on first insert, as one block, so a `Decoder::new` costs
nothing on an embedded heap.

```rust
use mfsk_core::decoder::{DecodeParams, Decoder};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::wsjt77::pack77_type4;

// "<JA1ABC> JL1NIE/1 RR73": the standard call travels as a 12-bit hash.
let msg77 = pack77_type4("JL1NIE/1", "JA1ABC", "RR73", false).unwrap();

// A fresh decoder cannot say whose hash that is ...
let mut decoder = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)));
let blind = decoder.unpack77(&msg77).unwrap();
assert!(blind.contains("<...>"), "{blind}");

// ... one that has heard the call can; another decoder still cannot.
assert!(decoder.learn_callsign("JA1ABC"));
assert!(decoder.unpack77(&msg77).unwrap().contains("<JA1ABC>"));
let other = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)));
assert!(other.unpack77(&msg77).unwrap().contains("<...>"));
```

**Choosing the mode at run time: `AnyDecoder`.** `AnyDecoder::new(Mode,
DecodeParams)` is an enum with one variant per `registry::Mode` this build
has (`Mode::ALL`, name lookup `Mode::from_name`), dispatched by `match`:
no `Box<dyn>` and no allocation on the decode path. It exists for code that
holds the mode as data: the IQ receiver's callers ([§2.7](#27-wideband-iq-input)),
the C ABI, a GUI. Its methods mirror `Decoder`'s, and so does its result:
`AnySlotResult` is `SlotResult<()>`, rows of `Row<()>` (`decoded` and `detail`, the native result
erased) and `budget`; `decode_with` takes the same `OnRow` callback, over `Row<()>` (code that
wants a mode's native result holds the typed `Decoder<P>`). `extras_mut()` returns an `AnyExtras`
to match on and `extras()` its read-only twin `AnyExtrasRef`; `set_ap_hint` sets the free-form AP hint
on the modes that take one and returns `Err(Unsupported { mode, option })` on the others (`Decoder<P>` has
it too, for the four modes that carry an `ap_hint`); `wcalls()` / `set_wcalls()` are FST4W's known-call
list, and `set_wcalls` says `WcallsError::Unsupported` for another mode, `WcallsError::TooManyCalls` for a
list that is too long; `decode_i16(audio, period)` is the short form (on `Decoder<P>` as well). `AnyDecoder` exists only when at least one
protocol feature does.

```rust
# #[cfg(all(feature = "ft8", feature = "wspr"))] {
use mfsk_core::Mode;
use mfsk_core::decoder::{AnyDecoder, AnyExtras, DecodeParams};
use mfsk_core::msg::ApHint;

let mut dec = AnyDecoder::new(Mode::Ft8, DecodeParams::for_band((200.0, 3_000.0)));
dec.set_ap_hint(Some(ApHint::new().with_call1("CQ").with_call2("JA1ABC"))).unwrap();
if let AnyExtras::Ft8(e) = dec.extras_mut() {
    e.a7 = true; // the mode's own options, typed
}
assert_eq!(dec.mode(), Mode::Ft8);

// WSPR has no AP hint: the mismatch is an error value, not a no-op.
let mut wspr = AnyDecoder::with_defaults(Mode::Wspr);
assert!(wspr.set_ap_hint(None).is_err());
# }
```

### 2.2 `DecodeParams` and `Depth`

`DecodeParams` is `lib/jt9com.f90`'s `params` block (`#[non_exhaustive]`,
built from the mode's defaults, `default_params(mode)`, or the bare `DecodeParams::for_band((lo, hi))`,
and chained setters; to change only the band, start from the defaults: `default_params(mode).band(lo, hi)`, #711). **Each
mode reads what its upstream decoder reads and ignores the rest, as `jt9`
does**; a field does not make an option exist for a mode. A value the GUI cannot send is made harmless before a
mode sees it (#717): band edges are clamped into 0–6000 Hz, a non-finite Rx / Tx frequency or a non-finite or negative
tolerance counts as unset; `params()` shows what you set.

| field | upstream | read by |
|---|---|---|
| `band_hz` | `nfa`, `nfb` | every mode but WSPR (wsprd takes no band) |
| `rx_freq_hz` | `nfqso` | FT8 (candidates within 10 Hz of it are decoded first; hypotheses naming a partner only within 50 Hz of it; a8; the sniper's centre), FT4 and FST4 (the same AP rule), FST4W (the centre of its search), JT9 (the Rx-frequency pass), Q65 (the q3 list decode, and `q65_dec0`'s `q012` + `q65_loops` stage at the best sync point near it) |
| `tol_hz` | `ntol` | FST4W (the width of its search), JT9 (default 50 Hz), JT65 (the averaging window), Q65 (F Tol, default 10 Hz) |
| `tx_freq_hz` | `nftx` | FT8: both-callsign hypotheses within 50 Hz of it |
| `depth` | `ndepth & 7` | every mode, table below |
| `averaging` | `ndepth & 16` on JT65 and Q65 | Every slot mode with `SlotInput::period`. The six binary modes use soft combining. |
| `deep_search` | `ndepth & 32` | JT65: the known-call correlation `hint65` (`Jt65Extras::known_calls`; `station` and `qso` give MYCALL and the DX station) |
| `station` | `mycall`, `mygrid` | `call`: FT8, FT4, FST4 (AP), JT65 (deep search), Q65 (AP list and passes); `grid`: none |
| `qso` | `hiscall`, `hisgrid`, `nQSOProgress` | the calls: as `station.call`; `progress`: FT8, FT4, FST4, Q65 |
| `ap` | `lft8apon`, `lapcqonly` | FT8, FT4, FST4, Q65: `ApMode::{Off, CqOnly, Full}` (JT65's AP is not ported, #703) |
| `contest` | `ncontest` | FT8 (keeps `/R` and `TU; ` messages, [§2.6](#26-message-acceptance); the contest's `CQ` token; Fox), FT4 and FST4 (the `CQ` token), Q65 (the `CQ` token, the callers list) |
| `eme_delay` | `emedelay` | FT8 (reports `dt` 2 s later), Q65 (the late search edge moves to +5.5 s, +4.0 s on Q65-15), FST4 / FST4W (the time search moves from DT -1..+2 s to 2.5 s ± 1.5 s) |

The complete per-mode table, with its conditions, is `params_read` below.

**Defaults follow the GUI.** `Decoder::with_defaults()` and
`decoder::default_params(mode)` give `Depth::Deep` (the GUI's `NDepth`
default), AP **off for FT8 and JT65** (their "Enable AP" boxes start
unchecked; the other modes have no box), and the band the GUI implies: the
GUI has none of its own (`nfa` is the waterfall's start, `nfb` its right
edge), so FT8 and FT4 take `jt9`'s command-line 200–4000 Hz, FST4 the GUI's
own F Low / F High 600–1400 Hz, FST4W `jt9 -W`'s 1400–1600 Hz, and WSPR,
JT9, JT65 and Q65 the band of their own `search::default_search_params()`
(the table in [§8.1](#81-the-protocols-registry)).
`DecodeParams::for_band` is the bare block: `Deep`, AP `Full`, no station or
QSO. With no station call that leaves only the blind `CQ` hypothesis, so it
is not the same as `default_params(Mode::Ft8)`, which is `ApMode::Off`.

**Which fields a mode reads: `decoder::params_read(mode)`** (#698). It returns
the `ParamFields` (a set of `ParamField`) the mode's decoder *can* read under
some setting; a field outside it changes nothing for that mode, so an
application can show which settings are effective (hide only what is outside
the set). FST4, FST4W and Q65 mean every sub-mode.

| field | FT8 | FT4 | FST4 | FST4W | WSPR | JT9 | JT65 | Q65 |
|---|---|---|---|---|---|---|---|---|
| `band_hz` | ✓ | ✓ | ✓ | ✓¹ | ⁷ | ✓ | ✓ | ✓ |
| `rx_freq_hz` | ✓ | ✓ | ✓ | ✓ | | ✓² | ¹¹ | ✓⁸ |
| `tol_hz` | | | ¹⁰ | ✓ | | ✓² | ✓³ | ✓⁸ |
| `tx_freq_hz` | ✓ | | | | | | | |
| `depth` | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `averaging` | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| `deep_search` | | | | | | | ✓ | |
| `station.call` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ✓⁵ | ✓⁸ |
| `station.grid` | | | | | | | | |
| `qso.his_call`, `qso.his_grid` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ✓⁵ | ✓⁸ |
| `qso.progress` | ✓⁴ | ✓⁴ | ✓⁴ | | | | | ✓¹² |
| `ap` | ✓⁴ | ✓⁴ | ✓⁴ | | | | ⁶ | ✓⁸ ¹² |
| `contest` | ✓⁹ | ✓⁴ |  | | | | | ✓⁸ |
| `eme_delay` | ✓ | | ✓ | ✓ | | | | ✓ |

1. FST4W: only as the fallback for `rx_freq_hz` / `tol_hz` (`fst4w.rs`).
2. JT9: an extra pass near `rx_freq_hz` (±`tol_hz`) over the wide scan (`jt9_decode.f90`'s `nqd = 1`); `tol_hz` only with `rx_freq_hz` set.
3. JT65: only with `averaging`.
4. The FT family's QSO-context AP (`frame.rs`, `qso_hint`): not read when the mode's `Extras::ap_hint` is set, which replaces it; FT4 and FST4 run no AP at `Depth::Fast`, and FT4 none for a Fox / Hound contest setting.
5. JT65: only with `deep_search` (the hint bank).
6. JT65 reads no AP setting: WSJT-X's AP passes (`extract.f90`) are not ported (`jt65/chase.rs`, #703).
7. WSPR searches the whole of wsprd's baseband (1500 ± 187.5 Hz). `wsprd` takes no band either: its `fmin` / `fmax` are fixed at ±110 Hz (`wsprd.c:781`), a narrowing this port applies only when `WsprExtras::freq_span_hz` is set (`wspr/decode.rs`, #697). `default_params` still sets a band for WSPR, which it ignores.
8. Q65: `rx_freq_hz` / `tol_hz` are `nfqso` / `ntol`: the AP-list and averaged q3 decodes (`q65_decode.f90:520-533`), and `q65_dec0`'s stage at the best sync point within `ntol` of it, `q65_dec_q012` and `q65_loops` (about 1-1.8 dB on C/D/E against a scan without it), before the candidate list, which searches `band_hz` (`score_threshold` is not read: `q65_ccf_22`'s SNR 6 admits; `max_candidates` is capped at its 20); `station.call`, the QSO calls, `ap` and `contest` build the AP list only with `ap` not Off, a station call, and `rx_freq_hz` set (`Contest::GridExchange`, the only contest that changes the list, also without it for averaging's `averaged_ap_list`).
9. FT8 also reads `contest` for its message filter (`/R`, `TU; `, §2.6), with or without `ap_hint`.
10. **Differs from WSJT-X** (#704): upstream bounds FST4's noise-blanker sweep with `ntol` (`fst4_decode.f90:318-319`); here `Fst4Extras::noise_blanker`'s `Sweep { ftol_hz }` does.
11. JT65: upstream reads `nfqso` on its VHF / single-decode paths only (`jt65_decode.f90`), which are not ported.
12. Q65's AP passes (below): not read when `Q65Extras::ap_hint` is set, which replaces them; nor by the `fading` metric.

No decoder reads
`station.grid`, as no upstream one reads `mygrid`. `tests/params_read.rs`
checks the empty cells on synthetic signals (setting such a field changes no
decode), except those a strong signal at default settings cannot reach (the
cells behind the AP context, listed in the test). C, Kotlin and Swift: `mfsk_mode_fields_read`, `BINDINGS.md` §2.3.

**`Depth` decides every search setting, as `ndepth` does**, unless the
mode's `Tuning` extra sets one ([§2.5](#25-extras-and-the-protocols-outside-decoder)). `Fast`,
`Normal` and `Deep` are `ndepth` 1 / 2 / 3, and per mode they set what the
mode's upstream decoder sets for them, line by line (the citations are on
each `Decodable` impl; the source is the `v3.2.0-rc1` export, not the 2.7
tree):

| mode | Fast | Normal | Deep | upstream |
|---|---|---|---|---|
| FT8 | sync 2.1, 1000 candidates, no OSD, 2 flat SIC rounds, nsync floor 8 | sync 2.1, OSD, `SicEarly`, floor 8 | sync 1.3, OSD, `SicEarly`, floor 6 / 7 | `ft8_decode.f90:175-181`, `ft8b.f90:178-180,430-437` |
| FT4 | sync 1.18, 200 candidates, 1 pass, no OSD, no AP | 3 passes, no OSD | 3 passes, OSD | `ft4_decode.f90:31,192-203,323-324` |
| FST4 | minsync 1.20 (FST4-15: 1.15), 200 candidates, OSD, no `i0 ± 1` timing retry, no AP | + the retry (`jittermax`) | same | `fst4_decode.f90:53,234-248,308-309,421-423` |
| WSPR | `wsprd -qB`: 2 passes, no jitter | `-C 500 -o 4`: 3 passes, OSD | `+ -d`: more candidates | `wsprd.c:819-900`; GUI `mainwindow.cpp:2824-2826` |
| JT9 | Fano limit 5000, `ccflim` 3.0 | 10000, 2.7 | 30000, 2.5 (the Rx-window pass always this) | `jt9_decode.f90:205-223` |
| JT65 | 2 passes, `nvec` 100 | 2 passes, 1000 | 4 passes, 1000 | `jt65_decode.f90:110-119` |
| Q65 | `maxiters` 40, `(idf, idt, maxdist)` (1, 1, 4) | 60, (3, 3, 5) | 100, (5, 5, 5) | `q65_decode.f90:183-188`, `q65_loops.f90:27-40` |

**QSO-context AP (FT8, FT4, FST4).** The AP hypotheses are derived from
`station`, `qso` and `ap` through upstream's `naptypes` tables
(`ft8b.f90:55-70`, `ft4_decode.f90:132-137`, `fst4_decode.f90:133-138`);
nothing runs unless `station` is set. The `iaptype`s tried in a period by
`nQSOProgress` (1 = `CQ ??? ???`, 2 = `MyCall ??? ???`, 3 = `MyCall DxCall ???`,
4 / 5 / 6 = type 3 ending `RRR` / `73` / `RR73`):

| `qso.progress` | FT8 | FT4, FST4 |
|---|---|---|
| `Calling` | 1, 2 | 1, 2 |
| `Replying`, `Report` | 2, 3 | 2, 3 |
| `RogerReport`, `Rogers` | 3, 4, 5, 6 | 3, 6 |
| `Signoff` | 3, 1, 2 | 3, 1, 2 |

Types 2 and up need the message upstream packs the two calls into to be a type 1
one: a compound `qso.his_call` rules them out, `/R` does not. **On FT8 a `/P`
`station.call` or `qso.his_call` runs them too** (a type 2 message; a divergence
from `ft8apset.f90`), and with a `qso.his_grid` the a8 list decoder; on FT4, FST4
and Q65 a `/P` rules them out. A
nonstandard `station.call` such as `PJ4/K1ABC` is locked as its hash on FT8 and
Q65 (`ft8apset`), and rules them out on FT4 and FST4. Types 3 and above run only within 50 Hz of the Rx or
Tx frequency. `ApMode::CqOnly` keeps type 1, `Off` none; FT4 and FST4 run no
AP at `Fast`; Fox (and FT4's Hound) run none. The blind `CQ` uses the
contest's token (`CQ TEST`, `CQ FD`, `CQ RU`). Hound's "below 950 Hz only"
is not applied. The free-form `ap_hint` extra ([§2.5](#25-extras-and-the-protocols-outside-decoder))
**replaces** this derivation when set.

**QSO-context AP (Q65).** The same fields drive `q65_ap.f90`'s passes, each
tried after the pass without AP, and `standard_qso_codewords` (or the contest
list) for the AP-list decode. `q65_loops` takes `qso.progress`: `Calling` 1, 2;
`Replying`, `Report` 2, 3; `RogerReport`, `Rogers` 3, then one pass for 4-6
(it leaves the blank / `RRR` / `RR73` / `73` bits free); `Signoff` 3, 1, 2.
The CQ pass runs with no station set. `CqOnly` keeps type 1; Fox and Hound run
none. The stage at the Rx frequency (`q65_dec_q012`) sets its own context, as
upstream does: 1 and 2 for every `progress`, contest and `ap` but `Off` (under
`CqOnly` the averaged spectra get type 1 only). The calls are packed as for FT8
(above). The AP list is decoded at
the Rx frequency only; without one a `Q65Extras::ap_list` of your own is the only thing decoded. The fading metric
(`Q65Extras::fading`) does not run these passes. Not ported: the EU VHF, Field Day and RTTY Roundup layouts
of types 2 and up, so those contests get the CQ pass in `q65_loops`.
`Q65Extras::ap_hint` replaces the passes when set.

**The strategy extensions are where phantom decodes come from.** Both
false-decode bugs this suite has shipped were in subtraction paths
(#243 in `__staged_sic`, #253 in `.sic_early()`), so a new strategy
ships with its precision guard in the same PR.

### 2.3 Early decode and the compute budget

Live use asks two things of a decoder that a recording does not: rows early
enough to answer a station **in this period**, and a decode that ends when
the caller's time does. WSJT-X answers the first by decoding FT8 three times
on growing prefixes of the period, and the second by bailing out on its own
wall clock. mfsk-core keeps the first as upstream's algorithm and changes
the second's mechanism, and both follow from two rules of this API:

- **What a period needs between its stages lives in the `Decoder`**, where
  `ft8_decode.f90` keeps its SAVE variables and where 0.13 already keeps
  everything held across periods. The caller hands audio; it does not carry
  the decoder's progress.
- **The library reads no clock.** Time is the sample count, and a deadline
  is the caller's predicate. The same code runs on a desktop, in wasm and on
  an MCU, with three different clocks, and a process can be suspended
  mid-slot.

#### Early decode: upstream's three checkpoints

`ft8_decode.f90` (v3.2.0-rc1) runs at three sample counts. The unit is
3456 samples, `jt9`'s streaming block (JT9's half-symbol), not an FT8
symbol, which is why the counts look arbitrary:

| | `nzhsym` | samples | time | what it does |
|---|---|---|---|---|
| A | 41 | 141 696 | 11.8 s | zero the tail, three sync + decode passes, **no AP**; keep the rows |
| B | 47 | 162 432 | 13.5 s | **no search**: subtract the A rows whose frame fits inside the prefix |
| C | 50 | 172 800 | 14.4 s | B's cleaned head + fresh raw tail; subtract the A rows deferred from B; three passes with AP; a7 and a8 |

`Ft8Strategy::SicEarly` is that algorithm. It is the strategy `Depth::Normal` and `Deep` select; `Fast` runs two
flat SIC rounds instead, as `ndepth == 1` runs nothing before 50. What is
kept on purpose:

- **Each checkpoint sees a full-length buffer whose content is zeroed past
  its count**, not a shorter one: a frame found near the edge still needs
  room for its reference waveform to be subtracted. WSJT-X's `dd` / `id2a`
  are fixed `15*12000` arrays for the same reason.
- **B subtracts only what fits.** A row whose 12.64 s frame ends past B's
  count would be fitted to the zeroed tail, so it is deferred to C, where
  the raw tail is there. Both re-search the row's `dt` ±90 samples before
  subtracting, as upstream's `lrefinedt` does: A's `dt` came from a coarse,
  early pass.
- **C splices at B's count**: the cleaned head is B's residual, the tail
  from there on is raw audio. A's own residual is dropped, as upstream
  reloads `dd = iwave` at B.
- **Two fallbacks to one flat pass**: audio shorter than A's count, and A
  finding nothing (upstream gates B's search and C's splice on
  `ndec_early >= 1`). A flat pass over the whole buffer finds as much or
  more, never less.

**Two ways to run it.** `decode` / `decode_with` take the whole period
and run A, B and C in one call: under `decode_with` A's rows reach the
callback first, but only once the period has ended. **`decode_prefix` /
`decode_prefix_with` run each checkpoint when its audio has arrived**
([#572](https://github.com/jl1nie/mfsk-core/issues/572)), so A's rows reach
a live caller at about 11.8 s, in time to answer in the next period:

```rust
use mfsk_core::decoder::{Decoder, SlotInput, Stage};
use mfsk_core::ft8::Ft8;

let mut rx = Decoder::<Ft8>::with_defaults();
let period = vec![0i16; 180_000]; // one period, arriving in blocks
let mut buf: Vec<i16> = Vec::new();
for block in period.chunks(4_800) {
    buf.extend_from_slice(block);
    let out = rx.decode_prefix_with(&SlotInput::i16(&buf).period(42), &|row| {
        if row.detail.stage == Some(Stage::Early) {
            // early enough to reply to this station in the next period
        }
    });
    if buf.len() == 180_000 {
        println!("{} rows in the period", out.rows.len()); // the complete set
    }
}
```

What the design settles, and why:

- **The decoder infers the stage; the caller passes everything received so
  far, with the period.** Every shape that had the caller name the stage
  also had it keep a copy of the decoder's progress. FT8 acts at 141 696
  samples (A: its rows return, marked `Stage::Early`), at 162 432 (B: the A
  rows that fit are subtracted; nothing returns) and at the whole period,
  180 000 samples (the rest, then a7 and a8, which upstream runs at
  `nzhsym == 50` only). A call between those returns at once. A shorter
  prefix is not a cheaper call (the spectrogram and the slot FFT are fixed
  size), so what a caller chooses is *when* it can call.
- **Every sequence is defined, and ends where `decode` ends.** Calls may be
  skipped or repeated; the final call's rows are the period's complete set,
  the same rows, in the same order, as a whole-period `decode` of the same
  16-bit audio (`tests/decoder_prefix.rs`, under `fixed-point` too). A
  skipped B is done by the final call, exactly as `decode` does it. A call
  for the same period after the final one returns the set again without
  decoding; a call for another period discards what the last one held.
- **A row is delivered once across the period.** `RowDetail::delivery`
  counts across the period's calls, so the final set pairs with rows an
  earlier call streamed, and its A rows keep `Stage::Early`. Rows are
  resolved against the callsign table as the period found it; the final
  call resolves the whole set in decode order, as `decode` does.
- **What the period's first call sees is pinned for the period**: the
  strategy and search, and the gain of `f32` audio (its RMS changes from one
  prefix to the next). So `f32` input finds the same messages as `i16`, but
  is not byte-equal to a whole-period decode, whose gain sees the whole
  period.
- **No period, no state.** Without `SlotInput::period` a prefix call is a
  one-shot `decode` of what it is given. A period that never reaches its
  final call leaves no a7 state.
- **A mode with no early decode needs no capability check.** It returns
  nothing until the audio is the whole period, then decodes. That covers
  FT8 at `Depth::Fast`, its single pass and its sniper, as `ndepth == 1`
  runs nothing before 50 upstream.

`decode_prefix` is synchronous and CPU-bound, like `decode`: it holds the
calling thread for the stage's work, so capture should not share that
thread, and `SlotInput::budget` bounds it. The C ABI has the same pair
(`mfsk_decoder_decode_prefix_i16` / `_f32`, [`BINDINGS.md`](BINDINGS.md)
§2.2), and the Kotlin and Swift decoders `decodePrefix`. `IqReceiver`
delivers the prefixes when a channel asks for them (§2.7, *Early decode over
IQ*), and the C ABI's push handles decode early too: `mfsk_iq_push` by
default, `mfsk_stream_*` when given the decoder's points (`BINDINGS.md` §2.5,
§2.8.2). The boards keep their own prefix path on the
low-level items, by decision. Design and measurements:
[`EARLY_DECODE_DESIGN.md`](../notes/EARLY_DECODE_DESIGN.md).

**FT4 has no `SicEarly`, and it is not missing.** Half the period suggests
less time to decide a reply, but the slack between the end of the signal
and key-up is what matters, and FT4's is *larger*: 1.96 s against FT8's
1.86 s (105 × 576 samples of a 7.5 s period against 79 × 1920 of 15 s),
with half the buffer to search in it. Upstream never needed checkpoints
there, and adding them would be a divergence from WSJT-X, not a port.

#### The compute budget

`SlotInput::budget(check)` takes a caller-supplied predicate
(`&(dyn Fn() -> bool + Sync)`). **The unit is a candidate**: every mode asks
the predicate once per candidate, before trying it, and a `false` stops the
search there. Three things are deliberately not cut:

- **A candidate already running finishes.** The budget has been spent on
  its FEC work; abandoning it half way would pay the cost and throw the
  answer away.
- **The coarse search is not cut.** It is what ranks the candidates, and
  the ranking is what lets a cut take the weakest ones first.
- **Q65's averaged decode is not cut.** Its unit of work is a whole
  period's spectra, not a candidate.

**Under `SicEarly` the budget follows the checkpoints.** Besides the
per-candidate polls of A's and C's searches, it is asked once after A and
before each row's subtraction in B and C. One
`subtract_signal_lpf_refine_dt` costs 60–150 ms (measured native and on
wasm32, #587), so an unpolled loop let a 300 ms budget run on to 0.95 s.
A budget spent during A skips B and C outright: C's search would be refused
at its first poll, so B's subtractions would clean a residual nobody
searches. What a cut leaves is therefore A's rows, already delivered — the
early decode doubles as the graceful degradation.

**What the cut left undone** is `SlotResult::budget`, a `BudgetReport`, so
a caller can tell "nothing was there" from "we ran out of time with a
promising candidate still queued":

| field | meaning | filled by |
|---|---|---|
| `exhausted` | the predicate said stop at least once | every mode |
| `candidates_skipped`, `stages_run` | units declined and run: a candidate, or a whole SIC round on FT4's `SicRounds(n)`, which subtracts a round as one batch | FT8, FT4, FST4 |
| `cut_at_sync` | Costas sync quality of the best skipped candidate, the key FT8's scheduler orders by | FT8 |
| `cut_at_score` | its sync score, on the mode's own search scale | FT8, FT4, FST4 |
| `rows_subtracted` | rows subtracted in B and C. Below the row count with `exhausted` set, the cut came while cleaning up rather than while looking | FT8 `SicEarly` |

On WSPR, JT9, JT65 and Q65 only `exhausted` is meaningful: the counts stay
`0` there, so `candidates_skipped == 0` does not mean nothing was skipped.
Where each polls: WSPR per survivor in every pass, and between a
candidate's ladder rungs (its scan runs under rayon, so the stop is an
`AtomicBool`); JT9 per candidate; JT65 per candidate in every pass; Q65 in
both syncs' candidate lists. A spent budget skips the passes after it.

**One allowance for the whole period.** With early decode a period reaches the decoder in
several calls (FT8's A, B and the end), and `SlotInput::budget` is per call: a deadline built
afresh for each gives the period an allowance per delivery, and a period cut in all three counts
as three cut slots. `PeriodBudget` (`decoder`, #626 / #627) is the accounting for that, kept by
the caller per open period: `PeriodBudget::share(period, mode, Some(0.02))` is 2 % of the mode's
slot, `left()` is what the next call may use (the time between calls, waiting for audio, costs
nothing, and it never goes below zero), `finish(took, &result.budget)` books the call and is
`true` once per period, on its first call that ran out, and `within(start)` (with `std`) is
the `BudgetCheck` for a call starting then. It holds no clock, since the library has none;
without `Instant`, build the predicate from `left()`. An example is on the type.

**A budget and a strategy are different knobs.** A shorter period is not a
cheaper one: FT8's spectrogram spans a fixed 15 s and its slot FFT is a
fixed 192 000 points, whatever the audio length. To fit a deadline every time, choose
the depth or strategy; a budget is for the period that runs long anyway,
and it keeps what was found.

In C, every mode with a decoder publishes `MFSK_CAP_BUDGET` and takes
`mfsk_decoder_set_budget`; `rows_subtracted` is in `MfskBudgetReport`
([`BINDINGS.md`](BINDINGS.md) §2.2).

### 2.4 Streaming delivery

`Decoder::decode_with(&slot, &|row: &Row<_>| …)` delivers each row as it is
found, on top of the `SlotResult` the call returns — for a UI that wants
something on screen before a long slot finishes. `AnyDecoder::decode_with`
takes the same callback over `Row<()>` (`&|row: &Row<()>| …`, `row.decoded`, `row.detail`).

The delivery-order and de-duplication contract is **not repeated
here**: [`STREAMING.md`](STREAMING.md) is the authoritative account.
In one line: a sequential strategy delivers exactly the rows the call
returns, in the same order; a parallel one delivers in completion order and
may show a transient duplicate that the returned rows have already deduped.
A row handed to the callback is resolved against the hash table as it stood
when the period began; the returned rows also see calls learned earlier in
the same period. The two can therefore differ, and `RowDetail::delivery`
pairs them exactly: the callback's row carries its position among the
period's deliveries, the returned row the position of the delivery it was.
Under FT8's `SicEarly` the deliveries come in checkpoint order, A's first
([§2.3](#23-early-decode-and-the-compute-budget)).

Every mode offers the same shape through the same method. WSPR's is the
parallel contract, not the exact one — see [`STREAMING.md`](STREAMING.md)
§3b. JTTY has no `Decoder` and delivers by callback from inside the audio
call: `jtty::rx::Stream::push(samples, &mut |update| …)` (and `finish`) call
it on the caller's thread — [§2.5](#25-extras-and-the-protocols-outside-decoder).

### 2.5 Extras, and the protocols outside `Decoder`

**Extras** are what the library adds beyond upstream. Each mode's
`Decodable::Extras` holds only the options that mode supports, so an option
a mode lacks is a compile error, not a runtime refusal (the C ABI and
`AnyExtras` return `Unsupported` for the same mismatch at run time). Extras
are `Clone + Default`, set with `extras_mut()` or `with_extras(..)`, and
may change between periods.

*The frame family* (`Ft8Extras`, `Ft4Extras`, `Fst4Extras`) shares these:

| field | type | default | effect |
|---|---|---|---|
| `tuning` | `Tuning<S>` | all `None` | the library's own search settings, overriding what `Depth` sets **only when set**: `sync_min`, `max_cand`, `osd`, `strictness` (`DecodeStrictness`, [§6](#6-engine-primitives)) and `strategy`. Embedded (15 candidates, one pass) and the tier-C sweeps use it |
| `ap_hint` | `Option<ApHint>` | none | a free-form a-priori hint beside upstream's QSO-context AP: the skimmer's "hunt one DX" case, which upstream expresses only through the QSO context. When set it replaces the derived hint. A call may be `CALL/P` (Type 2, `i3 = 2`), `CALL/R` or a hash `<CALL>` (what a standard station sends when it replies to a non-standard call). FT8 locks `/P`, which `ft8b` does not (the opt-in `ft8var` does); FT4, FST4 and Q65 lock no `/P` and no hash, as upstream. A `/1` or compound call without `<>` locks nothing (`docs/notes/APHINT_SLASH_HASH.md`). Hypotheses that lock both callsigns run only for a candidate within 50 Hz of `rx_freq_hz` (`ft4_decode.f90` / `ft8b.f90` always have an `nfqso`) |
| `grid_rr73` | `bool` | `false` | also expect the `RR73` of a standard message in the code WSJT-X up to 3.2 (and the programs on its code) sends, the grid `RR73` (field 32373), beside 3.3's acknowledgment 32403 that the packer and the AP use: one more a-priori hypothesis where `iaptype` 6 runs (pass id 13, right after 10; what `mrr73` locks in rc1, `ft8b.f90:47`), with `ap_hint` too, and on FT8 one more message in the a7 and a8 lists. `EncodeOptions::grid_rr73` (`Pack77Options::grid_rr73`) sends that code. What the air sends, measured: issue #781 |
| `eq` | `EqMode` | `Off` | `Off` / `Local`. A property of the **input audio**, not the search |
| `filter` | `MessageFilter` | `Default` | message acceptance, [§2.6](#26-message-acceptance) |

and, per mode:

| extra | on | effect |
|---|---|---|
| `Tuning::strategy` | FT8: `Ft8Strategy::{SinglePass, SicRounds(n), SicEarly}`; FT4: `Ft4Strategy::{SinglePass, SicRounds(n)}`; FST4: `Fst4Strategy::SinglePass` | an enum dispatched with `match` and monomorphised per mode, so a strategy that is not selected costs nothing. `SicRounds(n)` is flat successive-interference cancellation (n clamped to 1..=3); on FT8 it is the simplified strategy, with no re-subtraction between rounds, so next to a much stronger signal it trails `SicEarly` (ft8_lib's 22 recordings: 388 of `jt9`'s 401 against `SicEarly`'s 400; 902 crowded synthetic signals: 837 against 862); `SicEarly` is the checkpoint emulation (`jt9 -d2/-d3`), fixed 3-checkpoint structure. FT4 has no `SicEarly` and FST4 no subtraction, mirroring an upstream absence |
| `a7` | FT8 (`bool`, off) | WSJT-X's **a7** list decoder (`ft8_a7.f90`), fed by this decoder's own decodes of period *n* − 2 (the same sequence one cycle earlier; it needs `SlotInput::period`). For each of those pairs the messages it could send next are matched at its old frequency and DT (pass id 30) |
| `sniper` | FT8 (`Option<Sniper { search_hz }>`, 250 Hz) | the roofing-filter mode, below. Needs `rx_freq_hz` |
| `noise_blanker` | FST4 (`Option<NoiseBlanker>`) | WSJT-X's **NB** (`blanker.f90`): zero the loudest samples before the slot FFT. `Percent(n)` blanks `n` % (0..=25); `Sweep { step, ftol_hz }` decodes at 0, step, … 20 %, the levels above 0 only within `ftol_hz` of `rx_freq_hz` (up to 21 decodes). Off, like WSJT-X's default NB 0 % |

**Your own candidates: `Decoder::<Ft8>::decode_candidates(&slot, &[Ft8Candidate])`.** The search is replaced, nothing after it: every candidate
goes through the same fine sync (±2.5 Hz, ±50 ms: a candidate farther off decodes nothing), hard-sync gate, LLR variants, BP, OSD, AP, subtraction, dedupe and
SNR as `decode()`, and given the candidates `coarse_sync` found it returns the same rows bit for bit. For a `SicRounds(n)` strategy round 0 decodes the list and
each later round the candidates no decode sits on yet, **on the residual, without a new search**. The caller de-duplicates (a list does not pass the search's 4 Hz /
40 ms suppression; a duplicate costs time only), a candidate that is not finite or outside the band or the period is dropped, at most `Tuning::max_cand` of the list are tried (all rounds together)
in the order given, the a7 / a8 list decoders still run on the previous periods, and the period's a7 list is not replaced. `SicEarly` (the default at `Depth::Normal` and `Deep`) has a search at each checkpoint and a sniper has
its own window: both return `CandidatesError::UnsupportedStrategy`; set `tuning.strategy` to `SinglePass` or `SicRounds(n)`. **`decode_candidates_after(&slot, &candidates, &known)`** is the same for a period another decoder has already decoded `known` (`DecodeResult`s, a `Row`'s `native`): they are subtracted at the full rate with the refined place before round 0 and not returned again (`SicRounds(n)` only). Use: a cheap search of your own
(the cells flow of `decode_block`, an external scan) as the candidate generator and the faithful decode only for the candidates it fails: on the 60-slot corpus
the cells flow's `p0_late` (1 169 of `jt9`'s 1 338) plus the faithful decode of 10 more candidates reaches 1 226 for about a third of Normal's cost, and with 30 + 30 candidates after subtracting
the cells flow's decodes 1 277 (Normal 1 245, Deep 1 299) at 44 % of Deep's time (`docs/notes/PI3_JT9_GAP.md` sections 15-16). Like `decode_block`'s cells flow it is a host / embedded-measurement entry, not on `AnyDecoder` or the C ABI.

**What makes sniper mode is the window, not the hint.** `Sniper` confines the
search to ±`search_hz` around `rx_freq_hz`, and it exists because the
operator narrowed the transceiver's *analogue* roofing filter — the Yaesu
FTDX101MP and FTDX10 are the usual examples at ~500 Hz — and pointed it at a
station whose carrier is already known. The audio arriving is already
band-limited; the decoder is matching the hardware. `eq: EqMode::Local`
flattens the tilt that filter's skirt puts on the passband. It is
**FT8 alone**, and it is not a general "hunt one known station" convenience:
that is `ap_hint` on the wide-band path, which FT8, FT4 and every FST4
sub-mode have. FT4 and FST4 sniper entry points existed until 2026-09-13 and
were removed: the wide-band path is the main path for every mode here, and if
it is not WSJT-X-faithful without a sniper, that is a bug in the wide-band
path. Full reasoning in
[`DESIGN_RATIONALE.md` §6](../notes/DESIGN_RATIONALE.md#6-wide-band-is-the-main-path).

```rust
use mfsk_core::decoder::{Decoder, DecodeParams, Sniper};
use mfsk_core::engine::equalize::EqMode;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::ApHint;
use mfsk_core::msg::wsjt77::pack77;

let msg77 = pack77("CQ", "JA1ABC", "PM95").unwrap();
let tones = message_to_tones::<Ft8>(&msg77);
let frame = synthesize_i16::<Ft8>(&tones, 12_000, /* freq */ 1000.0, /* amp */ 20_000);
let mut audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let start = mfsk_core::engine::tx::tx_buffer_start::<Ft8>(12_000); // 6000
audio[start..start + frame.len()].copy_from_slice(&frame);

let mut decoder = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)).rx_freq(1000.0));
let extras = decoder.extras_mut();
extras.sniper = Some(Sniper::new(250.0));
extras.eq = EqMode::Local;
extras.ap_hint = Some(ApHint::new().with_call1("CQ").with_call2("JA1ABC"));

let result = decoder.decode(&mfsk_core::decoder::SlotInput::i16(&audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in &result.rows {
    println!("{:7.1} Hz  {}", row.decoded.freq_hz, row.decoded.text);
}
```

The strategy extensions are where phantom decodes come from ([§2.2](#22-decodeparams-and-depth));
`Tuning::strategy` and `a7` are the non-default code paths.

*WSPR, JT9, JT65* take `WsprExtras`, `Jt9Extras`, `Jt65Extras`. All three
carry `search: SearchTuning` (`time_tolerance_early_sec`,
`time_tolerance_late_sec`, `score_threshold`, `max_candidates`, each
`Option`, over the mode's `default_search_params()` with the block's band).
JT9 reads none of the four: its scan is `jt9`'s (`sync9` and the bin loop of
`jt9_decode.f90`), whose lag range and `ccflim` gates are fixed upstream (#726). JT9 adds
`low_sidelobes` (default `false`, as in `jt9`): the Nuttall window on the spectra `sync9` scores, WSJT-X v3.3.0-beta11's Low sidelobes setting (`jt9 -l`).
WSPR adds `max_cycles_per_bit` over the depth's (10000 is `wsprd`'s own
default, which the GUI's Normal and Deep lower to 500; measured: on the
WSJT-X golden 500 loses G8VDQ at −23 dB, which 10000 decodes); JT65 adds
`chase: Option<ChaseParams>` (by default the Chase decoder's trial count is
the depth's `nvec`).

*`wsprd` compatibility (WSPR).* The rest of `WsprExtras` mirrors `wsprd`'s options, each an `Option` that, when `Some`,
replaces that one setting of the depth's mapping (`-qB` / `-C 500 -o 4` / `+ -d`) and leaves the others: `passes`
(`npasses`, `wsprd.c:825`; `-B` 2, `-s` 1), `subtraction` (`-s` off), `jitter` (`-q` off), `more_candidates` (`-d`),
`osd: Option<WsprOsd>` (`-o n`, `wsprd.c:826,1422`: `WsprOsd::Off` none, `Wsprd(0..=5)` `osdwspr` at that depth on every rung
of every pass, accepting only what the callsign table holds, `wsprd.c:1462-1468`, a depth above 5 is 5; `Crate`, the
default, is the depth's own order-2 OSD on the final pass, which matches none of `wsprd -o 0..5`), `freq_span_hz` (`fmin` /
`fmax`, `wsprd.c:781`, `-w` is ±150; it also selects candidates in `wsprd`'s order, so `search.max_candidates` then means the
first N spectral peaks in frequency order, then the window, not the strongest N), `dial_error_hz` (`-e`; shifts the window once,
as WSJT-X v3.3.0-beta11 does (beta6's `wsprd.c:1172-1176` shifted it again on every pass); it implies `wsprd`'s ±110 Hz window when `freq_span_hz` is unset),
`fano_bias` (`-z`, default 0.45) and `wsprd_gates`. What is subtracted is the signal of **the decoded bits** in every mode (WSJT-X v3.3.0-beta11; beta6's `wsprd` rebuilt it from the
*printed text*, so a Type 3 whose call was not in the table was subtracted as the wrong codeword: the option `replica_from_text` that reproduced that is gone). `wsprd_gates` is
`wsprd`'s RMS gate on the quantised soft symbols (`wsprd.c:1400-1408`), the two limits of what it prints (a hashed call of 11 or 12 characters is not printed; with subtraction on, a Type 1 or 2 decode whose text `wspr_pack_message` refuses is neither subtracted nor printed) and its duplicate rule (same call text within 4 Hz,
at most 50 decodes, `wsprd.c:1506-1516`) in place of the crate's. `WsprExtras::wsprd()` sets every field to bare `wsprd`'s
default, so the depth no longer matters; `with_*` builders change one. Each `WsprResult` also carries what `wsprd` prints and
keeps: `sync`, `pass`, `blocksize`, `jitter`, `decode_type`, `nhardmin`, `cycles`, `metric`, and `f1_hz` (the four-tone centre as an offset from
1500 Hz, `wsprd`'s `f1`). `Decoder::state()` / `state_mut()` (generic over the mode, the least invasive accessor) reach the
`WsprState`, whose `table_mut()` is the `WsprCallsignTable`: `from_hashtable_txt` / `to_hashtable_txt` read and write
`wsprd`'s `hashtable.txt` (`wsprd.c:1051-1060,1637-1645`) and `iter()` lists it; `wsprd -H` is a caller that does neither.
`wspr::wsprd_fmt` (`std`) formats the stdout line, the `ALL_WSPR.TXT` line and the `wspr_spots.txt` line byte for byte
(`wsprd.c:1577-1594`) from a `WsprResult`, the file's date and time and the dial in MHz (`dialfreq - e * 1e-6` with `-e`);
`in_wsprd_order` sorts as `wsprd` does. Measured against v3.3.0-beta6, byte-equal: the golden under every option set and
`-o 0..5` with a preloaded table, and synthetic recordings for the Type 3 replica, the 13-byte limit and `-B -e`
(`tests/wsprd_parity.rs`, `docs/notes/WSPRD_PARITY.md`).

**WSPR** decimates the slot to wsprd's 375 Hz baseband and runs
wsprd's own coarse search and three decode passes there, rather than
the shared FT-style pipeline. The FEC (`ConvFano`) and message codec
(`Wspr50Message`) are still associated types on `impl Protocol for
Wspr`, so the trait surface stays consistent — only the slot-level
decoder differs. The decoder's table lets OSD re-find a station a previous
slot's Fano decode confirmed, which is how `wsprd` reaches W3BI at −25 dB on
its own sample file.

```rust
# #[cfg(feature = "wspr")] {
use mfsk_core::decoder::{DecodeParams, Decoder, SlotInput};
use mfsk_core::msg::WsprMessage;
use mfsk_core::wspr::Wspr;
use mfsk_core::wspr::tx::synthesize_type1;

// Synthesise a WSPR Type 1 frame (120 s @ 12 kHz slot).
let samples_f32 = synthesize_type1("K1ABC", "FN42", 37, 12_000, 1500.0, 0.3)
    .expect("valid message");

let mut decoder = Decoder::<Wspr>::new(DecodeParams::for_band((1400.0, 1600.0)));
let result = decoder.decode(&SlotInput::f32(&samples_f32));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in result.rows {
    let d = row.native; // WsprResult
    match &d.message {
        WsprMessage::Type1 { callsign, grid, power_dbm } => {
            println!("{:7.2} Hz  {:+.0} dB  {} {} {}dBm", d.freq_hz, d.snr_db, callsign, grid, power_dbm);
        }
        WsprMessage::Type2 { callsign, power_dbm } => {
            println!("{:7.2} Hz  {:+.0} dB  {} {}dBm", d.freq_hz, d.snr_db, callsign, power_dbm);
        }
        WsprMessage::Type3 { .. } => {
            // `<K1ABC> FN42LX 37` when this decoder has heard the call (`hashed_call`),
            // `<...> FN42LX 37` when not: the text `wsprd` prints.
            println!("{:7.2} Hz  {:+.0} dB  {}",
                     d.freq_hz, d.snr_db, d.message.render(d.hashed_call.as_deref()));
        }
    }
}
# }
```

**JT9** and **JT65** are the same shape: `Decoder::<Jt9>` and
`Decoder::<Jt65>`, `SlotInput::f32` (or `i16`) of the 60 s period. JT9 at
`rx_freq_hz` also runs upstream's Rx-frequency pass within `tol_hz`
(default 50 Hz). Both return the 72-bit message as text, in the form `jt9` prints it: standard,
compound-call (`CQ PJ4/K1ABC FK52`) and free-text messages alike (`Jt72Message::{Standard, Compound,
FreeText}`). Neither reports the all-zero codeword (`000AAA 000AAA RA90`), which a Reed-Solomon or
Fano decode of silence produces; JT65 also blanks the `0L6MWK` birdie, as `decode65b.f90` does.

```rust
# #[cfg(all(feature = "jt9", feature = "jt65"))] {
use mfsk_core::decoder::{DecodeParams, Decoder, Depth, SlotInput};
use mfsk_core::{Jt65, Jt9};

let jt9_audio = mfsk_core::jt9::tx::synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1500.0, 0.3)
    .expect("pack + synth");
let mut jt9 = Decoder::<Jt9>::new(DecodeParams::for_band((200.0, 4_000.0)).depth(Depth::Deep));
assert!(!jt9.decode(&SlotInput::f32(&jt9_audio)).rows.is_empty(), "roundtrip must decode");

let jt65_audio = mfsk_core::jt65::tx::synthesize_standard("CQ", "K1ABC", "FN42", 12_000, 1270.0, 0.3)
    .expect("pack + synth");
let mut jt65 = Decoder::<Jt65>::new(DecodeParams::for_band((200.0, 4_000.0)));
let result = jt65.decode(&SlotInput::f32(&jt65_audio));
assert!(!result.rows.is_empty(), "roundtrip must decode");
for row in result.rows {
    println!("{:7.2} Hz  {:+.0} dB  {}", row.decoded.freq_hz, row.decoded.snr_db, row.decoded.text);
}
# }
```

The JT65 Chase search (`jt65::chase`, issue #169) is a faithful port of
WSJT-X's `ftrsdap` stochastic Chase decoder, magic numbers included. On the
AWGN sweep it moves the 50% crossing from −22.5 to −23.5 dB, at the cost of
up to `ChaseParams::max_trials` RS attempts per candidate that does not
decode at once.

**JT65 averaging** (`params.averaging`, `ndepth & 16`; `jt65::averaging`, a port
of `avg65` in `jt65_decode.f90`). A candidate the single period fails on is
kept: its period, DT, frequency and 63 × 64 symbol powers, up to 64 periods per
decoder. The saved periods of the same parity, with a DT within 0.2 s and a
frequency within `tol_hz` (default 50 Hz) of the new one, are summed, and with
two or more the sum is decoded as one period would be (the Chase search; the
probabilities are `s1/psum`, so the sum needs no rescaling). It needs
`SlotInput::period` on every call (without it nothing is averaged), and
`clear()` forgets the saved periods. On noise with σ = 2.0 no single period
decodes and the sixth summed one does
(`tests/decoder_depth.rs::jt65_averaging_decodes_what_no_single_period_does`).
Not ported: the JT65B/C smoothing loop (`ismo`) and `nflip`. `deep_search`
(`ndepth & 32`) runs `hint65` (v3.3.0-beta1): a candidate Chase fails on is
matched against `MYCALL CALL GRID` and `CQ CALL GRID` for every entry of
`Jt65Extras::known_calls` (at most 10 000), and against `MYCALL HISCALL` with
the 63 reports for the DX station. The best message is taken when its margin
over the best different one is at least `2.0 - 0.1 * aggressiveness`. Standard
messages only (no free text, no compound calls); single periods only, not the
averaged path. On the `jt65sim` corpus it takes the lowest cell (-25 dB) from 0/20 to
20/20 (Chase alone: 20/20 down to -22), with no phantom on the 300 files
against a bank that lacks the station and none on 200 noise periods at 1 000
known calls (1 at 10 000). `docs/notes/BENCHMARKS.md`.

**Decoding at a known alignment.** A decode at a `(start_sample, frequency)` the caller already has is not a search;
each of WSPR, JT9, JT65 and Q65 has a function for it, over one shared position type, `engine::alignment::Alignment {
start_sample, freq_hz }` (not `SyncCandidate`, which is a search's *result*). Options are fields of a `#[non_exhaustive]`
config struct (`new(at)` and builder methods), not a builder that ends in `.decode()`:

| mode | call | options |
|---|---|---|
| WSPR | `wspr::decode_candidate(WsprInput, &WsprCandidate)`; `WsprInput::audio(samples, rate)` or `::baseband(idat, qdat, rate)` on a baseband already decimated | `drift_hz`, `nblocks`, `confirmed(&WsprCallsignTable)`, `refine_drift`: the knobs the scan's passes set per candidate (the boards' candidate loop is this) |
| JT65 | `jt65::decode_candidate(audio, rate, &Jt65Candidate)` | `Jt65Strategy::{Hard, Erasures(&[0, 8, 16, 24, 32]), Chase(ChaseParams)}` |
| JT9 | `jt9::decode_candidate(audio, rate, &Jt9Candidate)` | none yet (the candidate is its `Alignment`) |
| Q65 | `q65::decode_candidate::<P>(audio, rate, &Q65Candidate)`; from a store read forward, `q65::decode_candidate_streamed::<P>(&mut impl PcmSource, rate, &Q65Candidate)` | `ap_hint`, `pileup`, `ap_list`, `fading(model, b90_ts)`, `hash_table`; precedence `ap_list`, then `fading` (with `ap_hint`), then `ap_hint`, then plain |

**Q65 from a source read forward** (`engine::source::PcmSource`: an SD card, or `SliceSource` for a slice): `decode_candidate_streamed`
gives the same result without ever holding the audio (1.4 MB for 30 s, 14 MB for 300 s, as `f32` at 12 kHz). It reads one symbol's
`nsps` samples at a time (as `i16 / 32768`); the plain, AP-hint and AP-list decodes keep the 63 narrow rows (16 KB), the fast-fading
metric streams its wide rows into `fec::qra::FastFadingStream` and keeps the `63 x 64` metric (16 128 B whatever the sub-mode) in place of
the whole wide spectrogram (80 KB for sub-mode A to 322 KB for E). What it also holds grows with the symbol: about 14 bytes a sample (the
windows and the FFT buffer) plus the FFT plan, 50 KB at 30 s, 100 KB at 60 s, 580 KB at 300 s, and the intrinsics (16 KB). So the saving
against the wide spectrogram is real for short symbols only; against the audio it is always large. A candidate that fails costs one forward sweep over the 63 data symbols; one that decodes reads once more,
from the start, over all 85 symbols, for the SNR. The plain, hint and list decodes equal the slice decode's to the bit (message,
frequency, time, SNR, flag); the fading one equal to the float rounding of `FastFadingStream` (the message, time and SNR are the
same on every case tested). The memory figures are derived from the types, not measured on a target; the coarse search that finds
the candidate is still a whole-audio spectrogram and is not streamed. (The SNR has a fallback that reads the audio a third time and
rebuilds the wide spectrogram; no input that decodes reaches it.)

**The coarse search from a source** (`q65::search::coarse_search_streamed(src, rate, nominal_start, &SearchParams, max_drift, bands)`):
the whole-spectrogram search is a spectrogram of the slot (793 rows of 1 800 bins, 5.7 MB for Q65-30A at 12 kHz; 11.4 MB for 60A). A bin's
sync curve reads its own column (and `max_drift` columns either side) and no other, so the search is made band by band: each of `bands`
forward sweeps of the audio keeps the columns of one band, `n_time x (band + 2 * max_drift)` floats (the columns of 200-3 000 Hz are 2.7 MB
for 30A and 5.3 MB for 60A: about 170 KB at 16 and 32 bands). The candidates equal the whole-spectrogram search's to the bit (start,
frequency, score, drift): a synthetic slot at 1, 5 and more bands than columns, with and without a drift search, and two real recordings (47
candidates). The cost is `bands` times the FFTs (793 FFTs of `nsps` points a sweep) and `bands` times the reads; the FFT buffer (8 B x `nsps`,
330 KB at 300A) is the floor whatever `bands` is. This finds where signals are. The scan's grid of frequency and time shifts and its b90
ladder are not streamed, so a candidate's position is what `decode_candidate_streamed` is given (the real 10 GHz recording does not decode at
the coarse position itself). The figures are derived from the types, not measured on a target.

**The `SniperRequest` of these four modes is deprecated** (since 0.17.0; it calls the function above, so the decode is one):
`SniperRequest::new(audio, rate, start, freq)` is `Alignment::new(start, freq)` in the candidate; WSPR's `::baseband(..)`
is `WsprInput::baseband(..)`, its `.drift(d)` is `.drift_hz(d)`; JT65's `.chase(..)` / `.erasures(..)` are the same
methods of `Jt65Candidate`; Q65's `.on_result(cb)` has no counterpart (it fired once with the return value). Every option
is pinned by a test where it decides (`docs/notes/DECODE_CANDIDATE.md`); Q65's `pileup` and `hash_table` by `tests/q65_pileup_flag.rs` and
`q65::rx`'s `sniper_hash_table_resolves_hashed_callsign`, which go through `SniperRequest` and so must move with it. `Alignment` is
re-exported by each of the four modules.

**Q65** is ten sub-mode ZSTs, one `Decoder<Q65a30>` etc. each, with the
richest extras (`Q65Extras`):

| field | default | effect |
|---|---|---|
| `search` | — | `SearchTuning`, as above |
| `ap_hint` | none | free-form hint, as for the frame family, in place of the QSO-context passes (§2.2). **Each candidate is tried without AP first**, then with the hint, as `q65_decode.f90`'s `ipass` loop does, so one hinted scan returns what a plain scan and a hinted scan returned between them (`Q65Result::ap` says which carried a decode; since #555) |
| `ap_list` | empty | candidate codewords (`Vec<[i32; 63]>`) for the AP-list decode, in place of the list the decoder builds from `station` and `qso` |
| `callers` | none | `Q65Callers`, the contest stations heard (`q65_hist2`); with `Contest::GridExchange` they join the list |
| `pileup` | `false` | Q65 Pileup (WSJT-X 3.2): a Pileup station sets the spare 78th payload bit to say it copied its correspondent's last transmission. `Q65Result::copied_last_tx` reports it (WSJT-X marks the line `#`), and `encode_channel_symbols_flagged` / `synthesize_standard_flagged_for` send it. With `pileup` an `ap_hint` naming both callsigns leaves the bit free instead of locking it to 0, so a flagged reply still matches; the `ap_list` templates carry the bit clear, as `q65_set_list.f90` builds them |
| `max_drift` | `0` | WSJT-X's Max Drift (0..50 bins). The sync search tries a linear tone drift of up to `max_drift` bins across the frame (`q65_ccf_22`) and the grid decode takes the found drift back out (`q65_loops`' `twkfreq`). It costs `2*max_drift+1` times the plain search per frequency bin; WSJT-X narrows its window to Rx ± F Tol while it is on, so narrow `band_hz` to match. Plain and `ap_hint` scans only |
| `fading` | none | `(FadingModel, b90_ts)`: the fast-fading metric with a caller-picked model, for Doppler-spread channels (microwave EME, ≥10 Hz spread) |

Which front end runs (`q65/decode_request.rs`; `.decode()` resolves
precedence as `ap_list > fading (+ ap_hint) > ap_hint > plain`; `ap_list` and
`fading` are mutually exclusive in the engine). Q65's `Decoder` has three
paths, chosen by the block:

| when | strategy | how | threshold gain |
|---|---|---|---|
| default scan | `(Δf,Δt,b90)` grid + Lorentzian fading BP, depth as [§2.2](#22-decodeparams-and-depth) | nothing set | WSJT-X-faithful default |
| known callsign(s) or report, terrestrial | AP-hint BP | `extras.ap_hint` | ~2 dB |
| Doppler-spread channel | fast-fading metric + BP | `extras.fading` | 5–8 dB on spread channels |
| known call pair, no QSO context | AP-list template matching | `extras.ap_list` | ~3 dB |
| known call pair and an Rx frequency (WSJT-X's q3) | 85-symbol sync of every list message near the Rx frequency, then list decode | `station` (+ `qso`) and `rx_freq_hz` (+ `tol_hz`), or `extras.ap_list` with `rx_freq_hz` | `q65sim` Q65-30A, 20 files a level at −24 / −26 / −28 / −30 dB: 20 / 20 / 7 / 2, `jt9 -3 -d 1` the same on the same files |
| weak / ionoscatter signal spanning several periods | running average of the symbol spectra (`averaging`) | `params.averaging = true` and a consecutive `SlotInput::period` | recovers signals no single-period strategy can |

**Q65 averaging** is decoder state, not a separate request (0.12's
`MultiPeriodRequest`): with `averaging` on, each period is added to the
running average (`s1a`, weight `1/min(navg, 4)`; the last
`decoder::MAX_AVERAGED_PERIODS` = 8 periods are kept, older ones weigh
`0.75^8` ≈ 10 % or less), and a gap in `period`, or `None`, restarts it. It is
`q65_decode.f90`'s flow: `iavg=1`'s q3 decode on `s1a`; then `iavg=2`, `q65_ccf_22` and
`q65_dec_q012` on `s1a` at the Rx frequency, and the candidates of `s1a`, each decoded by
`q65_loops` on **this period's audio** (upstream's loops see the single period). Without an
Rx frequency only the candidates run. The averaged path takes the search tuning, the Rx
frequency, the AP hint and list / q3, not `fading`, `pileup` or `max_drift`. The crate's
own two stages, off by default, are `extras.averaged_ap_list` (AP-list decode on narrow
energies averaged over the periods) and `extras.averaging_ladder` (the fading and plain BP
over them): see below.

**The crate's additions to `q65_dec0`** (`Q65Extras`, all `false` = WSJT-X's flow; also
`MfskExtras::q65_options`, `MFSK_Q65_*`): `unsmoothed_sync` (#551: a first sync on the
unsmoothed spectrogram, D/E 0.8-3.6 dB ahead on AWGN, none under spread), `admit_sync_peak`
(#552: the sync curve's highest point is a candidate below SNR 6), `averaged_ap_list`,
`averaging_ladder`. Measured against `jt9` b13 on the same files: `Q65_BENCHMARK.md`,
"The receiver as `q65_dec0`". `max_candidates` defaults to 20, `q65_ccf_22`'s `maxcand`.

**Q65 q3 list decoding.** With `rx_freq_hz` and a list (built from `station`
and `qso`, or `extras.ap_list`), `tol_hz` (default 10 Hz, the `jt9` CLI's) is
WSJT-X's q3 decode: the 85-symbol sync of every list message within F Tol of
the Rx frequency (`q65_ccf_85`), then the list decode with the fast-fading
metric over the `b90` sweep (`q65_dec_q3`). It runs first, and the scan runs
after it for the rest of the band. At `max_drift` 50, when nothing decoded at
the Rx frequency, it runs again on spectra with the drift found there taken
out (the "w3sz" stage 5). **Not a 1:1 port everywhere an `ap_list` appears**
(issue #522): upstream's list decode only ever runs as q3, gated on the Rx
frequency, so an `extras.ap_list` without `rx_freq_hz` is this crate's own
per-candidate AWGN-metric template match with no upstream counterpart — a
deliberate extension, not a fidelity gap.

`q65::Q65History` is WSJT-X's `q65_hist`, held by the application:
`.record(&result)` after each decode (it keeps the last 100), and
`.lookup(rx_freq_hz)` returns the DX call — plus the grid when the message
carries one — from the most recent decode within 10 Hz. WSJT-X does this
on a manual Decode Again with no DX call entered, to build the full-AP
list (`standard_qso_codewords`, to pass as `extras.ap_list`) without the operator typing the call.
`q65::Q65Callers` and `contest_codewords` are the contest-mode variant
(`q65_hist2` / `q65_set_list2`): up to 50 stations that called with a
grid, kept by the application (`record(freq, msg, now)`, `expire(now)`),
and a full-AP list of every `MyCall Caller Grid` / `R Grid` / `RRR` /
`RR73` / `73` with the 78th bit clear and set.

**What each Q65 front end does.** Q65 is the one mode where one FEC frame
can be approached through several receiver chains, each trading run time
against a different channel pathology:

- **The default scan is not the plain Bessel path.** With nothing set,
  each coarse candidate goes through the `(Δf, Δt, b90)` grid search with
  the fast-fading metric and `FadingModel::Lorentzian` (`q65_loops.f90`,
  `q65_dec_q012`), as WSJT-X's automatic decoder does: it never runs a
  plain-AWGN pass for its scan either. The plain Bessel-I0 metric followed
  by belief propagation on the QRA code is what `q65::decode_candidate`, a
  decode at a known alignment, runs with nothing set. So "AWGN" and
  "fast-fading" name two entry points (known alignment vs scan), not two
  front ends picked by channel; `fading` is for choosing `(model, b90_ts)`
  explicitly.
- **`ap_hint`** clamps the intrinsic probabilities at the known bit
  positions before BP. A right hint moves BP's fixed point toward the
  truth; a wrong one usually fails to converge rather than misdecoding,
  and the CRC catches the rest. About 2 dB.
- **`fading`** replaces the Bessel front end with a spread-aware one,
  `Gaussian` or `Lorentzian`. `b90_ts` is the spread bandwidth times the
  symbol period: about 0.05 near-AWGN, 1.0 moderate, 5.0 and up severe.
  Microwave EME needs it (lunar libration spreads each tone over
  10–60 Hz): WSJT-X's `samples/Q65/60D_EME_10GHz/` decodes through it and
  gives no decode with the Bessel front end. 5–8 dB on spread channels.
- **`ap_list` without `rx_freq_hz`** runs no BP: it scores every
  candidate codeword (the full-AP list, `standard_qso_codewords`) against
  the soft observations and takes the best above a size-adjusted
  threshold, or none. For a known call pair with no QSO state: at −25 dB,
  1 dB below the published Q65-30A threshold, 6 of 6 frames against 0 of
  6 for plain BP. About 3 dB. This form is this crate's own (above).
- **Every list decode** (scan, sniper, averaged, q3) is accepted only when
  `plog > PLOG_MIN` (−242) and the message is not all zeros, as `q65_dec1`
  does. The size-adjusted threshold alone (about −256) let a wrong
  codeword through on the Q65-60B troposcatter golden.

**Q65 time window and EME delay.** `default_search_params()` searches
-1.0 .. +1.0 s around the nominal start, as WSJT-X's GUI does
(`q65.f90`'s `lag1`/`lag2`). `eme_delay` is its "Decode at 52 s" EME delay:
the late edge moves to +5.5 s (+4.0 s on Q65-15) for the Earth-Moon-Earth
round trip. `dt_sec` is measured from the nominal start.

```rust
# #[cfg(feature = "q65")] {
use mfsk_core::decoder::{DecodeParams, Decoder, Depth};
use mfsk_core::q65::Q65a30;

// A Q65-30A station in a QSO: the Rx frequency and tolerance gate the q3
// list decode, and averaging needs `SlotInput::period` on every call.
let params = DecodeParams::for_band((200.0, 3_000.0))
    .depth(Depth::Deep)
    .rx_freq(1_000.0)
    .tol(10.0)
    .station("K1ABC", "FN42")
    .qso("JA1XYZ", "PM95", mfsk_core::decoder::QsoProgress::Report)
    .averaging(true);
let mut decoder = Decoder::<Q65a30>::new(params);
decoder.extras_mut().max_drift = 0;
assert!(decoder.params().averaging);
# }
```

**`dt_sec`, `SearchParams` and `SyncCandidate`.** For WSPR, JT9, JT65 and
Q65 the result's `dt_sec` runs from the **nominal start** — the mode's
`tx_start_offset_s` (1.0 s for all four but Q65-15/30, where WSJT-X starts their audio) — and is
signed, so a frame that begins early reads negative (#397; it was measured
from the buffer start for Q65 and JT65, and a 0.5 s early frame read −0.013 s
and +0.442 s). `to_decoded` on `Q65Result` / `Jt65Result` / `Jt9Result` reads
that field. The scan modes share one coarse-search vocabulary in
`engine::search` (#394): `SearchParams { freq_min_hz, freq_max_hz,
time_tolerance_early_sec, time_tolerance_late_sec, score_threshold,
max_candidates }` (the window is an early/late pair in **seconds** because
Q65's is asymmetric; `SearchParams::symmetric(..)` sets both) and
`SyncCandidate { start_sample, freq_hz, score }`, where `freq_hz` is tone 0
and `.dt_sec(nominal, rate)` converts. There is no `SearchParams::default()`:
the defaults are mode-specific data, so each mode has
`search::default_search_params()` (Q65: 200-3000 Hz, ±1.0 s, 8 candidates,
threshold 0.1) — that is what `SearchTuning` overrides. JT9 takes only the band from it: its scan is
`jt9`'s `sync9` stage, with no time window or score threshold of its own (#726). FT8, FT4 and FST4 keep
`engine::sync::SyncCandidate`, which carries `dt_sec` instead of `start_sample`,
on purpose.

**uvpacket** has its own transmitter and receiver (`uvpacket::tx`,
`uvpacket::rx`), outside `Decoder`: a non-WSJT applied example that reuses only
the FEC mother code. Full account in [`UVPACKET.md`](UVPACKET.md).

**MSK144** is outside `Decoder` too, by design: it is not FSK, and
`msk144::decode::decode_slot` bypasses `engine::pipeline`. It scans the whole
T/R period for pings. `msk144::decode::Stream` is the same scan as WSJT-X's
real-time `mskrtd` runs it (#497): `push` audio in chunks of any size and each
decode comes back as soon as its 0.6 s window is complete, with `t_s` (`f64`)
counted from the first sample. The noise floor carries over the session;
`new_period()` resets only the dupe check, as `mskrtd.f90:88` does at a new
period; `reset()` forgets everything. Fed a slot in any chunk size it gives
exactly what `decode_slot` gives (`tests/msk144_stream.rs`). Transmit is
`msk144::tx`: `message_tones` (`genmsk_128_90.f90`) and `synthesize`, which plays
the frame as WSJT-X's modulator does, repeated for the period less 0.5 s at
1500 ± 500 Hz.

**JTTY** (WSJT-X 3.2.0-rc1's mode for weak-signal keyboard chat; a port of
`lib/jtty/`, tracked in #477 and `docs/notes/JTTY_UPSTREAM.md`) is the one
mode here with **no slot**: 4-GFSK at 31.25 baud, 1.888 s frames (59
symbols: 13 sync + 46 data) that can start at any moment, a message that is
several frames long and is put together by the receiver. From C, Kotlin and
Swift it is a receiver handle: `mfsk_jtty_*`, `MfskJttyReceiver` and
`JttyReceiver`, in [`BINDINGS.md` §2.8.1](BINDINGS.md#281-jtty--a-receiver-handle-instead-of-a-slot-call). So it is outside `Protocol` and `PROTOCOLS`, like
MSK144, and its receiver is *incremental*: `jtty::rx::Stream` takes audio in
chunks of any size and hands each message update to a callback from inside
`push`, on the caller's thread (and rayon's pool, under `parallel`; the
result does not depend on the thread count). The `Receiver` behind it holds
only immutable tables and is shared through an `Arc`, so one `Stream` per
audio channel costs a buffer each.

```rust
# #[cfg(all(feature = "jtty", feature = "fft-rustfft"))] {
use std::sync::Arc;
use mfsk_core::jtty::rx::{Params, Receiver, Stream};
use mfsk_core::jtty::source::{Atom, CallAction};
use mfsk_core::jtty::tx;

// one frame, "CQ K1ABC"; the last frame of a transmission carries end-of-message
let atoms = [Atom::call(CallAction::Cq, "K1ABC")];
let tones = tx::tones(&atoms).expect("encodable");
let mut audio: Vec<i16> = vec![0; 12_000];                 // one second of lead-in
audio.extend(tx::synth_f32(&tones, 1500.0, 3000.0).iter().map(|&x| x as i16));
audio.extend(std::iter::repeat(0).take(4 * 12_000));       // and room to finish

let mut stream = Stream::new(Arc::new(Receiver::new()), Params::default());
let mut updates = Vec::new();
for chunk in audio.chunks(4096) {                          // any chunk size
    stream.push(chunk, &mut |u| updates.push(u));
}
stream.finish(&mut |u| updates.push(u));                   // flush what is still open
assert!(updates.iter().any(|u| u.text.contains("CQ K1ABC")));
# }
```

An update also carries `calls`: the callsigns of the message's call atoms,
in the order they arrived and each once (`["K1ABC"]` above), for a station
list or a map that should not parse the text (#650). A call typed as free text
is not a call atom and is not there. Upstream's update has no such field.

**Sending** starts from text. `jtty::pack::pack(text, profile)` is upstream's `pack_jtty`:
it normalises the text (upper case, `~` and NUL are spaces, spaces collapse, anything
outside the 64-character alphabet becomes `#`) and picks the **fewest frames** with a
dynamic program — a callsign with its action (`CQ K1ABC CQ`), a control phrase (`TU`), a
number, a grid, `599 <location>`, or a Field Day `3A EMA` is one frame, anything else five
characters a frame. `ExchangeProfile::RttyRoundup` adds serial-number and state candidates
(`599 5` is sent as `599 005`); the other profiles pack alike. It refuses rather than
truncates: over 80 characters, over 16 frames, or a serial that does not fit is a
`PackError`. The result is what `jtty::tx::tones` and `synth_f32` take. It is tested
against upstream's own `pack_jtty` on 3 525 messages × exchange profiles
(`tests/jtty_pack.rs`), the same frames every time. What
WSJT-X's GUI wraps around it — F-key templates, the N1MM tags, deciding the profile from
the operating activity — is host policy and is not in the library (#463 draws the same
line for the QSO-state decoders).

```rust
# #[cfg(feature = "jtty")] {
use mfsk_core::jtty::pack::{self, ExchangeProfile};

let tones = pack::tones("cq k1abc cq", ExchangeProfile::Unknown)
    .expect("packs")
    .expect("not empty");
assert_eq!(tones.len(), 59);                       // one frame
assert_eq!(pack::pack("HELLO WORLD", ExchangeProfile::Unknown).unwrap().len(), 3);
# }
```

`Params` carries what `rjtty` takes: the operator's receive frequency and
±tolerance (channel 0), the sync floor `smin_db`, and the band channels 1
to `nchan` watch (since WSJT-X v3.3.0-beta11, nine tiles of 200-2800 Hz, each 10 Hz wider than its tile, for stations off the
operator's frequency; rc1 and beta6 had two, 1350 ± 150 Hz and 1650 ± 150 Hz). `.subtract` (on) takes each decoded frame off the
signal and re-searches the windows before it — that is what lets a weak
station under a strong one through; switching it off is a single-signal
receiver. `Receiver::scan` / `scan_messages` are the one-shot forms for a
whole recording, and give exactly what streaming the same samples does.
`MessageUpdate` is emitted each time a message grows and once more when it
completes (`complete`) or is given up on; `id` is stable for the life of the
message. Measured on the reference machine: 11.7 ms per 0.47 s window on one
thread (43x real time). Known limit, shared with upstream's receiver (#488):
a frequency drift beyond about 12-16 Hz/s is not tracked, which a low-orbit
satellite pass can exceed near closest approach.

**SNR comparability.** `Jt65Result::snr_db` and `Q65`'s are converted
to WSJT-X's 2500 Hz reference bandwidth. `Jt9Result::snr_db` is
**not** — JT9's multi-stage AGC/IFFT/coherent-sum pipeline doesn't
reduce to a simple bandwidth offset, so it is relative-only: compare
JT9 decodes against each other, not against other protocols.
`Wspr`'s is a `wsprd`-calibrated candidate SNR, the same figure
`wsprd` itself prints next to a spot.

### 2.6 Message acceptance

Everything below this point in the stack is error *detection*: the
LDPC parity check, then the CRC. Neither says anything about whether
what comes out is a message someone sent. A CRC-14 false positive is a
codeword the decoder converged on that is not the transmitted one, so
its 77 information bits are effectively uniform, and better than half
of those unpack to a syntactically valid message.

`MessageCodec::is_plausible` is what refuses them. **It has no WSJT-X
counterpart** — `ft8b.f90` accepts on `nbadcrc` and
`nharderrors <= 36`, and this crate's own ceiling is that same 36 — so
it is a judgement call rather than a port, and the judgement belongs
to whoever knows the band.

**Where it bites** (2 M uniform 77-bit payloads, bounded by
`wsjt77::tests::phantom_survival_is_bounded`; measured 2026-11-26): it keeps
every free-text, DXpedition, Field Day, telemetry, standard, EU VHF /P and
RTTY Roundup message that `unpack77` accepts and 98.5 % of the WSPR types, so
the whole grammar is in fact three arms: **5.3 % of the non-standard-call
messages (`i3=4`)** survive, and **none** of the EU VHF contest messages
(`i3=5`) whose two calls are unresolved hashes. 63.5 % of what `unpack77`
accepts survives; WSJT-X keeps all of it. On 65 real busy-band recordings (the
936 and 402 `jt9`-format reference decodes of two of the corpora), run through
five decoder profiles with the verdict on and off, the only thing it still
refuses is **one phantom** (`CQ ZNEWVJUSXYW`); before the `i3=4` number part
took a run of up to three digits it also refused the special-event stations
`DM100ZM` and `LZ365BM`, which `jt9` decodes (25 of their 28 reference decodes were refused). The
callsign grammar accepts 99.991 % of the 100 303 callsigns of JTDX's
`ALLCALL7.TXT` (spotted on PSK Reporter); of the 225 of them that no standard
call carries, and that a message therefore sends as `i3=4`, the verdict refuses 8
(four look like typos, three like special-event calls with a four-character
prefix: `8J4Y70A`, `8J9J2BM`, `DL0E35Y`, a loosening waiting for noise-slot
evidence). The EU VHF contest and WSPR-type arms refused no real decode of those
recordings, which hold no such traffic: they are unchanged, and untested by it. A caller that wants WSJT-X's own
acceptance, phantoms included, says `.message_filter(|_| true)`.

**It judges fields, not text.** `unpack` returns `Wsjt77Fields`, the
decoded message as its fields, and the verdict reads the *callsign*
fields. Asking anything of the rendered string instead means splitting
it back into tokens and guessing which ones were callsigns: judging
`JA1ABC 3Y0Z 6A EMA` that way tests `6A` and `EMA` against a callsign
grammar, and judging `JA1ABC PM95 20` tests `PM95` and `20`. The
verdict did exactly that until issue #383, and refused ARRL RTTY
Roundup, free text and telemetry outright for as long as it existed.
Everything else a text rule might check — the ARRL section index, the
grid bounds, the RTTY exchange range — was already enforced during
unpacking.

Two of the types have no callsign to check, and are handled by name:
free text and telemetry carry no redundancy at all (nearly every bit
pattern is a valid one), so they are accepted; the EU VHF contest
carries two hashes and nothing else, so it is accepted only when one
of them resolves.

One extra, `filter: MessageFilter`, on `Ft8Extras`, `Ft4Extras` and
`Fst4Extras` — **every frame-family mode** — with four values:

| value | verdict |
|---|---|
| `MessageFilter::Default` | the codec's verdict where the protocol runs it by default (FT8 and FT4, not FST4), none otherwise |
| `MessageFilter::Codec` | the codec's verdict and nothing else — the one-line way to get it on a protocol that does not run it by default |
| `MessageFilter::AlsoAccept(f)` | the codec's verdict **plus** what `f` accepts; widens the verdict and can only add |
| `MessageFilter::Only(f)` | replaces the verdict with `f` outright |

`f` is a `fn(&Wsjt77Fields) -> bool` — a function pointer, so the extras
stay `Clone` and `'static` (a closure that captures nothing coerces to one).

```rust
use mfsk_core::decoder::{DecodeParams, Decoder, MessageFilter, SlotInput};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::wsjt77::Wsjt77Fields;

/// Whatever the deployment knows and the callsign grammar does not. The
/// message is seen as fields, so `callsigns()` is exactly the callsign
/// fields — never a grid or a report.
fn special_event_only(m: &Wsjt77Fields) -> bool {
    m.callsigns().all(|c| c.starts_with("8J"))
}

let audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
let params = DecodeParams::for_band((200.0, 3_000.0));

// The codec verdict, plus callsigns it does not know about.
let mut widened = Decoder::<Ft8>::new(params.clone());
widened.extras_mut().filter = MessageFilter::AlsoAccept(special_event_only);

// No opinion at all — every CRC-passing message, phantoms included.
// This is WSJT-X's own acceptance rule with nothing on top.
let mut unfiltered = Decoder::<Ft8>::new(params);
unfiltered.extras_mut().filter = MessageFilter::Only(|_| true);

// Silence carries neither real signals nor CRC survivors, so even the
// filterless run comes back empty.
assert!(widened.decode(&SlotInput::i16(&audio)).rows.is_empty());
assert!(unfiltered.decode(&SlotInput::i16(&audio)).rows.is_empty());
```

`MessageFilter::Only(f)` replaces a verdict that removes roughly two thirds
of the CRC survivors that reach it, so a permissive `f` will surface phantom
rows.

**FT8 also drops `/R` and `TU; ` messages, whatever the policy.** Since
#439 FT8 does what `ft8b.f90` (WSJT-X 3.0 onward) does right after the
CRC: with no contest active, a standard or RTTY Roundup message carrying
`/R` or starting `TU; ` is discarded and the pass moves on. It sits
before the policy, so `MessageFilter::Only(|_| true)` does not bring those
rows back; a `contest` other than `Contest::None` in the block does, and is the right setting for a
contest, where `CALL1/R CALL2` and `TU; CALL1 CALL2` are real traffic.

**On by default for FT8 and FT4, and the reason is subtraction.** A
wrong decode is not a cosmetic error on a path that subtracts what it
accepts: `SicRounds` and `SicEarly` remove the decoded
waveform from the audio before looking again. Measured on
`qso3_busy.wav`, with the verdict off `SicEarly` accepts the
phantom `CQ G47OXF RD84`, subtracts it, and loses the real
`CQ EA2BFM IN83` underneath — 18/18 becomes 17/18. On the single-pass
path the same verdict removes two garbage rows at `max_cand = 200` and
**nothing at all** at the depth that ships on embedded hardware.

FT4 shares that CRC-14 and that SIC path, and joined it once the same
measurement existed for it — 720 `ft4sim` slots across the threshold
window (−21..−13 dB, four ITU-R channels): phantom rows **7 → 2**,
golden rows **353 → 354**, and all four 50 %-crossing SNRs unchanged
to 0.00 dB. The one recall cell that moves moves *up*, because a
rejection lets the candidate ladder keep going. What that corpus
cannot test is the verdict's risk to unusual callsigns — every slot in it
carries the same one. That risk was real while the verdict also judged
prefixes against an ITU table: it refused 13 of 100 303 callsigns spotted
on PSK Reporter in FT4/FT8 (special-event stations), and the table lacked 57
of the 138 letter+digit prefixes in `cty.dat`. Switching the table off
changed nothing that was measured (tier C for FT8 and FT4, the busy-band
corpus, the goldens, 3 000 FT4 noise slots), so #612 removed it; what remains
is the callsign grammar, and `MessageFilter::AlsoAccept` is still how a
deployment widens that.

**FST4 leaves it off**, and not for want of measuring: CRC-24 puts its
false-positive rate 512x below the other two, so there is little for
the verdict to remove and the recall it could cost is the same.

**Zero-cost when unused.** The policy is a type parameter of the engine,
not a `&dyn Fn` like the row callback and the budget: each `MessageFilter`
variant selects its own monomorphised copy, `Default` carries a zero-sized
`DefaultPolicy`, and for a protocol that does not filter by default the
message is not even decoded — both conditions are compile-time constants
inside that copy. The row callback fires once per decode; this one fires once per candidate
that reaches the message stage, which is why it is worth the type parameter.

---

### 2.7 Wideband IQ input

`mfsk_core::iq` takes a wideband complex-IQ stream (an SDR, an IQ recording)
where every decoder above takes 12 kHz real audio. It is library scope: DSP
plus decoding, no device handling, no UI, no spot upload. What it does *not*
do is find signals: the caller says which dial frequency carries which mode,
and the decoders search the channel's audio themselves, over the band of
their `DecodeParams`.

**One channel: `IqToAudio`.** The audio a transceiver's USB output would have
carried for a dial frequency, from IQ at any integer rate of 12 kHz or more:

```rust
use mfsk_core::iq::{IqError, IqSampleFormat, IqStream, IqToAudio};

let stream = IqStream::new(768_000, 14_200_000.0, IqSampleFormat::Cf32);
// 14.290 MHz is 90 kHz above the centre: inside the band, clear of DC.
let mut ch = IqToAudio::new(stream, 14_290_000.0).unwrap();
let mut audio = Vec::new();
ch.push_cf32(&[0.0; 2 * 1024], &mut audio);   // interleaved I/Q; appends 12 kHz f32 audio
assert_eq!(ch.samples_in(), 1024);
// DC inside the channel's 0-6 kHz window is refused.
assert_eq!(IqToAudio::new(stream, 14_199_000.0).err(), Some(IqError::TooCloseToDc));
```

Placement is checked up front: the channel's 0-6 kHz audio window must lie
inside `±Fs/2` (`IqError::OutsideBand`), must not contain the stream's DC
(`TooCloseToDc`), and the rate must reach 12 kHz through a small rational
factor (`UnsupportedRate` for, say, 999 983 Hz; `RateTooLow` under 12 kHz).
The path is: mix the channel's audio 3 kHz to DC, a cascade of short FIR
decimators down to 24-48 kS/s, a polyphase `L/M` resampler to exactly 12 kHz
complex, one sharp low-pass there, shift back up, take the real part.

**Usable audio starts near 200 Hz.** Taking the real part folds the sideband
*below* the dial onto the wanted one, so the low-pass has to be sharp at audio
0, not at Nyquist: it passes audio 200-5800 Hz and stops at -200 Hz. A signal
at 0-200 Hz is attenuated, not decoded reliably. An SSB receiver's own filter
starts about there; a decoder given complex input directly would not have the
limit, and would be a much larger change than this front end (issue #534).

**At 8 kHz, for the cells flows.** `IqToAudio::with_audio_rate(stream, dial_hz, AudioRate::Hz8000)` puts the
audio out at 8 kHz straight from the IQ, for the FT8 / FT4 cells flows that run at 8 kHz, instead of 12 kHz taken
down again by a second low-pass. Its window is the 12 kHz one scaled (centre 2 kHz, passes audio 200-3800 Hz,
stops at -200 Hz), with the same 120 dB and audio index 0 at IQ sample 0; `IqToAudio::new` is `AudioRate::Hz12000`,
its output unchanged. On a Pi Zero 2 W (one core, 6 minutes of 7041 kHz IQ at 184 375 S/s) the front end took 3.8 %
of the core against 5.6 % for 12 kHz and a second polyphase to 8 kHz (through `IqReceiver`: 3.9 % against 5.7 %); the cells flow decoded 1 099 of `jt9`'s 1 176
against 1 102 (two recordings).

**N channels, on UTC: `IqReceiver`.** (Needs an FFT backend.) It does
channelization and slot cutting only, and **decodes nothing**: the caller says
which dial frequency carries which mode, tells it what UTC the stream is at,
and pulls each completed slot out as an owned `CompletedSlot`. Decoding is the
caller's, with one `AnyDecoder` per channel — so each channel has its own
options and its own callsign table, and the decode can run on any thread
(a slot is owned and `Send`).

```rust
# #[cfg(all(feature = "ft8", feature = "ft4", feature = "fft-rustfft"))] {
use std::collections::HashMap;
use mfsk_core::Mode;
use mfsk_core::decoder::AnyDecoder;
use mfsk_core::iq::{IqReceiver, IqSampleFormat, IqStream};

let mut rx = IqReceiver::new(IqStream::new(768_000, 14_200_000.0, IqSampleFormat::Cf32));
let ft8_decoder = AnyDecoder::with_defaults(Mode::Ft8); // per channel: its own options and hash table
let ft4_decoder = AnyDecoder::with_defaults(Mode::Ft4);
// The channel takes its mode (and prefix points) from its decoder, so the mode is written once.
// Err if DC is in its window or it is out of band. A bare `Mode::Ft8` also works: whole slots only.
let ft8 = rx.add_channel(14_074_000.0, &ft8_decoder).unwrap();
let ft4 = rx.add_channel(14_080_000.0, &ft4_decoder).unwrap();
// Many channels: share one polyphase filter bank instead (see "Two channelizers" below):
//   IqReceiver::with_channelizer(stream, Channelizer::Pfb)?
let mut decoders = HashMap::from([(ft8, ft8_decoder), (ft4, ft4_decoder)]);

// rx.set_time(utc_ns, at_sample);   // as often as there is a reading
let mut slots = Vec::new();
rx.push_cf32(&vec![0.0f32; 2 * 4096], &mut slots); // interleaved I/Q; also push_cs16 / push_bytes
for slot in slots {
    // `decode_slot` picks `decode` or `decode_prefix` for this delivery; `Err(ModeMismatch)` if
    // the slot was cut for another mode than the decoder's.
    let out = decoders.get_mut(&slot.channel).unwrap().decode_slot(&slot).unwrap();
    for row in &out.rows {
        println!("{:.1} Hz  {}", slot.abs_freq_hz(row.decoded.freq_hz), row.decoded.text);
    }
}
let report = rx.retune(14_201_000.0); // RetuneReport { paused, resumed }
assert!(report.paused.is_empty());
rx.gap(1_000); // a hole in the samples
# }
```

`Mode` is `registry::Mode` (it replaces 0.12's `iq::IqMode`): FT8, FT4, the
five FST4 periods, WSPR, JT9, JT65 and the ten Q65 sub-modes, as the build
has them. A `CompletedSlot` carries `channel`, `mode`, `dial_hz`, `period`
(the slot's index on the grid), `start_sample`, `utc_ns` (with a clock set),
and `audio: Vec<f32>` — 12 kHz from the slot's nominal start, so `dt` reads as
it does on a WAV. `slot.input()` is the `SlotInput` (audio plus `period`, so
averaging and a7 see consecutive slots), and `slot.abs_freq_hz(audio_hz)` is
dial plus audio frequency. The public IQ types are `#[non_exhaustive]`.
Make the channel from its decoder (`add_channel(dial, &decoder)`, below) and decode with
`decoder.decode_slot(&slot)`: a slot cut for another mode is `Err(ModeMismatch)`. Only the
older `decoder.decode(&slot.input())` checks nothing: give it a decoder of the mode the
channel was added with (`slot.mode`), or the slot is decoded as another mode's audio, with no error.

*Time.* The sample count is the clock; no time source is read unless you give
one. A channel's audio index `k` is `k/12000` s after sample 0, and slot `j` of
a mode with period `T` covers UTC `[j·T, (j+1)·T)`, computed in integers.
`set_time(utc_ns, at_sample)` takes observations of the clock (nanoseconds
since the Unix epoch; `at_sample` counts input samples, as `samples_in()`
does) and follows them at a bounded rate through `slotgrid::SampleClock`, so a
drifting crystal or host clock moves slot boundaries by milliseconds and no
slot is lost. It returns the `ClockChange` the observation caused: `First`
(the clock is set), `Slewed { by_ns }` (within bounds, moved at most 400 ppm of
the time since the last observation, 6 ms across an FT8 slot) or `Stepped {
by_ns }` (more than a second away: a clock that was set, not one that
drifted; the open slots straddle the jump and are dropped). With no
observation the grid free-runs from sample 0, right for replaying a recording.
A slot always starts on its own boundary: when the stream is slightly faster
than the clock its first samples are the previous slot's last. A slot is
completed once all of it has arrived; the partial slot the stream opened in
the middle of is not. A slot's last audio sample comes out a few filter
lengths after the last IQ sample that carries it, so a recording needs a
moment of padding after its end, as a live stream has.

*A source whose clock is not its nominal one (#686).* The chain is built for one integer rate, and a source
that really delivers a few per cent more or fewer samples per second (an `rtl_tcp` server, a cheap USB
device, a sound card at an odd clock) is time-warped by that much: FT8's 79 symbols are 180-370 ms out at
1.4-2.9 %, and the mixing is off by `eps` of the channel's distance from the centre. Give the stream the
nearest rate the chain takes and say what is left: `let (nominal, ppm) = iq::plannable_rate(real_hz)?;`
(within 500 ppm of the real rate; `IqStream::new(nominal, ..)`), then `rx.set_rate_offset_ppm(ppm)`.
Every channel's audio is then on a true 12 kHz grid (a fractional-delay stage on the 12 kHz baseband,
no group delay; the NCO and the PFB sub-bands follow the real rate), and `set_time` / `utc_of` read their
sample counts at the real rate. It may change while running: the position moves continuously and no slot
is lost; up to `IqReceiver::MAX_RATE_OFFSET_PPM` (50000, 5 %: the edges of the channel window move 160 Hz). With no offset set the arithmetic is the old one.
`rx.track_rate(Some(RateTrackConfig::default()))` learns the offset from the readings of `set_time`
instead: the anchors (`utc - samples / Fs`) fall by the missing offset per second, a least-squares line
through a few minutes of them (more than three standard errors from zero) moves the offset by it, 400 ppm
at most per fit, a fit a minute at the earliest, and a step of the clock empties the window. The readings
must be cleaned of network delay and its jitter by the caller. The stage costs 0.016 % of a core per
channel at 768 kS/s (0.59 % without it). The chain's filters stay those of the nominal rate, which is right
to a few thousand ppm. A slot's `start_sample` is the sample at the nominal rate.

*Early decode over IQ.* A channel made from a decoder (`rx.add_channel(dial, &decoder)`;
`ChannelSpec::from(&decoder)` for a `Decoder<P>` or an `AnyDecoder`) is also delivered as prefixes,
for `decode_prefix` (§2.3): `push_*` hands over the slot cut at
exactly each of the decoder's `prefix_points()`, then whole, in that order, through the same
`Vec<CompletedSlot>` (`slot.is_whole()` tells them apart). **`decoder.decode_slot(&slot)` decodes each
delivery**: a prefix, or the whole of a period whose prefixes this decoder decoded, goes through
`decode_prefix`; any other whole slot through `decode`; a slot cut for another mode is
`Err(ModeMismatch)` and decodes nothing. `decode_slot_with(&slot, budget, on_row)` adds a deadline and
streamed rows. `prefix_points()` follows the decoder's settings, not the mode: FT8 under `SicEarly` gives
`[141_696, 162_432]`, everything else none. After changing the options, once the decoder has them, call
`rx.update_channel(id, &decoder)`: the points apply from the next slot that opens, and a spec for another
mode than the channel's is `Err(IqError::ModeChange)`. A `Mode` alone is a channel of whole slots;
`set_prefix_points(id, points)` is deprecated since 0.15 (it works as before; `update_channel` names the mode and says why it failed). A spec that is stale (points on the
channel for a decoder that wants none) returned the same rows on `qso3_busy.wav`, 14 and 14, SNR within
0.1 dB (`IQ_PREFIX_DESIGN.md` §10). The slot's level is
measured on its first prefix and kept for the rest of it, so the decoder sees
the period at one level; a period the channel already delivered part of is
not delivered again (a clock stepped back), so no decode splices two
recordings. Points are off by default, and a channel without them gets
exactly the slots it got before. Design: `docs/notes/IQ_PREFIX_DESIGN.md`.

*A channel with no slot.* `rx.add_audio_channel(dial_hz)` places a channel
as `add_channel` does but cuts nothing: it keeps its continuous 12 kHz audio
for a receiver that has no slot of its own, JTTY's `jtty::rx::Stream` (#650).
`rx.take_audio_from(id, &mut buf)` moves that audio out up to the first break
in it and returns the audio index of its first sample; call it until it
returns `None`. A retune or a gap starts a new run at a later index, and a
clock re-anchoring starts one at the same index, since the UTC jumped: an
index other than the one expected next means the audio before and after are
not one recording (finish the receiver, reset it). `rx.utc_of_audio(k)` is
the UTC of index `k`. The audio is unscaled, as `take_audio`'s is (that call
now joins the runs, as before), so scale it to `i16` before `Stream::push`.
`rx.add_audio_channel_at(dial_hz, AudioRate::Hz8000)` keeps it at 8 kHz instead: its indices count at
8 kHz, `rx.utc_of_audio_at(k, AudioRate::Hz8000)` is their UTC, and `rx.audio_rate(id)` says which. It is the
`Direct` path's only: the filter bank puts out 12 kHz (`IqError::AudioRateOnBank`).

`mfsk_core::slotgrid` is that arithmetic on its own, in integers with no
`std`, allocation or atomics, so it also fits an embedded board and the C
ABI's audio stream: `SlotGrid::new(period_ns, rate_hz)` (`start_of`,
`next_start`, `follow`), `SampleClock` (`observe`, `utc_of`,
`with_max_slew_ppm`, `with_step_ns`) and `SlotCutter<T>` (feed it samples at
the grid's rate and it hands back each slot on its own boundary, following the
clock's anchor). A simulated day at +13 ppm with 3–11 ms of jitter on the
observations loses no slot (`slotgrid::tests`).

*Retune and gaps.* `retune(center_hz)` moves every channel that still fits the
new centre and **pauses** the rest, returning a `RetuneReport { paused,
resumed }`; a paused channel keeps its dial, the caller keeps its decoder and
its tables, and the channel resumes when a later retune brings it back inside
the band (`channel_state(id)`: `Active` or `Paused(IqError)`). `retune` and
`gap(lost)` both drop every open slot — audio that straddles a change of
centre or a hole in the samples is not a slot — and the sample clock
continues.

*Threading.* Slots are returned from the `push_*` call that completes them and
decoded wherever the caller likes — hundreds of milliseconds on a busy FT8
band, so a caller that cannot block hands them to a worker. Each slot is scaled
to a fixed RMS before the decoders see it; they are scale-free and the IQ's own
level is not something to inherit, and a silent or NaN slot is not returned.

*Formats.* `Cf32`, `Cs16` typed or as bytes; `Cs8` (HackRF), `Cu8` (RTL-SDR,
128 = zero) and `Cs24` as byte streams through `push_bytes`, a sample split
across calls carried over.

*Selectivity.* 120 dB outside the channel's audio −200…6200 Hz, anywhere in
the band (`iq::REJECT_DB`): every filter is a Kaiser design for it, which is
the noise floor of an ideal 16-bit ADC in 2500 Hz at 768 kS/s. Measured worst
over ~1 150 interferer positions per rate, aimed at every decimator's alias
edges as well: −124.0 dB at 192 kS/s, −121.0 at 768 k, −122.0 at 2.4 M on the
`Direct` path; −124.3…−124.4 dB on the `Pfb` path at five rates (window placed
across a whole sub-band, ~1 000 positions each). `tests/iq_front_end.rs` and
`iq::pfb`'s unit tests assert it.

*Two channelizers, one choice.* `IqReceiver::new` uses `Channelizer::Direct`:
one `IqToAudio` per channel, each mixing and decimating from the input rate,
so cost is linear in channels. `IqReceiver::with_channelizer(stream,
Channelizer::Pfb)` shares one polyphase filter bank (`iq::PfbChannelizer`)
among all channels instead: 2x oversampled, sub-bands ~24 kHz apart, each
channel's back end an `IqToAudio` on the sub-band nearest its window. Both give
the decoders the same audio at the same selectivity: every IQ decode test runs
through each and gets the WAV path's set. Measured, one thread, release, `Cf32`
in, % of a core:

| channels | 768 kS/s Direct | 768 kS/s Pfb | 2.4 MS/s Direct | 2.4 MS/s Pfb |
|---:|---:|---:|---:|---:|
| 1 | 0.92 | 2.66 | 2.38 | 9.08 |
| 4 | 3.68 | 3.34 | 9.51 | 9.78 |
| 8 | 7.40 | 4.32 | 19.13 | 10.77 |
| 32 | 29.89 | 10.22 | 76.51 | 16.64 |
| 128 | — | 34.94 | — | 41.15 |

Break-even is about four channels at either rate. An amateur band's handful
of modes fits `Direct`; a skimmer across a band wants `Pfb`. The bank needs a
rate of 40 kS/s or more (`UnsupportedRate` otherwise). Its design, and why it
is a polyphase bank rather than an FFT with a mask (which leaked −71 dB between
bins), is `docs/notes/IQ_CHANNELIZER.md`.

*Evidence.* `tests/iq_front_end.rs` and `tests/iq_receiver.rs` place real
recordings as double-sideband IQ (so a leaking lower sideband would show as
phantoms) at 48 k, 192 k, 250 k, 768 k and 2.4 MS/s, I/Q swapped and off DC, and
require the WAV path's own decode set: 16/16 and 14/14 FT8, 11/11 FT4, with no
phantoms, frequency within 2 Hz and DT within 0.05 s. `tests/iq_receiver_modes.rs`
does the same for WSPR (9/9), JT9 (5/5), JT65 and Q65-120D / -300A. The C ABI is
[`mfsk_iq_*`](BINDINGS.md#282-wideband-iq--a-receiver-handle-for-an-sdr-stream).

### 2.8 Non-standard, compound and suffixed callsigns

A 77-bit message holds at most one full non-standard callsign; the others travel as hashes. This crate unpacks every such message
exactly as WSJT-X v3.2.0-rc1 does. Issue #568 checked that on the 168 messages that WS (the former WSJT-X Improved) composes for QSOs with
non-standard, compound and suffixed calls, in two table states (`tests/ws_77bit_extension.rs`). What a caller should expect from this traffic:

- **`<...>` means "a hash this decoder has not learnt", not an error.** A bystander shows it for the hashed field of a message, and a decoder shows
  it before it has seen the call in full (a type 4 message, or a CQ). A row never carries a guess: `RowDetail::hash_resolved` is set when the text
  needed the table. Keep one `Decoder` per mode for the whole session, so a call heard in one period resolves in the next.
- **The call in a report may be the base call.** Some programs send `DG2YCB` in the report and R-report of a QSO with `DG2YCB/QRP`; the first
  message and the RR73/73 carry the full call. Nothing in a message says the two are one station. Match a partner by its base call, as WSJT-X
  does, and take the call you log from a message that carried it in full.
- **Type 4 has no report and no grid.** A message with a plain non-standard call can be `<HIS> MY`, `... RRR`, `... RR73` or `... 73`.
  WSJT-X sends a report when the two calls fit a standard message: two standard calls (`W1XYZ/P DG2YCB -05` is type 2), or a standard call without a
  suffix and the other call as a 22-bit hash (`W9XYZ <PJ4/K1ABC> -11`, type 1). It cannot when one call is plain non-standard, or when a hash is combined
  with a `/R` or `/P` call (`W1XYZ/P <DG2YCB/MM> -05`): only type 4 holds those, type 4 has no report, and rc1 refuses to pack them. The format can carry such
  a report as type 1 with both calls hashed (`<W250USA> <DG123YCB> -05`; rc1 packs and unpacks it) once both calls are known. WS composes such messages; WSJT-X does not.
- **A hash resolves to whatever stored call has that hash.** A 12-bit hash (type 4) has 4,096 values, so a decoder that holds 500 distinct calls
  resolves about 11% of the unknown 12-bit hashes it meets to some stored call; a 22-bit hash with 1,000 stored calls, about 0.024% (arithmetic from
  the table sizes, not a measurement). Treat a resolved `<CALL>` as evidence; to log a contact, wait for the call in full.
- **`/P` and `/R` are part of the hashed call.** A call is hashed and learnt with its suffix, as in WSJT-X: `learn_callsign("W1XYZ/P")`, not `"W1XYZ"`.
- **QSO sequencing is not in this crate.** WSJT-X's own handling of such messages (for instance, a message with no third word counting as a
  report of 0) is application logic and is not ported.

Details, tables and the evidence: [`docs/notes/WS_77BIT_EXTENSION.md`](../notes/WS_77BIT_EXTENSION.md).

## 3. Protocols

### 3.1 Generic vs bespoke, per protocol

The map to read first. Each cell says whether that layer is **shared**
(reused verbatim from the generic core) or **own** (code in the
protocol's own module).

| Protocol | FEC codec | Message codec | Sync mode | Decode entry point |
|----------|-----------|---------------|-----------|--------------------|
| **FT8**  | shared `Ldpc174_91` | shared `Wsjt77Message` (77-bit) | `Block` — 3×Costas-7 | `Decoder<Ft8>`, dispatching to FT8's own `ft8::decode_block` engine [^ft8] |
| **FT4**  | shared `Ldpc174_91` | shared `Wsjt77Message` (77-bit) | `Block` — 4×Costas-4 | `Decoder<Ft4>` over the generic `engine::pipeline` |
| **FST4** | shared `Ldpc240_101` | shared `Wsjt77Message` (77-bit) | `Block` — 5×Costas-8 | `Decoder<P>` over the generic `engine::pipeline` |
| **WSPR** | own `ConvFano` (conv r=½ K=32 + Fano) | own `Wspr50Message` (50-bit) | own `Interleaved` [^wspr] | `Decoder<Wspr>` over the bespoke `wspr::decode` |
| **JT9**  | own `ConvFano232` (conv, 206-bit framing) | shared `Jt72Codec` (72-bit) | `Block` (length-1 slots) | `Decoder<Jt9>` over the bespoke `jt9` entry |
| **JT65** | own `Rs63_12` (RS GF(2⁶), erasure-aware) | shared `Jt72Codec` (72-bit) | `Block` (length-1 slots) | `Decoder<Jt65>` over the bespoke `jt65` entry |
| **Q65**  | own `Q65Fec` + QRA codec over GF(64) [^q65] | own `Q65Message` (77-bit) | `Block` | `Decoder<P>` over the bespoke `q65::rx` |
| **uvpacket** | shared `Ldpc240_101` (punctured) | own `UvPacketRawMessage` (byte-pipe) | `Block` — Costas-4 [^uv] | bespoke `uvpacket::rx` |
| **MSK144** | shared `Ldpc128_90` + CRC-13 | shared `msg::wsjt77` (77-bit) | **none — opts out of `Protocol`** [^msk] | bespoke `msk144::decode::decode_slot` |
| **JTTY** | own tail-biting conv r=½ K=10 (`jtty::tbcc`, list-WAVA in `jtty::trellis`) + CRC-12 | own 32-bit `jtty::source` grammar (`Atom`), several frames a message | **none — opts out of `Protocol`** [^jtty]; 13-tone sync at the head of every frame | bespoke `jtty::rx::{Receiver, Stream}` |

What the table makes visible:

- **FT8 / FT4 / FST4** are the cheap additions — LDPC + 77-bit message
  + block-Costas sync, so almost everything is shared.
- **WSPR** swaps all three of *FEC family*, *message width* and *sync
  mode* independently — the proof that those axes are orthogonal.
- **Q65** adds a third FEC family (non-binary QRA over GF(64)), ten
  sub-modes from one macro, and a family of decoder strategies
  (§3.4), all inside the same `Protocol` super-trait.
- **uvpacket** is a non-WSJT applied example: it reuses only the FEC
  mother code and bypasses the generic TX/RX pipeline. Full account in
  [`UVPACKET.md`](UVPACKET.md).
- **MSK144** opts out of the trait surface entirely, yet still reuses
  the FEC and message layers.
- **JTTY** opts out too, and shares nothing above the DSP: its FEC,
  message grammar and receiver are its own (`jtty::*`), and it is the one
  mode whose receiver is incremental — [§2.5](#25-extras-and-the-protocols-outside-decoder).

> This table is the source of truth that
> `mfsk-core/tests/common_selftest.rs`'s code-sharing ratchet, the
> `README.md` sharing paragraph and `lib.rs`'s own docs all trace back
> to. Change it and those change with it.

[^ft8]: FT8 is driven by the same `Decoder<P>` as FT4/FST4, but
    internally routes through its own hand-tuned `ft8::decode_block`
    engine (host + embedded shared) rather than `engine::pipeline`;
    see [§6](#6-engine-primitives).

[^wspr]: `SyncMode::Interleaved` — the lower bit of every channel
    symbol carries one bit of a fixed 162-bit sync vector, so sync is
    not a block of Costas arrays. WSPR is the only user of this variant.

[^q65]: `Q65Fec::decode_soft` returns `None` **by design** — the real
    decode runs over GF(64) probability vectors via the QRA codec
    (`fec::qra` + `fec::qra15_65_64`), not bit-LLRs. `NTONES = 65` with
    `BITS_PER_SYMBOL = 6` (tone 0 is a reserved sync tone) is the case
    that loosened the `GRAY_MAP` length contract to
    `[2^BITS_PER_SYMBOL, NTONES]`.
    The fast-fading metric has two forms: `fec::qra::intrinsics_fast_fading` over the whole wide-energy spectrogram
    (`63 x (64 x bins per tone + 2 x 128)` floats: 80 KB for sub-mode A, 322 KB for E; 48 / 290 KB before v3.3.0-beta13's 128-bin guard), and `fec::qra::FastFadingStream`,
    fed **one symbol row at a time** (`push_row`, then `finish`): it keeps only the `63 x 64` metric (16 128 B whatever
    the sub-mode) and needs no mean energy in advance. Same probabilities to float rounding (a tolerance test over every
    sub-mode, both models and spreads across the table), same `FastFadingState` to the bit; the SNR estimate
    (`esnodb_fast_fading`) still wants the wide energies once more after the decode. Under the stream is `fec::qra::FadingRow`, the
    stateless block for a decoder with its own layout (several spreads from one row, the metrics of several candidates interleaved,
    a store to spill them to): `metric(row, out)` is a row's logits before the division by the noise variance, `noise_var(mean_energy)`,
    `probabilities(metric, noise_var, out)` and `state(noise_var)` finish them once the mean is known; `weights()` and `es_no_metric()` give the window
    for a decoder that keeps its own tuned loop.

[^uv]: uvpacket bypasses the generic pipeline, so several of its
    `ModulationParams` constants are decorative — present only to
    satisfy the trait and the invariant test.

[^msk]: MSK144 (issue #25) is continuous-phase binary MSK sent as
    offset-QPSK, and repeats an 864-sample frame through the whole T/R
    period rather than sitting at a known offset in a fixed slot — so
    neither `ModulationParams`/`FrameLayout` nor `engine::pipeline`
    fit, and no ZST implements `Protocol` for it. Its own
    `msk144::decode::decode_slot` driver scans for pings via
    `msk144::spd`/`msk144::sync`. It still reuses the 77-bit
    `msg::wsjt77` codec and the generic LDPC BP/OSD engine
    (`fec::ldpc_128_90`). Golden-WAV recall vs WSJT-X
    `samples/MSK144/*.wav` is 3/3 (`tests/msk144_wsjtx_samples.rs`).

[^jtty]: JTTY (WSJT-X 3.2.0-rc1, #477) is 4-GFSK at 31.25 baud (`NSPS`
    384, GFSK BT 2, modulation index 1, so tone spacing = baud) in
    self-contained 1.888 s frames — 13 sync + 46 data tones — that may
    start at any moment. There is no T/R slot, so `ModulationParams` /
    `FrameLayout` have nothing to say and no ZST implements `Protocol`
    for it; it is not in `PROTOCOLS` (only `mfsk-ffi` gives it a mode
    number, `MFSK_MODE_JTTY`). `jtty::rx::Receiver` decodes a window and
    `Stream` a live feed, both port `jtty_mdecode` (signal subtraction,
    retro re-sweep, message assembly included), and `jtty::pack` /
    `jtty::tx` send text. Recall against upstream's `rjtty`: identical in
    all 18 cells of an AWGN/fading sweep; tier C 50 % crossing −16.20 dB
    (AWGN) and −15.25 dB (moderate fading), 0 unexpected decodes in 360
    files (`tests/jtty_sweep.rs`).

### 3.2 Geometry

30 wired ZSTs: 26 WSJT-family protocols and sub-modes plus 4
`uvpacket` sub-modes. MSK144 and JTTY are listed last for reference but
are **not** among them — neither implements `Protocol`, so they appear in
neither the registry nor `tests/protocol_invariants.rs`.

| Protocol   | Slot   | Tones | Symbols | Tone Δf    | FEC              | Msg   | Sync       | Notes |
|------------|--------|-------|---------|------------|------------------|-------|------------|--------|
| FT8        | 15 s   | 8     | 79      | 6.25 Hz    | LDPC(174, 91)    | 77 b  | 3×Costas-7 | |
| FT4        | 7.5 s  | 4     | 103     | 20.833 Hz  | LDPC(174, 91)    | 77 b  | 4×Costas-4 | |
| FST4-15    | 15 s   | 4     | 160     | 16.667 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | fastest FST4, ≈−20.7 dB threshold |
| FST4-30    | 30 s   | 4     | 160     | 7.143 Hz   | LDPC(240, 101)   | 77 b  | 5×Costas-8 | ≈−24.2 dB |
| FST4-60A   | 60 s   | 4     | 160     | 3.0864 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | dominant terrestrial sub-mode, ≈−28.1 dB |
| FST4-120   | 120 s  | 4     | 160     | 1.4634 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | ≈−31.3 dB |
| FST4-300   | 300 s  | 4     | 160     | 0.5580 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | ≈−35.3 dB |
| FST4-900   | 900 s  | 4     | 160     | 0.1803 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | slot transform 10 782 720 points |
| FST4-1800  | 1800 s | 4     | 160     | 0.0893 Hz  | LDPC(240, 101)   | 77 b  | 5×Costas-8 | slot transform 21 591 360 points, the largest of any mode |
| FST4W-120  | 120 s  | 4     | 160     | 1.4634 Hz  | LDPC(240, 74)    | 50 b  | 5×Costas-8 | WSPR-style beacon on FST4's modulation |
| FST4W-300  | 300 s  | 4     | 160     | 0.5580 Hz  | LDPC(240, 74)    | 50 b  | 5×Costas-8 | (same) |
| FST4W-900  | 900 s  | 4     | 160     | 0.1803 Hz  | LDPC(240, 74)    | 50 b  | 5×Costas-8 | (same) |
| FST4W-1800 | 1800 s | 4     | 160     | 0.0893 Hz  | LDPC(240, 74)    | 50 b  | 5×Costas-8 | (same) |
| WSPR       | 120 s  | 4     | 162     | 1.465 Hz   | conv r=½ K=32 + Fano | 50 b | per-symbol LSB (npr3) | |
| JT9        | 60 s   | 9     | 85      | 1.736 Hz   | conv r=½ K=32 + Fano | 72 b  | 16 distributed | |
| JT65       | 60 s   | 65    | 126     | 2.69 Hz    | RS(63, 12) GF(2⁶)     | 72 b  | 63 distributed | |
| Q65-15A    | 15 s   | 65    | 85      | 6.667 Hz   | QRA(15, 65) GF(2⁶) + CRC-12 | 77 b | 22 distributed | |
| Q65-30A    | 30 s   | 65    | 85      | 3.333 Hz   | (same QRA codec) | 77 b  | (same)     | |
| Q65-60A    | 60 s   | 65    | 85      | 1.667 Hz   | (same QRA codec) | 77 b  | (same)     | 6 m EME |
| Q65-60B    | 60 s   | 65    | 85      | 3.333 Hz   | (same QRA codec) | 77 b  | (same)     | 70 cm / 23 cm EME |
| Q65-60C    | 60 s   | 65    | 85      | 6.667 Hz   | (same QRA codec) | 77 b  | (same)     | ~3 GHz EME |
| Q65-60D    | 60 s   | 65    | 85      | 13.33 Hz   | (same QRA codec) | 77 b  | (same)     | 5.7 / 10 GHz EME |
| Q65-60E    | 60 s   | 65    | 85      | 26.67 Hz   | (same QRA codec) | 77 b  | (same)     | 24 GHz+, extreme spread |
| Q65-120D   | 120 s  | 65    | 85      | 6.0 Hz     | (same QRA codec) | 77 b  | (same)     | 10 GHz rain/troposcatter |
| Q65-120E   | 120 s  | 65    | 85      | 12.0 Hz    | (same QRA codec) | 77 b  | (same)     | 6 m ionoscatter |
| Q65-300A   | 300 s  | 65    | 85      | 0.289 Hz   | (same QRA codec) | 77 b  | (same)     | optical scatter, deepest AWGN |
| MSK144     | T/R period | 2 (MSK) | 144 | — | LDPC(128, 90) + CRC-13 | 77 b | burst scan | not a `Protocol` impl |
| JTTY       | none (any start) | 4 | 59 (13 sync + 46 data) | 31.25 Hz | tail-biting conv r=½ K=10 + CRC-12 | 32 b source + 2 flag b | 13-tone head sync | 1.888 s frame, NSPS 384 (31.25 baud); not a `Protocol` impl |

### 3.3 Per-protocol notes

- **FT8 / FT4 — what WSJT-X 3.x changed, and what this crate follows.**
  Read at the `v2.7.0` and `v3.0.0` tags (3.2.0-rc1 carries the same
  values). FT8 has the SNR floor and the `xsnr2` bail-out at **−25 dB**
  (`FT8_SNR_FLOOR_DB`, was −24), `Ft8::AP_MAG_SCALE` **1.1** (was 1.01),
  `mlag` **13**, three passes with passes 2 and 3 on the squared `|cs|²`
  metric, a fifth LLR variant `llre`, the nsync floor (`> 6`, `> 7` in
  the squared-metric passes, `> 8` at `Depth::Fast` and `Depth::Normal`, as `ndepth <= 2` does), and drops
  `/R` and `TU; ` messages outside a contest (#438, #439; §2.6). FT4's
  published defaults are `sync_min` 1.18, `max_cand` 200 (#440;
  `ft4_decode.f90` moved from 1.2 / 100). The message packer follows
  `pack77`: `RR73` after a non-CQ call goes out as the acknowledgment
  `MAXGRID4 + 3` (field 32403, v3.3.0-beta3 onward; `CQ ... RR73` stays the
  grid 32373, and `R RR73` is `ir = 1` with the grid; `Pack77Options::grid_rr73` / `EncodeOptions::grid_rr73`
  pack the grid 32373 there as WSJT-X up to 3.2 does, off by default, #781), reports −35..−31 dB wrap by 101 as upstream does, and
  `/P` / `/R` calls pack (Type 2 when either carries `/P`) (#464).
  **OSD runs the way `decode174_91` runs it (#456).** For FT4 (and FT8's
  AP rung) that is BP, then OSD on the BP sum after 1 and after 2
  iterations, a test pattern that flips a locked bit skipped, the CRC
  checked once on the winner (`osd174_91` on
  `bp_llr_zsum_ap_with_scratch`; since #417 it is `osd174_91.f90` line for line,
  basis choice included, and agrees with it on every recorded input). Before, the raw LLR was searched with
  the CRC on every candidate: on iid Gaussian LLRs **22.6 %** of
  `osd_depth` 2 calls passed the CRC against `decode174_91`'s 5.8e-5
  (9.7e-5 after). Within 50 Hz of `rx_freq_hz` FT4 also takes a third
  OSD snapshot (`FecOpts::osd_snapshots`, `maxosd = 3`): 41 gained, none
  lost on 20 800 sweep files. The post-OSD `osd_max_errors` gate is gone
  ([§6](#6-engine-primitives)).
- **FST4W** (`fst4w`, #649) — `Fst4w120` / `Fst4w300` / `Fst4w900` /
  `Fst4w1800`, WSJT-X's WSPR-style beacon on FST4's modulation. WSJT-X has no
  separate decoder for it: `fst4_decode.f90` runs with `iwspr=1`. Same 4-GFSK,
  160 symbols, Gray map and sync blocks, and the same front end (whole-slot
  FFT, `get_candidates_fst4` over `nfqso ± ntol`, `fst4_sync_search`, the four
  bit-metric variants); different **FEC** (LDPC(240, 74), 50 payload bits + a
  CRC-24 over 74, no scrambler: `fec::ldpc240_74`, with its own BP loop and
  `fastosd240_74` ported line for line and checked against upstream's
  `decode240_74_owned` on 1 208 recorded inputs, exact), **message** (pack77 type
  0.6, `i3=0, n3=6`: `CALL GRID4 DBM`, `PFX/CALL DBM`, `CALL/SFX DBM`,
  `<CALL> GRID6`; `msg::wsjt77::pack77_wspr`, exact against `genfst4` on 1 201
  messages) and **ladder** (`fst4w::decode`): per LLR variant Keff 66
  (`maxosd=2, norder=3`), then at `Depth::Deep` Keff 50 (`maxosd=1, norder=4`),
  which has no CRC and so is accepted only if a **non-blank entry of the
  known-call list is in the message** (beta1's fix; rc1 matched blank entries
  too). A Keff-66 decode of a type-1 message adds its `CALL GRID` to that list
  (100 entries, oldest shifted out). The list is state between candidates, so
  FST4W walks them one at a time, where FST4 decodes them in parallel; keep it
  between runs with `Decoder::wcalls()` / `set_wcalls()`, as WSJT-X keeps
  `fst4w_calls.txt`. No a-priori decoding. Rows are de-duplicated on
  `(text, hash22)`: two stations whose calls are unresolved both read
  `<...> PM95AA`, and `Decoded::hash22` is what tells them apart.
  `DecodeParams::rx_freq_hz` / `tol_hz` are the window (`nfqso`, `ntol`); the
  registry publishes 1500 ± 100 Hz. `Depth` is `ndepth`: Deep adds Keff 50,
  Normal keeps the `i0 ± 1` retry, Fast has neither. Evidence:
  `tests/fst4w_decode.rs` — seven synthesised rows match `jt9 -W` (recall 7/7,
  `max_extra` 0), and WSJT-X's own `201230_0300.wav` (FST4W-1800, 43 MB, not
  vendored; `$WSJTX_SAMPLES_DIR`) gives `DL0HOT JO60 30` at 1433 Hz, dt 0.28
  (`jt9` 0.3), SNR −43.9 (−44), in 3.0 s. Deliberate differences from
  upstream, listed in `fst4w/decode.rs`: the FST4 pipeline's one-stricter
  `nsync` gate (not yet measured for FST4W), hashes learned only from accepted
  messages, which duplicate candidate survives; and `pack_text` strips leading
  blanks properly where `genfst4.f90:40-43` eats characters after the second.
  Not on embedded: a 1800 s slot needs a 21.6 M-point FFT.
- **FST4** — LDPC(240, 101) + 24-bit CRC (`fec::ldpc240_101`); the
  BP/OSD code is the same across LDPC sizes, so the new material is
  just the parity-check/generator tables and code dimensions. The seven
  wired sub-modes (15, 30, 60A, 120, 300, 900, 1800 s) differ only in
  `NSPS` / `SYMBOL_DT` / `TONE_SPACING_HZ` — plus `TX_START_OFFSET_S` for
  FST4-15 alone (0.5 s rather than 1.0 s into the slot) — and are emitted by
  the `fst4_submode!` macro. FST4-900 and FST4-1800 take upstream's
  `nfft1` (`6480·1664` and `6426·3360`), a symbol short of the slot, which
  upstream drops as well. They have no sweep corpus (tens of GB): the
  evidence is `tests/fst4_long_period.rs`, cases synthesised in the test and
  `jt9 -7 -p T` run over the same samples, three rows kept (all three decode,
  no extra; #649). The **OSD searches the (240, 91) subcode**, as
  `fst4_decode.f90:478` (`decode240_101(llr, Keff=91, …)`) does: only the
  message and the first 14 CRC bits are free, the last 10 CRC bits are
  cascaded into the code (`ldpc240_101::FST4_KEFF = 91`, `osd::PartialCrc`).
  On upstream's own `decode240_101`, 4000 BPSK/AWGN draws a point, that
  recovers 3432 / 2071 / 593 at amplitude 1.0 / 0.9 / 0.8 against 2903 /
  1231 / 211 with all 101 bits free, about 0.5 dB. The CRC-24 is checked
  once, on the OSD winner (`osd240_101.f90:285`); with 14 detecting bits the
  wrong-codeword rate per call is FT8's 2⁻¹⁴, so
  `FrameDecodable::REQUIRES_UNPACK` (true for FST4) refuses a decode whose
  77 bits do not unpack, as `fst4_decode.f90:570` does. Tier C against
  `jt9 -7 -d3`, 20 groups: crossing −0.07 dB (this crate minus `jt9`, was
  +0.18), unexpected decodes 27 (was 99; `jt9` 7) (#456).
  The `noise_blanker` extra is WSJT-X's **NB** ([§2.5](#25-extras-and-the-protocols-outside-decoder)): on 50
  FST4-15 slots with 20 full-scale clicks a second, 0 decodes without it, 29
  here and 27 for `jt9` at NB 2 % (#469).
- **WSPR** — `ConvFano` ported from WSJT-X `lib/wsprd/fano.c`;
  `Wspr50Message` covers Types 1 / 2 / 3. The module adds a
  quarter-symbol spectrogram to keep the 120-s-slot coarse search
  within a reasonable time budget.
- **JT9 / JT65** — JT9's `ConvFano232` differs from WSPR's `ConvFano`
  only in its 206-bit codeword framing; both feed the 72-bit
  `Jt72Codec`. JT65's `Rs63_12` does erasure-aware decoding via Karn's
  Berlekamp-Massey.
- **Q65** — QRA over GF(64) (`fec::qra::QraCode` + the code instance
  `fec::qra15_65_64::QRA15_65_64_IRR_E23`); the application layer adds
  a CRC-12 over 13 information symbols and punctures the two CRC
  symbols out of the 65-symbol codeword, leaving 63 channel symbols
  transmitted. Ten sub-modes differ only in `NSPS` and tone spacing
  (×1…×16); all the decoder strategies share the one QRA codec. The
  decoder metric uses the punctured code rate 13/63 as `q65_init` does
  (it was 15/65, 12 % high), and every list decode requires
  `plog > PLOG_MIN` (−242) and a non-zero message, as `q65_dec1` does.
- **JTTY** — see the footnote in [§3.1](#31-generic-vs-bespoke-per-protocol)
  and [§2.5](#25-extras-and-the-protocols-outside-decoder). Its constants
  live in `jtty` (`NSPS`, `SYNC_SYMBOLS`, `FRAME_SYMBOLS`, `MAX_FRAMES` =
  16), not in trait constants. It has its own 1-based GFSK pulse in
  `jtty::tx`, not `engine::dsp::gfsk`: that pulse sat one sample early
  until #482, which JTTY's waveform check (4.9e-2 against upstream) exposed.

### 3.4 Decoder strategies

Every protocol runs the same underlying flow; the *strategy* wrapped
around it varies, and `Depth` ([§2.2](#22-decodeparams-and-depth)) picks it
as `ndepth` does. Most are a single pass. Only Q65 exposes several
parallel receiver chains for one FEC frame, MSK144 replaces the
slot model with a burst scan, and JTTY with an incremental receiver.

| Protocol | Strategy by `Depth` | Optional (extras and params) |
|----------|---------------------|------------------------------|
| **FT8**  | `Fast` 2 flat SIC rounds, no OSD; `Normal` / `Deep` `SicEarly` | `Tuning::strategy` (`SinglePass`, `SicRounds(n)`, `SicEarly`); AP iaptype loop (1–12, and 13 with `grid_rr73`) from the QSO context or `ap_hint`; the **a7 / a8 list decoders** (pass ids 30 / 31, run at the end of every FT8 strategy; a7 via the `a7` extra and `SlotInput::period`, a8 via MyCall, HisCall and HisGrid plus `rx_freq_hz`); `sniper` |
| **FT4**  | `Fast` single pass, no OSD, no AP; `Normal` `SicRounds(3)`; `Deep` `SicRounds(3)` with OSD | `Tuning::strategy` (`SinglePass`, `SicRounds(n)`); full-slot coherent sync (`sync2d`) |
| **FST4** | single-pass BP + OSD at every depth; the `i0 ± 1` timing retry from `Normal` | full-slot two-stage coherent sync search; `noise_blanker` (fixed % or sweep) |
| **WSPR** | wsprd's `-qB` / `-C 500 -o 4` / `+ -d` passes over the quarter-symbol spectrogram scan | `max_cycles_per_bit` |
| **JT9**  | `jt9`'s candidate stage: `sync9`'s 0.732 Hz bins walked upwards, `ccflim` and the Fano limit by depth; the Rx-frequency pass first at `rx_freq_hz` | — |
| **JT65** | 2 / 2 / 4 passes with subtraction; stochastic Chase decoder with the depth's `nvec` trials | `chase` (RS erasure decode is `Jt65Strategy::Erasures` in `jt65::decode_candidate`) |
| **Q65**  | `(Δf,Δt,b90)` grid + Lorentzian fading BP (scan), grid effort by depth | AP-hint, explicit fast-fading, AP-list, averaging; **q3** list decode; Max Drift; Pileup; EME delay ([§2.5](#25-extras-and-the-protocols-outside-decoder)) |
| **MSK144** | burst scan over the whole T/R period | — |
| **JTTY** | streaming: sync surface, candidates, four-rung list-WAVA ladder, gate; decoded frames subtracted, retro re-sweep, frames assembled into messages | `Params::subtract` off (single-signal receiver) |

**A-priori decoding is a general option, not a sniper feature.** AP is
the last rung of the per-candidate ladder — `process_candidate_basic`'s
for FT4 and every FST4 sub-mode, FT8's own for FT8 — and
`msg::pipeline_ap` is hypothesis generation with no engine of its own. It used to be coupled to the sniper by accident
and that cost most of the decodes — why it is a general option is
[`DESIGN_RATIONALE.md` §6](../notes/DESIGN_RATIONALE.md#6-wide-band-is-the-main-path), the measurement
[`CHANGELOG-0.11.md`](../historical/CHANGELOG-0.11.md).

**Q65's strategies** — which one runs for which block, the q3 list decode,
averaging, Pileup, Max Drift, the time window and EME delay, and the history
and callers helpers — are in [§2.5](#25-extras-and-the-protocols-outside-decoder).

---

## 4. Module and crate map

The public surface is wide on purpose: the crate serves applications (receive, decode, transmit) and protocol
builders (a new mode on the existing traits, codecs and DSP), so nothing is hidden or moved to separate the two. Three
tiers say where to look; the tree below marks each module with its tier.

| tier | for | modules |
|---|---|---|
| **A: application** | receive, decode, transmit | `prelude`, `decoder`, `encoder`, `iq`, `slotgrid`, `registry`, `msg` (codecs, `Decoded`, `ApHint`, `CallsignHashTable`), the protocol ZSTs at the crate root; MSK144 and JTTY through their own modules (`msk144::decode::Stream`, `jtty::rx`, `jtty::pack`, `jtty::tx`) |
| **P: protocol building** | a new mode | the root traits (`ModulationParams`, `FrameLayout`, `Protocol`, `FecCodec`, `MessageCodec`, `SyncFrontEnd`), `decoder::Decodable`, `engine::tx` (`FskWaveform`, `message_to_tones`, `synthesize*`), `fec::*` |
| **B: building blocks** | replace a stage, embedded | `engine::{dsp, sync, sync2d, llr, equalize, spectrogram, search, …}`, protocol internals (`ft8::decode_block`, `*::search`, `*::ddc`, `*::rx`) |

`engine::pipeline` is `pub(crate)`, and no path outside `mfsk_core::__internal` depends on a feature. The result, depth and budget types it produces (`DecodeResult`, `DecodeStrictness`, `DecodeDepth`, `LlrEffort`, `FftCache`, `BudgetCheck`, `BudgetReport`) live in `engine::frame` (#693). An item reachable by more than one path stays where the implementation put
it: a protocol module re-exports the shared parts it is built from, and a parent module flattens its children.

```text
mfsk_core
├── prelude.rs        [A] `use mfsk_core::prelude::*;` — Decoder · AnyDecoder · DecodeParams · SlotInput · Row · encode · Encoded ·
│                     TxAudio · IqReceiver · Mode · Decoded · ApHint … (the protocol ZSTs stay at the root)
├── encoder.rs        [A] encode / encode_with → Encoded (mode(), tones(), text(), hashed_calls()), synthesize; one call over Mode, no FFT needed
├── engine/           [P, B] Protocol traits, DSP, sync, LLR, equaliser, pipeline
│   ├── protocol.rs     [P] ModulationParams / FrameLayout / Protocol / FecCodec / MessageCodec
│   ├── dsp/            resample · downsample · gfsk · cpfsk · envelope · subtract ·
│   │                   msk · analytic · ddc · fir_decimate · polyphase · dotprod ·
│   │                   symbol_fft · blanker · fixed-point FFT kernels
│   ├── fft.rs          FftPlanner trait + the extern factory (see EMBEDDED.md); `with_planner`, a per-thread planner
│   ├── scalar.rs       Q-format fixed-point scalar types
│   ├── sync.rs         coarse_sync / refine_candidate
│   ├── sync2d.rs       FT4 / FST4 full-slot coherent sync searches
│   ├── search.rs       SearchParams / SyncCandidate / SearchWindow — the coarse
│   │                   search shared by WSPR, JT9, JT65, Q65 (#394)
│   ├── gray.rs         gray / inv_gray, width-parameterised (`igray.c`) — JT65, JT9
│   ├── ft4_coarse.rs   FT4 coarse candidate generation
│   ├── baseline.rs     spectral baseline fit (FT4 / FST4 normalisation)
│   ├── llr.rs          symbol_spectra / compute_llr / sync_quality
│   ├── equalize.rs     equalize_local (Wiener per-tone)
│   ├── spectrogram.rs  Spectrogram build/score kernel — JT9, JT65, Q65
│   │                   (WSPR keeps its own: fixed-point FFT backend +
│   │                   baseline-fit normalisation, a real difference)
│   ├── interleave.rs   bit-reversal interleave_bitrev/deinterleave_bitrev
│   │                   — WSPR, JT9 (JT65's is a 7×9 matrix transpose,
│   │                   a different algorithm, and stays in jt65/)
│   ├── tx.rs           [P] message_to_tones / info_to_tones, FskWaveform, and
│   │                   synthesize / synthesize_into / synthesize_i16 / synth_len
│   ├── frame.rs        [A] DecodeResult / DecodeStrictness / DecodeDepth / LlrEffort / FftCache / BudgetCheck / BudgetReport
│   └── pipeline.rs     decode_frame / decode_frame_subtract / process_candidate_basic
│                       (pub(crate) internals — call via
│                       decoder::Decoder)
├── decoder/          [A] the public decode API — §2
│   ├── mod.rs          Decoder<P> / Decodable / SlotInput / Audio / Row / RowDetail / SlotResult
│   ├── params.rs       DecodeParams / Depth / Station / QsoContext / ApMode / Contest / SearchTuning
│   ├── frame.rs        FT8 / FT4 / FST4: Ft8Extras · Ft4Extras · Fst4Extras, Tuning, strategies, QSO-context AP
│   ├── slow.rs         WSPR / JT9 / JT65: their extras and state
│   ├── q65.rs          Q65Extras / Q65State (averaging)
│   └── any.rs          AnyDecoder / AnyExtras / Unsupported
├── slotgrid.rs       [A] SlotGrid · SampleClock · ClockChange · SlotCutter — UTC slot arithmetic, integers only, no_std
├── fec/              [P] FecCodec implementations
│   ├── ldpc/           LDPC(174, 91)  — FT8, FT4 (bp.rs / osd.rs / params.rs / tables.rs)
│   ├── ldpc240_101/    LDPC(240, 101) — FST4, uvpacket (punctured)
│   ├── ldpc_128_90/    LDPC(128, 90)  — MSK144
│   ├── conv/           ConvFano r=½ K=32 — WSPR; ConvFano232 — JT9 (fano.rs)
│   ├── rs/             RS(63, 12) GF(2⁶) — JT65
│   ├── qra/            Q-ary RA codec family — Q65
│   │   ├── code.rs       Generic QRA encoder + non-binary BP decoder
│   │   ├── q65.rs        Q65 wrapper (CRC-12 + puncturing) + list-decoding
│   │   ├── fast_fading.rs Doppler-spread-aware intrinsic metric
│   │   ├── fading_tables.rs Gaussian / Lorentzian calibration tables
│   │   ├── npfwht.rs      Non-binary Walsh-Hadamard transform helpers
│   │   └── pdmath.rs      Probability-domain BP math helpers
│   └── qra15_65_64/    the QRA15_65_64_IRR_E23 code instance
├── msg/              [A] Message codecs and the public output row
│   ├── decode_request.rs the frame family's request builders — crate-private (`internal-testing` re-exports them from `__internal`); `decoder` drives them
│   ├── decoded.rs      Decoded — the cross-mode output row
│   ├── wsjt77.rs       77-bit WSJT message — FT8, FT4, FST4, Q65, MSK144; `pack77_message` (WSJT-X's whole-message packer)
│   ├── wspr.rs         50-bit WSPR Types 1 / 2 / 3
│   ├── jt72.rs         72-bit JT message — JT9, JT65
│   ├── callsign28.rs   shared base-37/36/10/27³ callsign pack/unpack core
│   ├── q65.rs          77-bit ↔ 13× GF(64)-symbol packing for the QRA codec
│   ├── ap.rs           ApHint — a-priori hint builder
│   ├── pipeline_ap.rs  AP hypothesis generation (77-bit-family protocols)
│   ├── packet_bytes.rs PacketBytesMessage — byte-payload example codec
│   └── hash_table.rs   Callsign hash table
├── registry.rs       [A] PROTOCOLS static + ProtocolMeta + by_id / by_name
├── iq/               [A] wideband IQ in — §2.7: IqToAudio (one channel → 12 kHz USB audio, 120 dB), IqReceiver (N channels
│                     cut into CompletedSlots on UTC, no decode; `Channelizer::Direct` or `Pfb`), PfbChannelizer (polyphase filter bank)
├── ft8/              [A: the ZST; B: the rest] FT8 ZST + decode + decode_block + wave_gen
│   ├── list_decode.rs  WSJT-X's a7 / a8 list decoders (pass ids 30 / 31)
│   └── acquire.rs      cold slot-phase acquisition from off-air audio (#356)
├── ft4/              FT4 ZST + decode
├── fst4/             FST4 family — 5 sub-mode ZSTs (15/30/60A/120/300) + decode
├── wspr/             WSPR ZST + decode + synth + spectrogram search + ddc
├── jt9/              JT9 ZST + decode
├── jt65/             JT65 ZST + decode (+ erasure-aware RS, chase)
├── q65/              Q65 family — 10 sub-mode ZSTs + decode + synth
│   ├── candidate.rs    Q65Candidate, decode_candidate (decode at a known alignment) — §2.5
│   ├── decode_request.rs wide-band and multi-period requests (crate-private); SniperRequest (deprecated) — §2.5
│   ├── search.rs       default_search_params, eme_delay_late_sec
│   ├── ap_list.rs      full-AP codeword list (`q65_set_list`)
│   ├── hist.rs         Q65History (`q65_hist`)
│   ├── contest.rs      Q65Callers, contest_codewords (`q65_hist2` / `q65_set_list2`)
│   └── q3.rs           q3 list decode (`q65_dec0` list branch; crate-private)
├── msk144/           MSK144 — no Protocol impl; own top-level driver
├── jtty/             JTTY — no Protocol impl (no slot); wire format, frame decoder, streaming receiver
│   ├── source.rs · crc.rs · tbcc.rs   32-bit grammar, CRC-12, tail-biting encoder
│   ├── pack.rs · tx.rs                text → fewest atoms → tones → audio
│   ├── trellis.rs · correlate.rs · ladder.rs · subtract.rs   list-WAVA decoder, correlators, ladder, subtraction
│   └── dsp.rs · rx.rs · assemble.rs   (FFT feature) window decoder, `Stream`, frame → message
└── uvpacket/         Applied non-WSJT example — 4 sub-mode ZSTs, own tx/rx
```

Each protocol module is gated behind a feature flag of the same name.
`engine`, `fec`, `msg`, `encoder`, `prelude` and `registry` are always available (`decoder` needs an FFT backend, and
`prelude` offers what the build has). The protocol modules are marked once, on `ft8/`: each one's ZST is tier A, the rest of it tier B. `msk144/` and `jtty/`
are tier A through the modules the table names.

### Conventions

- **Builder names.** A bare name on a plain parameter struct (`DecodeParams::band`, `SlotInput::budget`,
  `TxAudio::amplitude`, `EncodeOptions::q65_copied_last_tx`); `with_` on a type with behaviour
  (`ApHint::with_call2`, `Decoder::with_extras`, `IqReceiver::with_clock`).
- **`#[non_exhaustive]`** on the types expected to grow: `Default` or a constructor, then assign fields ([§1.3](#13-coming-from-013)).
- **Errors** are `Display` + `core::error::Error` (without `std` too); **every public type is `Debug`**, and one that holds
  sample or spectrum buffers prints their lengths.
- **Names that exist in two tiers are distinct:** `registry::Mode` (application) against `uvpacket::UvMode`,
  `decoder::Station` against `jtty::testsig::Transmission`, one `decoder::Depth` for every mode that has one.

### Workspace crates

`[workspace] members` in the root `Cargo.toml`:

| Crate | Responsibility | Published |
|-------|----------------|-----------|
| `mfsk-core` | The library. Host (rustfft) or `no_std` + alloc via a pluggable FFT backend. Everything else is a consumer. | **yes**, crates.io |
| `mfsk-ffi` | The C ABI over **all** protocols: `libmfsk.{so,a,dylib}` + the committed `mfsk.h`. See [`BINDINGS.md`](BINDINGS.md) | no |
| `mfsk-ffi-abi` | Shared `#[repr(C)]` mode / status / params / row types that `mfsk-ffi` re-emits (issue #205) | no |
| `hosttest/mfsk-app-shared` | Runs the host-testable parts of `embedded-poc/mfsk-app-shared` under a normal `cargo test` | no |

`workspace.package.version` is the single source of truth for all four.

Deliberately **outside** the workspace, because a host `cargo build`
would try to compile them with the stable toolchain and fail:
`embedded-poc/` (stand-alone Cargo projects for the M5Stack ESP32
boards, each with a path dep on `mfsk-core` — see
[`EMBEDDED.md`](EMBEDDED.md)) and `bench/wasm/` (a wasm-bindgen
harness, issue #208).

`bindings/kotlin/` and `bindings/swift/` are not Rust and so are in
neither list — see [`BINDINGS.md`](BINDINGS.md).

`mfsk-ffi-ft8`, a smaller FT8-only embedded C ABI, was **retired** in
0.11.0: an ESP-IDF consumer needs a Rust staticlib shim regardless
(pure C cannot define the `extern "Rust"` FFT-planner symbol), and
once a consumer is writing Rust, calling `mfsk-core` directly is
strictly simpler.

#### `FecCodec` is symbol-agnostic

The `FecCodec` trait surface (`engine/protocol.rs`) speaks in **bits**:
`&[u8]` info / codeword, `&[f32]` bit-LLRs, `K` and `N` counted in
bits. Two of the families are non-binary codes — Reed-Solomon over
GF(2⁶) for JT65 and QRA over GF(2⁶) for Q65 — and implement the
bit-level trait by packing / unpacking bits ↔ symbols inside their own
`encode`. Their natural symbol-level decode lives outside
`decode_soft`: `Q65Fec::decode_soft` returns `None` by design, and the
real Q65 decode runs over GF(64) probability vectors via
`fec::qra::Q65Codec`. Counting `K` / `N` in bits keeps the
cross-protocol invariant `FecCodec::N ≤ N_DATA × BITS_PER_SYMBOL`
meaningful for both binary and non-binary codes — see
[§8](#8-runtime-registry-and-trait-surface-verification).

---

## 5. The `Protocol` trait hierarchy

Read the crate bottom-up. There is a **generic core** that knows
nothing about any specific protocol, and each protocol is a thin
plug-in that selects which pieces of that core it uses.

1. **`engine/`** — protocol-agnostic DSP, sync, LLR, the equaliser and
   the decode pipeline. Every function is generic over `P: Protocol`
   and reads the protocol's constants; no per-protocol branches.
2. **`fec/`** — the FEC codec families, each an `impl FecCodec`.
3. **`msg/`** — the message codecs, each an `impl MessageCodec`, plus
   the crate-private request builders that drive the pipeline.
   **`decoder/`** sits on top: `Decoder<P>` (§2) maps WSJT-X's parameter
   block onto those builders and owns the cross-period state.
4. **A protocol** is a zero-sized type implementing three composable
   traits. It carries only constants and two associated-type choices —
   `type Fec` and `type Msg` — plus a `SYNC_MODE`. That is the entire
   act of adding a protocol.

At decode time those layers execute as one receive flow, shared by
every wired protocol:

```text
┌─────────┐  coarse_sync   ┌──────────────┐  refine_candidate  ┌──────────┐
│ samples │ ─────────────▶ │  candidates  │ ─────────────────▶ │ candidate│
│ i16/f32 │  (FFT/Costas)  │ (f, dt, snr) │   (fine sync)      │ refined  │
└─────────┘                └──────────────┘                    └────┬─────┘
                                                                    │  symbol_spectra
                                                                    ▼
                  ┌─────────────┐  compute_llr  ┌──────────────┐  equalize_local
                  │   LLR vec   │ ◀───────────  │     cs[]     │ ◀──────────┐
                  │  (4 vars)   │   (per WSJT)  │   Complex    │ (per-tone  │
                  └──────┬──────┘               │  per-symbol  │  Wiener)   │
                         │                      └──────────────┘            │
                         │  P::Fec::decode_soft  (LDPC BP / Fano / RS /     │
                         │                        QRA-symbol-level)         │
                         ▼                                                  │
                  ┌─────────────┐                                           │
                  │ info bits   │                                           │
                  └──────┬──────┘                                           │
                         │  P::Msg::unpack                                  │
                         ▼                                                  │
                  ┌─────────────┐                                           │
                  │ message txt │ ──── (subtract for next iter) ────────────┘
                  └─────────────┘
```

The traits:

<!-- Not compiled: re-declaring same-named traits here wouldn't
     actually check anything against the real definitions (unlike
     the worked examples below, which `impl` the real imported
     traits and so break if they drift). Kept in sync by hand against
     `engine/protocol.rs` when that file changes. -->

```rust,ignore
pub trait ModulationParams: Copy + Default + 'static {
    const NTONES: u32;
    const BITS_PER_SYMBOL: u32;
    const NSPS: u32;              // samples/symbol @ 12 kHz
    const SYMBOL_DT: f32 = Self::NSPS as f32 / 12_000.0;   // derived; nothing overrides it
    const TONE_SPACING_HZ: f32;   // required: tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS), times Q65's 2^(letter-1)
    const GRAY_MAP: &'static [u8];
    const GFSK_BT: f32;
    const GFSK_HMOD: f32;
    // Defaulted knobs — a protocol overrides only what its WSJT-X
    // counterpart does differently (`engine/protocol.rs`):
    const LLR_SCALE: f32 = 2.83;
    const LLR_NSYM_MAX: u32 = 3;                    // FT4 4, FST4 8
    const LLR_NSYM_MID: Option<u32> = None;         // FST4 Some(4): the nsym=4 rung
    const INFO_SCRAMBLE_RVEC: Option<&'static [u8]> = None;  // FT4, FST4: the 77-element rvec
    const SPECTRUM_WINDOW: SpectrumWindow = SpectrumWindow::Rectangular;  // FT4 Nuttall4
}

// The coarse-sync front end's geometry; only FT8, FT4 and FST4 implement it.
pub trait SyncFrontEnd: Protocol {
    const NFFT_PER_SYMBOL_FACTOR: u32;
    const NSTEP_PER_SYMBOL: u32;
    const NDOWN: u32;
    const LLR_TAIL: LlrTail = LlrTail::OverlapLastData;  // FT8 ContinueIntoNext: ft8b.f90's last nsym-group runs on into the next frame symbol
}

pub trait FrameLayout: Copy + Default + 'static {
    const N_DATA: u32;
    const N_SYNC: u32;
    const N_SYMBOLS: u32 = Self::N_DATA + Self::N_SYNC;   // derived
    const N_RAMP: u32;
    const SYNC_MODE: SyncMode;  // Block(&[SyncBlock]) or Interleaved { .. }
    const T_SLOT_S: f32;
    const TX_START_OFFSET_S: f32;
    const CODEWORD_INTERLEAVE: Option<&'static [u16]> = None;  // no wired protocol sets it
}

pub enum SyncMode {
    /// Block-based Costas / pilot arrays at fixed symbol positions.
    /// Used by FT8 / FT4 / FST4.
    Block(&'static [SyncBlock]),
    /// Per-symbol bit-interleaved sync: one bit of a known sync vector
    /// is embedded at `sync_bit_pos` within every channel-symbol tone
    /// index. Used by WSPR (symbol = 2·data + sync_bit).
    Interleaved {
        sync_bit_pos: u8,
        vector: &'static [u8],
    },
}

pub trait Protocol: ModulationParams + FrameLayout + 'static {
    type Fec: FecCodec;
    type Msg: MessageCodec;
    type SyncPhasors: SyncPhasors;   // what the Δt search precomputes; `()` except FT4
    const ID: ProtocolId;
    const AP_MAG_SCALE: f32 = 1.01;  // apmag = max|llr| * this; FT8 1.1, FT4 1.1, FST4 1.1 (3.0 onward)
    const DECODE_FFT1_SIZE: u32 = 0; // forward-FFT length over the slot; 0 = no shared downsampler
}
```

### `Decodable`: putting a protocol behind `Decoder<P>`

<!-- Not compiled: the decode hooks are `#[doc(hidden)]` and crate-internal. -->

```rust,ignore
pub trait Decodable: Sized {
    const MODE: Mode;                        // the registry::Mode this ZST decodes
    type State: Default + Send;              // what upstream keeps across periods
    type Extras: Clone + Default + Send;     // what this library adds, typed per mode
    type Row: Clone + Send;                  // the mode's native result
    // plus hidden hooks: the decode itself, 77-bit unpack against State, learn
}
```

It is implemented for every slot-decoded ZST (the 26 WSJT-family modes; not
`uvpacket`, MSK144 or JTTY). It is what the public API is generic over;
`FrameDecodable` and the per-family request types it replaced are
crate-private. A new mode adds an impl here, a line in the
registry's `modes!` list, and a variant in `any.rs`'s `any_decoder!`.

### Worked examples

Two concrete cases show how the three traits combine on a real ZST.
These compile against the real imported traits, so they break if the
trait surface drifts.

**FT4** — a standard block-Costas protocol that shares its FEC and
message codec with FT8:

```rust
use mfsk_core::engine::{
    FrameLayout, ModulationParams, Protocol, ProtocolId, SyncBlock, SyncFrontEnd, SyncMode,
    tone_spacing_hz,
};
use mfsk_core::fec::Ldpc174_91; // re-exported from fec::ldpc
use mfsk_core::msg::Wsjt77Message;

#[derive(Copy, Clone, Debug, Default)]
pub struct Ft4;

impl ModulationParams for Ft4 {
    const NTONES: u32 = 4;
    const BITS_PER_SYMBOL: u32 = 2;
    const NSPS: u32 = 576;          // 48 ms @ 12 kHz
    // SYMBOL_DT is derived from NSPS; the spacing is h / T.
    const TONE_SPACING_HZ: f32 = tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS);
    const GRAY_MAP: &'static [u8] = &[0, 1, 3, 2];
    const GFSK_BT: f32 = 1.0;
    const GFSK_HMOD: f32 = 1.0;
    // (LLR_NSYM_MAX/INFO_SCRAMBLE_RVEC etc. are recall-tuning knobs
    // with defaults — see the real `ft4::Ft4` for FT4's overrides.)
}

// Only a protocol that decodes through the shared coarse-sync front end
// implements this; it needs `Protocol`, which is implemented below.
impl SyncFrontEnd for Ft4 {
    const NFFT_PER_SYMBOL_FACTOR: u32 = 4;
    const NSTEP_PER_SYMBOL: u32 = 2;
    const NDOWN: u32 = 18;
}

impl FrameLayout for Ft4 {
    const N_DATA: u32 = 87;
    const N_SYNC: u32 = 16;            // N_SYMBOLS = 87 + 16 = 103 is derived
    const N_RAMP: u32 = 2;
    const SYNC_MODE: SyncMode = SyncMode::Block(&FT4_SYNC_BLOCKS);
    const T_SLOT_S: f32 = 7.5;
    const TX_START_OFFSET_S: f32 = 0.5;
}

impl Protocol for Ft4 {
    type Fec = Ldpc174_91;          // shared with FT8
    type Msg = Wsjt77Message;       // shared with FT8
    // What the Δt search precomputes. `()` is the ordinary answer;
    // FT4 itself carries `Ft4CoarsePhasors`, which is why the real
    // impl differs from this example here.
    type SyncPhasors = ();
    const ID: ProtocolId = ProtocolId::Ft4;
}

const FT4_SYNC_BLOCKS: [SyncBlock; 4] = [
    SyncBlock { start_symbol:  0, pattern: &[0, 1, 3, 2] },
    SyncBlock { start_symbol: 33, pattern: &[1, 0, 2, 3] },
    SyncBlock { start_symbol: 66, pattern: &[2, 3, 1, 0] },
    SyncBlock { start_symbol: 99, pattern: &[3, 2, 0, 1] },
];
```

**WSPR** — structurally different on all three axes. The `Fec` and
`Msg` associated types switch to a new pair, and the sync is expressed
via `SyncMode::Interleaved`:

```rust
use mfsk_core::engine::{
    FrameLayout, ModulationParams, Protocol, ProtocolId, SyncMode, tone_spacing_hz,
};
use mfsk_core::fec::conv::ConvFano;
use mfsk_core::msg::wspr::Wspr50Message;

#[derive(Copy, Clone, Debug, Default)]
pub struct Wspr;

impl ModulationParams for Wspr {
    const NTONES: u32 = 4;
    const BITS_PER_SYMBOL: u32 = 2;
    const NSPS: u32 = 8192;                  // ~683 ms @ 12 kHz
    const TONE_SPACING_HZ: f32 = tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS);  // ≈ 1.4648
    const GRAY_MAP: &'static [u8] = &[0, 1, 2, 3];
    const GFSK_BT: f32 = 1.0;
    const GFSK_HMOD: f32 = 1.0;
}

impl FrameLayout for Wspr {
    const N_DATA: u32 = 162;
    const N_SYNC: u32 = 0;                   // sync is embedded in data symbols
    const N_RAMP: u32 = 0;
    const SYNC_MODE: SyncMode = SyncMode::Interleaved {
        sync_bit_pos: 0,                     // LSB of the tone index
        vector: &WSPR_SYNC_VECTOR,           // 162-bit npr3
    };
    const T_SLOT_S: f32 = 120.0;
    const TX_START_OFFSET_S: f32 = 1.0;
}

impl Protocol for Wspr {
    type Fec = ConvFano;                     // convolutional + Fano
    type Msg = Wspr50Message;                // 50-bit message
    type SyncPhasors = ();                   // no Δt search tables
    const ID: ProtocolId = ProtocolId::Wspr;
}

// Illustrative stand-in — the real 162-bit npr3 vector lives in
// `wspr::decode`'s private sync table.
const WSPR_SYNC_VECTOR: [u8; 162] = [0u8; 162];
```

### Transmitting: `FskWaveform`

A protocol that transmits FSK also implements
`engine::tx::FskWaveform`, one constant saying which of WSJT-X's two
transmit families it belongs to, and which of the GFSK shapes (#391):

```rust,ignore
impl FskWaveform for Wspr {
    const WAVEFORM: Waveform = Waveform::Cpfsk;          // WSPR, JT9, JT65, Q65
}
impl FskWaveform for Ft8 {
    const WAVEFORM: Waveform = Waveform::Gfsk(FT8_GFSK); // FT8, FST4 (`Waveform::Fst4` since #726)
}
impl FskWaveform for Ft4 {
    const WAVEFORM: Waveform = Waveform::Ft4(FT4_GFSK);  // a ramp symbol each side
}
```

That is all `engine::tx` needs: `message_to_tones::<P>` turns a 77-bit
message into tones (FT8 / FT4 / FST4), and `synthesize::<P>` /
`synthesize_into` / `synthesize_i16` / `synth_len` turn tones into audio
at any sample rate, for every mode above. `Cpfsk` is plain
continuous-phase FSK at `TONE_SPACING_HZ` and `SYMBOL_DT`, which WSJT-X
generates in its modulator; `Gfsk` is the pre-computed shaped waveform
of `gen_ft8wave.f90` and friends. A test checks each `Gfsk` config
against its protocol's own `NSPS`, `GFSK_BT` and `GFSK_HMOD`, so the two
cannot drift apart. A protocol whose transmit chain is not FSK — the
`uvpacket` example is π/4-DQPSK — just doesn't implement it.

The audio is `N_SYMBOLS` symbols plus, for `Waveform::Ft4`, a ramp symbol each side (`synth_len`).
Only FT4 has a nonzero `N_RAMP`: `gen_ft4wave.f90` frames its 103 tone symbols with a ramp symbol
on each side (105 symbols, 60 480 samples at 12 kHz), and the raised-cosine ramp
is a whole symbol long. The tones therefore start `synth_lead_samples::<P>(rate)` (576 for FT4,
0 elsewhere) into the buffer. **Place the buffer at `tx_buffer_start::<P>(rate)`**
(`Encoded::tx_buffer_start`, `ModeMeta::tx_buffer_start_samples_12k`, C
`MfskModeInfo::tx_buffer_start_samples_12k`, Swift `txBufferStartSamples12k`, Kotlin the same):
where WSJT-X's own transmitter starts it, `Modulator::start`'s `delay_ms` (`Modulator.cpp:163-168`;
`FrameLayout::TX_DELAY_MS`). For every mode but FT4 that is `TX_START_OFFSET_S` less the lead, so the
frame lands at DT = 0 (FT8 6000, the 1 s modes 12 000). FT4 is 3600 (`delay_ms = 300`, since 0.16.1,
#749; 5424 in 0.16.0): its tones leave at 0.348 s and, over a chain with no latency, decode at
DT -0.152 s (measured on this crate's decoder; a WSJT-X receiver should agree, `ft4_decode.f90:477`
using the same 0.5 s reference, but `jt9` has not been run on it). For a frame at DT = 0 (a simulator, `ft4sim.f90:91`; FT4 5424)
use `engine::tx::dt0_buffer_start::<P>(rate)`. Up to 0.15 FT4 audio was the
103-symbol, `nsps / 8`-ramp form `gen_ft8wave` has, -45 dB from `gen_ft4wave`;
`tests/gen_wave_vs_wsjtx.rs` now holds FT8, FT4 and FST4 to WSJT-X v3.3.0-beta6's own
generators (-88 to -95 dB). FST4 (`Waveform::Fst4`) does not extend its first and last
symbol and ramps half a symbol, as `gen_fst4wave.f90` does; all three keep phase and
carrier in an integer accumulator (no `f64` per sample).

### Monomorphisation is why this is free

All hot-path functions take `P: Protocol` as a **compile-time** type
parameter. rustc monomorphises one copy per concrete protocol, and LLVM
inlines the trait constants as literals. The generated FT8 code is
byte-identical to the hand-written FT8-only path the library was forked
from, and FT4 benefits from every micro-optimisation applied to the
shared functions.

`dyn Trait` is reserved for cold paths: the FFI boundary and the
`MessageCodec` that unpacks decoded text (once per successful decode,
not once per candidate).

### Adding a protocol

`CONTRIBUTING.md` has the step-by-step. In short, how much work it
takes depends on how much it can reuse:

| case | work |
|---|---|
| Same FEC and message as an existing mode (another FST4 sub-mode) | a new ZST with different numeric constants; `Fec`/`Msg` are type aliases. The full generic pipeline runs unchanged, and a `Decodable` impl (its `State`, `Extras`, `Row`) is what puts it behind `Decoder<P>` |
| New FEC, same message (a different LDPC size) | add a module under `fec/` and implement `FecCodec`. BP/OSD/systematic-encode generalise across LDPC sizes, so the real changes are the tables and dimensions. `fec::ldpc240_101` is the example |
| Both new (WSPR) | add the FEC, add the message codec, and extend `SyncMode` if the sync structure is genuinely different |
| Sub-mode of an existing protocol | the `q65_submode!` / `fst4_submode!` macros emit the ZST and its three trait impls from the differing constants. One line in `tests/protocol_invariants.rs` picks it up |

FST4-60A landed without touching shared code.

---

## 6. Engine primitives

### DSP (`mfsk_core::engine::dsp`)

| Module | Purpose |
|---|---|
| `resample` | linear resampler to 12 kHz |
| `downsample` | FFT-based complex decimation (`DownsampleCfg`) |
| `gfsk` | GFSK tone-to-PCM synthesiser (`GfskCfg`, `GfskStream`). The 3-symbol Gaussian pulse is **1-based** since #482, as `gen_ft8wave.f90` / `gen_ft4wave` / `gen_fst4wave` build it (`tt=(i-1.5*nsps)/nsps`, `i=1..3*nsps`); it had run from `i=0`, one sample early, so every FT8 / FT4 / FST4 waveform was shifted (phase error up to 2π·Δf/fs, 0.023 rad on FT8). Worst normalised sample error against `ft8sim` (v3.2.0-rc1, SNR 99): 1.3e-2 → 1.2e-4 (`tests/gfsk_vs_wsjtx.rs`). Since 0.16 each mode has its own framing (`gen_ft4wave`'s ramp symbols, `gen_fst4wave`'s half-symbol ramp), the pulse is beta6's polynomial and the phase a `u64` accumulator: FT8 / FT4 / FST4-15 at -95 / -95 / -88 dB against beta6's generators (`tests/gen_wave_vs_wsjtx.rs`) |
| `cpfsk` | plain continuous-phase FSK synthesiser — WSJT-X's positive-`toneSpacing` transmit loop, WSPR / JT9 / JT65 / Q65 (`synth_f32`, `synth_f32_into`); one copy, where four `tx.rs` files had each carried one. Since 0.16 it is `Modulator::modulate`'s loop (`sin` of a phase advanced first, in a `u64` accumulator) |
| `envelope` | the raised-cosine ramp WSJT-X's modulator puts on those four modes' transmissions (`ramp_samples`, `apply_ramp`; #259) |
| `symbol_fft` | `SymbolFft`: one `nsps`-point FFT reused across a frame's symbols, planned through `engine::fft` — JT9, JT65, Q65 demodulators (#390) |
| `blanker` | `blanker(audio, nz, ndropmax, npct)`: `blanker.f90`'s impulse-noise blanker, behind FST4's `.noise_blanker()` |
| `subtract` | phase-continuous least-squares SIC (`SubtractCfg`) |
| `ddc` | streaming digital down-converter (WSPR's embedded channelizer) |
| `fir_decimate` | `FirStage`, a streaming FIR-and-decimate over complex I/Q, and the low-pass designers: `design_lowpass` (Blackman, ~74 dB) and, for a stated selectivity, `kaiser_order` + `design_lowpass_kaiser` (Kaiser, `f64`, `no_std`). `FirStage::from_taps` takes a designed prototype (#534) |
| `polyphase` | `PolyphaseResampler`, a streaming rational `L/M` resampler over complex I/Q; `from_prototype` takes a designed prototype (#534) |
| `dotprod` | the dot-product kernel the extern hook replaces |

Each takes a runtime `*Cfg` struct rather than `<P>`, because the
tuning parameters include composite-FFT sizes not trivially derived
from trait constants. Protocol modules expose module-level constants —
`ft8::downsample::FT8_CFG`, `ft4::decode::FT4_DOWNSAMPLE`, etc.

**Gray code.** `engine::gray::{gray, inv_gray}(n, bits)` is `igray.c`
for any width 1..=8 (computed in `u32`: the C loop's shift overflows a
`u8` from 4 bits up). JT65 (6 bits) and JT9 (3) use it; FT8 / FT4 / FST4
use their per-protocol `GRAY_MAP` table instead.

### Sync (`mfsk_core::engine::sync`)

* `coarse_sync::<P>(audio: AudioSource, freq_min, freq_max, sync_min,
  freq_hint: Option<f32>, max_cand, grid: RxGrid)` — UTC-aligned 2D
  peak search over `P::SYNC_MODE.blocks()` for non-FT8 protocols.
  `AudioSource` is `Real(&[i16])` or `Complex(&[f32], &[f32])`, paired
  with an `RxGrid` (`RxGrid::real(12_000.0)` for ordinary PCM).
* `refine_candidate::<P>(cd0, cand, search_steps)` — integer-sample
  scan + parabolic sub-sample interpolation.
* `make_costas_ref` / `score_costas_block` — raw correlation helpers
  exposed for diagnostics and custom pipelines.
* `sync_power_cv(per_block)` — the population coefficient of variation
  behind `DecodeResult::sync_cv`, one definition for every protocol
  since #414 (FT8's had been √3 times FT4's and FST4's for the same
  channel; nothing thresholds on it).

**FT8 routes through `ft8::decode_block::coarse_sync` exclusively.**
Calling `engine::sync::coarse_sync::<Ft8>` is still the right path for
hand-rolled non-default usage, but `Decoder<Ft8>` dispatches via
`decode_block::coarse_sync` internally. That is why an FT8 coarse-sync change cannot move an FST4
sensitivity curve: FST4 reaches sync through `engine::sync::coarse_sync`
+ `engine::sync2d::fst4_sync_search` instead.

### Sync2D (`mfsk_core::engine::sync2d`)

Two protocol-specific full-slot coherent searches, both ported from
WSJT-X and both scored via a **phase-continuous** Costas reference
(`make_costas_ref_continuous`, phase accumulating across the whole
8-symbol block instead of resetting per symbol) with
`score_flat_coherent` — ~3 dB better sync-score SNR discrimination
than a non-coherent `Σ|z_k|²` power-sum:

* `ft4_sync_search::<P>` and the windowed `ft4_sync_search_window::<P>`
  — **FT4 only**; a coherent full-slot Δt search (`ft4_decode.f90`'s
  `isync=1`/`isync=2` loop, `sync4d.f90` scorer) over the slot's
  downsampled-sample range rather than a local window around the
  coarse-sync candidate's own frequently-wrong Δt estimate.
* `fst4_sync_search::<P>` — FST4-specific two-stage full-slot search
  (`fst4_decode.f90:657-925`): a coarse pass over the entire T/R slot
  (±1.5 s, step 4, ±12 steps of 0.1·baud) then a fine pass (±7 steps
  of 0.02·baud × ±4 samples). Closed FST4's AWGN sensitivity gap vs
  WSJT-X's published thresholds to ~0.3 dB (issue #146).

`engine::sync::coarse_sync::<P>` also carries an FST4-only
augmentation: a bin can enter the candidate list either via the
short-time Costas-grid threshold *or* by clearing a full-slot
non-coherent 4-tone power check modelled on WSJT-X's
`get_candidates_fst4`. Gated on `P::ID == ProtocolId::Fst4`, so FT8 and
FT4 are byte-identical. It measured as a no-op on the narrow
single-signal AWGN sweep but is a real WSJT-X-faithful coverage
improvement for busy wideband scans.

### LLR (`mfsk_core::engine::llr`)

* `symbol_spectra::<P>(cd0, i_start)` — per-symbol FFT bins. FT8
  callers should prefer `ft8::decode_block::fill_symbol_spectra`, which
  avoids the intermediate `cd0` allocation.
* `compute_llr::<P, T>(cs)` (`T: LlrScalar`, returns `LlrSet<T>`) — four
  WSJT-style LLR variants (a/b/c/d), built from
  `nsym ∈ {1, 2, P::LLR_NSYM_MAX}` correlation-ladder hypotheses, plus
  an `llre` at `nsym = P::LLR_NSYM_MID` when the protocol sets one
  (FST4: 4). `LLR_NSYM_MAX` defaults to 3; FT4 overrides it to 4 and
  FST4 to 8, both matching their own WSJT-X bit-metric code
  (`get_ft4_bitmetrics.f90` / `get_fst4_bitmetrics.f90`).
* `sync_quality::<P>(cs)` — hard-decision sync symbol count.

### Equalise (`mfsk_core::engine::equalize`)

* `equalize_local::<P>(cs)` — per-tone Wiener equaliser driven by
  `P::SYNC_MODE.blocks()` pilot observations; linearly extrapolates any
  tones Costas doesn't visit.

### Pipeline (`mfsk_core::engine::pipeline`) and `engine::frame`

`decode_frame::<P>` (coarse sync → parallel `process_candidate` →
dedupe), `decode_frame_subtract::<P>` (SIC driver) and
`process_candidate_basic::<P>` (single-candidate BP+OSD) are the raw
engine functions. They are **`pub(crate)`**; `internal-testing` re-exports
them from `mfsk_core::__internal::pipeline`. Use `Decoder<P>`. The types they
return and take (`DecodeResult`, `DecodeStrictness`, `DecodeDepth`,
`LlrEffort`, `FftCache`, `BudgetCheck`, `BudgetReport`) are public in
`mfsk_core::engine::frame`. `ft8::decode`, `ft4::decode` and `fst4::decode`
re-export `DecodeDepth`, `DecodeStrictness`, `DecodeResult` and `FftCache`
(and `ft8::decode` also `LlrEffort`); `decoder` re-exports `BudgetCheck` and
`BudgetReport`.

**`DecodeStrictness` (`Strict`/`Normal`/`Deep`) does not reach every
protocol equally** — check which knob applies before assuming
`.strictness(...)` does anything for a given call:

| method | live for |
|---|---|
| `osd_max_errors()` — post-OSD hard-error ceiling, `osd_depth`-tiered | **No decode path.** `process_candidate_basic` applies it to no protocol any more: FST4 dropped it first (#146) and accepts on CRC-24 plus a successful unpack (`REQUIRES_UNPACK = true`, as `fst4_decode.f90:570`); FT4 followed in #456, once its OSD stopped returning a wrong codeword for 22.6 % of noise candidates (`ft4_decode.f90` has no such gate). FT8 has never called it. The method stays as public API and for the diagnostics that mirror the old ladder |
| `ap_max_errors(locked_bits)` — AP-assisted ceiling, graded by locked-bit count | FT8's per-candidate AP loop and the AP rung of the generic ladder (FT4, every FST4 sub-mode), numerically unified (issue #191). `Normal` is a flat **36**, `ft8b.f90`'s bound (`ft4_decode.f90` has none); 36 against the earlier 30 / 25 found 544 more hits on the FT8 sweep (+6.2 %, none lost) for 1-4 extra phantoms per 12 800 files (#456). `Strict` is 20 from 55 locked bits, else 24; `Deep` is 30 from 55, else 36 |
| `ft8_nharderrors_max()` — FT8's own flat (not tiered) ceiling for the non-AP BP staircase and OSD fallback | FT8 (`ft8::decode_block::process_candidates`/`osd_strategy`). `Normal` returns 36, WSJT-X's own `ft8b.f90:422` ceiling. `Strict = 22` reuses prior art from issue #72; `Deep = 37`, retuned from 40 in #253 by the FT8 sweep (`MFSK_FT8_SWEEP_STRICTNESS`, 16 AWGN/CCIR cells, 320 trials per level per strategy): golden recall was already saturated at 37 (105/320 single-pass, 108/320 `.sic_early()`, identical through 40) while false accepts kept climbing (15 → 16, 20 → 21) |

### FT8 block-decoder entry points (`mfsk_core::ft8::decode_block`)

FT8 exposes a parallel set of entries on top of the shared pipeline,
sharing one `process_one_candidate_inner` body between host and
embedded callers. All operate on the same audio + spectrogram inputs
and differ only in which inner steps they enable:

* `decode_block` / `decode_block_tuned` — pass-1 BP only.
* `decode_block_with_ap` / `decode_block_with_ap_tuned` — pass-1 BP
  followed by the WSJT-X AP iaptype loop (1–12) for any candidate whose
  pass-1 step missed but whose sync quality crosses `q_thresh`.
* `decode_block_into[_tuned]` — the embedded fixed-point entry point
  (`fixed-point` feature); same shape as `decode_block[_tuned]`, kept
  as a distinct name for API stability with `embedded-shared::dual_core`.
* `coarse_sync` / `coarse_sync_with_allsum` — the FT8 sync grid itself.
* `fill_symbol_spectra` / `fill_symbol_spectra_goertzel` — per-symbol
  FFT extraction directly from audio.
* `decode_block_low_mem` and `LowMem` are **not public API** (2026-12-01): they are `__internal::ft8_low_mem` (`internal-testing`, no semver). The low-memory decode that reads the audio again for each
  group of candidates is beaten by the cells flow's late path on cost and recall at every point measured (`docs/notes/P1_P2_DECODER_DESIGN.md` section 5.1), and the MCU class runs the cells flow (`PROFILES.md` section 0).
* `fine_sync_at(audio, Ft8Rate, &cands)`, `fill_symbol_spectra_goertzel_at(out, audio, Ft8Rate, ..)`, `refine_candidates_into_at` (fixed-point), `goertzel_window_end_sample_at` —
  the board-path pieces on 8 kHz audio (the S3's flow; the 12 kHz functions are these at `Hz12000`). The fixed-point spectrogram also takes an `Ft8Rate`;
  its 8 kHz FFT is `Plan2560Sc16` (256 x 10). Host only so far: no board uses them.
* `coarse_sync_gated(src, Ft8Rate, &GatedSearch, bands)` / `coarse_sync_gated_spec(&Spectrogram, &GatedSearch)` — the hard-sync gate,
  from a `PcmSource` or from a spectrogram you already hold (the boards' streaming one: `GatedSearch::fill(SpecFill)`
  says how many rows are measured). One `GatedSearch::new(freq_min, freq_max, sync_min, keep)` serves both; `.lag_s()`
  and `.fill()` are the options (`bands` is how many bands the spectrogram is built in, one read each), and the doc of each function says which it reads.
* `coarse_sync_gated_cells(src, Ft8Rate, &GatedSearch, bands)` / `decode_block_cells(audio, Ft8Rate, &GatedSearch, max_cand, depth)` / `HalfDbCells`
  (`fixed-point`, `Hz8000` only: `None` at any other rate) — the S3's flow with the symbol spectra **read from the half-dB cells** the search scored, not computed per
  candidate: the search is `ft8_lib`'s statistic (the same candidates `coarse_sync_gated` returns here) and keeps its cells, `HalfDbCells` (a byte each, 0.5 dB of
  the power, 172 KB at 200-3000 Hz), made in one band by the byte demux; `decode_block_cells` decodes the first `max_cand` of them at their grid place (3.125 Hz, 80 ms: no fine
  sync) and gives a candidate that did not decode a second try at the place the Costas tones point to, if that is a quarter of a cell or more off. **Not
  `decode_block`'s decodes** (a deliberate divergence from WSJT-X; the retry is `ft8dec`'s). Measured on 60 slots (38 `20m_busy` + the 22 recordings) against the union of
  `jt9`'s and `ft8dec`'s lists (1 409): 765 / 1 035 found at 15 / 30 candidates against the `fine_sync_at` flow's 769 / 1 036, **165 / 382 M instructions against 295 / 549 M**
  (host), peak heap 258 KB against 422 KB; on `jt9`'s list alone 754 / 1 001 against 761 / 1 009. `snr_db` is computed from cell amplitudes and is **not validated**
  (about 1.3 dB below the `fine_sync_at` flow's); noise-only slots (tier C) have not been run. `DecodeResult::sync_score` is the search's integer score (0.5 dB units).
* `decode_block_cells_sic(audio, Ft8Rate, &GatedSearch, max_cand, depth, passes)` (`fixed-point`, `Hz8000` only: `None` otherwise) — `decode_block_cells` with
  **`ft8dec`'s subtraction passes**: after pass 0 every decoded signal is subtracted from the audio as it is read (no copy of the slot, no FFT: the GFSK reference
  correlated symbol by symbol, its amplitude interpolated between symbol centres, 1.5 symbols behind), the cells of the residual are made, and only the carriers
  within +-18 cells (56 Hz) of the signals the previous pass added are searched and decoded, up to `passes` in all. `passes` 1 decodes the same messages as `decode_block_cells`, at refined places (396 against 382 M). Decodes
  report a refined place (the parabola on the energy of the 79 tones). **A deliberate divergence from WSJT-X** (the subtraction and the passes are `ft8dec`'s;
  the staircase is the library's). Measured on 60 slots, 30 candidates: `jt9` hits 1 001 / 1 192 / 1 206 at 1 / 2 / 3 passes (`ft8dec`: 990 / 1 189 / 1 204),
  host instructions 396 / 881 / 1 443 M (`ft8dec`: 335 / 850 / 1 278 M); a pass after the first decodes at most `max_cand / 2` candidates (8 at least: a divergence from `ft8dec`, which decodes 300 a pass) with `ft8dec`'s hard-sync minimum of 7. `snr_db` not validated; noise-only slots not run; two of the nine new decodes in neither of the
  reference lists read like noise (a subtraction ghost is the risk of any SIC).
* `CellsWorker` / `CellTables` / `Grid` / `Found`, `HalfDbCells::{new, row_mut, mark_filled, filled_rows}`, `search_cells` / `merge_cells_parts` / `CellsPart` / `candidate_ready`,
  `engine::dsp::resample_to_8k` / `LinearResamplerI16To8k` (`fixed-point`, `Hz8000`; the cells items are the pieces a firmware builds `decode_block_cells` from, no_std + alloc) — **a
  worker**: `CellsWorker` borrows the caller's staging block, BP scratch and tables and decodes one candidate (`decode_candidate`: the grid try, then the interpolated retry), what
  `decode_block_cells` does per candidate, with no `Box` / `Vec` of its own (the shared LLR scratch, at most 696 B, remains); **variant `d` only from a score**: `with_d_min_score(CELLS_D_MIN_SCORE)` (16: measured, Issue #765) gives a candidate under that search score the staircase's first BP only, at the grid and at the retry (`CellsWorker::new` keeps the whole staircase; `decode_block_cells` and `decode_block_cells_sic` set 16); **the BP work it ran**: `bp_stats` / `take_bp_stats` return `fec::ldpc::bp::BpStats` (`calls`, `decoded`, `passes`: the message-update passes BP ran on the worker's scratch, the unit BP's time scales with; `BpScratch::{stats, take_stats}` give the same for any scratch; the host build's AP pass and OSD are not counted); **a store written a row at a time**: `HalfDbCells::new` makes a zeroed store,
  `row_mut` / `mark_filled` write it as audio arrives, and the search reads **only the rows written** (a row past the fill is off the slot as the slot's end is); `search_cells` scores a range of carriers
  and `merge_cells_parts` merges the parts into the list `coarse_sync_gated_cells` returns, **bit for bit for any split** (two cores, half each); `candidate_ready` says whether every row a decode of a candidate
  reads is written (the early / late split of an emit before the slot's tail). **Resampling**: `resample_to_8k` and `LinearResamplerI16To8k` take `src_rate` to 8 kHz with a Kaiser low-pass (pass 3 200 Hz, stop 4 000 Hz, 40 dB;
  about 135 taps at 48 kHz, evaluated once per output); the 12 kHz functions are unchanged to the sample. Measured: the 22 recordings through 12 -> 48 -> 8 kHz decode 225 / 285 of `jt9`'s 402 at
  15 / 30 candidates (the 12 -> 8 kHz model that preceded it: 226 / 286). From 12 kHz, `resample_to_8k` uses a polyphase low-pass (up 2, 60 dB, down 3) instead of the interpolation, which put an image of each
  signal at `4 000 - f` (since 2026-12-04; `docs/notes/FT8_REPLY_TIMELINE.md` section 8.8); `LinearResamplerI16To8k` still interpolates: from 48 kHz (6 : 1) that reads one sample an output, from 12 kHz (the CoreS3's UAC stream) it keeps the images. These pieces run on the CoreS3 (`embedded-poc/m5stack-cores3-app`) and, as a measurement, on an RP2350 (a Cortex-M33 under QEMU,
  `embedded-poc/rp2350-qemu`).
* **The presets and the rest of the flow** (`fixed-point` = `cells-flow` + `cells-ap`, `Hz8000`): `CellsOptions::{p0_window(), p1_window(), p1_late(), p2_late()}` (+ `with_max_cand`, `OsdOptions`, `SicOptions`) are the profiles' presets
  (`docs/notes/PROFILES.md` section 0: P0 the boards without PSRAM, P1 the CoreS3, P2 a Pi Zero 2 W): the **window path** `p0_window` (30 candidates, the BP staircase, an OSD deferred and capped at 6), P1's window at 24 candidates, the **late path** `p1_late` (the window path with two subtraction passes; `p0_late` is its deprecated name) and P2's (three passes, the OSD at once), and `decode_block_cells_with(audio, Ft8Rate, &GatedSearch, &options)` runs one over a slot's
  audio in one call (host convenience: it builds the whole band's store, which is not a microcontroller's memory profile). A firmware drives the pieces instead: `CellsProducer::{new, advance, finish, restart, store}`
  makes the rows as the audio arrives, and **`advance_window(&window, first)` / `finish_window` / `first_needed()` take only a sliding window of the slot** (a pair of rows reads 3 200 samples at 8 kHz, and the pairs come in
  order, so the caller drops everything before `first_needed()`: the peak heap of the window path is 295 KB with a window of at most 4 800 samples, 514 KB with the whole slot's 240 KB beside the cells;
  bit for bit the whole-slot cells at any block size, `tests/cells_producer.rs`). `SnrBaseline::new(cells, tables)` is the slot's noise floor for the decodes' SNR, and **`SnrBaselineAccum::{new, add_rows, finish, reset}`** sums it as the
  rows are written, bit for bit the same (27 ms of the CoreS3's time after the slot's end moved into the reception). The late path over the caller's memory is `sic_passes_osd` (the incremental subtraction of
  `ft8dec`, `ft8dec_sic`) with a `SicStorage` the firmware keeps (its audio source must hold the whole slot: the late path of an RP2350 without PSRAM does not fit 520 KB, 624 KB measured), and `ApContext` is the QSO
  context of the AP rung (`cells-ap`). Numbers and the board runs: `docs/notes/PROFILES.md` section 0, `embedded-poc/rp2350-qemu/README.md`, `docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md` section 36h.
* `osd_available()` — whether this build has FT8's OSD fallback. `DecodeDepth::osd` and `Tuning::osd` do something
  only if so (`fft-rustfft`, or the `osd` feature without it); otherwise they are ignored without an error, and an
  application that must have OSD asserts it at compile time.

`GatedSearch`, `SpecFill` and `ReadCost` are `#[non_exhaustive]`: make them with `new` and the builder
methods, not with a struct expression. The experimental band baseband (`ft8::decode_block::band_bb`, one read of the
audio and the subtraction on it) is not public API: it is `__internal::ft8_band_bb` (`internal-testing`).

FT8 also has `ft8::list_decode` (the a7 / a8 list decoders, run at the end
of every strategy — [§3.4](#34-decoder-strategies)) and `ft8::acquire`
(`acquire_slot_phase`: cold slot-phase acquisition for a receiver with no
clock, three ±2.5 s windows of a longer capture 5 s apart, reduced with
`circular_dt_medoid`; #356).

### FT4 cells flow (`mfsk_core::ft4::cells`)

`fixed-point` + `ft8` + an FFT backend (it uses the FT8 cells' framer and demux and the sc16 FFT). **An option for the MCU profiles (P0, P1) and a WSJT-X
divergence** (`docs/notes/FT4_CELLS_DESIGN.md`, `PROFILES.md`): the candidates come from a 2-D search of half-dB row spectra (the
four Costas blocks, carrier x start row) instead of `getcandidates4` + `ft4_downsample` + `sync4d`; each is refined and its
symbol spectra taken by a direct DFT of the audio; what follows is the decoder's own ladder (LLR, BP, OSD), the SNR is the
faithful one (`getcandidates4.f90`'s score at the decoded carrier). For a board that cannot afford a baseband per candidate.

* `decode_slot(audio_12k, &Ft4CellsOptions)` — a whole slot (sample 0 = the slot's start): the store, the search, each candidate,
  one decode per message. `snr_profile(audio)` is the SNR source it builds (`engine::ft4_coarse::Ft4SnrProfile`, also what
  `ft4_coarse_sync_from_savg` scores on).
* `Ft4Cells` (the store: a row every 288 samples of the 1152-point power spectrum of 576 samples, 285 bins of 10.42 Hz from 104 Hz,
  a byte each), `Ft4CellsProducer::{new, advance, finish, restart, store}` (the rows as audio arrives, bit for bit the whole slot's),
  `ft4_gain_shift_for_peak`, `search(&Ft4Cells, n) -> Vec<Ft4CellsCand>` (`ready(filled)` says whether a candidate can be decoded
  before the slot ends), `Ft4CellsWorker::decode_candidate(audio, &cand, Option<&Ft4SnrProfile>)`, `refine`, `direct_cs`.
* `Ft4CellsOptions::p0()`: 30 candidates, `nsync > 11` (the faithful path's gate is `> 8`: here the search returns its best
  positions whatever their score, and at `> 8` 1 000 noise-only slots decoded 4 phantoms), the start and carrier refined from the 16 sync symbols' phases (one DFT each at its
  own tone). `#[non_exhaustive]`.
* Measured (host): the WSJT-X FT4 sample 9 of `jt9`'s 14 with no phantom and the SNR within 0.6 dB of `jt9`'s (no subtraction:
  the faithful path reaches 14 with three rounds); 144 of 150 stations on ten synthesised busy slots; no decode in 1 000
  noise-only slots. **Known loss**: a weak station 100-200 Hz from one 20 dB louder (design note section 7).
* **8 kHz** (a further divergence: WSJT-X reads 12 kHz): `Ft4Rate::{Hz12000, Hz8000}`; `decode_slot_at(audio, rate, &opts)`,
  `Ft4CellsProducer::new_at(rate, ..)`, `Ft4Cells::new_at`, `snr_profile_at` (and `Ft4SavgBuilder::with_nsps(rate.nsps(), ..)` during
  capture), `Ft4CellsOptions::p0_for(rate)` (at 8 kHz `nsync > 11`). The store's grid is the same at both rates (rows of 24 ms, bins
  of 10.42 Hz); the row transform is 768 points at 8 kHz (`engine::dsp::fft_mixed_768_sc16`, gain 1/128 as the 1152 one), and the SNR
  periodogram a 1 536-point f32 FFT: a board with `fft-extern` gives both (neither is a power of two; the ESP planners have neither; `engine::fft::BuiltinPlanner` / `BuiltinPlanner16` have both). A candidate knows its store's rate (`Ft4CellsCand::rate`). `Ft4CellsWorker::decode_candidate_from(&mut A,
  ..)` reads the slot through `Ft4Audio` a symbol at a time (119 reads a candidate), so a receiver can keep the slot outside the
  decoder's memory (SD, SDRAM). Host: the WSJT-X sample resampled to 8 kHz 10 of `jt9`'s 14 with no phantom; no decode in 1 000
  noise-only slots, and in 10 000 none plain and 2 with the own-call AP (12 kHz: 1); heap peak 161 kB streamed (`docs/notes/ICAP_FIT.md`). The subtraction is 12 kHz only.
* AP: `Ft4CellsWorker::set_ap(Option<&ApHint>)` (`clear_ap` for none, the default): upstream's receiver hypotheses on the ladder's
  last rung, the blind `CQ ??? ???` and with the hint's call `MyCall ??? ???`; a decode that does not unpack is dropped
  (`ft4_decode.f90:447-448`). Host: one station's threshold 0.25-0.43 dB lower, no extra on others' QSOs or on noise.
* Subtraction for a second pass (none in `decode_slot`): `subtract_fixed_blocks(audio, &result, &mut FixedTables, block_syms)`
  (fixed point, one complex amplitude every `block_syms` symbols; 4 measured) and its float twin `subtract_cheap_blocks` with
  `GfskPulse`. A frame-long amplitude (`block_syms = usize::MAX`, as `ft4::subtract::subtract_signal`) removes almost nothing once
  the carrier is 0.5 Hz off. On the CoreS3 the receiver (`ft4-cells-flow`) decodes 14 on the replayed sample and keeps the
  subtraction off: 50 ms a station did not fit the reply budget (design note sections 14-18).

---

## 7. Feature flags

**`mfsk-core/Cargo.toml` is the authoritative table**, and it is worth
reading as documentation: each flag carries the measurement that
justified it. The summary here covers what a Rust host consumer needs;
[`EMBEDDED.md`](EMBEDDED.md) covers the `no_std` and fixed-point side.

`default = ["std", "ft8", "ft4", "parallel", "fft-rustfft"]`.

| Feature | Default | Effect |
|---|---|---|
| `std` | on | standard library. Off implies `alloc` + an extern FFT backend |
| `alloc` | — | `no_std` with an allocator |
| `ft8` | on | FT8 ZST, decode, wave_gen |
| `ft4` | on | FT4 ZST, decode |
| `fst4w` | off | FST4W-120/300/900/1800 ZSTs, `Fst4wMessage`, `Ldpc240_74`, decode. Implies `fst4`; in `full`. Rows in the feature matrix: `fst4w` and `alloc fst4w fft-extern` |
| `fst4` | off | FST4-15/30/60A/120/300/900/1800 ZSTs, decode. **Not host-only** — routes entirely through the backend-agnostic engine and type-checks clean under `alloc,fst4,fft-extern` (issue #306) |
| `wspr` | off | WSPR ZST, decode, synth, spectrogram search |
| `jt9` / `jt65` / `q65` | off | **Not host-only since #390** — no forced backend, and each type-checks clean under `alloc,<mode>,fft-extern` with no `std`/`rustfft` pulled in (one feature-matrix row each, in `scripts/feature-matrix.txt`, which `ci.yml` builds). Decoders only; no embedded app uses them yet |
| `msk144` | off | MSK144 — no `Protocol` ZST; own top-level driver |
| `jtty` | off | JTTY — no `Protocol` ZST; the FFT-free modules (`source`, `crc`, `tbcc`, `tx`, `pack`, `trellis`, `correlate`, `ladder`, `subtract`) build anywhere, `dsp`, `rx` and `assemble` need a host FFT (`fft-rustfft` or `fft-extern`). Has `alloc,jtty` and `alloc,jtty,fft-extern` rows in the feature matrix |
| `uvpacket` | off | applied non-WSJT example, 4 sub-mode ZSTs. Pulls in `fst4`, and **declares `std` explicitly** (it reaches for `std::f32::consts::PI`) |
| `packet-bytes` | off | `PacketBytesMessage` — byte-payload example `MessageCodec` |
| `full` | off | every protocol + `uvpacket` + `packet-bytes` + `serde` + `parallel` + host FFT |
| `parallel` | on | rayon `par_iter` in the pipeline (no-op under wasm) |
| `fft-rustfft` | on | host FFT backend |
| `fft-extern` | off | the final binary supplies `mfsk_core_make_default_fft_planner`. See `engine::fft`. Without an FFT library it can return `engine::fft::BuiltinPlanner` / `BuiltinPlanner16` (pure Rust): the cells flows' lengths only, not the faithful pipelines' (FT8 downsample, WSPR, MSK144, JT9) |
| `dotprod-extern` | off | likewise for `mfsk_core_dotprod_f32` |
| `fixed-point` | off | **the cells flows** (= `cells-flow` + `cells-ap`, since 2026-12-01; `cells-ap` split out 2026-12-03): FT8 / FT4 decoded at 8 kHz from half-dB cells, with the integer front end they read. **Additive**: `full,fixed-point` keeps every function and result of `full`. It used to be the embedded numeric path (the `u16` spectrogram): that is `old-s3-flow` now |
| `cells-flow` | off | the cells flows without the QSO-context AP rung (the name an image that does not run AP asks for, e.g. ICAP's apps); additive |
| `cells-ap` | off | the FT8 cells flow's QSO-context AP rung (`ApContext`, `CellsWorker::with_ap_context` / `set_ap_context` / `decode_partner`; since 2026-12-03). Implies `cells-flow`; `fixed-point` implies it. Without it those items do not exist (a compile error, not a silent no-op); a worker without a context decodes the same either way |
| `old-s3-flow` | off | **deprecated** (to go with the old S3 flow, `docs/notes/PROFILES.md` section 9): the old S3 flow's `u16` spectrogram, `i16` DFT and sliding sums, and at 8 kHz its other windows and search in `coarse_sync_gated` / `decode_block_low_mem` / the Goertzel. **Not additive.** Implies `nstep-half` and `cells-flow`. The boards name it beside `fixed-point` |
| `serde` | off | `Serialize`/`Deserialize` on the public result types |
| `instrument` | off | the 22 process-global counters of `wspr::instrument` and `fec::conv::fano::instrument`; the embedded WSPR benchmarks and two tests read them. Not in `full` |
| `internal-testing` | off | adds `mfsk_core::__internal`, which re-exports crate-private engine internals for the crate's own tests and the embedded builds (no semver promise). Nothing else changes: every other path is the same with or without it. Deliberately **not** in `full` |

Flags that bite:

- **`internal-testing` is not optional for whole-crate commands.**
  Without it, `cargo clippy --all-targets --features full` reports
  `E0603` private-item errors in `fst4_wsjtx_samples` and the other tests that call `__internal`. That is a missing flag, not a regression.
- **`old-s3-flow` implies `nstep-half`** (it was `fixed-point` until 2026-12-01). Decoupled, a host build of the old flow
  ran a different time grid (NSTEP=NSPS/4) from embedded (NSPS/2) and
  produced a completely different candidate ranking on the same WAV —
  4 vs 7 decodes on `qso3_busy` single-pass. The point of host
  `old-s3-flow` is to simulate the boards faithfully.
- **`wspr-ddc` and `wspr-ddc-cascade` are mutually exclusive** —
  `compile_error!` in `decode_scan_inner`. They swap WSPR's channelizer
  from the reference whole-slot FFT to the streaming down-converter
  (single-stage / two-stage cascade). Host default stays on the exact
  reference.
- **`wspr-fano-cap-fast` is not a free knob upward.** Raising the cycle
  budget past the reference starts manufacturing phantom decodes; the
  swept table is in `wspr::decode`.

---

## 8. Runtime registry and trait-surface verification

### 8.1 The `PROTOCOLS` registry

`mfsk_core::PROTOCOLS` is a `&'static [ProtocolMeta]` populated at
compile time from each `Protocol`-impl ZST's associated constants, so a
consumer asking "what does this build support?" doesn't hardcode a list:

```rust
use mfsk_core::PROTOCOLS;

for p in PROTOCOLS {
    println!(
        "{:10}  {:>3}-tone  {:>4} bits/sym  {:>5.1} s slot  ID={:?}",
        p.name, p.ntones, p.bits_per_symbol, p.t_slot_s, p.id,
    );
}
```

Each `ProtocolMeta` carries the protocol's `id` (`ProtocolId`,
family-level), display `name`, and every constant the trait surface
exposes: modulation (`ntones`, `bits_per_symbol`, `nsps`, `symbol_dt`,
`tone_spacing_hz`, `gfsk_bt`, `gfsk_hmod`), frame (`n_data`, `n_sync`,
`n_symbols`, `t_slot_s`) and codec (`fec_k`, `fec_n`, `payload_bits`).
Beyond that geometry it publishes what a host cannot otherwise ask for:

* `tx_start_offset_s` — seconds from the start of the slot to the first tone
  of a frame at DT = 0, the reference `dt_sec` is measured from: 0.5 for FT8, FT4,
  FST4-15 and Q65 15 / 30 s, 1.0 for the other FST4 sub-modes, Q65 from 60 s up,
  WSPR, JT9 and JT65 (Q65 follows `nsps` as `q65.f90:130-131` does; every
  sub-mode had published 1.0 until #399; JT9 and JT65 were 0.0 until #726).
* `tx_buffer_start_samples_12k` — where a synthesised buffer goes, in samples
  from the start of the slot, where WSJT-X's transmitter starts it (`delay_ms`):
  FT4 3600, FT8 6000, the 1 s modes 12 000. Place a transmission by this, not by
  `tx_start_offset_s`. For every mode but FT4 the frame then lands at DT = 0.
* `slot_samples_12k` — the slot in samples (FT4 90 000, FT8 180 000,
  FST4-300 3 600 000), and `decode_fft1_size` — the forward FFT the
  decoder takes over the whole slot (`Protocol::DECODE_FFT1_SIZE`; FT4
  92 160, FT8 192 000, **FST4-300 4 194 304**, **FST4W-1800 21 591 360** (the largest), 0 for the modes with their
  own front end). The second is the number that makes "one call shape for
  every mode" wrong as a memory story.
* `profile: DecodeProfile { caps, sync_scale }`.

`caps` is a `u32` of bits in `registry::caps`, each naming an operation of
the public API, checked by `tests/registry_caps.rs` against `AnyDecoder` and,
in both directions, against the engine traits the decoders pass into (a bit
claimed without the trait fails, and so does a trait without the bit):
`WSJT77_FAMILY` 0 (the FT8 / FT4 / FST4 decoders: `ap_hint`, `eq` and
`filter` in their `Extras`, and the QSO-context AP ladder built from
`DecodeParams`' station and QSO context — Q65 and JT65 read those fields too,
without the bit; `DECODE_HANDLE` is its deprecated alias), `SNIPER` 1, `AP_NARROW` 2, `AP_WIDEBAND` 3, `SIC_ROUNDS` 4,
`SIC_EARLY` 5, `OSD` 6, `EQ_MODE` 7, `STRICTNESS` 8, `BUDGET` 9,
`ON_RESULT` 13, `ENCODE` 14, `NOISE_BLANKER` 16 (every FST4 sub-mode),
`TX_FREQ` 17 (FT8; no marker trait, so the claim list pins it) and
`DECODER` 18 (`AnyDecoder` opens the mode: every `Mode`). Bits 10-12 are
retired since 0.15.0 and not reused (#698): they described the 0.12 builders'
`.known()` and `.fft_cache()`. **Bit 15 is skipped on purpose**: it is `MFSK_CAP_STREAM_RECEIVER`,
which only `mfsk-ffi` defines (JTTY has no registry entry to claim it).
`sync_scale` says how to read a sync threshold a caller sets
(`Tuning::sync_min`, `SearchTuning::score_threshold`), because the scales are
not the same number: `CostasAbsolute` (FT8; noise has no fixed value),
`BaselineNormalised` (FT4, and FST4 since #554: the spectrum is divided by a
fitted baseline, so noise sits at ~1.0 and any threshold below that admits
every peak), and
`SyncFraction` (WSPR, JT9, JT65, Q65: sync power over sync plus noise, in
0‥1, default `DEFAULT_SCORE_THRESHOLD` = 0.1).

The registry carries **no default search parameters** (#698: `DecodeDefaults`
and `sniper_max_cand_cap` went in 0.15.0; nothing but `default_params`' band
read them). A mode's defaults are `decoder::default_params(mode)`, the
`DecodeParams` every decoder, `AnyDecoder::with_defaults` and C's
`mfsk_params_init` start from. For the FT family its `Depth` decides the sync
threshold and candidate count ([§2.2](#22-decodeparams-and-depth)). The band
it sets:

| mode | band (Hz) | source |
|---|---|---|
| FT8, FT4 | 200-4000 | `jt9`'s command line (`jt9.f90:40-41`) |
| FST4 (all seven) | 600-1400 | the GUI's F Low / F High (`mainwindow_settings.cpp:481-482`) |
| FST4W (all four) | 1400-1600 | `jt9 -W`'s `-f 1500 -F 100` |
| WSPR | 1400-1600 | `wspr::search::default_search_params()` |
| JT9 | 200-4000 | `jt9::search::default_search_params()` |
| JT65 | 1000-2000 | `jt65::search::default_search_params()` |
| Q65 (all ten) | 200-3000 | `q65::search::default_search_params()` |

The scan modes' time window, score threshold and candidate cap start from
their own `default_search_params()` too.

Lookup:

* `by_id(ProtocolId::Q65)` — *every* entry sharing the family-level id.
  Q65 yields ten, FST4 five, others one.
* `by_name("Q65-60D")` — exact-match name lookup.
* `for_protocol_id(id)` — first entry sharing the id; convenient for
  the single-mode-per-family case.

The family / sub-mode distinction matters most for Q65: all ten
sub-modes share `ProtocolId::Q65` but live as distinct registry entries
because their NSPS, tone spacing and slot length differ.

The registry is built by an internal `protocol_meta!` macro in
`mfsk-core/src/registry.rs`; adding a protocol is one line per ZST plus
its display name.

### 8.2 The generic trait-surface checker

`tests/protocol_invariants.rs` runs one generic
`assert_protocol_invariants::<P>` over every wired ZST — 30 of them:
26 WSJT-family, plus `uvpacket`'s four — and pins ~25 trait-level
invariants, among them `FecCodec::N ≤ N_DATA × BITS_PER_SYMBOL` and the
`GRAY_MAP` length contract `[2^BITS_PER_SYMBOL, NTONES]`.

A new protocol gets one line there. MSK144 and JTTY do not appear,
because neither implements `Protocol` — that is an architectural
decision, not a gap to close.

---

## License

See [`LICENSE`](../../LICENSE) at the repository root. Every algorithm
here derives from WSJT-X (Joe Taylor K1JT and collaborators), and each
source file cites the `lib/*.f90` / `lib/*.c` it ports.

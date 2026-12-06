# mfsk-serve — manual

A resident process that decodes and encodes through `mfsk-core`. One JSON object per line in on stdin, one or more per request out on stdout.

> **A sample app.** It is `publish = false`, has no tag of its own, and was written to show how to hold decoders across slots from a program in
> another language. It reads and writes files and stdin/stdout only: no network, no authentication.
>
> **A host program, not `no_std`.** It uses `std` (files, clocks, `catch_unwind`), `serde_json` and `rayon`. A microcontroller does not run it: its firmware drives the library's cells-flow pieces (`CellsProducer`, `search_cells`, `CellsWorker`, `sic_passes_osd`) over its own memory, as `embedded-poc/rp2350-qemu` and the CoreS3 app do; `flow` here is for a small Linux board (`docs/notes/PROFILES.md`, class 2).

## 1. Why a resident process

A program that decodes one slot at a time can start a process per slot or keep one. A `Decoder` holds state between calls: the callsign hash
table, the two latest periods (FT8 a7), and a period's checkpoint state. A process per slot starts every slot with none of it, so a hashed
call heard in full a slot ago prints as `<...>`. This process keeps one decoder per mode for as long as it runs.

It is not, by itself, a speed-up. Measured on x86 (`qso3_busy.wav`, one thread): a warm process saves 10-21 ms of an 82-620 ms call
(`Depth::Fast` 82 ms, `Normal` 280 ms, `Deep` 620 ms). What the board costs is [#761](https://github.com/jl1nie/mfsk-core/issues/761), measured with
`bench` (section 5).

## 2. Install

```sh
cargo install --git https://github.com/jl1nie/mfsk-core --rev <commit> --profile dist mfsk-serve
```

`--profile dist` is a release build with fat LTO and one codegen unit: measured 3.6-5 % faster at every depth on an Apple arm64 core, the same output, a slower build (50 s against 14 s there). Not measured on a Raspberry Pi: a fat-LTO link needs more memory and time, and on a 1 GB board it may not finish; if it fails, install without `--profile dist` (the plain `release` profile).

`--rev` pins the build; without it the tip of `main` is built, which can hold changes that are not in a release yet. On a Raspberry Pi build
on the board with a 64-bit OS: on 32-bit ARM, rustc 1.100.0 offers NEON only as an unstable target feature (it warns that this will become an error). `RUSTFLAGS="-C target-cpu=native"` is allowed there; what
it buys has not been measured.

## 3. Commands

```text
mfsk-serve                                    serve requests from stdin until it closes
mfsk-serve decode FILE [--mode M] [--depth D] [--band LO-HI] [--flow F]    one request, answers on stdout
mfsk-serve bench FILE [--mode M] [--iters N]                    time the decoder on FILE
```

Every command takes `--threads N` (or the environment variable `MFSK_SERVE_THREADS=N`) to cap the decoder's worker threads; `0` or absent leaves rayon's default (every core, or `RAYON_NUM_THREADS`). On a board that also runs a radio controller, set it: the decoder uses the other cores for candidate-parallel work and for the three trials of `refine_dt`, and with `--threads 1` it stays on one core (same output; only the time changes).

`FILE` is a `.wav` (mono, 12 kHz, s16 or f32) or a `.raw` (s16le, mono, 12 kHz). `M` is a mode name as the library spells it (`FT8`, `FT4`,
`FST4-60`, `WSPR`, …), `FT8` by default.

## 4. The protocol

Every line is one JSON object. A request has `op` and may have `id`; every line answering it carries the same `id` (any JSON value, or none).
Requests are served in order, one at a time. A line that cannot be served gets one `error` line and the next request is served as usual.

### `decode`

| field | | |
|---|---|---|
| `mode` | required | mode name |
| `wav` | required | path; `.raw` is read as s16le, anything else as WAV |
| `depth` | | `fast`, `normal`, `deep` (the library's default, `deep`, when absent) |
| `band` | | `[lo, hi]` Hz (the mode's default band when absent) |
| `period` | | the period's index on the UTC grid; `prefix` needs it, and state that spans periods is used only when it is given |
| `budget_ms` | | stop taking candidates once this many milliseconds have passed |
| `learn` | | calls handed to `learn_callsign` before decoding |
| `prefix` | | `true`: the call is `Decoder::decode_prefix`, `wav` is the period so far; needs `period` |
| `samples` | | use only the first this many samples of the file, so a whole recording can be replayed at the checkpoints |
| `flow` | | FT8 only. `faithful` (the default: `Decoder<Ft8>`, the WSJT-X flow; `depth` sets its effort), or one of the cells flow's two MCU presets on the slot resampled to 8 kHz (P0's window path, P1's late path): `window` (30 candidates, the BP staircase, an OSD capped at 6: what a board has out before the slot's boundary) and `late` (the same with two subtraction passes: more decodes, about 1.5 times the work of `window` on a host). They take `band` and nothing else of the faithful call: `depth`, `prefix`, `budget_ms`, `learn` and `period` are refused. A hashed call shows as `<...>` (no hash table); the `done` line carries `flow` and no `candidates` or `budget` |

On the vendored `qso3_busy` slot (a host, one thread): `faithful` 21 messages in 0.75 s, `late` 13 in 56 ms, `window` 11 in 36 ms, the two cells flows' messages a subset of the faithful call's. The flows are for a small Linux board that has to answer inside the slot (`docs/notes/PROFILES.md`).

Depth, band and the other settings are those of this request; a request that leaves one out gets the default, not the previous request's.

Answer: one `row` per decoded message, then one `done`.

```json
{"id":7,"type":"row","mode":"FT8","text":"CQ EA2BFM IN83","freq_hz":2279.75,"dt_sec":0.105,"snr_db":-16.5}
{"id":7,"type":"done","rows":21,"candidates":161,"elapsed_ms":312.9,
 "budget":{"exhausted":false,"candidates_skipped":0,"stages_run":643,"cut_at_sync":null}}
```

`candidates` is how many candidates the call's first search kept (`SlotResult::candidates`; it is what was searched, not a recall figure). `budget`
is the library's `BudgetReport`. `elapsed_ms` is wall clock, for a person to read.

**Checkpoints.** With `prefix`, a call before a checkpoint returns no rows. FT8's are at 141 696, 162 432 and 180 000 samples; the decoder lists its
own (`AnyDecoder::prefix_points`). The call at the full length returns the period's complete set, the rows a whole-period call returns, in the
same order. Rows found by an earlier call of the period are in it again.

### `encode`

| field | | |
|---|---|---|
| `mode`, `text` | required | the message |
| `f0_hz` | required | the carrier: the frequency of tone 0 |
| `rate` | required | sample rate, 1 to 192 000 Hz |
| `out` | required | path; raw s16le samples are written there |
| `amplitude` | | peak of the s16 waveform (14 000 when absent) |

```json
{"id":"tx","type":"encoded","mode":"FT8","text":"CQ JA1ABC PM95","hashed_calls":["JA1ABC"],"samples":606720,"out":"/tmp/tx.raw"}
```

`text` is the message as the receiver will print it. The waveform is one frame from sample 0; placing it in the period (0.5 s after the boundary for
FT8) is the caller's. `hashed_calls` are what the message sends as hashes; the process hands them to its decoder (`learn_callsign`, WSJT-X's
`record_tx_hashes`), so a reply that refers to them resolves.

### `error`

```json
{"id":4,"type":"error","error":"unknown depth \"warp\" (fast, normal, deep)"}
```

A request line that is not JSON has no `id`. A request that panics inside the library is answered with an `error`, and that mode's decoder is dropped
(built again, empty, on its next request), because its state is unknown after a panic.

### Slot steps, the transmit stream and the lanes

`mfsk-serve` runs three **lanes** at once: `batch` (`decode`, `encode`, `resample`), `slot` and `tx`. A request waits only behind the requests of its own lane; an answer's lines are written together; answers of different lanes arrive in the order they finish, so match them by `id`. (`Server::handle`, used by `mfsk-serve decode`, is the one-lane form.) On a Pi Zero 2 W, one core: a `tx_read` every 20 ms stayed within 10 ms while `slot_emit` (about 270 ms) and `slot_sic` (about 350 ms) ran; in one lane it was up to 549 ms late.

| op | request | answer |
|---|---|---|
| `slot_open` | `peak` (i16 counts: the cells' gain shift), `mode`, `qso` (FT8: the operator's QSO, below), `ap` (FT8: the blind CQ AP step, default false) | `done` |
| `slot_feed` | `samples` (8 kHz mono s16le, base64) | `done` (`filled_rows`) |
| `slot_emit` | | `row`s (`where":"emit"`), `done`; an error before 174 rows are in |
| `slot_sic` | `staged` (default true: start from the emit's decodes, if there was an emit) | `row`s (`"sic"`, `"ap"`), `done` (`partner`) |
| `slot_finish` | | `row`s (`"tail"`), `done` |
| `tx_open` | `text`, `mode`, `f0_hz`, `amplitude`, `rate` (default 48000) | `tx` (`samples`, `open_ms`) |
| `tx_read` | `n` samples | `audio` (`data` base64 s16le, `remaining`) |
| `resample` | `wav` (12 kHz), `out` (raw 8 kHz s16le) | `resampled` (`samples`, `peak`) |

`mode` (`FT8`, the default, or `FT4`) on `slot_open` and `tx_open`. FT4: a 7.5 s slot, the cells flow at 8 kHz; `slot_emit` decodes the candidates whose rows are in; `slot_sic` subtracts what is decoded so far from the audio (one amplitude a symbol, linear between the symbols' centres; for a decode at +10 dB or more the frame's start is refined first, so a weak station under a loud one is found: section 24) and searches the residual again (`staged` has no meaning: it always starts from the decodes so far); `slot_finish` decodes the rest and, after a `slot_sic`, makes one more such pass. On `ft4_mult` n30 (ten slots, 30 stations each) on a Pi Zero 2 W in real time: 126 messages without the SIC steps, **196 with**, none that the slot does not hold; `slot_sic` 173 ms and `slot_finish` 192 ms (medians), the last decode 1.12 s before the slot's end (`docs/notes/FT4_CELLS_DESIGN.md` section 23); the reply's waveform (a different form from FT8's) streams as FT8's does. The caller holds the slot's clock. Drivers: `apps/serve/examples/slot_driver.py`, `tx_stream_test.py`.

FT8's `slot_sic` runs three passes of the subtraction over the whole slot (the third at most 8 candidates). Called with no `slot_emit` before it at 13.4 s (`slot_driver.py`'s default; `--staged`: the emit at 14.1 s and the SIC at 14.2 s): on the 60 real slots 1 279 of `jt9`'s 1 458 (87.7 %, host model), and on live IQ on a Pi Zero 2 W (7041 kHz, busy) `slot_sic` 0.77 s at the median, done at 14.30 s at worst (`docs/notes/FT8_REPLY_TIMELINE.md` section 8.10). At 13.6 s, on the same slots on the Pi in real time: 1 284 (88.1 %), 20 messages beyond it, the last decode 664 ms before the slot's end (median); staged, 1 290 and 23, the last decode 109 ms before the end (section 8.9).

**The AP of the partner's reply (FT8).** `slot_open`'s `qso` is `{"mycall", "call", "stage", "freq_hz", "dt_sec"}`: the operator's and the partner's calls (both standard; a hashed or compound call is refused, it has no fixed bits to lock), what the partner is expected to send (`replying`: a report or grid; `rogers`: `RRR`, `RR73`, `73`; `signoff`), and where it was last heard (a decode's `freq_hz` and `dt_sec`). For that slot the candidates near the partner get the AP passes in every round, and after `slot_sic` and `slot_finish` the partner's own candidates are decoded with it (rows `"ap"`; `done`'s `partner` is how many that pass decoded, returned before or not). On the 60 real slots with a reply added (`ap_busy_cells`, this SIC): `RR73` at -22 dB decoded 53 % without and 79 % with it, `-15` 48 % and 69 %; 25 Hz from the strongest station 0-6 % without, 4-19 % with; no false accept in 180 slots a stage; the pass costs 0.1 % of the SIC at the median (`docs/notes/FT8_REPLY_TIMELINE.md` section 8.10). `ap` (the blind CQ AP step on every candidate the staircase fails) is off by default: on a Pi it made the SIC 0.77 -> 1.20 s for one decode more in eleven busy slots.

## 5. Measuring a board

```sh
mfsk-serve bench qso3_busy.wav --iters 6
```

For each depth: `whole #i` is a whole-period call, `#0` cold (the first call of a process, which is what a process per slot pays every slot), then
`prefix period i` is the same period fed in at the decoder's checkpoints, one time per checkpoint. The figures are wall clock on the machine that runs it.

What a reply needs is the time after the period ends: a reply is due when the transmit audio starts, 0.5 s after the boundary for FT8. For
`decode_prefix` that is the last figure of a line; for a whole-period call at `Fast`, all of it. Run it on the board and read those against 0.5 s. Where the time of a call goes, by stage, and how to read it: [`docs/notes/FT8_SLOT_PROFILE.md`](../notes/FT8_SLOT_PROFILE.md). The
earlier checkpoints have the time to the next one (1.7 s from A to B, 1.5 s from B to the end for FT8).

## 6. Limits

- 12 kHz audio only; a file at another rate is refused rather than resampled.
- One request at a time. The decoders are not shared between processes; start one process per independent stream if you need two.
- `period` is what the caller says it is: the process has no clock.

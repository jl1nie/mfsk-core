# FT8 timeline from the protocol, and the reply budget

Written 2026-12-04 after the same sum was got wrong several times in one session (Zero 2 W, `PROFILES.md` class P2). **Read this before
writing any figure of the form "the decode finishes N ms after the slot's end" or "the reply deadline is X".** It derives the budget from the
protocol's constants alone; every implementation (WSJT-X's GUI, the CoreS3's pipeline, the cells flow's emit point) is a separate fact that
sits on top of it and is listed in section 5 so that it is not mixed in.

## 1. The mistakes this note exists to stop

1. **Adding a batch time to the slot boundary.** `pi3_sweep` decodes the whole slot at once. Its milliseconds are an upper bound on the work, not
   "the time after the end": a streaming decoder builds its store during reception, starts its search at an emit point before the end, and has only a
   tail left after it (CoreS3, `FT8_WINDOW_AND_COARSE_DESIGN.md` section on the timeline: about a third of the work lies after the end).
2. **Starting the clock at 15.0 s.** The partner's last symbol arrives at 13.14 s + DT, not at the boundary. The last 1.86 s of the period hold no
   symbol of a DT = 0 partner.
3. **Taking an implementation's deadline for the protocol's.** WSJT-X's GUI commits the next message at the boundary; the protocol only requires the
   audio to start 0.5 s after it. Which one binds a given design is a separate question (section 5).
4. **Quoting one emit position.** `FT8_WINDOW_AND_COARSE_DESIGN.md` gives the cells flow's emit as 0.65 s, 0.81 s and about 0.9 s before the end in
   three places (measured at different stages). It is an implementation parameter: look up the build you mean.

## 2. The protocol's constants (as the crate has them)

| quantity | value | where |
|---|---|---|
| T/R period | 15.0 s | `ft8/mod.rs:116` (`T_SLOT_S`) |
| audio start after the period boundary, DT = 0 | 0.5 s | `ft8/mod.rs:117` (`TX_START_OFFSET_S`) |
| symbols | 79 | `ft8/params.rs:10` (`NN`) |
| symbol | 0.16 s (1920 samples at 12 kHz) | `ft8/params.rs:64` (`SYMBOL_DT`) |
| signal | 12.64 s (79 x 0.16; `NZ` = 151 680 samples) | `ft8/params.rs:14` |
| DT accepted for a given candidate | -2.5 .. +3.0 s | `decoder/frame.rs:259` (an implementation range, not the protocol's) |

## 3. The timeline (t = 0 is the start of the period in which the partner transmits)

| t | what |
|---|---|
| 0.5 + DT | the partner's first symbol |
| **13.14 + DT** | the partner's **last symbol** has arrived (0.5 + 12.64) |
| 15.0 | the next period begins (the period in which we reply) |
| **15.5** | our reply's audio begins (nominal, DT = 0) |

## 4. The reply budget

From the partner's last symbol to our audio start:

```text
available  =  15.5 - (13.14 + DT)  =  2.36 s - DT
slack      =  2.36 s - DT - D - E - L          must be >= 0
```

- **D** the decode, from the moment the partner's last symbol is in the store. Use the batch time as a **worst case** (everything after the last
  symbol); a streaming decoder does part of it earlier.
- **E** the encode of the reply (pack, LDPC, GFSK synthesis).
- **L** the output chain: audio buffer, the USB audio class, the rig's PTT / VOX turnaround. **Rig-specific, measured per rig.**
- **DT** the partner's: its clock error. A partner 1 s late has 1.36 s, not 2.36 s.

The 15.5 s is the nominal start. A receiver tolerates a late start (the crate accepts DT up to +3.0 s), so it is a soft bound; but a start `d` seconds
late ends at 13.14 + d + DT and leaves the period at `d` = 1.86 s - DT, so the tolerance is not unlimited. *The softness is my reading of the
decoder's range, not something the protocol states.*

## 5. What is not the protocol (implementation facts, kept apart)

- **WSJT-X's GUI** takes the message from the auto-sequencer **at the boundary** (`mainwindow.cpp:4657-4663`; `EMBEDDED.md`, "The transmit period,
  as WSJT-X defines it"). A decode after 15.0 s cannot change what that GUI sends in this period.
- **A VOX-keyed sender** (the CoreS3 with the IC-705) has no PTT step; the message is needed when the audio starts. The owner's 2026-09-21 reading:
  *the reply deadline is the audio start*. `FT8_WINDOW_AND_COARSE_DESIGN.md` (the consequence for `PROFILES.md`) says the same.
- **The cells flow's late path** needs the whole slot because of how the board builds its store; that is why it starts at the boundary there. A
  decoder that can decode from the signal's end has no such constraint.
- **Where the docs disagree** (not edited here, for the owner): `PROFILES.md` section 0 and `CORES3_FT8_SLOT_BUDGET.md` section 1 say the reply
  deadline is the boundary; this note and the design note above use the audio start. Which one a given product takes depends on how it keys the rig.

## 6. Worked example: Raspberry Pi Zero 2 W, the cells flow alone (measured 2026-12-04)

Board: Zero 2 W Rev 1.0, Raspberry Pi OS Lite arm64 (trixie, image 2026-12-03), 4 x A53 at 1 GHz, governor `performance`, one core (`taskset -c 0`,
`RAYON_NUM_THREADS=1`), no throttling (49.4 C at most). Binary: `pi3_sweep` for `aarch64-unknown-linux-gnu`, `--features full,cells-flow,internal-testing`
(commit `b89a92a9`). Corpus: 60 slots, the 22 recordings and the 38 of `20m_busy` of ft8_lib (`kgoba/ft8_lib` `9fec6ca3`, 12 kHz). Slot 1 left out of the
statistics (59 slots).

| config | median | p90 | max | decodes of the 60 | same message set as x86 |
|---|---|---|---|---|---|
| `cells:p0_late` | 488 ms | 516 ms | 524 ms | 1 198 | all 60 slots |
| `cells:sic2osd` | 711 ms | 783 ms | 835 ms | 1 225 | all 60 slots |
| `cells:sic3osd` | 1 069 ms | 1 187 ms | 1 249 ms | 1 239 | all 60 slots |

The same, against the budget (D = the maximum above, the worst case; E and L still to be taken off the slack):

| config | slack, DT = 0 (2.36 s - D) | slack, DT = +1 s |
|---|---|---|
| `p0_late` | 1.84 s | 0.84 s |
| `sic2osd` | 1.52 s | 0.52 s |
| `sic3osd` | 1.11 s | 0.11 s |

Faithful `Decoder<Ft8>` on `qso3_busy`, one core: Normal 9.55 s, Deep 14.7 s. Against 2.36 s it is not a reply decoder (it is a logger's); four threads
give 1.17x / 1.13x (`PI3_JT9_GAP.md` section 13 had already corrected the 60-80 % the earlier notes assumed). What the cells flow recovers, against the
faithful pipeline and with or without the SIC, is measured in section 7 on today's build (the 60-slot percentages of `PI3_JT9_GAP.md` section 1 are older: section 7 says why).

### The window path in time (`pi3_stream`, 2026-12-04, the same board and corpus, one core)

The table above is the batch worst case. `mfsk-core/examples/pi3_stream.rs` runs the cells flow's **window path as it streams**: the audio arrives in 100 ms chunks, the
producer builds the store, the search starts at the emit (row 174, 14.101 s, about 0.9 s before the end), only the tail is left after the end. It is a virtual-time,
one-core model driven by measured costs (a piece of work starts when its input has arrived and the core is free; nothing sleeps), so a slot takes its compute time.

| piece of work (60 slots) | median | p90 | max |
|---|---|---|---|
| producer, the slowest 100 ms chunk of a slot | 0.6 ms | 0.7 ms | 1.0 ms (no backlog: 0 ms in every slot) |
| the emit (search + ready candidates), starts at 14.101 s | 38 ms | 52 ms | 65 ms |
| **the tail, after the slot's end = the window path's `post_slotend`** | **58 ms** | 71 ms | **85 ms** |

- The window path's result is complete **15.06 s into the period (median), 15.09 s at worst**: 0.41 s before the 15.5 s audio start is left for E and L (section 4).
  Against a *boundary* deadline (15.0 s, section 5) the tail's decodes miss it by 58 to 85 ms.
- Where the 986 decodes of the 60 slots come from: the emit 380 (39 %, done about 0.86 s before the end), the tail 572 (58 %), the OSD pass 34 (3 %).
- Pi and x86 give the **same message set on every slot**; the streaming flow and the batch `cells:p0_window` differ by **one decode** (986 against 985).
- For the same `qso3_busy` the Pi costs 11 x (emit), 16 x (tail) the x86 host's: about 13 x in all. The batch `p0_window` (0.24 s) is the production (about 0.1 s over
  the 150 chunks, spread over the reception) plus these two; reading it as the time after the end overstates it four- to five-fold.
- **Not modelled**: the board's `Finalize` (SNR baseline, QSO hand-off, UI: 100-130 ms on the CoreS3), the late path, the resampler (the 8 kHz audio is
  made before the clock), a second core; the gain shift is the slot's own peak. `Finalize` adds to the tail: measure it before quoting the margin. The AP pass is below.

#### The QSO-context AP pass in the stream (`pi3_stream` with `cells-ap`, same board, corpus and day)

`CellsWorker::decode_partner` (`PI3_JT9_GAP.md` sections 22-24) runs on the same core as soon as every row it reads is written. Two measurements; the stations of the 60 slots
play the partner (`TO FROM x` with standard calls: `TO` the operator, `FROM` the partner, at the place it was decoded at; 516 stations, stage `Replying` for 384 and `Rogers` for 132).

| | median | p90 | max |
|---|---|---|---|
| the pass's cost, one partner, complete store, nothing known (`Q`) | 0.7 ms | 22 ms | 80 ms (`Replying` max 44 ms, `Rogers` 80 ms) |
| recovers the station's own message by itself (`Q`) | 516 of 516 | | |

- **That recovery is an easy test**: these are stations the regular flow already decoded, aimed at at their own place. It says the pass costs little and loses nothing it should
  find; it does not say how much it adds below the regular flow's threshold (`PI3_JT9_GAP.md` sections 22-23 have that on the host, and the false accepts of the locks).
- The distribution is heavy-tailed: most passes end at once (the BP succeeds early on a strong signal), a few cost tens of ms. The CoreS3's 245-248 ms for one partner (section 35 of
  `FT8_WINDOW_AND_COARSE_DESIGN.md`: 9 BP calls, 252 passes) is such a case; it was not reconciled with these figures.
- **In the stream** (`P`): the partner is the decoded station with the **latest DT** of each slot (59 slots; DT median 1.65 s, up to 2.45 s), the hardest case: its rows are not
  written until about the slot's end. The pass was ready 205 ms (median; 725 ms at most) after that station's last symbol, **done 275 ms (median; 749 ms at most) after it, which is
  60 ms (median; 117 ms at most) after the slot's end**; 42 of the 59 finished after the end. The window path **and** the pass are complete **15.06 s (median), 15.12 s (worst)**
  into the period: 0.38 s of the 15.5 s audio start is left for E and L. For 13 of the 59 the pass added a decode that was not yet in hand when it ran.
- A partner with an ordinary DT (a few tenths of a second) is ready at the emit (about 14.1 s), the pass costs the above, and it is done about 0.9 s before the end
  (`qso3_busy` on the x86 host: the partner at DT 0.38 s is done 892 ms before the end). That case was not run on the Pi.

How to repeat it:

- Cross-build in a container with `gcc-aarch64-linux-gnu`, glibc target (not musl: the malloc differs). The host's `~/.cargo/config.toml` may force
  `clang` and `mold` for x86_64; override the host linker and rustflags with the `CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_*` variables, use a separate
  `CARGO_TARGET_DIR`.
- **`pi3_sweep` skips a fixed 44-byte WAV header** (`pi3_sweep.rs`, `load`). Nine of the 22 ft8_lib recordings have a 202-byte header: rewrite them
  with a 44-byte header (audio unchanged) in a copy, or the first 79 samples are header bytes.
- One configuration, one run (the decodes are bit-defined: a second run only repeats the time).

### E and the tail taken apart, and what was done about E (Pi Zero 2 W, one core, 2026-12-04)

`examples/encode_time.rs` (E) and `pi3_stream`'s `B` lines (the tail's parts; the library's part of the board's `Finalize`, not charged to the model's clock). 60 slots; the window path alone, and the SIC at 14.0 s with the OSD at once.

| the tail after the slot's end (ms) | window path: median / p90 / max | SIC 14.0 s, OSD at once: median / p90 / max |
|---|---|---|
| `finish_window` + `into_store` | 0.0 / 0.0 / 0.0 | 0.0 / 0.0 / 0.0 |
| search + merge | 23.1 / 23.5 / 23.7 | 23.3 / 23.6 / 23.9 |
| the candidates' decodes | 21.9 / 36.1 / 52.1 | 28.8 / 63.0 / 89.5 |
| the OSD pass | 14.5 / 15.1 / 15.7 | (the OSD is at once) |
| **the tail** | **59.5 / 72.3 / 89.9** | **52.0 / 86.1 / 112.3** |
| `Finalize`, the library's part: `SnrBaseline::new` / `apply` over the decodes | 2.9 / 0.4 | 2.9 / 0.0 |

The search + merge is a fixed 23 ms (it does not depend on the candidates). The library's part of `Finalize` is 3 ms: the board's 100-130 ms is the UI, the list and the storage, outside the library.

**E (encode + the waveform at 48 kHz mono 16-bit, what a USB audio class output takes), before the change:** encode (pack + LDPC) **0.14 ms**, the waveform at 12 kHz 22.2 ms, **at 48 kHz 94.6 ms**: 44 and 34 times the host's (0.50 ms, 2.76 ms; the estimate was 13 times). Not a slow spot: 60 M instructions a call (callgrind: the per-symbol `dphi` array with a bounds check and a branch for every one of the 79 x 3 x `nsps` additions 37 %, the sample loop 35 % (the integer NCO and its degree-9 polynomial: no libm), the `f32` buffer and the second pass to 16 bits 11 %, the pulse table 1 %), at 1.6 ns an instruction, which is `PROFILES.md`'s 1.0-1.5 ns for an A53.

What was done, in order, each **bit for bit** the old samples (the old implementation kept as a reference in `gfsk.rs`'s tests: `f32` and `i16`, six shapes, the edge cases `nsym` = 1 and 2, any chunk size):

| E on the critical path (Pi, median of 20, two runs) | |
|---|---|
| before | 94.7 ms |
| the `dphi` array replaced by a per-symbol row (a plain loop over three slices for the 77 inner symbols) and the 16-bit scale inside the loop (`synth_scaled_i16_into`) | **50.4 ms** (-47 %; host 2.76 -> 1.41 ms, instructions -38 %) |
| the waveform as a stream (`GfskI16Stream`, `engine::tx::synthesize_i16_stream`): the encode and the first 20 ms chunk (960 samples) lie before the audio; the other 57 ms of work is done while it plays (12.64 s: 0.45 % of the core) | 2.04 ms |
| the pulse, `dphi_peak * pulse` and the ramps made once per configuration (`SynthTables`, with `std`) | **0.65 ms** (0.80-0.96 ms in the process's first call) |

With E = 0.65 ms the reply's slack is the section 8.5 figure: all work done 15.14 s at the latest, **0.36 s of the 15.5 s audio start left for L** (the output chain, rig-specific, not measured). The streaming form needs the transmitter to ask for the audio in chunks (a USB audio output FIFO every 20 ms); the CoreS3's TX builds the whole buffer (`decode_pipeline.rs`): moving it to the stream is the board's change, **not made**.

**More cores, measured and not taken.** The same six slots, one thread against four, on the host: faithful `deep:off` 2.10 -> 1.89 s (**1.11 x**), `normal:off` 1.25 -> 1.12 s (1.12 x), cells `sic2osd` 0.25 -> 0.25 s (1.00 x); the Pi's 1.17 x and 1.13 x are the same: the faithful SIC subtracts each decode before the next candidate is tried (`ft8b.f90`), so the parallel part is small (Amdahl), and a second thread is not a Pi problem. Using the four cores of a Zero 2 W would also take them from the late path and the system's processes: the plan is the computation and the timing, not the cores.

### The slot flow run in real time through `mfsk-serve` (Pi Zero 2 W, one core, `taskset -c 0`, 2026-12-04)

`mfsk-serve`'s slot steps (`slot_open/feed/emit/sic/finish`, `tx_open/tx_read`; `apps/serve`) and the Python drivers in `apps/serve/examples/` run the flow on the slot's clock with the audio from a file in 100 ms chunks: no rig, no sound card. It measures what a program around the library costs (JSON lines, base64, Python), not the output chain L.

- **One slot, `qso3_busy`, real time** (staged SIC at 14.2 s): 16 decodes; emit 256 ms, SIC 335 ms (unstaged, from 14.0 s: 566 ms), tail 17 ms; the last decode in hand at 14.695 s (305 ms before the slot's end), the work done at 15.018 s. A `slot_feed` round trip is 1.2 ms (median), `tx_open` + the first 960 samples 3.1 ms. The JSON / base64 / Python cost per call is 1-2 ms.
- **The reply read every 20 ms (960 samples at 48 kHz) for the 12.64 s of a frame while a slot runs** (`tx_stream_test.py`, 632 reads, the receiver's emit and SIC inside the frame): how late an answer came after its tick.

| arrangement | median | max | later than 20 ms |
|---|---|---|---|
| transmit alone | 0.5 ms | 1.3 ms | 0 |
| one lane (every request in order; the first `mfsk-serve`) | 0.6 ms | **549 ms** | 30 |
| two processes | 0.6 ms | 4.5 ms | 0 |
| two processes, the receiver niced 10 | 0.6 ms | 2.9 ms | 0 |
| **one process, three lanes** (`batch` / `slot` / `tx`; what `mfsk-serve` is now) | 0.8 ms | 10.0 ms (7.1 on a second run) | 0 |

  A request waits behind a 335 ms SIC in one lane, so the refill of an audio device's buffer must not share a lane with the slot steps. The operating system's scheduler does the rest on one core. Not measured: the same with the device's own timing (ALSA), and with the Pi's other load.
- **FT4** (`mode: "FT4"`, the WSJT-X recording at 8 kHz, real time, two runs): 13 decodes, emit at 5.9 s 75 ms, tail 30 ms, the work done at 7.531 s of the 7.5 s slot. The reply's waveform streams as FT8's does (`Ft4I16Stream`, bit for bit the batch at 12 and 48 kHz in any chunking): `tx_open` 0.9 ms, with the first 960 samples 2.5 ms (FT8: 1.6 and 3.8 ms); made whole at once it was 24 ms.
- **All 60 slots in real time, one process, one core, staged SIC at 14.2 s** (`slot_corpus.py`, one run, 15 min; 43.5 C, no throttling): reference hits **1 208 / 1 458 = 82.9%** (the virtual-time model's 82.9%), 20 messages beyond the reference. Medians (p90, max): emit 106 ms (159, 269), SIC 453 ms (496, 574), tail 40 ms (72, 92); `slot_feed` worst round trip per slot 1.7 ms (2.2, 6.8). The latest chunk was 379 ms behind its time at most per slot (median; max 477 ms: the chunks queue behind the emit and the SIC and catch up). **The last decode was in hand 318 ms before the slot's end** (median; p90 269 ms before; 2 of 60 slots had a decode after the end, the latest 43 ms after); the slots' work ended 42 ms after the end (median; max 93 ms: the tail on the last chunk). The L budget is what is left before 15.5 s less the reply's encode: not measured here (no output chain).

## 7. What the cells flow recovers, against the faithful pipeline, and the SIC (measured 2026-12-04)

The 22 recordings of ft8_lib with `jt9` v3.3.0-beta6's output as the reference (`mfsk-core/tests/fixtures/ft8_lib_jt9_beta6.tsv`: 402 decodes). x86 host, one thread, today's
build (`full,cells-ap,internal-testing`; the cells flow's message sets equal the Pi's, section 6). A reference is **hit** when the same message (whitespace normalised) is decoded in
its slot; **extras** are decodes outside `jt9`'s list (not shown to be false: the reference is one decoder's list).

| configuration (`pi3_sweep`) | hits of 402 | extras | host ms a slot | on the Pi (one core) |
|---|---|---|---|---|
| cells, 1 pass + OSD, **no SIC** (`cells:sic1osd`) | 278 (69.2 %) | 3 | 23 | |
| cells, **SIC 2 passes** + OSD (`cells:sic2osd`) | 325 (80.8 %) | 8 | 39 | 0.71 s median (60 slots) |
| cells, SIC 3 passes + OSD (`cells:sic3osd`) | 327 (81.3 %) | 8 | 50 | 1.07 s median |
| cells `p0_late` (30 candidates, SIC 2 passes) | 316 (78.6 %) | 7 | 26 | 0.49 s median |
| cells `p0_window`, **the window path** (1 pass, no SIC) | 270 (67.2 %) | 2 | 15 | 0.24 s (`qso3_busy`, batch) |
| faithful Normal, AP off | 377 (93.8 %) | 2 | 142 | 9.55 s (`qso3_busy`) |
| faithful Deep, AP off | 389 (96.8 %) | 4 | 272 | 14.7 s (`qso3_busy`) |

- **The SIC is the lever**: 1 to 2 passes is **+11.6 points** (278 to 325); the third pass adds 0.5. The cells flow is at its plateau at two passes (`PI3_JT9_GAP.md` section 1: 60, 100
  or 300 candidates and 3 or 4 passes give the same decodes).
- **The SIC subtracts decoded signals from the audio and searches the residual.** On the board it is the **late path**, started after the slot's end on a second core. **The window
  path is one pass, no SIC** (67 %). Section 8 measures what the SIC costs on the Pi (0.31 s after the end, **not** the 0.5-0.7 s of the batch figures in the table above, which also
  build the cells) and shows that **it can start before the slot's end, for about one point of recall**.
- **Against the faithful pipeline**: the cells flow with the SIC is **13 points under Normal and 16 under Deep**; the window path is 27 under Normal. The faithful pipeline gives the
  same hits on the Pi as on the host; it does not fit the reply budget (section 4).
- **Why the 60-slot figures of `PI3_JT9_GAP.md` section 1 (88-90 % for the SIC) are higher than these**: they used a cells flow that ran the blind-CQ AP rung the board does not have
  (section 21 of that note: this build lacks it), and the reference of the 38 busy slots was ft8_lib's own list, which is incomplete (936 entries against the 1 056 `jt9` finds: section 7.1).
- **Not shown**: precision beyond the extras count (the 22 recordings' extras are 2 to 8 a configuration; a phantom guard is `tests/`'s job, `CLAUDE.md` section 4); the busy 38's recall is in section 7.1.
### 7.1 All 60 slots, with `jt9`'s references for the busy 38 too (2026-12-04)

`scripts/jt9_reference_tsv.py` makes a reference file from `jt9` (the beta6 binary of `scripts/build_jt9_upstream.sh`, `-8 -d 3 -L 200 -H 3000`, the command of the 22 recordings' fixture); it reproduces
`ft8_lib_jt9_beta6.tsv` row for row (402 of 402). New fixtures: `mfsk-core/tests/fixtures/ft8_lib_busy_jt9_beta6.tsv` (the 38 `20m_busy` recordings of ft8_lib `9fec6ca3`: **1 056 decodes**, 18-34 a recording; the wavs
are not vendored) and `qso3_busy_jt9_beta6.tsv` (21 decodes: the faithful pipeline's 21 exactly). The 60 slots have **1 458 references** (402 + 1 056). Hits against them (the stream rows: Pi, one core; the batch rows and
the faithful ones: x86 host, the same message sets):

| configuration | 22 recordings (402) | busy 38 (1 056) | **all 60 (1 458)** | extras (22 / 38) |
|---|---|---|---|---|
| window path (emit 14.1 s + tail), stream | 270 (67.2 %) | 709 (67.1 %) | **979 (67.1 %)** | 2 / 5 |
| early SIC at 14.5 s, OSD capped (the board's), stream | 314 (78.1 %) | 865 (81.9 %) | 1 179 (80.9 %) | 7 / 8 |
| **early SIC at 14.0 s, OSD at once, stream** | 323 (80.3 %) | 876 (83.0 %) | **1 199 (82.2 %)** | 7 / 13 |
| SIC at 15.0 s, OSD at once, stream | 325 (80.8 %) | 878 (83.1 %) | 1 203 (82.5 %) | 8 / 13 |
| batch `p0_late` / `sic2osd` / `sic3osd` | 316 / 325 / 327 | 866 / 878 / 890 | 1 182 (81.1 %) / 1 203 (82.5 %) / 1 217 (83.5 %) | 7-8 / 9-14 |
| faithful Normal, AP off | 377 (93.8 %) | 999 (94.6 %) | **1 376 (94.4 %)** | 2 / 14 |
| faithful Deep, AP off | 389 (96.8 %) | 1 032 (97.7 %) | **1 421 (97.5 %)** | 4 / 16 |

**The faithful pipeline against the busy 38 is now a CI gate** (`tests/ft8_busy_recordings_vs_jt9.rs`, the recordings vendored in `embedded-poc/assets/ft8_lib_busy/`): Deep with the AP finds 1 050 of the 1 056, six known
misses (four overlapped signals, two not; section 7.2), with a fresh decoder a recording and the hashed calls read blind (the AP-off 97.5 % above is a measurement setting, not what the gate runs).

The busy slots are not harder for the cells flow than the 22 recordings (83.0 % against 80.3 % at 14.0 s); the window path is 67 % in both. The recommended configuration (the SIC at 14.0 s, the OSD at once) finds
**82.2 % of `jt9`'s 1 458, against the faithful Normal's 94.4 %**. The extras of the busy slots (13 for the stream row, 14-16 for the faithful ones) are decodes `jt9` does not list.

### 7.2 Where the faithful pipeline differed from `jt9` on the busy slots: five divergences found and fixed (2026-12-04, issue #780)

Before: the faithful Deep (AP, a fresh decoder a recording) found 1 050 of `jt9`'s 1 056 on the 38 busy recordings (section 7.1, the gate `tests/ft8_busy_recordings_vs_jt9.rs`) and 13 decodes `jt9` lacks. **After the five fixes below: 1 056 of 1 056 under `jt9`'s default MyCall (`K1ABC`, `lib/jt9.f90:127`: the reference was made with it), 1 055 without a MyCall, and 4 extras** (each attested). The method: `jt9`'s own trace (the `v3.2.0-rc1-trace` build with `ft8_trace.dat` and `resid_<nzhsym>_<pass>.bin`, plus dumps added to the build: the residual at the start of the final stage, the `idt` of every `subtractft8`, `ft8b`'s stage A/B/C values) against this crate's, **stage by stage on the same input**; where the two agreed on `jt9`'s own input the stage was cleared, and the first stage that did not was read against the Fortran.

**What was cleared** (each shown on `jt9`'s own input): the coarse search (`sync8`: the candidate lists, scores and the dedupe agree, `coarse_sync` on `jt9`'s residual gives `jt9`'s list); the symbol spectra; the LLRs (identical to 0.00 on a decode `jt9` makes); BP, AP and OSD; the subtraction itself (fed `jt9`'s decode list in `jt9`'s order, this crate's `subtract_tones_lpf` leaves a residual within 0.1 dB of `jt9`'s on average, the `idt` of the 25 refined subtractions of `test_06` agree to 1-3 samples of 12 kHz); and the residual at the start of the final stage (0.2-0.3 dB, but for `LU5HA UA9TK R-20`, a real signal this crate decodes at checkpoint A and `jt9` does not).

**The five divergences** (all ported from the Fortran; the host faithful path):

1. **`ft8b.f90` stage 3 takes the baseband again at the refined frequency** (`ft8_downsample(dd0,.false.,f1,cd0)` after the peak-up, then the +-4 idt search on it with no tweak). This crate kept the old baseband and tweaked the reference waveform (a speed-up its comment called "the same as WSJT-X"). The two agree to the filter's edge and differ where the correlation is a tie: `test_06` `ZY50Y` at 1 002.6 Hz, DT 0.830 against `jt9`'s 0.825 on the same residual (the blind OSD decodes only at 0.825). `refine_fine::fine_refine_3stage_redownsample`; the boards' `fine_refine_3stage` is unchanged.
2. **`NP2=2812`** (`ft8b`, `sync8d`, `ft8_a7`, `ft8c`): a Costas block or symbol reaching sample 2812 of the 3200-sample `cd0` counts for nothing (`i1+31.le.NP2-1`), so a signal starting later than about 0.9 s loses its last blocks in `jt9`'s fine sync and its last symbols in its LLRs. This crate used the buffer length. The largest of the first four: `test_06` `BD8NBG` and 5 of the 13 extras (a late candidate refined onto another local maximum, `SP4TXI` at 2 518.25 Hz against `jt9`'s 2 518.75, and its leftover was subtracted at the wrong frequency).
3. **`subtractft8.f90`'s DT refinement scores the frame only** (`x=0.; x(i)=dd(j)` for the frame's samples, then the band power of the FFT of `x`). This crate took the FFT of the whole slot (a divergence marked at the #761 review, "left as it is: changing it changes results"), so the other signals added cross terms to the three trials' scores and the parabola's vertex moved (`test_06` `CQ DG0OFT JO50`'s re-found leftover: 446.875 Hz against `jt9`'s 447.375).
4. **`sync8.f90` reports the integer-lag DT** `(jpeak-0.5)*tstep`; it has no `peakup` (that is `subtractft8`'s, and this crate's comment named it wrongly). This crate interpolated the candidate DT with a parabola, which moves `ft8b`'s start `nint((xdt+0.5)*200)` by a sample. `test_12` `JO1LVZ PD1PDR JO21`: from DT 0.74 it refines to 2 713.625 Hz and decodes, from the interpolated 0.744 to 2 713.125 Hz and does not. **Only the host faithful pipeline takes it** (`coarse_sync_lag_dt`); `coarse_sync` and the gated and cells searches keep the interpolated DT, because the boards' decode has no fine sync after the search (a 40 ms lag against a 160 ms symbol). Gave `JO1LVZ` and 4 of the 8 extras that were left.
5. **The residual is `f32`** (`jt9`'s `dd` is `real`; this crate's was `i16`, truncated after every subtraction, 25 or more of them in a slot). The two residuals differed by about 1 LSB rms (even over the frame and the bins; in `test_04`'s band 750-830 Hz), and the last three misses were decisions that flip on that: `test_04` `ZL2OK` (BP, 17 hard errors; `sync8` offers a bin's second peak only where the global maximum is not the narrow window's, and on the `i16` residual it was not offered), `test_37` `CQ SV2BRA KN10` (blind-CQ AP + OSD, 24 hard errors, LLRs differing by at most 0.09) and `OR7EG OM7OM JN98` (lost with it), and, from this crate's own residual, `test_12` `K1ABC X8TFX AI57`. Rounding instead of truncating the `i16` had moved which extras appear and no miss. `engine::dsp::subtract::Pcm` (`i16` and `f32`; the `i16` form is unchanged for the boards), `AudioSample for f32`, the SIC residual and the staged buffers (A, B, C) of `decode.rs` in `f32`; the a7 / a8 list decoders read 16-bit audio (the residual rounded).

| fix | misses (of 1 056) | extras | measured by |
|---|---|---|---|
| none | 6 | 13 | |
| 1 + 2 + 3 | 5 | 8 | the busy gate |
| + 4 (integer-lag DT) | 4 | 4 | |
| + 5 (`f32` residual) | **1** | 4 | |
| + `ApHint` call1 `K1ABC` (`jt9`'s default MyCall) | **0** | 4 | |

**`test_12` `K1ABC X8TFX AI57`** (-3 dB), the last one, is `jt9`'s AP type 2 (`MyCall ??? ???`) with its default MyCall `K1ABC`, on the residual of `ES3AT R4HM -06` (decoded in stage 41 and subtracted), 1 Hz and the same DT away; 30 hard errors, `dmin` 4.5, 8 of 21 sync symbols (the limit is 7). A weak candidate (sync 1.90 for a "-3 dB" report), an unallocated prefix `X8`, in no other recording (the only row of 1 477 in the three references that needs a MyCall). With `ApHint` call1 `K1ABC` this crate decodes it from `jt9`'s residual (2 724.5 Hz, DT 0.66, 8 hard-sync symbols, as `jt9`) and, since fix 5, from its own. The gate gives the decoder that MyCall; `without_a_mycall_only_the_mycall_ap_rows_are_missed` runs the 38 recordings with none.

- Measurements of mine that were wrong and are retracted: a reported frequency 0.5 Hz off `jt9`'s (my own print rounded to 0.1 Hz); "the six are five different residuals' fault" (a first reading before NP2 was found); "`JO1LVZ` depends on the `K1ABC` decode's subtraction" (on `jt9`'s residual it decodes alone); an experiment that scaled the audio to cut the `i16` rounding (it clipped, and the decoder's thresholds are in the audio's scale: void).
- The `<...>` against `<9A9A>` differences (10 of the 37 misses of the AP-off Deep) are not misses: `jt9` prints a hashed call as `<...>` when it has not learned it yet, this crate prints what the slot teaches it. The gate reads both blind.
- The trace is rc1's, the reference beta6's; the decodes are the same in both.
- The lever left to the SIC (the cells subtractor against the faithful one, +1 to 4 points at most): `PI3_JT9_GAP.md` sections 10 and 17.

How to repeat the recall measurement: `pi3_sweep <config> <the 22 wavs>` for each configuration (the files named in the fixture's first column, in `embedded-poc/assets/`; nine of them have a 202-byte header, which `pi3_sweep` does not skip: rewrite to 44 bytes in a copy, section 6), then for each slot intersect the `D` lines' messages with the fixture's fifth column. The busy gate runs the 38 recordings in 15 s (two decodes of each).

### 7.3 With a MyCall: the AP types 2-6 against `jt9` (2026-12-04)

Sections 7.1-7.2 ran blind: no MyCall, no QSO. `jt9`'s CLI runs with `mycall='K1ABC'` by default (`lib/jt9.f90:127`), so the one blind reference row that needs a MyCall (`test_12` `K1ABC X8TFX AI57`, tag `a2`) is `jt9`'s AP on that default. To measure the AP types that need one, `scripts/jt9_ap_reference.py` runs `jt9 -8 -d 3 -c CALL1 -x CALL2 -f FREQ -Q Q` (its CLI sets `nfqso = nftx = FREQ`, `napwid = 75`, AP on) for the **two weakest addressed messages of each of the 38 busy recordings** (`CALL1 CALL2 report`: MyCall = `CALL1`, DxCall = `CALL2`, the message's own frequency), at QSO progress 1 (types 2, 3) and 3 (types 3-6): **152 conditions, 4 177 `jt9` rows**. This crate decodes the same conditions (`station`, `qso`, `rx_freq_hz`, `tx_freq_hz`, Deep, AP):

- **MyCall-AP rows** (tags `a2`-`a6`: `CT3IQ PH0WAW JO32`, `JO1COV PD0MNO JO22` (`a2` and `a3`), `CT3IQ UY7IV KN97`, `CT3IQ IT9HVZ JM78`): **5 of 5 decoded** by this crate.
- Missed: 4 rows, all `test_04` `ZL2OK PD1PDR JO21` (the known miss, once a condition).
- Extras (3 messages, each in 2 conditions): `MM0IMC DL1GHB RR73` (`test_23`) is in `jt9`'s blind list and in its other conditions but **absent from `jt9`'s output under MyCall `MM0IMC`** (29 rows against 30); `CQ PA33EUDXF` and `DM2DLG UR7HN RR73` (`test_28`, `test_35`) are decodes of weak signals of other slots that neither `jt9` run has: the QSO frequency changes the candidate order, hence the residual.

So **no AP defect shows**. Only 5 of 4 177 rows need the MyCall AP: at these levels the blind ladder already decodes nearly everything. What this does not test is the AP's own range (a signal below the blind threshold); that takes degraded slots (the recordings plus noise, tier C) with `jt9` and this crate on the same samples: not done.

### 7.4 The boards' flows and the Pi Zero 2 W (2026-12-04, issue #780)

Which of the five divergences the boards' flows share, and what the fixes cost on the P2 class. The survey is a read of the code (`decode_block/**`, `cells_flow.rs`, `ft8dec_sic.rs`); the numbers are measured.

| | `decode_block` (the 12 kHz flow: `old-s3-flow`, deprecated) | cells flow (8 kHz half-dB cells) |
|---|---|---|
| 1 stage 3 | **present** (`fine_refine_3stage` at `process_candidates.rs`; the boards' `fine_refine_pass1` is a no-op) | does not apply: no `cd0`, no `ft8b` fine sync |
| 2 `NP2` | present in `fine_refine_3stage`; fixed in `fill_symbol_spectra_via_cd0` (the `fft-rustfft` fill) | does not apply |
| 3 `sqf` score | not used (the boards' SIC calls the non-refining `subtract_signal_lpf`) | does not apply: a streaming per-symbol correlation, a deliberate divergence (`ft8dec_sic.rs`) |
| 4 integer-lag DT | **kept interpolated on purpose**: no fine sync follows, a 40 ms lag is too coarse | not through `coarse_sync` |
| 5 `i16` residual | present (`decode_block_multipass`'s `Vec<i16>`) | the ring and the correlation are `f32`; one rounding to `i16` on read |

**`decode_block_low_mem` with the fine sync of `ft8b` ported, on the 60 slots (1 458 `jt9` references; `examples/block_sweep.rs`, `LowMem::with_fine(FineMode)`, the default `Plain` is what the boards ship):**

| form | 30 candidates | 100 candidates |
|---|---|---|
| `Plain` | 886 found (60.8 %), 4 extras, 2.10 s | 892, 4, 5.6 s |
| `Np2` (`NP2=2812` in the fine sync and in the symbol fill) | 883, 2 extras, 2.09 s | 889, 2, 5.6 s |
| `Np2Redown` (and stage 3 on the baseband built again at the refined frequency) | 882, 2 extras, **3.24 s (+54 %)** | 888, 2, 9.4 s |

No gain: -3 or -4 of 1 458 (not significant), 2 fewer extras, +54 % time for the re-built baseband. The decoder is short of recall for other reasons (a 30-candidate list, no SIC, a Goertzel-class FIR baseband) before the ties these fixes decide. So the boards' `decode_block_low_mem` keeps its form; the experiment stays in the code as it is (`FineMode`, `block_sweep`), the default unchanged. `P1_P2_DECODER_DESIGN.md` 5.1 already records that this flow is beaten by the cells flow's late path on every axis measured.

**The `f32` residual on the Pi Zero 2 W** (P2: Cortex-A53 at 1.0 GHz, 415 MB; the `aarch64` glibc cross-build of the host library, `pi3_sweep`, one core `taskset -c 0`, governor `performance`, 44-47 C, no throttling; the 6 busy slots `test_01`-`test_06`, 165 `jt9` references; the binary before the fixes against the binary after them):

| configuration | decodes (found, extras) before -> after | time | max RSS |
|---|---|---|---|
| faithful `deep:off` | 165 (162, 3) -> 165 (164, 1) | 106.97 s -> 110.88 s (**+3.7 %**) | 27.2 -> 29.1 MB |
| faithful `normal:off` | 162 (159, 3) -> 160 (159, 1) | 83.57 s -> 86.38 s (+3.4 %) | 27.2 -> 28.4 MB |
| cells `sic2osd` | 135 (131, 4) -> 135 (131, 4) | 4.39 s -> 4.43 s (+1 %) | 5.36 -> 5.49 MB |

The cost of the `f32` residual is small on the P2 (+3-4 % time, +1-2 MB). **The cells flow does not change** (the same decodes, +1 % time, within the run's noise): the fixes did not reach it. The faithful pipeline is 14-18 s a slot on one core, over the 15 s period: the P2's structure stays the cells flow alone (section 6). A recall of the cells flow against the faithful one (82 % against 97 % on the 60 slots, section 7.1) is its own design's, not these five divergences'; whether its subtractor would gain from what decided the faithful pipeline's last three misses (a residual a fraction of an LSB off) is **not measured**.

## 8. The SIC: where its time goes, and starting it before the slot's end (measured 2026-12-04)

**Correction of an earlier reading** (made and corrected on 2026-12-04): the "on the Pi" column of section 7 for the SIC rows is a *batch* time: the cells of the slot, the first search and
the SIC, with the OSD at once for `sic2osd`. In the stream the cells are built during reception, so what is left after the slot's end is the SIC alone, 0.31 s; reading 0.71 s as "the late
path after the end" overstated it more than two-fold.

### 8.1 Where the SIC's time goes (`pi3_sic_split`, Pi, one core, 60 slots, `p0_late`: SIC 2 passes, the OSD capped at 6 a round)

| | median | p90 | max |
|---|---|---|---|
| build: the slot's cells and the first search (in the stream: during reception) | 85.5 ms | 85.8 ms | 86.0 ms |
| **the SIC**, whole call of `sic_passes_with` | **310 ms** | 341 ms | 346 ms |
| of it, the rounds (the candidates' BP and the capped OSD: independent per candidate) | 94 ms (31 %) | 108 ms | 133 ms |
| of it, the rest (subtraction, the residual's search, the store rewritten: **serial**) | 216 ms (69 %) | 240 ms | 256 ms |

- A second core that shares the rounds (the library's own design: `sic_passes_with`'s closure, the rest "stays on the calling core") gains **at most 1.18 x** (median; 1.30 x with
  four cores). Three passes: the SIC is 569 ms (rounds 121 ms, rest 446 ms): each later pass adds about 230 ms of serial work.
- The rounds' share was predicted at 40-60 % and is 31 %; what inside the serial part is the largest (the subtraction, the residual's search or the store's rewrite) was not split further.

### 8.2 Recall against the time the SIC starts (the 22 recordings, host; the audio zeroed after T, `pi3_sweep cells:p0_late`)

| start T | hits of 402 | refs with DT <= 0.5 s (228) | extras |
|---|---|---|---|
| 13.5 s | 308 (76.6 %) | 169 | 6 |
| 14.0 s | 309 (76.9 %) | 170 | 6 |
| 14.5 s | 314 (78.1 %) | 171 | 7 |
| 15.0 s | 316 (78.6 %) | 172 | 7 |

Signals that have not ended at T still decode (at 13.5 s, 154 of the 194 refs whose last symbol comes later were hit): the code recovers a few missing last symbols. `cells:sic2osd` shows the
same (79.1 % at 13.5 s, 80.8 % at 15.0 s).

### 8.3 In the stream (`pi3_stream sic=T`, Pi, one core; recall on the 22 recordings, timing over the 60 slots)

At T the late path's flow (`CellsOptions::p0_late`) runs once on a **copy** of the store as it is then and the audio so far (zero beyond), as the board's late path is handed a copy; the tail
after the slot's end completes it. The message sets equal the x86 host's on all slots.

| start T | hits of 402 | refs DT <= 0.5 (228) | extras | the SIC's cost (median / max) | the SIC's decodes done, against the slot's end (median / max) | all work done after the end (median / max) |
|---|---|---|---|---|---|---|
| the window path only (emit 14.1 s + tail, section 6) | 270 (67.2 %) | 144 | 2 | | | 58 / 85 ms |
| 13.5 s | 310 (77.1 %) | 169 | 6 | 320 / 360 ms | -1 175 / -1 139 ms | 42 / 57 ms |
| 14.0 s | 312 (77.6 %) | 170 | 6 | 326 / 365 ms | -669 / -635 ms | 37 / 52 ms |
| **14.5 s** | **314 (78.1 %)** | 170 | 7 | 329 / 365 ms | **-166 / -135 ms** | **30 / 49 ms** |
| 15.0 s (the board's late path: at the slot's end) | 316 (78.6 %) | 172 | 7 | 328 / 365 ms | +337 / +365 ms | 352 / 389 ms |

- **Started at 14.5 s the SIC's decodes are out 0.17 s before the slot's end** (14.83 s) and all the work is done 30 ms (median; 49 ms at most) after it: **15.05 s, which leaves 0.45 s of the 15.5 s
  audio start for E and L**, with **78.1 % instead of the window path's 67.2 %** (for DT <= 0.5 s: 170 against 144 of 228). Started at the slot's end it is done 15.35 s (median; 15.39 s at most).
- The cost of starting early is 2 hits (14.5 s) to 6 (13.5 s) of 402; on the 60 slots the SIC finds 1 192 / 1 186 / 1 164 decodes at 14.5 / 14.0 / 13.5 s against 1 198 at 15.0 s.
- **Not in this run** (the AP pass is in section 8.4): E and L, a second core, and the window path's own emit (this mode replaces it:
  the SIC at T is the only decode before the tail). A slot's late-DT signals are decoded from an incomplete audio (about 79 % of them, section 8.2).

### 8.4 With the AP pass in the stream (`pi3_stream sic=14.5` and the window path, Pi, one core, 60 slots)

The QSO-context AP pass (section 6) runs on the same core as soon as the rows it reads are written. Two stations of each slot play the partner: the one with the **latest DT** (its rows are
written last: the hardest case) and the one with the DT nearest **0.2 s** (an ordinary partner).

| (Pi, 60 slots) | ordinary partner (DT median 0.34 s) | latest-DT partner (DT median 1.84 s) |
|---|---|---|
| the AP pass decodes it, against the slot's end (median / max) | **-856 / -126 ms** (14.14 s) | +33 / +59 ms |
| after the partner's last symbol (median / p90 / max) | 710 / 888 / 978 ms | 50 / 625 / 697 ms |
| the pass's cost (median / max) | 0.8 / 43.5 ms | 0.7 / 32.9 ms |
| **all work (the SIC, the tail, the AP pass) done after the slot's end** (median / max) | 30 / 48 ms | 34 / 59 ms |

- An ordinary partner is decoded by the AP pass about **0.7 s after its last symbol, 0.86 s before the slot's end and before the SIC at 14.5 s has started**. The latest-DT partner is decoded
  in the tail. **Everything is done 15.06 s into the period at the latest: 0.44 s of the 15.5 s audio start is left for E and L**; the window path with the AP pass is done at 15.12 s.
- Read "the AP pass added a decode" (55 of 57 ordinary partners in the `sic=14.5` run) as an artefact: the pass runs before the SIC, so what it finds is not yet in hand. It is not a recall figure.

### 8.5 The OSD at once instead of the board's capped OSD (`osd=inline`, Pi, the same corpus; measured 2026-12-04)

The board caps the OSD at 6 attempts a round (the CoreS3's budget). A Pi has no such budget: `OsdOptions::Inline` runs the OSD for every attempt the BP staircase fails (`ft8b.f90`'s
ten runs), as WSJT-X does. `pi3_sic_split osd=inline` and `pi3_stream sic=T osd=inline`.

| the SIC alone (Pi, one core, 60 slots, 2 passes) | median | max | rounds / rest | 2 cores (4) at best |
|---|---|---|---|---|
| OSD capped at 6 (`p0_late`) | 310 ms | 346 ms | 94 / 216 ms (31 % rounds) | 1.18 x (1.30 x) |
| **OSD at once** | **511 ms** | 635 ms | 295 / 218 ms (58 % rounds) | **1.41 x** (1.77 x) |

| start T, OSD at once | hits of 402 | refs DT <= 0.5 (228) | extras | the SIC's cost (median / max) | the SIC's decodes done, against the slot's end (median / max) | all work done after the end (median / max) |
|---|---|---|---|---|---|---|
| 15.0 s | 325 (80.8 %) | 180 | 8 | 528 / 651 ms | +533 / +651 ms | 551 / 674 ms |
| 14.5 s | 324 (80.6 %) | 179 | 8 | 532 / 640 ms | +40 / +140 ms | 76 / 177 ms |
| **14.0 s** | **323 (80.3 %)** | 178 | 7 | 524 / 642 ms | **-472 / -358 ms** | **52 / 112 ms** |
| 13.5 s | 322 (80.1 %) | 178 | 7 | 499 / 634 ms | -996 / -865 ms | 69 / 139 ms |
| (section 8.3, capped, 14.5 s) | 314 (78.1 %) | 170 | 7 | 329 / 365 ms | -166 / -135 ms | 30 / 49 ms |

- `sic=15.0 osd=inline` equals the batch `cells:sic2osd` (325 hits, 8 extras), and the Pi's message sets equal the x86 host's. The OSD at once is **+2.2 to +2.5 points** over the cap at the same T
  (323 against 312 at 14.0 s, 324 against 314 at 14.5 s); for DT <= 0.5 s it is +8 hits. It costs 0.2 s more of the SIC.
- **Against `ft8dec`** (icap-sdk, the C flow the cells SIC is ported from; its list on `qso3_busy` is the 16 of `tests/cells_flow_host_reference.rs`): the capped late path decodes 12 of the 16, the SIC with the
  OSD at once 15 (two passes) and 16 (three passes, plus one `ft8dec` does not list); the faithful Normal and Deep decode all 16 and five more. On the 60 slots with `jt9`'s references
  (`PROFILES.md` section 4, a host measurement older than section 21): `ft8dec` at 30 candidates and 2 / 3 passes 1 036 / 1 053, at its default (300 candidates, 3 passes) 1 204; the cells flow with the OSD at once
  1 192 / 1 206. The gap to `ft8dec` was the board's cap, not the flow.
- **The best trade measured: T = 14.0 s with the OSD at once**: the SIC's decodes are out 0.47 s before the slot's end (14.53 s), everything (the SIC and the tail) is done 15.05 s into the period (median;
  15.11 s at most), which leaves 0.39 s of the 15.5 s audio start for E and L, with 80.3 % on the 22 recordings. T = 14.5 s adds 0.3 points and ends 15.18 s at most.
- **With the AP pass in the same run** (the `P` rows of the same runs; two stations a slot play the partner, section 8.4): at **T = 14.0 s** the latest-DT partner is decoded +60 ms (median; +135 ms at most) after the
  slot's end and **all work including the AP pass is done 69 ms (median) / 135 ms (at most) after the end: 15.14 s, 0.36 s of the audio start left for E and L**. An ordinary partner (DT median 0.28 s) is decoded
  at -433 ms (median; -199 ms at most), later than at T = 14.5 s (-825 ms) only because the model's core is not pre-emptible: the AP pass becomes ready (about 14.06 s) while the SIC runs (14.0-14.5 s) and waits;
  it costs 1 ms (80 ms at most), so a pre-emption or a second core removes the wait. At T = 14.5 s: all work 91 / 189 ms after the end. The AP pass costs 0.7-0.8 ms (median), 56-80 ms (max).
- Predicted before the run: the SIC at 0.45-0.60 s (0.51 s), the 2-core bound at 1.3-1.5 x (1.41 x); the maximum of the work after the end at 14.5 s was predicted within 150 ms and is 177 ms.
- A second core (the rounds are 58 % now) would give at most 1.41 x; the SIC at 14.0 s already finishes before the slot's end on one core.

### 8.5a The tail's search made from the early SIC's, and a SIC that starts from the emit's decodes (Pi Zero 2 W, one core, 60 slots, 2026-12-04)

Two changes to the time after the slot's end that keep the decodes. Both run on the model of section 8.3-8.5 (`pi3_stream sic=T osd=inline`), the second behind `PI3_STAGED`, the first behind `PI3_INC`.

**1. The tail's search from the SIC's (`search_cells_after`, `PI3_INC=1`).** The cells search scores each position (carrier, row) by `ft8_lib`'s integer statistic, **on that carrier's cells alone**: no normalisation across carriers. A position whose reads (its three Costas blocks' rows and their neighbours: up to row `j0 + 158`) all lay inside the rows written when the early search ran scores as it did, so the tail rescored only the positions from row `filled - 158` on (37 % of them, over the rows they read: half of a carrier's terms) and merges them with the earlier search's. **The same positions in the same order as the whole search** (a unit test at 9 fills from 120 to 184 rows; the candidate list equal on every run of the 60 slots; the one thing not exact is a position the earlier search's 3 600-position heap dropped and the whole search would keep: none seen). Pi: the tail's search + merge **25.2 -> 14.5 ms** (p90 25.5 -> 14.6), the tail 54 -> 43 ms (max 114 -> 103.5), the same 1 219 decodes, two runs within 0.4 ms.

**2. A SIC that starts from the emit (`sic_passes_with_known`, `PI3_STAGED=eq`).** The window path's early emit (row 174, 14.1 s) runs as well; the SIC starts after it with the emit's decodes in `known` (subtracted with the first pass's) and the candidates the emit tried (decoded or not: the same cells give the same answer) left out of the first round, the candidate budget kept (`eq`: the emit's attempts count against the SIC's 30).

| (Pi, 60 slots, `PI3_INC=1`, two runs each) | unstaged, SIC at 14.0 s | **staged, SIC at 14.2 s** |
|---|---|---|
| found of `jt9`'s 1 458 | 1 199 (82.2 %) | **1 208 (82.9 %)** |
| extras | 20 | 20 |
| the SIC's cost (median / p90 / max) | 533 / 593 / 651 ms | 453 / 496 / 574 ms |
| the emit's cost (median) | | 105 ms |
| the SIC done (median / max) | 14.53 / 14.65 s | 14.68 / 14.77 s |
| **the tail after the slot's end (median / max)** | 43.2 / 103.4 ms | **36.5 / 87.6 ms** |

The work is the same in total (105 + 453 = 558 ms against 533 ms), it is only placed differently, and **0.7 points more are found**. The host agrees (82.2 -> 82.9 %, SIC 29.4 -> 24.1 ms plus 5.3 ms of emit). Why more are found is **not explained**: the same cells give the same answer to a candidate, and the budget is equal; the order in which the candidates are tried (the emit takes the ready ones, the first round the others) is the difference I can name, not a cause. The SIC is done 0.32 s before the slot's end (0.47 s unstaged). Also run on the host with the emit's candidates as an addition (`PI3_STAGED=1`, not `eq`): 82.9 % at 14.5 s with the SIC's cost unchanged, which is what more candidates buys (`PROFILES.md`).

**Not done**: the CoreS3's flow is not changed: its emit and its late path are the board's tasks (`cells_pipeline.rs`), and `sic_passes_with_known` is the library's side only.

### 8.6 What the AP pass and the SIC each give the partner's reply, in a busy band (`ap_busy_cells`, host x86, 60 recordings; measured 2026-12-04)

The method of `ap_qso busy` (`PI3_JT9_GAP.md` section 23) for the cells flow: a real recording is the background; the reply `K1JT HA0DU RR73` (stage Rogers) or `-15` (Replying) is added at two start times at an SNR on
the faithful decoder's own scale (its reading of the reply at a calibrated amplitude); the QSO context says where the partner was last heard (frequency + 1 Hz, DT + 20 ms); a **hit** is the reply's text among the decodes.
Compared: `win` the window path's flow on the whole slot; `win+ap` the same with the context in the rounds and `decode_partner`; `sic` the late path's flow with the OSD at once and two SIC passes started at 14.0 s
(the audio zero after it); `sic+ap` the same with the context **in every round** and `decode_partner` on the original store; `sic+ap+r` also `decode_partner` on the residual store the SIC leaves; `deep` / `deep+ap` the
faithful `Decoder<Ft8>` at `Depth::Deep` without / with the AP (the ceiling).

**The reply at a free frequency** (nothing the faithful decode finds within 40 Hz; 112 trials a cell, the recordings with a usable ruler: 56 of 60). Hits in percent, and the SNR at which half are decoded (linear interpolation):

| reply | `win` | `win+ap` | `sic` | `sic+ap` | `sic+ap+r` |
|---|---|---|---|---|---|
| `RR73`: -16 / -18 / -20 / -22 / -24 dB | 68 / 57 / 47 / 29 / 18 | 85 / 77 / 72 / 66 / 46 | 70 / 58 / 49 / 37 / 21 | 85 / 77 / 72 / 66 / 46 | 85 / 78 / 72 / 66 / 46 |
| `RR73`: 50 % at | -19.5 dB | **-23.6 dB** | -19.8 dB | -23.6 dB | -23.6 dB |
| `-15`: -16 / -18 / -20 / -22 / -24 dB | 71 / 58 / 47 / 31 / 20 | 78 / 73 / 66 / 51 / 38 | 71 / 60 / 49 / 34 / 23 | 78 / 73 / 66 / 51 / 38 | 79 / 74 / 66 / 51 / 38 |
| `-15`: 50 % at | -19.5 dB | **-22.1 dB** | -19.8 dB | -22.1 dB | -22.1 dB |

- **The AP pass gives +4.1 dB (`RR73`) and +2.6 dB (`-15`)** on the window path, +3.8 / +2.3 dB on the SIC: the same as in AWGN (`PI3_JT9_GAP.md` section 24: +4.6 / +2.6 dB).
- **The SIC alone gives the reply +0.3 dB** (within the trials' noise: a hit rate near 50 % has a standard error of about 5 points, 0.3-0.5 dB), and `sic+ap` equals `win+ap` hit for hit: the AP pass finds
  what the SIC would. **The AP pass on the residual store adds nothing** (+0.00 dB; at most one hit in a cell).
- **False accepts**: the recordings with no reply, the context set at the free frequency and at 100 Hz either side, the SIC flow with the AP: **0 of 180 slots** for each stage (a message with both calls). That bounds
  the rate at about 1.7 % a slot (95 %); `PI3_JT9_GAP.md` section 24's 0 in 6 000 per stage (the DT window of +-0.4 s) is the stronger evidence.

**The reply beside a strong signal** (`near`: 25 Hz from the strongest signal the faithful decode finds, inside its 50 Hz: the case the SIC is for; 90 trials a cell, 45 recordings with a ruler), hits in percent at
-16 / -18 / -20 / -22 / -24 dB:

| reply | `win` and `win+ap` | `sic` | `sic+ap` | `sic+ap+r` | `deep` | `deep+ap` |
|---|---|---|---|---|---|---|
| `RR73` | 0 / 0 / 0 / 0 / 0 | 8 / 1 / 0 / 0 / 0 | **12 / 9 / 4 / 2 / 0** | 13 / 10 / 4 / 2 / 0 | 14 / 9 / 2 / 0 / 1 | **18 / 14 / 10 / 7 / 3** |
| `-15` | 0 / 0 / 0 / 0 / 0 | 8 / 3 / 0 / 0 / 0 | **9 / 7 / 3 / 1 / 0** | 9 / 7 / 3 / 1 / 0 | 14 / 9 / 6 / 0 / 0 | **18 / 13 / 9 / 2 / 2** |

- **Without the SIC nothing is decoded, with or without the AP pass** (0 of 90 in every cell of both columns): the strong neighbour masks the reply, and only its subtraction makes the reply decodable. **With the SIC the AP pass
  adds** (`RR73` at -18 dB: 1 to 8 hits): here the combination matters.
- **The AP pass has to be in the SIC's rounds.** In `sic+ap` the context is set on the worker for every round (the AP rung runs on the candidates near the partner **after** the subtraction); a `decode_partner` pass on the
  original store alone (the stream measurement of section 8.4) would be `win+ap`: 0. `pi3_stream` runs the pass on the original store and does **not** set the context in the rounds: its timing stands, its recall benefit
  for an overlapped partner does not.
- **Against the faithful pipeline**: `sic+ap` is at the level of the faithful `Deep` without the AP, and about 1.5-2 dB under `deep+ap`. The scenario is hard for both (14-18 % at -16 dB).

**Not shown**: the cost of the context in the rounds on the Pi (`PI3_JT9_GAP.md` section 24: +2-5 ms a slot on the host; not measured on the Pi); one geometry of overlap (25 Hz, one strong neighbour); fading; the partner at a
DT far from its last one; the phantoms near a strong signal. The window variants run on the whole slot (an upper bound for the window path at its emit).

How to repeat it: `ap_busy_cells [near] [faithful] <the 60 wavs of section 7's corpus>` (`cells-ap` build; about 2 minutes for the sweep, 3 more with `faithful`), `ap_busy_cells phantoms <wavs>` for the false accepts.

### 8.7 The QSO context set for the SIC's rounds costs nothing (`pi3_stream sic=14.0 osd=inline ctx`, Pi, one core, 60 slots; measured 2026-12-04)

Section 8.6 needs the context on the worker for the rounds, not only for a separate `decode_partner` pass. Two runs, one partner a run (the latest-DT station, an ordinary one):

| (Pi, `sic=14.0 osd=inline`) | the SIC's cost (median / max) | all work after the end, latest-DT partner (median / max) | all work, ordinary partner (median / max) |
|---|---|---|---|
| context for the separate pass only | 528-531 / 644-650 ms | 68 / 134 ms | 52 / 112 ms |
| **context for the rounds too** | 528-529 / 645-663 ms | 66 / **150 ms** | 52 / 112 ms |

The context costs **nothing at the median** and at most +16 ms at the maximum (predicted +20-100 ms: the rung runs only on the candidates within 50 Hz and 0.4 s of the partner). With it everything, the SIC and the
AP pass included, is done **15.15 s into the period at the latest**: 0.35 s of the 15.5 s audio start is left for E and L.

How to repeat it: `pi3_sic_split [passes] <wavs>` for 8.1; for 8.2 the wavs with the samples after T zeroed, `pi3_sweep cells:p0_late`; for 8.3 `pi3_stream sic=T <wavs>` (`cells-ap` build, as section 6),
scored against `ft8_lib_jt9_beta6.tsv` as in section 7.

### 8.8 Why the cells flow's SIC gained half of the faithful one's, and two fixes (host and Pi Zero 2 W, 60 slots; measured 2026-12-04)

The 60 slots, `jt9`'s 1 458 messages. The faithful pipeline's first pass finds 1 013 and its SIC brings it to 1 457 (+444); the cells flow's first pass 994 and its SIC (4 passes, OSD)
1 217 (+223). Taken apart (tools not kept: each pass's residual made one way and decoded another):

- **The 12 -> 8 kHz resampler** (`resample_to_8k`): a low-pass then linear interpolation. At 3 : 2 every other sample is the mean of two neighbours, an image of each signal at
  `4 000 - f` (-20 dB for one at 2.5 kHz) that no subtraction at 8 kHz removes. A windowed sinc in its place took the first pass 994 -> 1 031. Now a polyphase low-pass (60 dB,
  the old filter's delay kept: DTs unchanged): `p0_window` 978 -> 1 012, 2 passes with the OSD 1 203 -> 1 239, 4 passes 1 217 -> 1 255; `pi3_stream` on the Pi 1 219 -> 1 253 (twice).
  **48 kHz audio taken to 8 kHz (6 : 1) never had the images**: the same slots raised to 48 kHz by a windowed sinc and brought down through the library give 1 009 / 1 240
  (`LinearResamplerI16To8k` from 48 kHz: 1 003 / 1 233). So the 8 kHz flow measured on 12 kHz WAVs was 3 % under itself; a 48 kHz card is not affected. **The CoreS3 was** until 2026-12-06: it took
  the IC-705's 12 kHz UAC stream to 8 kHz with `LinearResamplerI16To8k`; it now streams the same polyphase (`Polyphase12To8k`, `m5stack-cores3-app/src/cells_pipeline.rs`;
  on `qso3_busy` looped on the board one decode more, `jt9`'s `W0RSJ EA3BMU RR73` at 400 Hz, and none lost: `PROFILES.md` section 0).
- **The subtraction** (with the resampler fixed): the residual made the faithful way (12 kHz, `subtractft8`) and decoded by the cells flow reaches 1 310 after three passes; the cells
  flow's own 1 255. The streamed subtraction fits every signal's amplitude on the input, so signals sharing tones take each other's energy; fitted in turn the second one comes out
  10 dB deeper (-15.3 -> -25.5 dB, `signals_sharing_tones_come_out_deeper_fitted_in_turn`); the decoder's start is 2-4.6 ms rms off (`ft8sim`, one station at +20 dB:
  the depth at the true start is 2-8 dB more). The frequency's refinement changed nothing (+-2).
- **The detection on a residual**: on the same residual (the faithful single pass's 1 016 subtracted the faithful way) the faithful single pass finds 348 more, the cells flow 310 (30
  or 300 candidates alike); every one the cells flow misses (-27..-12 dB mostly) had a candidate (median rank 8): the decode, not the search. Not pursued.
- **What `sic_early` adds over plain passes**: the faithful subtraction and decoder iterated give 1 392; `sic_early` 1 457. Not pursued.

**The whole-slot subtraction** (`SicScratch::whole_slot`, `SicOptions::with_whole_slot`; off by default, the board streams): the slot in memory, the signals fitted in turn where
they are within 200 Hz (farther ones together: a round is one `ResidualSource` over its span, the span from a whole number of half symbols), the residual kept from pass to pass, the
start of a decode at +10 dB or more refined from the slot's audio (the fitted power at the start and 2.5 ms either side and the parabola's vertex). Host, `p0_window`:

| | 2 passes | 4 passes | extras (`jt9` lacks) |
|---|---|---|---|
| streamed | 1 217 | 1 231 | 17 |
| in turn, every signal | 1 228 | | 20 |
| in turn, +10 dB refined | 1 246 | 1 274 | 20 |
| **rounds by 200 Hz, +10 dB refined (shipped)** | **1 242** | **1 264** | 19 |

Overlap width: 60 / 100 / 200 / 400 Hz / every signal in turn 1 236 / 1 236 / 1 242 / 1 243 / 1 246; refinement from +10 / 0 / every decode 1 246 / 1 246 / 1 243. The extras it adds
are QSOs the neighbouring slots carry (`UA9SIX GM0LIR R-07` answering `GM0LIR UA9SIX -09` a slot before; `R8AU EA3YE JN11`, `JO1LVZ PD1PDR JO21`, `LU5HA UA9TK R-20` repeating). On the
Pi Zero 2 W (`pi3_stream sic=14.0 osd=inline`, `PI3_INC=1`, one core, twice each, identical):

| | decodes | SIC backlog median / p90 / max | after the slot's end median / max |
|---|---|---|---|
| streamed | 1 253 | 419 / 482 / 523 ms | 35.2 / 97.2 ms |
| in turn, no refinement | 1 270 | 498 / 561 / 646 ms | 35.2 / 97.3 ms |
| in turn, +10 dB refined | 1 279 | 532 / 589 / 630 ms | 35.2 / 97.4 ms |
| **rounds by 200 Hz, +10 dB refined** | **1 275** | **467 / 520 / 598 ms** | 35.1 / 97.1 ms |

The SIC starts at 14.0 s; its worst case is done 0.30 s before the slot's end (0.38 s streamed; the backlog above is the wait of the chunk due at 14.1 s, 0.1 s less than the SIC's time from its start: corrected 2026-12-05). On ft8_lib's 38 busy recordings (vendored; `cells_whole_slot_busy`, 4 passes): 903 -> 938 of
`jt9`'s 1 056, one `jt9` decode lost (`test_19` `UY7IV SQ9JJR JO90`), 3 decodes `jt9` lacks that only the whole slot makes, each a QSO the corpus carries elsewhere. `mfsk-serve`'s FT8 `slot_sic` runs it. On `qso3_busy` alone nothing moved (13 of
`jt9`'s 21 with 2 passes, 14 with 4, before and after both fixes): what it misses is the detection above.

### 8.9 A third pass, and the SIC at 13.6 s (Pi Zero 2 W, one core, 60 slots; measured 2026-12-04/05)

`pi3_stream sic=T osd=inline`, `PI3_INC=1`, `PI3_WHOLE=10` (section 8.8's shipped subtraction), `PI3_PASSES`, `PI3_LATER_CAP` (`SicScratch::later_cap`: a pass after the second decodes at most that many
candidates; the second's are 15), unstaged (no emit), two runs each, identical. Found of `jt9`'s 1 458; the SIC's time from its start (the `E` lines: section 8.8's backlog column is the wait of the
chunk due 0.1 s after the start, 0.1 s less):

| | found | extras | SIC median / p90 / max | SIC done, worst | after the slot's end median / max |
|---|---|---|---|---|---|
| 2 passes, 14.0 s (section 8.8) | 1 250 | 25 | 566 / 619 / 698 ms | 14.70 s | 35.1 / 97.1 ms |
| 3 passes, 14.0 s | 1 281 | 25 | 731 / 847 / 971 ms | 14.97 s | 35.3 / 97.5 ms |
| 3 passes, the third 8, 14.0 s | 1 281 | 25 | 722 / 815 / 881 ms | 14.88 s | 35.6 / 97.8 ms |
| 3 passes, 13.6 s | 1 284 | 20 | 718 / 841 / 894 ms | 14.50 s | 51.1 / 98.7 ms |
| **3 passes, the third 8, 13.6 s (`mfsk-serve`)** | **1 284** | **20** | 717 / 808 / 850 ms | **14.45 s** | 51.3 / 98.7 ms |

- **The third pass finds 31 more** (1 250 -> 1 281) and costs about 160 ms at the median; capped at 8 candidates it finds the same and its worst case is 90 ms less.
- **Started 0.4 s sooner: 3 more found, 5 extras fewer, the work done 0.25 s sooner** (0.55 s before the slot's end at worst against 0.30 s with 2 passes at 14.0 s). The sets are not nested: against
  the capped 14.0 s run the 13.6 s run loses 14 of `jt9`'s and finds 17 others (16 of them in the SIC), and the 14.0 s run's 5 extras are among what it does not make. Why so many change is not
  explained: the SIC reads 0.4 s less audio and the store as it is at 13.6 s, so its candidates and their order differ; the tail decodes what arrived after (its median +16 ms: 1.4 s of audio to
  search instead of 1.0 s).
- Host (`pi3_stream`, the same arguments): `PI3_LATER_CAP=8` gives the decodes of an experimental build that capped the pass inline, line for line (1 304). On ft8_lib's 38 busy recordings
  (`cells_whole_slot_busy`) 3 passes with the third capped find 938 of `jt9`'s 1 056, as 4 passes do, and nothing 4 passes do not.
- **`mfsk-serve` in real time** (`slot_corpus.py`, the 60 slots one after the other, 15 min, one process on one core; `slot_sic` at 13.6 s with no emit, `slot_driver.py`'s default until 13.4 s replaced it (section 8.10); 44 C, no
  throttling): **1 284 of 1 458 (88.1 %), 20 extras**, the model's figures. `slot_sic` 720 / 813 / 855 ms (median / p90 / max), `slot_finish` 52 / 91 / 103 ms; the last decode in hand 664 ms before
  the slot's end (median; 7 of 60 slots had one after it, the latest 66 ms after: the tail's); the slot's work done 54 ms after the end (median; max 104 ms). **Staged** on the same build
  (`slot_corpus.py --staged`: the emit at 14.1 s, the SIC at 14.2 s from its decodes, one run): **1 290, 23 extras**, emit 98 ms, `slot_sic` 673 / 753 / 839 ms, `slot_finish` 36 ms; the last
  decode in hand **109 ms** before the end (median; 5 slots after it, the latest 44 ms after), the work done 38 ms after (max 91 ms). So staged finds 6 more (and 3 more extras), and the SIC at
  13.6 s has the decodes in hand 0.55 s sooner: the drivers' default is the SIC at 13.6 s for that margin (a reply's encode and an AP pass after the SIC), `--staged` the other choice.
  (Section 8.5a's staged run, before the resampler and whole-slot fixes and with 2 passes: 1 208.)
- Not taken: the faithful ladder's blind CQ AP step on a candidate the staircase fails (`PI3_LADDER_AP=1`, an experimental build): with 2 passes 1 270 and 32 extras, the tail 91 / 408 ms; with 3 passes
  1 301 and 32 extras, the tail 282 / 727 ms (the slot's work ends up to 0.73 s after its end).


### 8.10 Live IQ on the Pi: the slot's clock, the level, the 8 kHz front end and the two APs (Pi Zero 2 W, SpyServer, 7041 / 7074 kHz; measured 2026-12-05)

`apps/serve/examples/live_cells.rs`: a SpyServer's IQ (`sdr-io`), slots cut on UTC as mfsk-skimmer cuts them (`IqReceiver`, the UTC of IQ sample 0 the minimum over 30 s of
`arrival - samples / rate`), the 8 kHz audio fed to `mfsk-serve`'s slot steps in 100 ms chunks, every time against the Pi's NTP-corrected clock; `--record-iq` / `--replay-iq` run the identical
IQ again (live and replay decode the same messages, 154 and 579 checked). Live only: the SpyServer's own fixed latency is not visible to the anchor (it makes every boundary late and every
DT larger by it); `dt_med` of the decodes was +0.05..+0.20 s.

- **The audio's lateness**: a 100 ms chunk was in hand 20-30 ms after its true time (median; the chunks behind a SIC wait for it, up to its length).
- **The level from the slot of the same parity.** The gain and `peak` of a slot came from the slot before: on 7041 kHz the odd and even slots differed by ~15 dB (a strong station in one
  period), and three even slots lost 3, 4 and 9 decodes against the same audio replayed with its own level (469 against 488 of `jt9`'s 507). Taken from the slot two before, the same
  parity, on the next six minutes: 488 against 490 of 509.
- **The SIC's start** (live, 22-23 slots each, the blind CQ AP on): at 13.6 s the SIC ended at 15.03 s at worst (3 slots past 15.0 s); at 13.2 s at 14.67 s, at 13.4 s at 14.85-14.88 s,
  none past 15.0 s. The decodes, on the same slots' audio (host model): 13.6 / 13.4 / 13.2 s within +-2 of each other on two sets, -8 at 13.2 s on a third; on the 60 real slots (host
  model, this SIC, no blind AP) 1 284 / 1 279 / 1 273 of `jt9`'s 1 458. **13.4 s is `slot_driver.py`'s default since**: with the blind AP off the SIC ends at 14.30 s at worst (below).
- **8 kHz straight from the IQ** (`IqToAudio::with_audio_rate(.., AudioRate::Hz8000)`, `IqReceiver::add_audio_channel_at`) against the receiver's 12 kHz taken down by a second
  polyphase: front end 3.9 % of a core against 5.7 % (the same 6 minutes of IQ, `live_cells --bench-fe`, one core); decodes 1 099 against 1 102 of `jt9`'s 1 176 (two recordings); in
  real time on the same IQ the chunks 2 ms sooner, the SIC's end unchanged (14.90 s worst both).
- **The blind CQ AP step** (`slot_open`'s `ap`, the ladder AP on every candidate the staircase fails), the same IQ replayed, 11 busy slots: the SIC 0.77 -> 1.20 s at the median (0.89 ->
  1.44 s worst) for 259 -> 260 of `jt9`'s 281; started at 13.4 s the SIC was done at 14.30 s at worst without it, 14.90 s with it. **Off by default since.**
- **The QSO-context AP** (`slot_open`'s `qso`: the context in every round, `decode_partner` after `slot_sic` and `slot_finish`), `ap_busy_cells` on the 60 real slots with this SIC
  (`ABC_T=13.4 ABC_PASSES=3 ABC_WHOLE=10 ABC_LATER_CAP=8`), hits in percent at -16 / -18 / -20 / -22 / -24 dB:

  | the reply | where | SIC only | SIC + the QSO AP |
  |---|---|---|---|
  | `RR73` | a free frequency (112 trials a cell) | 86 / 76 / 66 / 53 / 33 (50 % at -22.3 dB) | 92 / 90 / 87 / 79 / 62 (50 % below -24 dB) |
  | `-15` | a free frequency (112) | 87 / 79 / 65 / 48 / 38 (50 % at -21.8 dB) | 88 / 86 / 81 / 69 / 53 (50 % below -24 dB) |
  | `RR73` | 25 Hz from the strongest station (90) | 6 / 1 / 0 / 0 / 0 | 19 / 13 / 7 / 4 / 0 |
  | `-15` | 25 Hz from the strongest station (94) | 5 / 4 / 0 / 0 / 0 | 13 / 9 / 4 / 1 / 0 |

  No false accept in 180 slots a stage (`phantoms`). Its cost (aarch64, QEMU): the context in the rounds +0 at the median, +4 % of the SIC at most (12 slots); the `decode_partner` pass
  0.1 % of the SIC at the median, 14 % at most.

**Instructions a busy slot** (the 24 slots of 7041 kHz, median): `jt9` v3.3.0-beta6 `-d 3` 27 165 M on x86-64 (callgrind, 24 files in one process, the FFTW planning, 11.9 G once, taken out);
the faithful `Decoder<Ft8>` at `Depth::Deep` with the CQ AP 9 967 M on x86-64, 10 760 M on aarch64 (QEMU 8.2.2 with `embedded-poc/rp2350-qemu/tools/insncount.c`, the binary the Pi runs);
`Depth::Normal` 6 541 M; the cells flow with this SIC, no blind AP, **1 036 M** (aarch64, `pi3_stream` with `PI3_PARTNERS=0`, 12 of the slots; a run of `pi3_stream` with its
partner runs decodes the slot about three times: 2 937 M, and 4 354 M with the blind CQ AP, which puts the blind AP's slot at about 1.5 G). Of `jt9`'s 612 messages: Deep 612, Normal 606,
the cells flow 570 (572 with the blind AP). So the faithful Deep makes `jt9`'s list in about 0.37 of its instructions, and the cells flow without the blind AP makes 93 % of it in about
1/28 (the aarch64 `jt9`, about 29 300 M, estimated through the faithful Deep's aarch64 / x86 ratio, 1.08). (Corrected 2026-12-05: a first version of this paragraph took the three-run
counts for one slot.)

### 8.11 The RP2350 (class 1) on live IQ: emit and tail against the boundary (Pico 2 W, two cores, 150 MHz; measured 2026-12-06)

`embedded-poc/rp2350-wifi`: the emit at `EMIT_ROWS` (174 rows, 14.1 s; core 1 searches the store as it is, both cores decode the ready candidates), the tail after the
slot's end decodes only the candidates the emit found not ready (the CoreS3's tail), then the capped OSD. Every decode carries the time it was out against the boundary.

| | emit done (median / max) | tail done (median / max) | slots |
|---|---|---|---|
| recorded slots from flash (`BENCH`, no Wi-Fi) | -0.23 / -0.11 s | +0.27 / +0.31 s | 10 |
| the same with the QSO context (partner at -18..-24 dB) | -0.20 / **+0.09 s** | +0.28 / +0.62 s | 10 |
| a recorded 7041 kHz IQ replayed over Wi-Fi (`spy_replay.py`) | -0.16 / -0.07 s | +0.45 / +1.15 s | 24 |
| live 7074 kHz, quiet (noon) | -0.28 / -0.18 s | +0.51 / +0.67 s | 38 |

The emit's decodes are in hand before the boundary (the reply deadline, section 0 of `PROFILES.md`) in every slot but one heavy slot with the QSO context (many failing
candidates near the partner run the rung's OSD: 1 006 ms against 685 without the context). The tail's later numbers on IQ include the stream's own latency (the last
samples arrive after the boundary). Details and the decodes: `PROFILES.md` section 0, "Update 2026-12-06".

**FT4 on the same board (2026-12-07)**: a 7.5 s slot whose capture closes at 6.775 s (the frames end at 5.54 s + DT); the decode, both cores, is done
0.67-1.20 s after the close on recorded slots and 0.72-1.46 s over Wi-Fi (14 synthesized slots; 20 to 30 candidates), i.e. -0.03 to +0.78 s from the slot's
end. A reply's audio starts 0.5 s after the boundary (sent 150 ms earlier into the IC-705): the decision is due 1.075 s after the close. Measured, not yet a
transmitter: `PROFILES.md` section 0, "Update 2026-12-07".

## 9. Not measured

- **E**, the encode time on the Pi. **L**, the output chain: the Pi's USB audio to the IC-705 and its VOX turnaround (no IC-705 was on the Pi).
- On the Pi: `Finalize`'s equivalent (the SNR baseline and the hand-off), the late path on a second core, and the resampler; section 6's streaming run models none of them.
- The AP pass's **gain** on the Pi's real band (a weak partner below the regular threshold) and its false accepts: only the cost and the easy recovery are measured (section 6).
- The partner DT distribution on a real band.
- Memory: resident set 5.4 MB for the three configurations (`/usr/bin/time -v`, `qso3_busy`, 2026-12-04); not measured over the 60 slots.

# P1 / P2 decoder: why the structure is lopsided, and what is left to design (2026-11-30)

Mode: design

Status: **an analysis with measurements; no architecture is proposed.** The first version of this note proposed "the cells flow plus a non-incremental subtraction"
as the P1 / P2 decoder. A review (a `reviewer` agent, 2026-11-30, section 8) found that the data does not support it, and the owner asked for the cause of the
structure to be analysed first. The proposal is **withdrawn**; section 3 is now the centre. Nothing in the library or an application changes with this note; it adds
two measurement configurations to `mfsk-core/examples/pi3_sweep.rs` (`hybrid3`, `hybrid4`). Written in a Sonnet session; `AGENT_WORKFLOW.md` section 2a asks for an Opus
plan and a `reviewer` before anything is built from it (a reviewer read the first version; this version has not been reviewed).

**Terminology (2026-12-01).** *Coarse-to-fine decode* = a **coarse pass** (the cells flow) followed by a **fine pass** (the faithful ladder, `Decoder::<Ft8>::decode_candidates`) on the
candidates the coarse pass found and could not decode. The earlier text, sections 1-4 and the `pi3_sweep` configurations (`hybrid`, `hybrid2`, ...) call it "the hybrid"; that name suggested two decoders
in one binary, which it is not, and it says nothing of what it does. Sections 5-7 use the new name; the configuration names stay as they are in the code.

## 0. Decision (2026-12-01): three classes, what each runs, and how that was estimated without hardware

**There is no real board for any class but the CoreS3**, so every figure below joins two kinds of fact: **measured** (instruction counts on x86 with callgrind, on an Apple M5 with `time -l`, and on 32-bit ARM, no NEON, under QEMU user-mode with a counting plugin; peak heap with the host's heap meter;
recall on the 60 slots) and an **assumed** throughput of each core (G instructions a second: from clock and a typical IPC, **not measured**). A configuration is "sure" when the pessimistic end of the assumed range still gives it twice the throughput it needs, "optimistic" when the optimistic end does.

**The classes** (the same table is `PROFILES.md` section 0):

| class | hardware, floor first | decoder |
|---|---|---|
| **1. MCU** (`no_std`: `alloc` + `fft-extern`) | CoreS3 (ESP32-S3, measured); **Pico 2** (RP2350, 520 KB SRAM, no PSRAM) and **Pimoroni Pico Plus 2** (RP2350B, 8 MiB PSRAM; Switch Science 2 651 yen); Teensy 4.1 | the cells flow: window path, then the late path (needs the audio: PSRAM on a 520 KB part) |
| **2. Small Linux** (std, **64-bit OS**) | **Pi Zero 2 W** (4 x A53 1 GHz, 512 MB, 3 250 yen at Akizuki) as the floor; Pi 3B | faithful `Decoder<Ft8>`; for a reply, the cells window path |
| **3. Large Linux** | Pi 4 and later | faithful up to Deep |

**What a class can reach, as recall of the 1 338 references** (sure / optimistic; "reply" = decoded before the slot boundary, the only decodes that can change the next message (5.0); "receive" = decoded after it, for the log):

| board | reply | receive | what runs |
|---|---|---|---|
| Pico 2 (no PSRAM) | 0 % / 0 % | 73.4 % / 73.4 % | cells window path only: **295 KB peak heap with the producer fed a sliding window** (`advance_window`; 514 KB with the whole slot's audio held), 175 M instructions median (QEMU, no board); the late path is 624 KB and does not fit 520 KB |
| Pico Plus 2 (PSRAM) | 0 % / 0 % | 87.6 % / 87.6 % | window + late path (488 M instructions median) |
| Teensy 4.1 | 71.8 % / 71.8 % | 92.8 % / 92.8 % | cells window; `band_bb` (`std`-free, optional) |
| **Pi Zero 2 W**, 64-bit | 71.8 % / 90.1 % | 97.0 % / 98.7 % | reply: cells window, optimistic faithful Deep early stage; receive: faithful Normal / Deep |
| Pi Zero 2 W, 32-bit | 71.8 % / 71.8 % | 90.3 % / 97.0 % | faithful's instruction count is 2.7 times higher: coarse-to-fine, or Normal |
| Pi 3B, 64-bit | 84.0 % / 90.1 % | 97.0 % / 98.7 % | faithful Normal early stage |
| Pi 4, 64-bit | 90.1 % / 90.1 % | 98.7 % / 98.7 % | faithful Deep |

**The CoreS3, as built, is in "receive" today**: its window path ends 0.3-0.5 s after the boundary on air (5.0, measured 2026-09-19); with the 2026-12-01 changes (the decode log after the hand-off, the SNR baseline summed during the reception, the emit's search and the ready decodes shared with core 1) the decodes reach the QSO logic **230 ms after the slot's end, 396 ms before** (looped `qso3_busy`, the board, 19-42 slots a build; `FT8_WINDOW_AND_COARSE_DESIGN.md` section 36h): still after the boundary, a reply needs 0 ms. The cells flow's options are bit-defined, so the window path decodes the same rows on every CPU: the MCU boards differ in speed and memory, not in recall.

**Recall figures, two references.** The 71.8 % / 85.7 % (961 / 1 146 of 1 338) of the tables below were measured with `pi3_sweep`, whose 12 -> 8 kHz conversion is the library's `resample_to_8k` (a 40 dB low-pass and linear interpolation); the 73.4 % / 87.6 % of the table above are the same flows on 8 kHz audio made with a windowed-sinc converter (what a radio hands an app), 982 / 1 172 of the same 1 338 (`embedded-poc/rp2350-qemu/README.md`): **the linear-interpolation resampler costs 25 references (1.9 points)**, the flow is the same in the three harnesses. Which to expect depends on what feeds the board (8 kHz from the radio, or 12 kHz converted on it).

**Off the recommended set, kept as measured options** (5.1): `sic3osd` (2.2 points over `p0_late` for 2.4 times the cost, and beaten by coarse-to-fine at the same cost), **coarse-to-fine** (needs the faithful pipeline, so Linux only; useful where Normal does not fit and the cells flow's 85.7 % is not enough: a 32-bit Pi), `band_bb` (the best `std`-free decode, 92.8 % at 3.8 G instructions
on 32-bit ARM; above the Pico 2's floor), `decode_block_low_mem` (68 %, beaten by `p0_late` on every axis), faithful Fast. **Decided (0.17.0)**: `decode_band_low_mem` and `decode_block_low_mem` are `__internal`, not public API.

**Measured 2026-12-01 (RP2350 under QEMU, Cortex-M33, no board; 64 real slots: `embedded-poc/rp2350-qemu/README.md`).** The window path: **175 M instructions median (208 M worst), peak heap 295 KB**, the decodes those of the host's flow; the late path: 488 M median (532 M worst), **624 KB**, so it needs PSRAM. After the signals end (13.14 s) the slot's boundary is 1.86 s away; the window path's work after the producer is 121 M median (158 M worst), which at the assumed 0.12-0.17 G instructions a second is 0.7-1.3 s: **inside 1.86 s, with a 2x margin only at the optimistic end**. The cycles per instruction of a Cortex-M33 are **not known** (its TRM has no per-instruction timing table), nor is the second core's gain on the shared SRAM: a Pico 2 WH's DWT cycle counter settles both. **On 32-bit ARM without NEON (QEMU user-mode, `qso3_busy`): faithful Normal 11 116 M instructions, the cells window path 311 M (35.7 x fewer), the late path 590 M** (`PROFILES.md` section 8); on an Apple M5 the faithful pipeline is 4 039 M (about 15 x), which is the 2.7 of the class-2 row.

**What is assumed and what is not known**: the throughput of every core; the A stage's instruction count on ARM (taken as 35 % / 38 % of Normal's / Deep's, the share of the x86 time); the RP2350's double precision (not found in the sources read; `band_bb`'s subtraction uses `f64`); a Zero 2 W's clock under a continuous load; the Pico Plus 2's PSRAM speed (QSPI).
**One measurement settles most of it**: run `scripts/arm-profile.sh` on a Pi Zero 2 W and compare the times with the limits of 5.1 (3.2 s for an early stage, 0.92 s for the cells window path, 15 s for a whole decode).

## 1. The question

P1 (Cortex-A9, Linux, 1-2 cores) and P2 (Raspberry Pi 3B class, 4 cores): a receiver / logger (no reply deadline) and an auto-QSO station (a reply deadline, boundary
+ 0.5 s, for the message addressed to this station). The faithful pipeline is **not assumed for a Pi 3B** (`PROFILES.md` section 8 extrapolates it at 2.3-4.9 s on
four cores, plus or minus 50 %; the owner was told a Pi 3B is too tight and a Pi 4 is needed; no number). Not an operator console, not a skimmer. The figures here are
extrapolations too; the owner chose to go on those.

The "hybrid" of `PI3_JT9_GAP.md` sections 15-16 (the cells flow decodes, then the faithful `Decoder<Ft8>` decodes the candidates the cells flow failed, on audio from which
the cells flow's decodes were subtracted) looked odd. **Why is the structure like this?**

## 2. What the structure is

Three FT8 decoder families live in one crate: the faithful `Decoder<Ft8>` (`ft8::decode`, the host's), the old S3 flow (`ft8::decode_block`'s 12 kHz `sync8` / Goertzel path
and `embedded-shared`'s `dual_core`), and the cells flow (8 kHz, half-dB cells, `ft8dec`'s streaming subtraction). What picks among them is mostly **compile-time features
that act on the whole crate**: `fixed-point`, `nstep-half`, `fixed-point-llr` (144 sites, `FIXED_POINT_CFG_INVENTORY.md`).

*Since 2026-12-01 (decoupling plan S5, `de0a182`)* this paragraph is the state the analysis started from, not the current one: `fixed-point` is now `cells-flow`, which is additive
(`full,cells-flow` keeps the host's faithful pipeline beside the cells flows), and the old S3 flow is behind `old-s3-flow`, deprecated and not additive; its per-candidate Goertzel is deprecated with it (`4309461`).

## 3. Why it is lopsided (the analysis)

**Facts** (history and documents):

| date | event |
|---|---|
| 2026-05-02 | `ft8::decode_block`: the embedded migration (`f118a649`). The first embedded target (an ESP32-S3) gets its own FT8 decode path beside the faithful one |
| 2026-05-05 | `nstep-half` (0.5.5): a crate-wide compile-time switch for the embedded recall |
| 2026-11-25 / 26 | the ICAP analysis, `band_bb` (experimental), and the **cells flow**: a port of icap-sdk's `ft8dec.c` (another algorithm family: its candidate search, the BP / OSD placement, a streaming subtraction), `d626a6fe` |
| 2026-11-27 | `PROFILES.md` (P0-P3) is written: **after** the three implementations exist, to organise them |
| 2026-11-28 | the hybrid is measured (`PI3_JT9_GAP.md` 15-16) |
| 2026-11-30 | the cfg inventory finds that the hybrid's "faithful" half was **not the host's pipeline**: `full,fixed-point` finds 393 of `jt9`'s 402 with 7 unattested extras, `full` 402 and 0 |

`release-status.sh` already records the older form of the same trap: "FT8 reaches sync and spectrogram through its own `decode_block` copies" (issue #280, "learned the expensive way").

**Causes** (inference from the facts; the intent of the time was not checked, the owner's memory is the better source):

1. **Implementations grew per target, in place.** The unit of design was a target (the S3 board, then an SD-card radio's decoder, then the host), not a use. The classes
   P0-P3 came after the code. Structure first, requirements second.
2. **Variation was written as compile-time, crate-wide cfgs, not as values or types a flow carries.** A feature meant "build for the board" and silently rewrote the faithful
   pipeline too (class D of the inventory: the BP kind, the SNR and its gate, the search step, the spectrogram's number type). Two flows could not share a binary.
   Everything that needed both, the hybrid first, needed a refactor (the decoupling plan's S1-S6) just to exist.
3. **Another algorithm family was imported as a divergence.** The cells flow is `ft8dec`'s approach, not `ft8b`'s. Under principle 1 (WSJT-X is the reference; a divergence
   is an option, marked) the divergences accumulated, and the recall gap to the faithful pipeline (87 % against 93-97 %) was then closed by calling the other decoder.
4. **The middle class was served by composing the two ends.** Cells for P0, faithful for the host; "what runs on P1 / P2" was answered by putting them together, not by design.
5. **The measurement base kept moving**: the faithful half of the hybrid was the 393-of-402 build; the cells baseline `p0_late` drifted from 1 169 to 1 143 after section 16 was written;
   the harness for the embedded path lives in a crate named after a platform (`icap-app`, renamed `embedded-host` on 2026-11-30).

**What the first version of this note did**: it added one more subtractor (`subtract_tones_lpf`: f32, rustfft, 12 kHz `i16`) to the cells flow and called the result "one
decoder, one numeric path". It kept causes 1 and 2 and chose a different composition. The review (section 8, finding 6) says so.

## 4. How the symptoms follow

| symptom | from |
|---|---|
| two complete decoders in one binary, two searches, two representations | 1, 3, 4 |
| the same signal subtracted twice (the cells' light subtraction, then the faithful pass's exact one) | 3, 4 |
| the hybrid needs the whole decoupling plan before it can be built | 2 |
| "the faithful" in earlier measurements was another build | 2, 5 |
| every option (OSD cap, SIC passes, AP, depth) exists as a flow-specific knob | 1, 2 |

*Since 2026-12-01 (S5)*: the third row no longer holds: the hybrid builds in one `full,cells-flow` binary, and the measurements of section 5 were taken in that build. The other rows still hold.

## 5. Measurements

Host (x86-64), one thread pinned to a core, an idle machine (my runs and the reviewer's re-runs; the first timings of this work, taken under load, are discarded). **60 slots**: the 22
vendored recordings (references `jt9` beta6) and ft8_lib's 38 `20m_busy` slots at 9fec6ca3 (references its lists): **1 338 reference messages**. `hits` = reference messages decoded,
`extras` = decoded messages in no reference. The decode is deterministic: one run a configuration. **Scoring**: a per-slot set of normalised messages, so nothing is counted
twice and a union of two stages cannot double-count. **The `<>` columns** normalise a hash `<...>` / `<CALL>` to one token on both sides: the cells flow prints `<...>` where
7 reference lines carry a resolved hash, which scores 3-7 hits against the cells rows (0.2-0.5 points) in the plain columns. **The faithful rows are the host's `Decoder<Ft8>`** (a `full,cells-flow` build; decoupling plan S5, 2026-11-30). The first version of this note measured them in a `fixed-point` build, which is not the host's pipeline
(its coarse search runs on the old S3 flow's `u16` spectrogram: 393 of `jt9`'s 402, section 3); those rows are kept in 5.1's last paragraph. Every cells and hybrid row is **identical in the two builds** (11 configurations, same session). `qso3_busy` instruction counts are one slot, callgrind, one thread (0.5 M of start-up).

### 5.0 What counts: the deadline (read from the code, 2026-12-01)

A decode is **for a reply** only if it is done before the slot boundary, and otherwise only for the log and the screen. From the code (`embedded-poc/embedded-shared/src/dual_core.rs` 448-500, `embedded-poc/m5stack-cores3-app/src/decode_pipeline.rs` 296-317, `mfsk-core/src/decoder/mod.rs` 268-275 and 697-726):

- FT8's signals occupy 0.5 s .. **13.14 s** of the 15 s slot. WSJT-X **commits the next message at the boundary** (`m_bTxTime`, tx1 = 0): a decode that lands later "cannot change what is sent this period". The 0.5 s after the boundary is the transceiver's (PTT, rig turnaround, modulator
  padding), not the decoder's. The CoreS3's 500 ms is **not** a reply deadline: the code says it protects the next slot's audio pipeline, and that the number to watch once the board transmits is `post_slotend` against 0 (on air, 2026-09-19: median 332 ms, p90 479 ms, so the board's window path ends **after** the boundary on most slots; it does not transmit).
- The library's early decode (`Decoder::decode_prefix`, FT8 under `SicEarly`) has three points: **checkpoint A** at 141 696 samples (11.8 s; its rows are `Stage::Early`, "soon enough to answer in the next period"), **B** at 162 432 (13.5 s; subtracts, returns nothing), and the **end** at the full 180 000 samples (15 s; `Stage::Final`).
  The end stage needs the whole slot, so it runs **after** the boundary by construction.
- So there are two kinds of decode, and they are not compared with each other: **(1) completes before the boundary** (can be answered; counted as hits for a station that replies), **(2) completes after the boundary** (counted as hits for a receiver, a logger, a skimmer; never for a reply). A class that answers is judged on (1) only.

Scoring and corpus as below (60 slots, 1 338 references, `<>` folded, per-slot sets). Cost is Apple M5 **instructions retired** (`scripts/arm-profile.sh`, `PROFILES.md` section 8) where it was measured, and x86 ms a slot (one thread, this box) otherwise; **a time on a Pi 3B or a Cortex-A9 is not measured**: the "slower than this box" column is the break-even, not a prediction.

### 5.1 (rewritten 2026-12-01) The two kinds of decode

**(1) Completes before the boundary** (a reply can use it). Faithful `Decoder<Ft8>`, `SicEarly`, AP off, 60 slots (Fast: 58, two slots did not time; not traced):

| stage | starts | hits | of 1 338 | extras | x86 ms a slot, stage (mean / max) | window to the boundary | break-even: a core this much slower than this box still makes it (window / max ms) |
|---|---|---:|---:|---:|---|---|---:|
| faithful Fast, checkpoint A | 11.8 s | 961 | 71.8 % | 15 | 121 / 162 | 3.2 s | about 20 times |
| faithful **Normal**, checkpoint A | 11.8 s | **1 124** | **84.0 %** | 33 | 132 / 182 | 3.2 s | about **18** times (24 on the mean) |
| faithful **Deep**, checkpoint A | 11.8 s | **1 206** | **90.1 %** | 46 | 226 / 276 | 3.2 s | about **12** times (14 on the mean) |
| cells flow, window path (`p0_window`; the CoreS3's) | 14.08 s (row pair 87) | 961 | 71.8 % | 24 | 31 / 40 | 0.92 s | about **23** times (30 on the mean) |

The A stage decodes from 70 of the 79 symbols (11.8 s): that is why it finds 84 % and not 97 %; the strong signals come first. Instructions of the A stage on the M5 were **not** measured (the M5 run is the whole decode); as a share of the x86 time it is
about 35 % (Normal) and 38 % (Deep) of 4 039 / 7 584 M, **an assumption**, which would be 1.4 G and 2.9 G. The cells window path is 262 M on the M5. *The CoreS3, as built, ends this path 0.27-0.48 s after the boundary on air (above): by 5.0 it is in (2) today.*

**(2) Completes after the boundary** (the log, the screen, a receiver). Everything that needs the whole slot, run to completion; cost on the M5 (instructions retired, `qso3_busy`), hits on the 60 slots:

| configuration | M5 M instr | hits | of 1 338 | extras |
|---|---:|---:|---:|---:|
| cells flow, late path (`p0_late`: 2 passes, capped OSD) | 500 | 1 146 | 85.7 % | 52 |
| `decode_block_low_mem`, 15 candidates (one pass) | 633 | 730 | 54.6 % | 7 |
| `decode_block_low_mem`, 30 candidates (one pass) | 855 | 907 | 67.8 % | 18 |
| **coarse-to-fine**: `p0_late`, then the fine pass on 10 undecoded candidates (`hybrid2:10:0:2`) | 893 | 1 208 | 90.3 % | 74 |
| cells flow, 3 passes with OSD (`sic3osd`) | 1 139 | 1 176 | 87.9 % | 63 |
| `band_bb`, 1 pass, 30 candidates | 1 154 | 905 | 67.6 % | 18 |
| faithful Fast, run to completion | 1 203 | 1 139 | 85.1 % | 27 |
| `band_bb`, 3 passes, 15 candidates | 1 883 | 1 189 | 88.9 % | 53 |
| `band_bb`, 3 passes, 30 candidates | 2 458 | 1 241 | 92.8 % | 69 |
| faithful Normal, run to completion | 4 039 | 1 298 | 97.0 % | 94 |
| faithful Deep, run to completion | 7 584 | 1 321 | 98.7 % | 120 |

(The faithful rows with `SicEarly` find the same sets in total: Normal 1 124 early + 174 final-only = 1 298; Deep 1 206 + 115 = 1 321; Fast 961 + 221 = 1 182 against 1 139 without it, at 3 times the time.)

**Reading.**

1. **For a class that answers, only the first table counts**: the faithful early stage (84 % of the references with Normal, 90 % with Deep, from 11.8 s) and the cells window path (72 %, from 14.08 s). Whether a core makes them depends on how much slower it is than this x86 box: Normal's A stage up to about 18-24 times, Deep's 12-14, the cells window path 23-30.
   How slow a Pi 3B or a Cortex-A9 is, against this box, is **not measured**; the table gives the number to compare it with. Everything in the second table is **after the deadline** for such a class, whatever its recall.
2. **For a receiver, a logger or a skimmer, only the second table counts**, and the efficient line is: `p0_late` (500 M, 85.7 %) -> coarse-to-fine (893 M, 90.3 %) -> `band_bb` 3 passes 30 candidates (2 458 M, 92.8 %) -> Normal (4 039 M, 97.0 %) -> Deep (7 584 M, 98.7 %).
   Dominated, by both cost and recall: `sic3osd` and Fast (by coarse-to-fine), `decode_block_low_mem` and `band_bb` with one pass (by `p0_late`), `band_bb` 3 passes 15 candidates (by coarse-to-fine, at half the cost).
3. On **AArch64** (M5) the instruction counts of the faithful pipeline are the x86 ones (+5 %, 0 %, -5 % for Normal, Deep, Fast) and the cells flow's are about 20 % lower: the earlier "ARM needs 20-40 % more" is not seen, and the cells flow is relatively cheaper there.
4. **Precision**: the extras beside the early rows (15 / 33 / 46) and the final ones are only an upper bound on phantoms (the `b_*` lists are incomplete).

### 5.1c The first version's table (x86, callgrind, run to completion; kept because other notes cite it)

| configuration | hits | extras | hits `<>` | extras `<>` | host ms a slot | M instr (`qso3_busy`) |
|---|---|---|---|---|---|---|
| cells `p0_window` (the window path: 1 pass, 30 candidates, OSD capped at 6) | 960 | 25 | 961 | 24 | 30 | 327 |
| cells `p0_late` (the board's late path: 2 passes, capped OSD) | 1 143 | 55 | 1 146 | 52 | 57 | 639 |
| cells `sic1osd` / `sic2osd` / `sic3osd` (OSD at once, no cap: what P1 / P2 may run) | 975 / 1 160 / 1 171 | 32 / 65 / 68 | 976 / 1 163 / 1 176 | 31 / 62 / 63 | 40 / 74 / 106 | — / — / 1 414 |
| cells `sic5osd` | 1 171 | 68 | 1 176 | 63 | — | — |
| coarse-to-fine: `p0_late`, then the fine pass (faithful Deep) on 10 undecoded candidates, 2 rounds (`hybrid2:10:0:2`) | 1 205 | 77 | 1 208 | 74 | **83** | — |
| coarse-to-fine 10 + 10 candidates, the `known` within 30 Hz subtracted (`10:10:2:near30`) | 1 243 | 102 | 1 246 | 99 | 158 | — |
| coarse-to-fine 30 + 30, within 30 Hz | 1 263 | 116 | 1 267 | 112 | 230 | — |
| coarse-to-fine 30 + 30, all of `known` (`30:30:2:known`) | 1 266 | 121 | 1 270 | 117 | 267 | 2 588 |
| cells `sic3osd`, then the 6 strongest subtracted (plain low-pass, the cells' own places), a 2-pass cells stage (`hybrid4:3:6:lpfonly:2`) | 1 210 | 85 | 1 217 | 78 | 200 | 2 685 |
| the same, all (about 20) subtracted | 1 221 | 86 | 1 226 | 81 | 229 | 2 821 |
| the same, all subtracted with the place refined (`exact`), 1 pass | 1 213 | 98 | 1 220 | 91 | 846 | 10 062 |
| faithful Fast / Normal / Deep, AP off (the host's pipeline) | 1 138 / 1 297 / 1 320 | 28 / 95 / 121 | 1 139 / 1 298 / 1 321 | 27 / 94 / 120 | 108 / 370 / 587 | 1 265 / 3 848 / 7 568 |

The first version's faithful rows (the `fixed-point` build, same corpus, same machine): Fast / Normal / Deep 1 116 / 1 245 / 1 299 hits, 28 / 86 / 117 extras, 110 / 372 / 594 ms, 1 360 / 3 912 / 7 455 M: the host's pipeline finds **+22 / +52 / +21** more and costs about the same
(the instruction counts differ by -7 % / -2 % / +2 %). The `PROFILES.md` section 8 counts for the f32 faithful, 7 280 / 13 050 M for Normal / Deep, are 1.9 / 1.7 times this build's: not reconciled (another slot or build; not checked).

**Reading (corrected 2026-11-30: against the host's faithful pipeline).** The first version found the coarse-to-fine *above* faithful Normal (1 266 against 1 245) at 72 % of its time; **that came from the weaker `fixed-point` faithful: against the host's, the largest coarse-to-fine is 31 hits *below* Normal (1 266 against 1 297) with 26 more extras (121 against 95), at 72 % of Normal's time (267 against 370 ms) and 67 % of its instructions (2.59 against 3.85 G)**. The hybrids sit on the cheap part of the same cost-recall curve (57 ms 1 143; 83 ms 1 205; 158 ms 1 243; 267 ms 1 266; Faithful Normal 370 ms 1 297; Deep 587 ms 1 320), and Normal continues it (+31 hits for +103 ms). Faithful Fast (108 ms, 1 138) is dominated by `p0_late` (57 ms, 1 143) and by every coarse-to-fine. What stands: the cheap coarse-to-fine decodes reach the recall of "cells plus subtraction" faster. On this host, at one thread: the coarse-to-fine with a few faithful candidates reaches the recall of "cells plus subtraction" in **41 % of its time** with fewer extras
(`10:0:2`: 1 205 / 83 ms against 1 210 / 200 ms), and the 10 + 10 coarse-to-fine beats it on hits and on time (1 243 / 158 ms). The instruction counts of the two agree (2.59 G and 2.69 G for the
largest of each). **Cost and recall do not argue against the coarse-to-fine; the argument against it is the structure of section 3.** The ratio of an ARM core's cost for the faithful f32
pipeline against the cells flow's fixed-point one is **not measured** and could change this.

### 5.2 Is a message to a station easier than a CQ? (no)

The references split by their first word: `CQ` 481, the rest 857 (replies, reports, RR73 / 73: a stand-in for "addressed to someone", not for "addressed to MyCall").

| configuration | CQ | not CQ |
|---|---|---|
| cells `p0_window` | 71.9 % | 71.6 % (614 / 857) |
| cells `p0_late` | 87.1 % | 84.5 % |
| faithful Fast / Normal / Deep (the host's) | 85.0 / 95.8 / 97.7 % | 85.1 / 97.5 / 99.2 % |

The window path alone reaches about 72 % of the addressed messages: a reply deadline cannot rest on it alone. The QSO-context AP at the partner's place is `PI3_JT9_GAP.md` sections 22-25.

### 5.3 What the coarse-to-fine decode's gain is made of

`hybrid3`: the cells flow (`p0_late`), the faithful *subtractor* on its decodes, the cells flow again on the residual (no faithful ladder). Against `p0_late` = 1 143:

| second stage / subtraction | hits | extras |
|---|---|---|
| `p0_window` 30 candidates, `exact`, all | 1 184 (+41) | 78 |
| `p0_late` 30 candidates, `exact`, all (about 20) | 1 202 (+59) | 89 |
| `p0_late`, the 3 / 6 / 10 / 15 strongest | 1 177 / 1 182 / 1 187 / 1 197 | 74 / 76 / 78 / 86 |
| `p0_late`, all: the cells' own place, plain low-pass (`lpfonly`) | 1 192 (+49) | 67 |
| `p0_late`, all: the frequency refined (`refinefreq`) | 1 192 (+49) | 66 |
| the coarse-to-fine of 5.1 (faithful ladder on 30 + 30 failed candidates) | 1 266 (+123) | 121 |

The subtraction accounts for +41 to +59 of the coarse-to-fine decode's +123 (a third to a half; the range is the choice of second stage, and it assumes the gains add, which was not tested: the coarse-to-fine decode's
faithful pass decodes the failed candidates, not a fresh search). A refined **frequency** gives nothing; a refined **DT** gives +10 hits and +22 extras on this baseline and nothing on the
`sic3osd` baseline (`exact` 1 213 / 98 against `lpfonly` 1 215 / 84), at 15 times the subtraction's time (35.5 against 2.3 ms a signal) and, in callgrind, 64 % of that run's instructions in `refine_freq`.
Of the rest of the coarse-to-fine decode's gain (the faithful pass's own decode: its ladder, its rounds, the depth) nothing is separated here. More candidates for the second stage give nothing (30 -> 100: +1; measured for this stage only).

### 5.4 The two ideas of the owner

(i) **More light SIC passes**: `sic3osd` = `sic5osd` = 1 171; `sic2osd` is 1 160. They saturate at 3 passes (`PI3_JT9_GAP.md` section 6 found the same plateau).
(ii) **A non-incremental subtraction, then the cells flow again** (`hybrid4`, first stage `sic3osd`, 1 171): K strongest subtracted, second stage 1 pass: K = 3 / 6 / 10 / all 1 185 / 1 189 / 1 199 / 1 215;
with a 2-pass second stage K = 6 1 210, all 1 221. It adds, but **the mechanism is not established**: at depth 1 the same subtraction (`hybrid4:1:99:lpfonly:1`, 1 060) is far behind the light SIC's second pass
(`sic2osd`, 1 160). A fresh search on a residual, or a second subtractor that catches different leftovers, may be the cause, not "a better subtraction". The control that would settle it:
keep everything but the subtractor fixed (light-subtract all decodes at 8 kHz, then a fresh `decode_block_cells` pass).

### 5.5 Cost of the late stage

Subtraction alone: about 2.3-3.8 ms a signal on the host (warm; a fixed part of about 5 ms a slot is in the first call of each slot; the per-signal figure of the first, loaded run is not repeated idle), about 27 M instructions
after the one-off 93 M of FFT planning. **The late stage as a whole** (the second cells decode included) costs +91 ms a slot over `sic3osd`, +1.27 G instructions (+90 %): the subtraction is 13 ms of it.
Two extrapolations to a Pi 3B disagree: instructions (`PROFILES.md` section 8, 1.0-1.5 ns an instruction) give 2.7-4.0 s for the whole `hybrid4:3:6:lpfonly:2`; the host's wall time (200 ms a slot, 25-40 times) gives 5-8 s.
Which is nearer is unknown (an ARM run decides it); on a 32-bit Cortex-A9 `rustc` offers NEON only as an unstable feature (`MANUAL_SERVE.md`), so the FFT-heavy subtraction would be scalar. `PI3_JT9_GAP.md` section 13 measured 1.07 times from four threads for the **faithful** pipeline (the `fixed-point` build's, before 2026-11-30's re-measurement) (it concluded the coarse-to-fine must cost less than the faithful pipeline and that the application deals candidates out to the cores); for the cells flow it is not measured.

## 6. What follows

1. **The recommendation of the first version is withdrawn, and the comparison is now by the deadline (5.0, 5.1).** For a class that **answers**, the decodes that count are those that complete before the boundary: the faithful early stage (checkpoint A: 84 % of the references with Normal, 90 % with Deep, at 11.8 s, a 3.2 s window)
   and the cells window path (72 %, from 14.08 s, a 0.92 s window); whether a core makes them is a question of how much slower it is than the x86 box (Normal's A stage up to about 18-24 times, Deep's 12-14, the cells window path 23-30), which is **not measured** for a Pi 3B or a Cortex-A9. For a class that only **receives** (a logger, a skimmer), the question is where on the cost-recall line the time budget ends:
   `p0_late` -> coarse-to-fine -> `band_bb` 3 passes -> Normal -> Deep (5.1, second table). The first version's "the coarse-to-fine decode beats faithful Normal" was an artefact of the weaker `fixed-point` faithful; against the host's it is a cheaper point on the same line, and **it needs the whole slot, so it is never a reply decode**.
2. **The design question is not "which composition" but "what are the stages, and which of their choices are values."** If the stages (search, cell / spectrogram representation, BP kind, OSD, subtraction, number of passes) were
   parameters of one pipeline, the coarse-to-fine, the cells-only flow and the faithful pipeline would be **schedules over it** (for a class: a window schedule, a late schedule), and the cost-recall trade-off would be a choice of schedule. The decoupling plan's
   S1-S5 (the BP kind as a value, the step as a value, additive features) are steps in that direction; they were planned to make the coarse-to-fine buildable, and they would stay useful on this reading.
3. **The next design step** (not done): list the stages and which knobs exist now (from the inventory's classes), mark which must be a type (a number representation) and which can be a value, and write the schedules of the classes as data,
   with the cost model of 5.1 (instructions) as the arbiter.
4. **Measurements that could change the picture**: the A stage's instruction count on an ARM core (the M5 run is the whole decode; measured: the cells flow is about 20 % cheaper on AArch64 and the faithful pipeline the same); **how much slower a Pi 3B or a Cortex-A9 is than the x86 box on the A stage and on the cells window path** (the break-even of 5.1); the coarse-to-fine decode on a `sic3osd` first stage (never run); the control of 5.4; a precision set for the extras.
5. For `mfsk-serve` (the owner's end goal): a feature that names a pipeline is meaningful only when there are two pipelines to choose from; with the faithful alone, a class preset names nothing. No feature is proposed now.

## 7. Open, and not done

No Pi / A9 run (every Pi figure is an extrapolation; the M5 gives **instruction counts** only, and the A stage's own are not measured); the faithful rows were re-measured once (2026-11-30) after the first version's review, with one run a configuration; Deep's remaining gain (the faithful pass's own decode) is not decomposed; the coarse-to-fine on a `sic3osd` first stage; the control of 5.4; **a precision set**: of the 18 extras the late stage of
`hybrid4:3:99:lpfonly:2` adds over `sic3osd` (the reviewer's count, re-checked: 86 against 68), 11 are also extras of faithful Normal or Deep (probably gaps in the reference lists), 7 are unattested (for example `b_03 CQ RX3ASQ KO95`, `b_38 <...> ZY50Y 73`), and for the 38 `b_*` slots an extra cannot tell a phantom from a missing reference line;
`CLAUDE.md` section 2.5 asks for the precision side with every recall figure, and a noise-only / attested guard must exist before any new stage does. One corpus. The cells baseline drifted (1 143 here, 1 169 in an older note; the `d` floor of issue #765, the AP rung: not traced). Intent of the time (section 3's causes): not checked with the owner.

## 8. Review of the first version (a `reviewer` agent, 2026-11-30) and what was done

Every table number matched the raw files; the scoring and the subtraction's inputs (DT convention, the 77 bits, the order) are sound. Findings and their disposition in this version:

| finding | disposition |
|---|---|
| 1 (high): the proposal was never compared on cost with the coarse-to-fine, which is cheaper at the same recall | 5.1 has the cost columns and says so; the recommendation is withdrawn (6.1) |
| 2 (high): the Pi time for K = 6 counted the subtraction only | 5.5: the late stage as a whole, two extrapolations that disagree |
| 3 (high): the decoupling plan's pointer said "most of the coarse-to-fine decode's gain" | reworded to "a third to a half", and to what the note now says (this commit) |
| 4: "the refined place gives nothing" | 5.3: frequency nothing, DT +10 hits and +22 extras on `p0_late`, nothing on `sic3osd` |
| 5: the mechanism of the late stage is not established (`sic1osd` / `sic2osd` controls) | 5.4 |
| 6: the proposal brought back the flaws charged to the coarse-to-fine ("one numeric path" was false; a bit-equality test over an f32 rustfft path is infeasible) | 3 (last paragraph); no architecture is proposed |
| 7: recall without the precision side | the extras are beside every recall figure; 7 lists what is unattested |
| 8: the `<...>` hash rendering biases the cells rows | the `<>` columns |
| 9: the note was stale against its own later data (idle timing, callgrind) | 5.1, 5.5 |
| 10: wording stronger than the data ("about +4 points", "more candidates: none pays") | the late stage's gain is +2.9 points (K = 6) to +3.7 (all); "more candidates" is for the second stage only |
| 11: stale comments in the example | fixed |

## 9. Reproduction

```sh
git clone https://github.com/kgoba/ft8_lib && git -C ft8_lib checkout 9fec6ca3      # MIT; the 38 busy slots and their lists
python3 scripts/cands-corpus.py slots ft8_lib                                         # a_* (22) and b_* (38) are the 60 slots
cargo build --release -p mfsk-core --features full,cells-flow,internal-testing --example pi3_sweep      # the host's faithful; `full,fixed-point` gives the first version's
cd slots && RAYON_NUM_THREADS=1 taskset -c 2 ../target/release/examples/pi3_sweep <config> a_*.wav b_*.wav     # last line `T <decodes> <hits> <extras> <ms>`
# configs: cells:p0_window  cells:p0_late  cells:sic1osd|sic2osd|sic3osd|sic5osd  fast:off  normal:off  deep:off
#          hybrid2:10:0:2  hybrid2:10:10:2:near30  hybrid2:30:30:2:known     (the faithful pass on the cells flow's failed candidates)
#          hybrid3:late:30[:K[:exact|refinefreq|lpfonly]]   hybrid4:<p1>:<K>:lpfonly:<p2>
# instruction counts: valgrind --tool=callgrind ... pi3_sweep <config> qso3_busy.wav   (a slot directory with a `.ref` beside it)
```

`cands-corpus.py` also builds the generated sets under `embedded-poc/assets` when they exist; take `a_*` and `b_*` only. The hash normalisation of the `<>` columns is a re-score of the saved `D` lines
(`<...>` and `<CALL>` to `<>` on both sides); the example's own `T` line is the plain one.

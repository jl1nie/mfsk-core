# rp2350-qemu: the FT8 cells flow's window path on a Cortex-M33

The RP2350 (a Raspberry Pi Pico 2) has two Cortex-M33 cores (single-precision FPU, DSP extension), 520 KB of SRAM and no PSRAM. QEMU has no RP2350 machine, but
`mps2-an505` is a Cortex-M33 with the same instruction set: this crate builds the library for `thumbv8m.main-none-eabihf` without `std`, runs one slot through the
cells flow **as the CoreS3 app drives it** (`CellsProducer` -> `search_cells` -> `merge_cells_parts` -> `CellsWorker::decode_candidate_hs` -> the deferred OSD pass;
not `decode_block_cells_with`, which builds the whole band in one call for the host), and prints what the run decoded, the **peak heap**, and the **instructions**
(a TCG plugin, `tools/insncount.c`). No time: QEMU does not model the core's clock, caches or flash; instructions divided by an assumed throughput is the estimate
(`docs/notes/P1_P2_DECODER_DESIGN.md` section 0).

```sh
./run-slots.sh ../assets/*.wav   # the Pico 2 path over many slots against the host's embedded-p0 window
./run.sh fit        # RAM 512 KB, heap 360 KB: does it fit a Pico 2
./run.sh measure    # RAM 2 MB: the peak is printed whatever it is
FRONT=f32 ./run.sh measure   # the front end's 2560-point FFT with an f32 inner kernel (microfft)
```

Measured 2026-12-01 (`qso3_busy`, `p0_window`, the library's software i16 FFT, `microfft` for the f32 planner that the window path never asks for):

| | front end i16 | front end f32 |
|---|---:|---:|
| decodes | the host's 11 messages (`embedded-p0 window`) | the same 11 |
| peak heap, **slot audio included** (240 KB at 8 kHz) | **514 KB** (527 204 B); without the audio 280 KB | the same within 0.1 % |
| instructions | 232.3 M | 198.4 M (-14.6 %) |
| i16 FFT kernel, 256 points | 49.7 k instructions | f32 `microfft::cfft_256`: 18.2 k |

The window path makes **92 i16 2560-point FFTs and no f32 FFT**: the front end is integer, the back end (LLR, BP, OSD) f32. The ten inner 256-point FFTs of each
2560-point transform are the part that moves to f32; the outer stage is f32 in the library already.

**Does it fit a Pico 2 (520 KB SRAM)?** With the whole slot held, no: `CellsProducer::finish(&audio)` reads the slot from its start, so the slot's 240 KB (8 kHz) sits beside the 172 KB cell store: **514 KB** of heap. With the producer fed a **sliding window** (`advance_window` / `finish_window` / `first_needed`, blocks of 800 samples as a CoreS3 chunk), the audio held is at most 4 800 samples (9 KB) and the peak heap is **280 KB**; `./run.sh fit` (heap 360 KB, RAM 512 KB) runs and decodes the same 11 messages. (A first version of this note said 280 KB for the whole-slot flow: that figure left the audio out of the count.) Instructions: 251.6 M with the window against 231.1 M with the whole slot (+3.6 M the producer; about 14 M sits in the code after it and is not explained); the front end's f32 kernel takes 14.6 % off.

256-point FFT kernel, instructions each (M33, QEMU, `RP2350_BENCH`, a fresh input every time, the refill subtracted): library i16 46 385; CMSIS-DSP `arm_cfft_q15` 18 552; CMSIS-DSP `arm_cfft_f32` 17 659; microfft f32 16 271. CMSIS-DSP (`cmsis/build.sh`, clang, Apache-2.0, not vendored) does not beat the pure-Rust f32 kernel on the M33, so it is not used. Cycles are not known: the Cortex-M33 TRM (r1p0) has no per-instruction timing table (checked 2026-12-01: in-order pipeline, limited dual issue of 16-bit pairs, FPv5 single precision with fused MAC, DWT `CYCCNT` / `CPICNT` / `LSUCNT`), so the order of the kernels in time is for a board to say.

## The Pico 2 path (provisional): what `run-slots.sh` measured

The path is the window path of the cells flow as the firmware here drives it: the slot arrives in 800-sample blocks, `CellsProducer::advance_window` makes the cells from a window of 4 800 samples at most, the front end's 2560-point FFT has microfft's f32 inner kernel, `search_cells` + `merge_cells_parts`, `CellsWorker` over the candidates and the deferred OSD pass (best 6), **one core**. RAM 512 KB, heap arena 360 KB. 26 vendored slots (the `embedded-poc/assets` wavs), the host reference is `embedded-p0 window` (the board's build), 2026-12-01:

| | host (`embedded-p0 window`) | M33 under QEMU, f32 front end | M33, i16 front end |
|---|---:|---:|---:|
| messages, 26 slots | 303 | **301**, none that the host lacks | 303 (the same set as the host, slot by slot) |
| peak heap | | **max 292 KB** (273-292), no allocation failure | 282 / 291 on the two slots |
| instructions per slot | | median 196 M, max 228 M | 217 M / 221 M on the two slots (+12 %) |

Against **`jt9`** (v3.3.0-beta6 built by `scripts/build_jt9_upstream.sh`, `jt9 -8 -d 3 -L 200 -H 3000`; `gen-jt9-ref.sh` makes the reference; on the 22 vendored slots it reproduces `tests/fixtures/ft8_lib_jt9_beta6.tsv` exactly), **60 slots: the 22 vendored recordings and ft8_lib's 38 busy 20 m slots**, 2026-12-01:

| | refs | host `embedded-p0 window` (i16 flow) | M33, i16 front end | M33, f32 front end (default) |
|---|---:|---:|---:|---:|
| 22 recordings | 402 | 280 (69.7 %) | 280 (69.7 %) | 278 (69.2 %) |
| 38 busy 20 m | 1 056 | 731 (69.2 %) | 731 (69.2 %) | 729 (69.0 %) |
| **60 slots** | **1 458** | 1 011 (69.3 %) | **1 011 (69.3 %)** | **1 007 (69.1 %)** |
| decodes not in `jt9`'s list | | 8 | 8 | 10 |

The M33 build with the i16 front end gives the host's messages slot by slot; the f32 front end loses 4 of 1 458 (0.3 points) and adds 2 decodes that `jt9` does not list. No allocation failure on any slot; peak heap max 295 KB in the 360 KB arena (RAM 512 KB); instructions per slot: f32 median 199 M, max 233 M; i16 median 225 M, max 263 M on the busy slots. **The integer front end is our deviation from WSJT-X (`sync8` is float), not a fidelity to keep**, so the f32 front end is the default here (about 12 % fewer instructions: the path is bound by compute, not memory); `FRONT=i16` is the other side. `run-slots.sh` compares with `embedded-p0 window`, which is our own i16 flow, not WSJT-X.

**Where the 71.8 % (961 of 1 338) recorded for the window path comes from, and why it differs from the 69.3 % above.** The 1 338 is the 22 recordings (402, `jt9` beta6) plus **ft8_lib's own expected decodes for the 38 busy slots (936: `ft8_lib/test/wav/20m_busy/*.txt`, `cat *.txt | wc -l`)**, not a `jt9` run. `jt9` beta6 (`-d 3`) lists 1 056 on those slots: 923 are in both, 13 only in ft8_lib's list, 133 only in `jt9` beta6's, so the same decodes score lower against the longer list. Against the 1 338 (message text only, per slot): host `embedded-p0 window` 985 (73.6 %), M33 i16 front end 985 (73.6 %), M33 f32 front end 982 (73.4 %); on the 38 slots alone, against the 936: 705 / 705 / 704 (75.3 % / 75.3 % / 75.2 %). **Reconciled (2026-12-01): 985 here against the 961 recorded is the resampler, not the flow.** `pi3_sweep cells:p0_window` over the same 60 slots and the same 1 338 references gives 985 decodes, **960 hits**, 25 extras: the recorded 961. It resamples 12 kHz to 8 kHz with the library's `resample_to_8k` (a 40 dB low-pass, then linear interpolation); `embedded-p0` and the firmware here are fed by this crate's windowed sinc (96 taps, double precision: a model of the 8 kHz audio a radio hands over). The M33 firmware with the i16 front end on slots made by `resample_to_8k` (`SLOT_RESAMPLER=lib ./run-slots.sh`) gives **985 decodes, 960 hits: the same as `pi3_sweep`**. So the flow is the same in the three harnesses, and the linear-interpolation resampler costs 25 of 1 338 references (1.9 points) against the sinc one: the audio's rate conversion matters as much as the front end's numerics, and what a Pico 2 would get depends on what feeds it (8 kHz from the radio, or 12 kHz resampled on the board). Of the 33 decodes the f32 build makes on the busy slots that ft8_lib's list lacks, 26 are in `jt9` beta6's list. Not measured: time on a Pico 2, the second core.

## The deadline budget (no board: instructions, and an assumed throughput)

`qso3_busy`, default build (f32 front end), instructions by stage (`RP2350_STAGE=feed|producer|all`): the firmware's own feed of the slot 12.7 M (a board's DMA does it), feed + producer 74.9 M (92 FFTs and 93 pairs: the same on every slot), the whole run 216.5 M, so **141.7 M after the producer** (search, BP, OSD). By function: BP (`bp_decode_generic_nms_with_scratch`) 71.5 M (33 %), the front end's FFT wrapper 30.0 M + microfft 7.6 M, `make_pair` 15.7 M, OSD 12.5 M, software double add / mul 5.9 M.

What has to finish after the signals end (13.14 s) and before the slot boundary (15 s, the reply is decided there): the producer runs while the slot is received, so the **instructions after the producer stage** are the budget. Over 64 slots (the 26 vendored wavs and ft8_lib's 38 busy ones): median 121 M, p90 142 M, max 158 M. In 1.86 s that needs **0.065 / 0.076 / 0.085 G instr/s** (twice that for a 2x margin: 0.13 / 0.15 / 0.17). At the assumed 0.12-0.17 G instr/s of a 150 MHz M33 (an assumption: the TRM has no per-instruction cycle table) the rest takes 0.71-1.01 s (median) and 0.93-1.32 s (worst slot): inside 1.86 s on every slot at both ends of the assumption, with the 2x margin only at the upper end. Not counted: a board's USB audio, Wi-Fi and CAT, the search starting before the store is complete (a possible gain, not measured), the second core (BP is a third of the run and per candidate, so a split is possible; the cost of two cores sharing the SRAM is not known for the RP2350). What would change the answer: cycles per instruction on the real core.

## The late path on the Cortex-M33 (`RP2350_PRESET=late`, `./run-slots.sh` with `RP2350_PRESET=late`)

`CellsOptions::p0_late()` driven as the board's late path is (`CellsProducer`, `search_cells`, then `sic_passes_osd`: `ft8dec`'s incremental subtraction over the caller's memory, 2 passes, the OSD capped at 6 in each round, `SicStorage` held), the slot's audio **held whole in the heap and counted** (the subtraction makes the cells of the residual from the audio, so it is needed after the first pass). Built as a measurement (RAM 2 MB): it does not fit 512 KB. 2026-12-01, 64 slots (the 26 vendored wavs and ft8_lib's 38 busy slots), f32 front end, sinc-resampled slots:

| | window path | **late path** |
|---|---:|---:|
| peak heap, audio included | 295 KB max | **624 KB max** (613 KB on `qso3_busy`: 234 KB audio, 527 KB when `SicStorage` is ready, the passes add about 86 KB) |
| instructions per slot | median 199 M, max 233 M | **median 600 M, max 665 M** |
| messages against the host's `embedded-p0 late` (1 256) | | M33 1 257, in both 1 250, no PANIC |
| recall, 60 slots against the 1 338 references | 73.4 % (982) | **87.6 % (1 172)**; the host's flow 87.5 % (1 171); decodes not in the list 62 / 62 |

So **the late path does not fit a Pico 2 without PSRAM**: 624 KB against 520 KB, with the whole audio the larger part of the gap; without the audio it would be about 390 KB. The instructions after the producer are about 525 M (median) to 590 M (worst), which at the assumed 0.12-0.17 G instr/s is 3.1-4.9 s: the late path ends 1.2-3.0 s after the slot boundary, so it is a decode for the log, not for the reply. (The recall of the late path recorded elsewhere, 85.7 %, was measured with the library's linear-interpolation resampler; the sinc-resampled slots give 87.5 %.)

## Speed: where the late path's instructions go, and what did not help (2026-12-01, `qso3_busy`)

Late path, 499.7 M instructions: the incremental subtraction (`ResidualSource`, `sig_corr` / `sig_sub`) 145.7 M (29 %), BP 93.7 M (19 %), the search's scoring (`band_best`) 63.3 M (13 %), the front end's FFT (the f32 wrapper 60.1 M, microfft 24 M) 17 %, OSD 26.1 M (5 %); the software double add / mul 13.9 M (3 %). The subtraction's inner loop is about 60 instructions a sample and a signal (2.4 M sample-steps a pass); its transition zones (37 % of the samples) look the phase up in a table with a linear interpolation (`psc`, 23.8 M).

Measured, instruction counts (deterministic): `-C target-cpu=cortex-m33` in `.cargo/config.toml`: window path 217.7 M -> 209.7 M (-3.7 %), late path 499.7 M -> 495.0 M (-0.9 %), the same decodes (kept). **Did not help**: precomputing the ten twiddles of `fft_10` (it evaluates ten `cos` and ten `sin` per call; I expected about 47 M and measured 0.2 M: the loop's constants are folded at compile time on this target; not kept). No cheap win is left in the build; what remains is the loops themselves (the subtraction's inner loop, BP) and the second core.

**The subtraction's loops, rewritten to run a zone at a time (`ft8dec_sic`, same results bit for bit)**: late path 495.0 M -> **427.6 M** instructions on `qso3_busy` (-13.6 %); over 64 slots the median 600 M -> **488 M**, the worst 665 M -> **532 M**, no PANIC, the M33 decode sets identical; the window path is untouched (209.7 M). The same change on armv7 (QEMU user mode, 3 slots, the `full` host build) -8.8 to -9.7 %, on x86-64 (valgrind) -9.0 %, with the decodes' message, frequency, DT and SNR identical as bits (`mfsk-core/examples/sic_probe.rs`, 60 slots).

**The front end's FFT wrapper and the search's position sum (same decodes)**: the firmware's f32 2560-point transform (`F32Plan2560`) works in place on a 20 KB array of **stack** (not heap: a plan that kept it added 20 KB to the heap's peak, 287 KB -> 307 KB, measured), reads the samples through iterators and rounds to `i16` with no round trip through `f32`: window path 202.4 M -> **193.9 M** (-4.2 %), late path 415.2 M -> 398.2 M (-4.1 %); a firmware's stack must have room for the 20 KB while a slot's cells are made. With `carrier_scores`' fast path (`CHANGELOG`) and `target-cpu`: the window path on the 512 KB build over 64 slots, **median 199 M -> 175 M, worst 233 M -> 208 M**, peak heap max 295 KB, no PANIC, the decode sets identical to before.

Not measured: a Pico 2's time (no board), the late path, CMSIS-DSP's q15 (SIMD) against this Rust i16 kernel (it could reverse the comparison), 60 slots with an
f32 front end (one slot here).

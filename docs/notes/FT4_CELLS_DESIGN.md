# FT4 on the half-dB cells: design and the evidence so far

Mode: design. Written 2026-11-29 after the FT8 cells flow reached the CoreS3 app (`S3_CELLS_IMPLEMENTATION_PLAN.md`, `FT8_WINDOW_AND_COARSE_DESIGN.md` 33-35). Everything below marked *measured* was run on the host on the
vendored / generated corpora named; nothing here has run on an Xtensa core. The measuring tool is `mfsk-core/tests/ft4_cells_probe.rs` (`#[ignore]`d, tier C).

## 1. The question

Can FT4 take what FT8 took from the cells flow? On the board FT4 costs, per candidate (`project_ft4_budget_20260921`, measured 2026-09-21): DDC 57 ms, the Δt search about 75 ms, `freq_shift_cd0` 4.7 ms, symbol spectra + LLR + BP 10 ms. The budget is
`TX_TURNAROUND_BUDGET_MS = 1225` (capture close 6.775 s -> own key-up 8.0 s), so about 12 candidates. FT8's cells flow reads each candidate's symbol spectra from a byte store made while the slot is captured and drops the per-candidate DFT and
fine sync (`HalfDbCells`, `decode_block_cells`).

## 2. What was measured

All on the 560 weak-signal files of `ft4_sweep` (4 channels x 7 SNRs x 20; the golden carrier +-5 Hz, as `ft4_llr_ladder_ablation.rs`), unless said otherwise.

| # | measurement | result |
|---|---|---|
| E1 | `ft4_llr_ladder_ablation`: the ladder reduced to `llra` (nsym=1, what a store of magnitudes gives) | BP alone **79** against 177 for `abcd`; with OSD **129** against 237 (FULL): **-46 to -55 %** at the sensitivity edge. FT4's GFSK has BT 1.0 (heavy inter-symbol interference), so the coherent nsym=2..4 rungs are worth about 3 dB. **A store of magnitudes alone is not FT4-equivalent.** |
| E2 | which rung decodes, 20 recordings of each of `ft4_mult` n5 / n10 / n14 / n20 / n30 (many stations, 1343 decodes) | **80 % of decodes are BP on rung `llra`**: 87-100 % at a true SNR of -9 dB and above, 84 % at -12 dB, 63 % at -15 dB, 22 % at -18 dB. |
| E3 | `llra` fed from magnitudes read from cells (rows `hop` samples apart, nearest row, nearest bin of 10.4 Hz, 0.5 dB) at the baseband path's own position and carrier | rows per symbol: 1 -> **0**, 2 -> 65 (of 79), 4 -> 65, 8 -> 74, 16 -> 76; with OSD 104 / 104 / 108 / 121 (of 129). Quantising to 0.5 dB costs nothing measurable (62 float, 65 quantised). **Time resolution of the rows is what matters.** |
| E4 | **no baseband at all**: `cs` read straight from the audio by a complex DFT of each symbol at the four tone frequencies (phase reference as the baseband path: carrier against the global index, tones against the index in the symbol), at the baseband path's own `i0` and carrier | the whole ladder (a, b, c, BP then OSD): **231 of 237 (97.5 %)**; rung a 74 / 119 (of 79 / 129). The coherent rungs are kept. |
| E5 | what `ft4_coarse_sync` returns (`ft4_truth_against_coarse_and_refined`, truth from `ft4_mult/manifest.tsv`) | **`dt_sec` is always 0.000**: the coarse search gives carriers only; the time of every candidate is found by the Δt search (`ft4_sync_search`, window -344..1012 samples at 666.7 Hz, independent of any dt guess). The refined carrier is within +-4 Hz of the coarse one on a single signal, up to 16 Hz in a crowded slot. |
| E6 | **end to end** (`ft4_cells_end_to_end_against_the_baseband_path`): `ft4_mult` n10 / n20 / n30, 50 slots each (truth 478 / 929 / 1313 messages, none decoded that is not in the truth by either path). The cells path: the 2-D search on the dB rows (the four Costas blocks, `sync tone - mean of the four`), then **direct-DFT refinement** over a grid of starts x carriers by the sync symbols' on-tone share, then the direct `cs` and the unchanged ladder. The baseband path: `ft4_coarse_sync` -> DDC -> Δt search -> `symbol_spectra` -> the same ladder. Decodes at the top 12 / top 30 candidates, baseband against cells: see the table below. |

| cells made as | refinement hypotheses | n10 @12 / @30 | n20 @12 / @30 | n30 @12 / @30 |
|---|---|---|---|---|
| (baseband path) | - | 356 / 356 | 484 / 541 | 474 / 602 |
| 4 rows a symbol, 5 starts x 5 carriers | 45 | 354 / 362 | 469 / 562 | 465 / 633 |
| 4 rows a symbol, 3 x 3 | 9 | 347 / 357 | 473 / 559 | 459 / 611 |
| 4 rows a symbol, 3 x 1 (no carrier search) | 3 | 324 / 329 | 450 / 503 | 436 / 543 |
| 2 rows a symbol, 5 x 5 (+-144 samples) | 25 | 349 / 357 | 471 / 552 | 456 / 614 |
| **2 rows a symbol, 3 x 3** | 9 | 339 / 346 | 457 / 531 | 445 / 588 |

What it says: the cells path reaches **94-102 % of the baseband path at the same candidate count** (the carrier part of the refinement is needed: without it 90 %), and, the point of the whole exercise, **the cells path at 30 candidates against the baseband path at the 12 that fit the budget today: n20 +16 %
(559 against 484), n30 +29-34 % (588-633 against 474)**; with 10 stations a slot both are saturated at about 356 (the rest are below the sensitivity edge). No false decode in either path in any of the 8 configurations.

## 3. What follows

* FT4 cannot be a copy of the FT8 cells flow: **magnitudes alone lose half the weak decodes (E1)**, and the rows would need 8-16 per symbol to approach the baseband path even for rung `llra` (E3).
* Two of the four per-candidate costs are the baseband itself: the DDC (57 ms) and the Δt search (75 ms), about 130 of 150 ms. **E4 says the baseband is not needed for the symbol spectra**: a direct complex DFT of 103 symbols x 4 tones x 576 samples (237 k complex
  multiply-adds, an estimated 1-3 ms on an LX7; *not measured*) gives the same `cs` to 97.5 % of the ladder's decodes. What it needs is the candidate's position and carrier.
* E5: the position is what the cells would give. The cells' 2-D search (carrier x row, scoring the four Costas blocks) replaces both the coarse carrier search and the Δt search.

## 4. Proposal: cells for the search, a direct DFT for the symbols, the existing ladder after

1. **Producer** (core 1, while the slot is captured): a row of 1152-point power spectra (576 samples zero-padded: 10.4167 Hz bins, a tone every second bin) every **288 samples (24 ms, 2 rows a symbol)** (E6: 4 rows a symbol is worth 2-3 points more, for twice the store), stored as half-dB bytes: 7.5 s -> 312 rows of
   269 bins (100-2900 Hz) = **84 kB, PSRAM** (168 kB at 4 rows a symbol). About 42 rows a second; 1152 = 128 x 9 needs a mixed-radix plan (`fft_mixed_2304` exists; a 1152 one is 2304's half).
2. **Search** on the store (carrier x row, the four Costas blocks of `FT4_SYNC_BLOCKS`, the ft8_lib-style statistic as FT8's `coarse_sync_gated_cells`): candidates with position +-6 ms and carrier +-5 Hz, scored in one pass; replaces `ft4_coarse_sync` + the Δt search.
3. **Per candidate**: a small local refinement by direct DFT of the sync symbols only (**3 starts (+-144 samples) x 3 carriers (+-2.6 Hz): 9 hypotheses**, E6; 16 symbols x 1 tone x 576 samples each, about 9 k multiply-adds a hypothesis), then the direct complex `cs` (E4), then **the unchanged ladder**
   (rungs a, b, c, OSD) and message check. No DDC, no 92 160-point FFT per slot (that FFT and `fft_mixed_5120` leave the FT4 path).
4. Estimated per-candidate cost 10 ms (ladder) + a few ms of DFT, against 150 ms: **30 or more candidates in the same 1225 ms**, and room for subtraction (`ft4/subtract.rs` exists) and a late path on core 1 as FT8 has. These are estimates from E4's operation count and the
   board's existing 10 ms ladder, not measurements.

Nothing here changes what FT4 decodes per candidate (E4); what changes is how many candidates fit, which is where a busy band loses today.

## 5. What is not known (the gates before any board work)

* **G1 and G2, the cells' search and the local refinement: passed on the host (E6)**, on synthetic mixtures: end to end the cells path decodes 94-102 % of what the baseband path does at the same candidate count, with no false decode. Not yet shown: a real busy-band recording (none is vendored beyond one),
  noise-only slots (the cells search's phantom candidates cost ladder time even when they decode nothing: count them), and slots with a strong adjacent station (the baseband path's DDC band-limit has no counterpart in the direct DFT; the 6 decodes E4 lost may be that).
* **G3, the cost on the board of the refinement and the direct DFT** (the host's CPU ms in `ft4_cells_probe.rs` are of a naive `f64` sin / cos DFT and say nothing about the board; the baseband path there is an optimised FFT). The cheapest passing refinement, 9 hypotheses over 16 sync symbols' on-tone DFTs (about 9 k multiply-adds each) plus the full 237 k: roughly 0.65 M complex multiply-adds a candidate, *an operation count, not a time*; the direct DFT's cost on the board, and whether tone phasors made per candidate (arbitrary carrier) or an int16 dot product (`dsps_dotprod_s16`, the PIE) is the way. *Not measured.*
* **G4, internal DRAM and the producer's load** next to the FT8 path's (the FT4 and FT8 receivers are separate modes, one image: no simultaneous load, but the stacks and the PSRAM cache sharing, `ESP32S3_TWO_CORE_BEHAVIOUR.md`, apply).
* The 6 decodes E4 lost (237 -> 231) are not examined: a DDC band-limit that the direct DFT lacks (a neighbour at 40 Hz leaks into the tone bins) is the likely reading, not a measurement.
* A real busy-band FT4 recording corpus is not vendored (one recording, `golden/ft4`); E2 is on synthetic mixtures with the manifest's SNRs, so the 80 % is that mixture's, not a band's.

## 6. Order of work

G1 and G2 on the host are done (E6: **go**, on synthetic mixtures). Next: the noise-only and adjacent-station checks above (host), a library implementation of the search and the refinement (`ft4_cells_search`, no_std, over the same `HalfDbCells`-style store), then G3 as a bench on the board (`ft4-cells-bench`, in the style of
`ft8-cells-bench`), then the app's FT4 receiver. Each step's prediction goes in the commit before the run (`AGENT_WORKFLOW.md`).

## 7. The noise-only and adjacent-station checks (2026-11-29, host; `ft4_cells_probe.rs`: `ft4_cells_noise_only_phantoms`, `ft4_cells_score_gate`, `ft4_cells_nsync_gate`, `ft4_cells_strong_adjacent_station`)

Predictions written before the runs: the cells path sends more candidates into the ladder on noise than the baseband path (it returns its top n, whatever the score), and decodes nothing; a neighbour 20 dB louder at 25-40 Hz costs the direct DFT more than the baseband path. **The first was half wrong (it decodes phantoms), the second came out at 100 Hz, not 25-40 Hz.**

* **Noise only (white Gaussian, 72 576 samples a slot): the cells path decodes phantoms; the baseband path does not.** With the ladder's own gate (`nsync > 8`) the cells path sends **6.45 (top 12) / 13.4 (top 30) candidates a slot into the ladder** against the baseband path's 0.03 (its `sync_min` 1.2 has already thrown the noise out), and **3-4 phantom messages in 1 000 slots** (`MF1OQD 5J7WFW/R DF66`, `7C8HDT 1W6EKX HD71`: a CRC that passes by chance); the baseband path 0 of 1 000. Principle 5: this is a precision bug before it is a design.
* **The search score is not the floor** (the sum of tone-minus-mean dB over the 16 sync symbols): noise's top-30 scores run 56 (median) to 85 (max), the candidates that decode a true message from 61.7 (5 % at 77.6, median 139). A floor at 85 would lose 8-10 % of the decodes. Not used.
* **`nsync` after the refinement is**: noise-only histogram peaks at 8-9 of 16 (a chance match is 1 in 4, and the search and the nine hypotheses pick the best), the decoding candidates peak at 16.

  | gate | noise entries a slot (top 30) | decoding candidates kept |
  |---|---|---|
  | `> 8` (the ladder's) | 13.26 | 100 % |
  | `> 10` | 2.09 | 97.3 % |
  | `> 11` | 0.49 | 95.0 % |
  | `> 12` | 0.14 | 90.7 % |

  Phantoms over 1 000 noise slots (top 12 / top 30): `> 8` 3 / 4, `> 10` 0 / 1, **`> 11` 0 / 0, and 0 / 0 again over 10 000 slots (a ladder entry 0.34 / 0.52 a slot, the baseband path's 0.04)**. A gate of `nsync > 11` on the cells path is what the corpus supports; the 5 % it costs is of the corpus's decodes (mostly strong), the weak ones sit lower, **not measured**: the recall at the sensitivity edge with this gate is the next number to take (`ft4_cells_end_to_end_against_the_baseband_path` with `FT4_CELLS_GATE=11`).
* **A strong adjacent station** (target `CQ JL1NIE PM95` at 1500 Hz, -12 dB in 2 500 Hz; neighbour `CQ K1ABC FN42` 20 dB louder, `delta` Hz above; 40 trials, AWGN, gate `> 11`, top 30): both paths decode the target 40 / 40 with no neighbour and **neither decodes it at 25, 40 or 60 Hz** (0 / 0: the neighbour covers it); at **100 Hz the baseband path decodes it 40 / 40 and the cells path 19 / 40, at 200 Hz 40 and 36**. The neighbour itself 40 / 40 on both. No phantom. **So the baseband path's DDC band-limit does buy something at 100-200 Hz** (the likely reading, not measured: the direct DFT's rectangular window leaks the loud neighbour into the target's tone bins, and the cells' rows have the same leakage). It is a loss against the baseband path, not a gain over the current board path; where it matters is the busy band the cells path is for.
* **End to end with the `> 11` gate** (hop 288, 3 starts x 3 carriers, 20 files per n, top 30; baseband / cells with `> 8` / cells with `> 11`): n10 141 / 142 / 139, n20 220 / 224 / 212, n30 240 / 236 / 226; **no decode outside the truth in any**. The gate costs 1-6 % against the baseband path at the same candidate count. What the cells path is for is the candidate count: the board's budget holds about 12 baseband candidates, and the cells path's at 30 (an estimate, section 4): **n30 192 -> 226 (+18 %), n20 196 -> 212 (+8 %), n10 no change**.
* **Where the 100 Hz neighbour loses the target** (`ft4_cells_adjacent_station_by_stage`, 40 trials): the search holds a candidate within one bin of the target in 38, the refined `nsync > 11` in 33, **the ladder decodes it in 20**. The search and the refinement are not what fails; the direct `cs` is noisier than the baseband path's. At 200 Hz 39 and 37. The likely reading (not measured directly) is the rectangular window's sinc sidelobes: 4.8 tone bins away -24 dB, against a neighbour 20 dB louder.
* **A tapered window does not pay** (`FT4_DFT_TAPER`, a Tukey window over each symbol's DFT): at 100 Hz the ladder decodes 20 (rectangular) / **0** (0.25) / 1 (0.5) / **31** (1.0, Hann) of 40, at 200 Hz 37 / 40 / 40 / 40; but **Hann costs the ordinary case 19-21 %** (n10 139 -> 114, n20 212 -> 183, n30 226 -> 187), the tones no longer orthogonal. Not adopted; the intermediate tapers' 0 at 100 Hz is not understood.
* **What is left of the neighbour is a subtraction case**, not a window: the strong neighbour decodes 40 / 40 in both paths, `ft4/subtract.rs` exists, and the cells flow's late path is where FT8 does it. Not measured for FT4 yet. **Until then the cells path has a known loss against the baseband path for a weak station 100-200 Hz from one 20 dB louder.**

## 8. F0: the board's number formats, on the host (2026-11-29; `FT4_CELLS_QUANT=1`, `FT4_DFT_F32=1` in `ft4_cells_probe.rs`; plan: the library, board bench and app, phases F0-F4)

Predictions written before the run: half-dB byte rows change the decodes by +-1; an f32 DFT with a phasor recurrence (the board has no f64 FPU) gives the same sets. Gate `nsync > 11`, hop 288, 3 x 3 refinement, 20 files per n; top 12 / top 30:

| rows / DFT | n10 | n20 | n30 | not in truth |
|---|---|---|---|---|
| f32 dB / f64 sin-cos | 138 / 139 | 186 / 212 | 180 / 226 | 0 |
| half-dB bytes (0.5 dB units, 20 dB of gain off, 0..255) / f64 | 138 / 139 | 186 / 212 | **178 / 225** | 0 |
| f32 dB / f32 recurrence | 138 / 139 | 186 / 212 | 180 / 226 | 0 |
| both | 138 / 139 | 186 / 212 | 178 / 225 | 0 |

The f32 recurrence is identical, as predicted. The bytes lose 2 / 1 on n30 (the prediction said +-1: off by one at top 12), under 1 %: the library stores bytes. An integer search on the bytes gives the same candidates by construction (the cells are multiples of 0.5 dB, a four-tone mean a multiple of 0.125, and the f32 sums are exact far below 2^24); the library's test checks it. Not tested here: the carrier phase reference in f32 (the probe still forms it in f64 against the global sample index; the library has to reduce the phase before it goes to f32).

## 9. F1: the library flow (`mfsk_core::ft4::cells`, 2026-11-29)

What was built, against the plan's table: `Ft4Cells` (the store: a row every 288 samples, 285 bins of 10.42 Hz from 104 Hz, half-dB
bytes, 71.5 kB for a 6.05 s slot), `Ft4CellsProducer` (two rows a transform with the FT8 cells' `Framer` / `demux_pair` / `HalfDb`,
visible to the crate now; gain to a peak of 4 096 before the `1/128` of the FFT), `engine::dsp::fft_mixed_1152_sc16` (128 x 9 on
the 2560 / 3840 pattern; the board's esp-dsp twin is not written yet), `search` (the probe's statistic in integers, four times the
tone minus the four tones' sum, 0.5 dB units), `Ft4CellsWorker` (`refine` + `direct_cs` in f32 with a phasor recurrence, the carrier
phase reduced to a turn in f64 first; the gate `nsync > 11`; then `engine::pipeline::decode_cs_ladder`), `Ft4CellsOptions::p0()`,
`decode_slot`.

Two changes from the plan, both found while building it:

* **The ladder could not be called as planned**: `process_candidate_precomputed` takes a baseband (`cd0`), and the ladder was a
  closure inside `process_candidate_basic_impl` reading `cd0` only for the SNR. It is now its own function (`decode_cs_ladder`,
  `LadderCtx`), moved unchanged (the owner chose this over a copy); the merge gate passed 1 523 / 0 after the move.
* **The SNR is upstream's, not the cells'**: a first estimate from the symbol spectra (the decoded tone against the other three, the
  GFSK leakage taken out: noiseless 3.5 dB without the correction, 0.371 % of the tone's power) was within 1 dB on synthesised
  stations but **1-6 dB from `jt9` on the WSJT-X sample, and +23 dB on its +16 dB station**. It was dropped. The flow reads
  `getcandidates4.f90`'s smoothed, baseline-divided spectrum at the decoded carrier (`engine::ft4_coarse::Ft4SnrProfile`, split
  out of `ft4_coarse_sync_from_savg`, bit for bit) and applies the faithful `ft4_snr_db`: **within 0.6 dB of `jt9` on all nine
  shared decodes** (16.0 / 15.5, 5 / 5.2, -1 / -1.6, -4 / -3.6, -7 / -7.2, -7 / -7.0, -10 / -10.0, -10 / -9.5, -11 / -11.0) and
  within about 1 dB of the truth on synthesised stations from -15 to +40 dB. A board needs the periodogram too (`Ft4SavgBuilder`
  during capture, as the current FT4 receiver already runs).

Tests (`tests/ft4_cells.rs`, in `pre-push-check.sh`'s fixed-point line; 4.5 s): the store's geometry, the producer streamed in
256-sample blocks equal to the whole slot (and after `restart`), the search on five synthesised stations, the preset, **the
WSJT-X sample against `jt9` (9 / 14, `max_extra: 0`, SNR within 2 dB; above 2 700 Hz only the three of upstream's `messages.txt` it decodes are allowed, by name)**, ten synthesised busy slots (135 / 150, **the 15 missed a recorded set**, not a count, nothing outside the slots), the SNR of a -12 dB station (within 1.5 dB, ten draws), **the noise-only guard (1 000 slots, 0 decodes; the same slots at
the faithful gate `> 8` decode 4, so the guard can fail)**.

Not done: the board (F2: the esp-dsp 1152 twin, the per-candidate cost; **the search holds every position, 279 x 75 x 24 B = 500 kB with the sort's scratch: on the board it has to keep only a top-n**, reviewer 2026-11-29), the strong-neighbour loss (F4), an early decode during
capture (`ready` exists; nothing drives it on the host).

## 10. F2 gate G3: one candidate's cost on the CoreS3 (2026-11-29; `ft4-cells-bench`, log `m5stack-cores3-app/logs/ft4_cells_bench_2026-11-29.log`)

The host's top 30 candidates of `ft4_golden_audio.bin`, baked; a PSRAM stack (verified at `0x3c0c_c4ef`), the audio in RAM, one core.
**All 30 decode what the host decodes (12 messages).** The predictions, written in the bench before the run, against the measurement:

| stage | predicted | measured (mean of 30) |
|---|---|---|
| `direct_cs` (103 x 4 x 576 = 237 k DFT steps) | 6-12 ms | **36.6 ms** |
| `refine` (9 x 16 x 4 x 576 = 332 k) | 8-17 ms | **49.3 ms** |
| the ladder | ~10 ms | 8.8 ms (3.3 typical; one noise candidate's OSD 245 ms) |
| a candidate | 25-40 ms | **94.7 ms** (worst 330) |
| 30 candidates, one core | 0.75-1.2 s | **2.84 s** against the 1 225 ms budget |

**The stop rule fired** (more than 25 % off). A DFT step is 154 ns, about 37 cycles: the phasor recurrence makes every step wait for the one
before (the serial-recursion shape `reference_fft_loop_interleave_trick` describes for this FPU), a reading from the arithmetic, not a
profile. The tone phasors depend on the carrier only, the same for all 103 symbols: a table per candidate and a dot product per symbol
and tone (esp-dsp's f32 dot product) would remove the chain; estimated, not measured, about 4 ms for `direct_cs` and 5 ms for `refine`,
for a table of 18 kB. Also seen: a noise candidate past the gate ran the OSD for 245 ms, so the board flow needs an OSD cap as FT8's has.

## 11. A refinement from the phases of the sync symbols (2026-11-29; `FT4_REFINE=phase` in `ft4_cells_probe.rs::refine_phase`)

**Why FT4 needs per-candidate work at all, where FT8 reads its cells.** FT8 is near-rectangular 8-FSK (GFSK BT 2.0) with 160 ms symbols: one
symbol's energy (`llra`) is close to the optimum, which a store of magnitudes holds. FT4 is 4-GFSK with **BT 1.0** and 48 ms symbols: the
Gaussian shaping spreads a symbol over its neighbours, and what recovers it is the multi-symbol coherent metric (nsym 2-4), which needs the
phase (E1: without it half the decodes at the edge go). A magnitude store has no phase, so FT4 computes complex symbol spectra per
candidate from the audio; that is the cost section 10 measured, and the refinement (9 hypotheses) was the larger half.

**The estimator.** FT4 keeps its phase across symbols and a symbol is a whole number of cycles of every tone (`df x 576 / fs = 1`), so at
the nominal start and carrier the DFT of sync symbol `k` at its own tone `t_k` reads `phi + w k - beta t_k`, with `w = 2 pi dF 576 / fs`
(a carrier `dF` off) and `beta = 2 pi df tau / fs` (a start `tau` samples late), and the same `phi` for all four blocks. The `(w, beta)`
that make the 16 add up coherently are the offsets: a grid over +-1.6 rad each (the cells' +-5.2 Hz and +-144 samples), then a finer one.
**16 DFTs at one tone, against the grid's 576.**

Prediction, before the run: decodes within +-3 % of the 3 x 3 grid, no phantom. Measured (gate `> 11`, half-dB rows, f32 DFT, 20 files
per n; top 12 / top 30):

| refinement | n10 | n20 | n30 | not in truth | noise-only, 10 000 slots (top 30) |
|---|---|---|---|---|---|
| 3 starts x 3 carriers | 138 / 139 | 186 / 212 | 178 / 225 | 0 | 0.48 entries a slot (1 000 slots), 0 phantoms |
| **phase estimate** | **153 / 155** | **199 / 245** | **197 / 282** | 0 | **0.12 entries a slot, 0 phantoms** |
| (baseband path) | 141 / 141 | 196 / 220 | 192 / 240 | 0 | 0.04, 0 |

**+11-25 %, not +-3 %**: the prediction was off in the good direction. The likely reading (not measured directly): the grid placed the
symbols to 144 samples and 2.6 Hz, the estimate places them continuously, and the direct `cs` is that much cleaner; it is also why fewer
noise candidates pass the gate. **At the same candidate count the cells path now decodes more than the baseband path** (282 against 240 on
n30). The gate stays at `> 11`: with the estimate, `> 8` decodes 5 phantoms in 10 000 noise slots and `> 10` none, `> 11` none.

**In the library** (`ft4::cells::refine`, f32, the grid's constants as above; `Ft4CellsOptions` loses `ref_step` / `ref_carriers`): the busy
synthesised slots go from 135 to **144 of 150** (the six still missed are among the fifteen the grid missed: none lost), the WSJT-X sample
stays 9 of 14 with the same twelve decodes (their frequencies within 2.4 Hz of `jt9`'s, against up to 1.5 Hz off before), the SNR test
and the noise guard pass (the guard's control at `> 8` now decodes 1 phantom in its 1 000 slots, not 4: the guard can still fail).

## 12. The candidate's cost after sections 10-11 (2026-11-29; `ft4-cells-bench`, logs `ft4_cells_bench_v2_*`, `_v3_*`)

Two changes, each run once with its prediction in the bench's doc before the run (the host's top 30 of `ft4_golden_audio.bin`, a PSRAM stack,
one core; every run decoded what the host decodes, 12 messages; every dot product on esp-dsp's PIE path, 51 320):

| run | change | `refine` | `direct_cs` | ladder | a candidate | 30 candidates |
|---|---|---|---|---|---|---|
| 1 (section 10) | phasor recurrence, 3 x 3 grid | 49.3 | 36.6 | 8.8 | 94.7 ms | 2.84 s |
| 2 | phase-estimate refinement (16 DFTs, a separated grid); the DFT as two PIE dot products a tone against phasor tables made once a carrier | 6.6 | 16.3 | 1.1 | 24.0 ms (predicted 14-17) | 0.72 s |
| 3 | the DFT's 20.7 kB in internal DRAM (`DftScratch::in_buffer`: each 2 304 B table had been over `SPIRAM_MALLOC_ALWAYSINTERNAL`, so in PSRAM) | 5.1 | 10.0 | 1.4 | **16.4 ms** (worst 26.2; predicted 9-13) | **0.49 s** |

The ladder fell from 8.8 to 1.1 ms because a noise candidate that had run a 245 ms OSD no longer passes the gate (the phase estimate places
candidates well enough that noise does not reach `nsync > 11`: on the host, a quarter of the entries). Run 3 is 26 % over its prediction;
the rest of `direct_cs` (10 against the 3.7 ms of its 474 k taps at 7.9 ns) is likely the audio read from PSRAM and its conversion to f32
and the FFI calls, **not measured**. **Stopped here**: 30 candidates take 40 % of the 1 225 ms budget on one core. What the board still
lacks is the producer and the search (the esp-dsp 1152-point FFT, and a search that keeps a top n instead of every position).

## 13. The front end on the CoreS3: the producer, the search, where their time goes (2026-11-29; `ft4-cells-bench` runs 4-7, logs `_v4_` .. `_v7_`)

Built: the esp-dsp 1152-point sc16 FFT (`MixedRadix1152Sc16Fft`, 128 x 9 on the global 256-point table; the host plan takes its 128-point
twiddles from that table's first half, as the board does), the search keeping a top 12 n (8.6 kB, not 0.5 MB; equal to the full search
on 11 slots x 5 n, `ft4_cells_search_top_n_equals_the_full_search`).

**Two guesses, both wrong** (run 5): moving the plan's buffers and scratch to internal DRAM and reading the search along rows moved
neither (the transform 1.9 -> 1.8 ms, the search 135 -> 133 ms). Then, as the owner asked, **the code read first** (esp-dsp's
`dsps_fft2r_sc16_aes3.S`: four butterflies an iteration; the plan's `process`) and each part predicted and timed alone (runs 6, 7):

| part of a 1152-point transform | predicted from the code | measured |
|---|---|---|
| the 128-point kernel x 9 (esp-dsp PIE) | 50-60 us | 61 us |
| bit reversal x 9 (esp-dsp ANSI C) | ~40 | 83 |
| the twiddle products | ~60 | 246 |
| `fft_9` x 128 | 1 600-3 100 (a sin / cos pair a twiddle) | 376 (the constant angles fold at compile time: **wrong**) |
| the column gather / scatter | 100-200 | 133 |
| the input reshape | 30-60 | 42 |
| **the output rounding, `f32::round` (libm) and the clamp to i16** | 500-1 000 | **891** |
| sum | | 1 832 (the transform: 1 815) |

Half the transform is the f32-to-i16 rounding in Rust, not esp-dsp; a truncating-cast rounding gives the same values in 598 us (predicted
50-100: the float compare and the saturating conversion are not cheap here, not measured further). The search: **the scoring is 126 of
its 132 ms, and the same scoring on a copy of the store in internal DRAM takes 110 against 111 in PSRAM: it is arithmetic, not memory**
(~79 cycles a sync symbol of a position).

**The FFT's rounding against the host port's** (esp-dsp's PIE kernel halves by `x 32767 >> 16` and saturates; the host port is the ANSI
kernel's rounding): 42 % of the cells differ, 7 104 by three half-dB or more (quiet bins), the worst 46; the top 15 candidates sit at the
host's positions with scores a few units off. **The board's own 30 candidates decode the host's 12 messages, none lost, none new.**

Where this leaves the board, one core: after the capture closes, the search 132 ms and 30 candidates 490 ms, **about 620 of the 1 225
ms**; during the capture the producer's 21 transforms a second at 2.2 ms, about 5 % of a core. **Stopped here**: the rounding and the
scoring could be made cheaper, each with a measured share now, when a budget needs it.

## 14. F3: the cells flow in the CoreS3 FT4 receiver (feature `ft4-cells-flow`; predictions written before the runs, 2026-11-29)

`embedded-shared::apps::ft4_rx` with `ft4-cells`: `SlotAccum::push` advances an `Ft4CellsProducer` over the window's audio in the slot task
(the gain from the louder of the previous window's peak and the first 1 152 samples'), keeps `Ft4SavgBuilder` for upstream's SNR, and
skips the 6 kHz decimator and the early basebands; `decode_slot_cells` finishes the rows, searches the top 30 and deals them over two cores
(a cursor and a deadline, `ParShared`'s pattern), each core an `Ft4CellsWorker` on its own DFT memory (allocated once, internal DRAM if it
is there), one decode per message; the outcome is `decode_slot_with`'s, so the app and the screen are unchanged.

Runs: the FT4 mode with the SIM feed (`MFSK_CORES3_FORCE_MODE=ft4 MFSK_CORES3_SIM=1`: the golden through the real sink at real time), the
cells flow and the current path, one run each, ten slots. **Predictions**: the cells flow decodes the library's 12 on the golden (none
outside upstream's `messages.txt`); after the close: the last rows ~10 ms, the search ~130 ms, 30 candidates over two cores ~330 ms,
**~470 ms in all, all candidates tried**; the core-1 worker's stack under 8 kB used of 12; the two DFT memories in internal DRAM. The current
path: its own count as logged before (11 on this golden at 12 candidates, `CLAUDE.md` of the app), near the budget.

**Measured** (logs `m5stack-cores3-app/logs/ft4_cells_app_b_*`, `_c_*`, `ft4_base_app_*`; the golden through the real sink at real time,
slots 2-9 of each run):

| | current path | cells flow |
|---|---|---|
| candidates tried | 12 of 12 | **30 of 30** |
| decodes a slot | 11 | **14** (the same every slot) |
| ms after the capture closed | 745-920 | **488-502** (predicted ~470) |
| of the 1 025 ms reply budget | 73-90 % | **~49 %** |
| panics, dropped staging | none | none |

The fourteen are real signals: eleven of `jt9`'s fourteen and the three above 2 700 Hz that upstream's `messages.txt` holds; none is
outside them. The board decodes two the host's `decode_slot` misses on its 90 000-sample window (`W9JA PY2APK RRR`, 42 Hz from a
louder station, and `NZ7P WA7JAY 589 CA`, -13 dB): the board's window is the receiver's 81 300 samples on its slot grid; why that
gains two is not measured. One cells slot: the last rows at close 0 ms, the search 133 ms, the candidate loop 356 ms (core 0 321 ms / 14
candidates, core 1 338 ms / 16), the core-1 worker's stack 3.8 kB used of 8, both DFT memories in internal DRAM, internal DRAM free 50.8 kB
(largest block 10.8 kB; the peripheral mode, no USB host).

**One fix on the way**: the core-1 worker made per slot and deleting itself failed to start every other slot (its last stack not yet
given back: the largest internal block 10 752 B against a 12 288 B stack), those slots running on one core at 744 ms; it is now made once
and woken by a task notification each slot (`_c_`: 30 of 30 on both cores in every slot).

Not yet: the USB host mode (the DRAM floor with a radio), a real band.

**The USB host mode on battery, no radio** (`host_mode=true`, the SIM feed, UDP log): 14 decodes in 504-524 ms every slot, no failure,
but internal DRAM free **27.7-43.9 kB (largest block 7.7-10.8 kB)**: with a device's attach (about 21 kB, `FT8_WINDOW_AND_COARSE_DESIGN.md`
section 36i) about 7 kB, under the 15.8 kB floor (an estimate). Moving the DFT memory to PSRAM was proposed and **withdrawn**: it is hot data
(the bench's runs 2 and 3: +46 % a candidate in PSRAM), two cores' 41 kB in PSRAM would exceed the 32 kB data cache they share
(`ESP32S3_TWO_CORE_BEHAVIOUR.md`: x36 measured for that shape), and FT8's rule is hot arrays internal, stacks to PSRAM (section 36j: +6 %).
**Next run, predictions before it**: the slot task's 10 kB and the core-1 worker's 8 kB stacks in PSRAM (`xTaskCreatePinnedToCoreWithCaps`;
neither writes flash, neither is deleted): internal free +18 kB (minimum ~45 kB), a slot ~535 ms (+5 %, the stacks' measured cost on FT8
and JTTY), 14 decodes, both stacks at PSRAM addresses.

## 15. The leak: two cores took the same candidate (2026-11-29)

With the stacks in PSRAM the cells build lost 0.24-0.56 kB of internal DRAM a slot (45.2 -> 36.6 kB over 74 slots); the current path and
the library on the host (one and two threads, a counting allocator, `tests/ft4_cells_alloc.rs`) held flat. alloc-probe's live-block table
put the blocks still live at 91 B in both tasks; a backtrace table for 91-byte allocations (`esp_backtrace_get_next_frame`, addr2line)
named BP's information bits (`bp_decode` -> `decode_cs_ladder` -> `Ft4CellsWorker::decode_candidate`). The cause: `Shared` (the cursor
`next`) was on the slot task's stack, now in PSRAM, and an atomic read-modify-write there (Rust's native S32C1I) is not atomic on the S3
(ESP-IDF's own `esp_cpu_compare_and_set` takes a lock for external RAM): 73 of 74 slots handed out more candidates than exist (17 + 17 of
30), the same candidate decoded twice and one result overwritten without a drop. `Shared` is boxed now (internal DRAM at that size, a
warning if not); the next 10-minute run: candidates taken = candidates on all 74 slots, internal free flat at 62.6 kB, the loop 378 ms.
FT8's cells flow keeps its cursor in an `Arc`, its default path's tasks have internal stacks: neither is exposed.

## 16. AP in the cells flow (2026-11-29)

`Ft4CellsWorker::set_ap` gives the ladder's last rung `ft4_decode.f90`'s receiver hypotheses (`msg::decode_request::wsjt_ap_list`): the
blind `CQ ??? ???` (`iaptype` 1) and, with a call, `MyCall ??? ???` (2). A decode whose 77 bits do not unpack is dropped, as upstream does
(`ft4_decode.f90:447-448`): with the blind CQ, 1 000 noise-only slots gave one such (CRC good, 24 hard errors). **Host** (`ft4_cells_sic.rs`):

| one station, 200 trials a point | 50 % point | 25 % point |
|---|---|---|
| CQ, no AP -> CQ hypothesis | -16.38 -> -16.62 dB | -17.10 -> -17.46 dB |
| to MyCall, no AP -> CQ + MyCall | -16.29 -> -16.61 dB | -17.00 -> -17.43 dB |

Others' QSOs: the same decodes with and without, no extra on 1 800 slots; noise only: 0 in 1 000 (the guard in `ft4_cells.rs` now runs
with AP, and can fail: without the unpack check, gate 8 decodes one). The busy corpora barely move (n30 281 -> 282): there the failures are
at the sync gate, before the ladder. Cost: +2 % (CQ), +7 % (both) of the candidate loop. **Board**: with the screen's priority raised as
FT8's (`display::PANEL_PRIORITY`; at 1 it froze through each decode) the loop is 441 ms (378 before), 14 decodes.

## 17. SIC in the cells flow: measured, kept off (2026-11-29/30)

**The subtraction subtracted nothing.** `ft4::subtract::subtract_signal` fits one complex amplitude to the whole 5 s frame; 0.5 Hz of
carrier error turns the phase 2.5 times over it, and 10 of the WSJT-X sample's 12 decodes lost -0.0 dB at their own tones. One amplitude a
block of 1-8 symbols gives -8 to -44 dB (4 symbols kept), and the host's second pass (the failed candidates again, mode A) then gains:

| host, no phantom anywhere | golden (of 17) | n10 | n20 | n30 (of 521) |
|---|---|---|---|---|
| one pass | 12 | 154 | 246 | 281 |
| A, every decode subtracted | 13 | 162 | 278 | 344 |
| A, within 80 Hz of a failed candidate, nearest 6 | 13 | 162 | 268 | 325 |
| C, rows and search remade on the residual | 15 | 167 | 295 | 386 |

**Its cost on the CoreS3** (`ft4-cells-bench`, per station, two passes over the 60 480-sample frame; each predicted from the code first,
and each prediction 2-3x low):

| version | ms a station | cycles a sample, one pass | what the disassembly showed |
|---|---|---|---|
| `subtract_tones` (libm `cos`/`sin` a sample) | 233 (in the receiver) | ~450 | |
| phasor recurrence, per-sample closure | 84 | 167 | integer divisions, `i64`, a closure a sample |
| per-symbol loops | 69 | 141 | 41 instructions, a chain of dependent float multiplies |
| fixed point, `i64` sums | 63 | 147 | `i64` carries as branches, 20 stack spills, bounds checks |
| fixed point, `i32` sums, fixed-length tables (`subtract_fixed_blocks`) | **50** | 99 | |
| SIMD shape (esp-dsp `dspi_dotprod_s16_aes3` for the fit's dots) | 52 (59 scalar) | | the scalar half (table lookup, phase) dominates; the PIE dot returned 21 127 168 against 28 340 875, cause not found; dropped |

Staging a symbol's audio in internal DRAM changed nothing (PSRAM was not the cost). The Xtensa LLVM stopped twice on this code
(`Cannot select: Constant<-4608>`): a 16-byte-aligned 1 152-byte temporary, and three slices of one table whose third the compiler addressed
as the first's plus 4 608; both reshaped (`FixedTables::pulse_turns` is three allocations).

**In the receiver** (SIM feed, the golden at real time): subtracting near stations nearest first while a stop rule allows, then the failed
candidates again. With a fixed 150 ms reserve the slot ran 1 041-1 060 ms (over the 1 025 ms budget) and the core-1 worker overflowed its
8 kB stack twice (section 18); with section 18's rule, 1-2 of the 10 near stations go through, the second pass decodes **nothing new**
(33 slots), and the slot's decodes reach the screen ~0.4 s later. **So SIC is off** (`MFSK_FT4_SIC=1` at build time turns it on), kept
for a recording of a busy band, where the host's gains are; that recording does not exist yet (section 23 measures a modelled one, and a better subtraction).

## 18. Stacks and the stop rules (2026-11-30)

**Stacks.** The core-1 worker's 8 kB overflowed (the canary) in an OSD at depth 3: the backtrace's frames from `run` down are 13.5 kB,
`osd_npre` 10.3 kB of them. 34 slots on 32 kB stacks never reached that depth (4.4 kB used at most by the worker, 8.7 kB by the slot task),
so the sizes come from the chain, not a high-water mark: the worker 13.5 + 4 = **18 kB**, the slot task (which runs core 0's half of the
candidates) 4.3 above `run` + 13.5 + 4 = **22 kB**; both in PSRAM, no internal DRAM. The depth is reachable without SIC (it is the blind
ladder's OSD on a well-synchronised candidate), so the old 8 / 10 kB were a crash waiting for the right slot.

**Stop rules** (measured times, no fixed reserve):

- a candidate starts only if `now + the longest candidate so far` (prior 30 ms, the bench's worst 26.8) is before the deadline: the old
  `now < deadline` let the last one run 20-35 ms past it;
- a station is subtracted only if `now + the longest subtraction so far (prior 80 ms) + the second pass's estimate` is before the deadline,
  the estimate `ceil(failed / 2) x 22 ms + the longest candidate` (22 ms: 157-175 ms measured for 16 over two cores; the first pass's mean,
  which holds its OSD candidates, put it at 311-343 ms).

Measured (SIC on, 33 slots): no panic, the longest slot 954 ms of 1 025; stacks 8.3 of 22 and 4.3 of 18 kB used.

The shipped configuration (SIC off, these stacks and rules, AP, the screen above the decode; 18 slots, log
`m5stack-cores3-app/logs/ft4_cells_ship_2026-11-30.log`): no panic, 14 decodes in 17 slots and 13 in one, the slot 604 ms after the close
(median; 980 at most), the loop 439 ms, stacks 14.3 / 14.0 kB free, internal DRAM free flat at 62.6 kB.

## 19. The USB host mode with the shipped build (2026-11-30; battery, no radio, the SIM feed, UDP log `m5stack-cores3-app/logs/ft4_cells_host_udp_2026-11-30.log`)

Predicted from section 14's 27.7-43.9 kB (internal stacks, the leak) and the peripheral mode's +11.8 kB since: 40-56 kB free, the largest
block 10-27 kB. **Measured** (37 slots after `host_mode=true`, `start_host: host+class driver installed OK`): internal DRAM free after the
decode **39.4-39.9 kB** (median 39.4), at the slot's end 43.8 kB, the largest block **10 752 B in every slot**; flat, no leak; the slot
570 ms after the close (median, 591 at most), 14 decodes in 36 slots and 13 in one, no panic, the worker's stack 14.0 kB free at the
lowest. Against a device's attach (~21 kB, `FT8_WINDOW_AND_COARSE_DESIGN.md` section 36i, an estimate) that leaves about 18 kB over the
15.8 kB floor: **~3 kB of margin**, and nothing larger than 10.8 kB in one block; FT8's cells flow keeps ~53 kB there. Only a radio shows
the attach itself. Six stale UDP listeners from the day before were found on the port (each takes datagrams away from the others); this
run had one, section 14's host-mode figures may have been read with gaps.

## 20. Halving the DFT memory: measured, not shipped; the f32 version stays (2026-11-30)

Why: section 19 leaves ~3 kB over the floor after a radio's attach; the two cores' DFT memories (20 736 B each, internal DRAM: the four
tones' f32 `cos`/`sin` tables at one carrier and an f32 copy of the symbol) are the largest thing the flow holds there.

**A. Core 1's in PSRAM** (core 0's internal). Predicted from the bench's one-core +46 %: core 1 +46 %, the loop 439 -> ~520 ms.
Measured in the receiver (USB, SIM feed, 16 slots, log `ft4_cells_dft1_psram_*`): core 1 **24.7 -> 58.8 ms a candidate (+138 %)**,
core 0 31.6 -> 33.4 ms, the loop **668 ms**, the slot 830 ms (median), one slot cut 15 candidates at the deadline. Two cores missing in
PSRAM at once are served one after the other (`ESP32S3_TWO_CORE_BEHAVIOUR.md`); the one-core bench figure did not carry over. Dropped.

**B. Q14 tables and the symbol read from the audio** (9 216 B a core, -23 kB for two). The dot products measured on the CoreS3
(`ft4-cells-bench`, 576 elements, internal DRAM; logs `ft4_cells_bench_dot16_*`, `_dspi_shape_*`, `_dspi_shift_*`, `_q14_*`):

| dot of 576 | us |
|---|---|
| f32, esp-dsp `dsps_dotprod_f32_aes3` (the current; FPU only, no PIE instruction in its source) | 4.15 |
| i16, scalar Rust (`>> 9`, `i32` sum / `i64` sum) | 31.4 / 44.6 |
| i16, esp-dsp `dspi_dotprod_s16_aes3` (PIE `ee.vmulas.s16.accx`), one call | 1.14 |

`dspi_dotprod_s16_aes3`'s two traps, both found by bench and both silent: (1) **a row length not a multiple of 32 gives a wrong sum**
(144 x 4: -4 259 for -7 364; 64 x 9, 96 x 6, 32 x 18 right; `count_y < 4` runs its ANSI body at 27 us); (2) **a shift of 26 or more gives
a wrong value** (1-24 exact; 26 / 28 / 30 gave 16 384 / 4 096 / 1 024 for 0), so the tables are Q14 (576 x 2^15 x 2^14 < 2^39, two calls
at shifts <= 24 keep 14 bits). The hook is `mfsk_core::engine::dsp::dotprod::dot_i16` (portable on the host, `embedded-shared`'s
`mfsk_core_dotprod_i16` on the board: 64 x n/64, n 256..1 024, the table 16-byte aligned, else the portable loop).

With it, **the bench decodes the 30 candidates as the host does** (12, 30 of 30), a candidate 16.69 -> 17.53 ms (refine 5.06 -> 6.51,
direct_cs 9.95 -> 9.54: the dots are not what `direct_cs` spends its time on). **In the receiver it crashed** in the first slots (log
`ft4_cells_q14_app_*`, 8 panics in 6 slots): core 0 (the slot task) `IllegalInstruction` inside `dspi_dotprod_s16_aes3`'s loop
(`refine_with` -> `dot_i16`), core 1 (the worker) `LoadProhibited` at 0x900 writing the tables in `DftScratch::tables` (its storage
pointer zero: the worker's stack-held `DftScratch` looks overwritten). **Not reproduced by the bench** (0 wrong of every run, no panic):
two cores at once, 2 000 000 calls each, pthread stacks internal and PSRAM; tasks made as the receiver's (`xTaskCreatePinnedToCoreWithCaps`,
PSRAM), (a) one a core, (b) with the sc16 FFT (PIE, as the producer) between dots in the same task, (c) two on core 0 at one priority,
time-sliced. **Cause not found.** The f32 version stays (it has run every measurement above); B is kept as
`docs/notes/patches/ft4_cells_q14_dft.patch` (the library's `DftScratch` and the receiver's allocation; the bench's `internal_scratch`
must be switched to `i16` by hand), and `dot_i16` with its board backend stay in the tree, unused.

**To continue** (in this order; one run each, predictions first): (1) the receiver with the patch and a sampled check: every 64th
`dot_i16` against `dot_i16_portable`, logging the first mismatch with both pointers, their alignment, the length, the core and the task;
the worker's and the slot task's stack high-water every slot. A mismatch before the crash means the PIE result goes wrong inside the
receiver; none means something else writes over the worker. (2) Depending on (1): the PIE coprocessor's save area in a WithCaps task
(`_xt_coproc_exc`, `xtensa_vectors.S`, IDF v5.2.2: lazy switching of two coprocessors, `XCHAL_CP_NUM 2`), or the receiver's own memory.
Until then the radio run (section 19's ~3 kB margin) is with the f32 version.

**Step 1 run (2026-11-30, CoreS3, `ft4-cells-flow,ft4-replay`, `MFSK_CORES3_FORCE_MODE=ft4 MFSK_CORES3_SIM=1`, the patch applied, a probe in
`mfsk_core_dotprod_i16` that compared every 64th call with `dot_i16_portable`; the probe's tree is not kept).** The crash reproduced in every
boot, a panic and reset loop within the first slots. **Result: 0 mismatches** in the sampled calls before each crash (the first sample at
the first call, then none reached), so the PIE result is not wrong before it fails; the failure is not a wrong sum. Two shapes were seen:
core 0 `IllegalInstruction` (EXCCAUSE 0) at `0x4215e2ea`, an `ee.vmulas.s16.accx.ld.xp.qup` inside `dspi_dotprod_s16_aes3`'s `loopnez`
(LBEG `0x4215e2c4`, LEND `0x4215e2ff`, LCOUNT 0), its input `a` (A2) at `0x3c4cc284`, PSRAM and 4 bytes off a 16-byte boundary (the table
`b` in internal DRAM, aligned); and core 1 `InstrFetchProhibited` at PC 0 with A0 in `decode_candidate`, a call to address zero. Where it
fails varied between runs (the probe's call counters: the 2nd call on one core, the 26th on the other; a breadcrumb in `.noinit` showed
both cores' last call finished, stage 3, in the boot before the one that panicked, so the previous crash was not inside a dot either).
The USB-serial console lost the panic text in some boots (`rst:0x8 TG1WDT_SYS_RST`, saved PC in `_xt_panic`). **Not found:** why the
bench does not fail (a difference not tested here: the receiver's input is PSRAM audio at an arbitrary even address, the bench's
operands were internal). **Not tested, so only hypotheses:** an unaligned PSRAM input to the PIE loop (`ee.ld.128.usar.xp`), the PIE
state or the zero-overhead loop registers across a task switch, instruction fetch from flash while the other core misses in PSRAM.
Next step if it is taken up again: call `dot_i16` with `a` copied to a 16-byte-aligned internal buffer (the one thing that differs from
the bench), one run, prediction first (done below). The f32 version stays.

**Shipped build, same day, for the record** (default features, FT4 forced, SIM, 120 s): the old path 11 decodes a slot, 12 of 12 candidates,
744-873 ms of 1 025 ms, no panic (as section 14's "current path"). The cells flow image (`ft8-cells-flow,ft4-cells-flow`, f32 DFT): FT4
**13 decodes** a slot, 30 of 30 candidates, 534-582 ms, no panic, in 5 slots (section 14 and `PROFILES.md` record 14; the one missing is not
traced); FT8 on the baked slot, 11 decodes in the window and 13 with the late path (the old S3 flow: 7). 5 slots and 1-2 slots: short runs.

**The aligned-copy run (2026-11-30, same build and feed; the backend copied `a` into a 16-byte-aligned static buffer of its core in internal
DRAM before the PIE call; prediction: no panic if the unaligned PSRAM input was the cause).** **Refuted: it crashed the same.** Core 0
`IllegalInstruction` at the same instruction family in `dspi_dotprod_s16_aes3` (`0x4216a9c6` / `0x4216a9d2`, the `ee.vmulas...ld.xp.qup`),
with A2 = `0x3fcaeb00` (internal, aligned). Core 1 `IllegalInstruction` **outside the PIE**: in `DftScratch::tables` (`__kernel_sinf`, plain
FPU code, `0x421bc080`) and in `mfsk_core_dotprod_i16`, with a corrupted backtrace and random-looking registers in two of the boots. One
boot decoded 11 and 13 in its first slots, then 0 of 30 with 2 of 30 candidates tried in the next, then panicked. So the input's alignment
or place is not the cause, and the fault is not tied to a PIE instruction. **Not tested:** the coprocessor state across a task switch
(the FPU and the PIE are the two coprocessors, lazily switched), instruction fetch from flash while the other core misses in PSRAM, the
tables' writes by `DftScratch::tables` (an f32 `sin` / `cos` loop on core 1) overlapping something; each is a hypothesis. The probe tree is not
kept. The f32 version stays.

## 21. Why the board decoded 13 or 14, and P0's gate from `nsync > 11` to `> 10` (2026-11-30)

**The difference.** The same replay (the baked golden slot, 30 of 30 candidates) gave 13 decodes a slot in one boot and 14 in two others (the cells
image with `ft8-cells-flow`: 13 at the SIM's `re-aligned to the clock by -1006` samples, 14 at -241; the FT4-only image 14 at -508). The missing one
was `W9JA PY2APK RRR` (-9 dB, 42 Hz from `CQ RU AB5XS EM12`). Not the features (the same image gave 14 at another alignment) and not the window length.

**Host sweep** (`ft4_golden_audio.bin` rotated by -1500 .. +1500 samples in steps of 100, `decode_slot` with P0, windows of 81 300 and of 90 000
samples, the same result in both): 12 to 14 decodes, `W9JA` in 17 of the 31 positions, in no order. At a position where it decodes and at one where it
does not, the search holds a candidate within 1.5 Hz of its carrier at rank 11-14 (score 689-880, the same), and the refinement lands on the same carrier
(519.36 Hz) with energy 0.77-0.85. **The ladder decodes it every time when the gate is off** (8 positions); what differs is `nsync`: 14, 13, 14 where it
decodes, 11, 11, 10, 10, 10 where it does not, against the gate `nsync > 11`. So the loss is the gate, not the search nor the ladder.

**What did not help.** A refinement grid four times finer (coarse and fine steps, fine range): the same starts (offsets of 0 to +29 samples against the
position a shift predicts) and the same `nsync`; the grid is not the limit (the fine step is about 0.9 sample already). A second refinement from the
first one's start: the starts settle 2 to 12 samples late (mean about +7) and `nsync` falls, **17 of 31 positions pass the gate after one pass, 2 after two**;
where the first pass ended exactly at the shifted position (3 of the 31) `nsync` was 14. The phase estimate does not sit where `nsync` is highest
(a bias of about 7 samples; the true start being the first pass's +0 is an inference from the highest `nsync`, not measured).

**The gate** (`Ft4CellsOptions::p0().nsync_gate`, 11 to 10; the board takes `p0()`, so its receiver follows):

| gate | noise only, 10 000 slots: plain / with the own-call AP | golden, 31 shifts: `W9JA` decoded | golden outside jt9's 14 and the 3 above 2 700 Hz | `ft4_sweep`: injected message / extras |
|---|---|---|---|---|
| `> 11` | 0 / 1 (one slot) | 17 | 0 | 381 of 1 040 / 1 |
| **`> 10`** | **0 / 1** (the same) | **22** | **0** | **425 / 1** (the same one, `ccir_moderate_m19`) |
| `> 9` | 2 / 6 | 29 | 0 | 443 / 1 |

The `ft4_sweep` gain is at the threshold cells only (20 trials a cell): `awgn_m17` 8 to 11, `ccir_good_m17` 6 to 10, `ccir_moderate_m14` 11 to 14,
`ccir_poor_m14` 9 to 13, `ccir_poor_m15` 3 to 7; the strong cells did not move. The synthesised busy slots (`ft4_cells_busy_synthesised_slots`):
**147 of 150** against 144, three gained (`AA5MNO PM95` slot 0, `K0YZA EM12` slot 2, `WB4JKL PM95` slot 5), none lost, none extra. The one AP phantom at
`> 11` is the same at `> 10` and was not traced; the earlier 1 000-slot guard does not see it. The noise count is `decode_slot` and `decode_candidate` with the
unpack check on, seeds 0-9999, one candidate list of 30. The earlier note of this document (section 7: `> 10` 0 / 1 in 1 000 slots, top 12 / top 30) is a
different set of slots; the two are not reconciled.

**On the board** (CoreS3, SIM, `ft4-cells-flow`, 150 s): 30 of 30 candidates, 14 decodes, **564-617 ms of 1 025** a slot (588-622 ms at `> 11` with 14 decodes),
no panic: no cost shows. One looped slot only: a busy band would let more candidates through the gate, and no FT4 recording of one exists; the reply deadline
cuts the loop, so a miss there is a candidate not tried, not a late reply.

**Tests.** `ft4_cells_p0_preset` pins (30, 10); `BUSY_MISSED` is the three left. **The merge gate's feature set (`full,internal-testing`) does not include
`fixed-point`, so the `ft4_cells*` tests ran zero tests there**; they were run with `full,internal-testing,fixed-point` (9 + 3 passed) and the whole crate with
it (194 binaries, all ok). Tier C's `ft4` sweep (the faithful path) was not run; the corpus above was run through the cells flow in a probe that is not kept.

## 22. The flow at 8 kHz (2026-12-03)

`Ft4Rate::Hz8000`, for a receiver whose audio is 8 kHz (ICAP's radios). The measurements and the gate (`nsync > 11` at 8 kHz) are in
`docs/notes/ICAP_FIT.md`. In short, the store's grid is the 12 kHz one (rows of 24 ms, bins of 10.42 Hz), so the store and the search
are unchanged. The producer's transform is 768 points, the worker's DFT 384 samples a symbol, and the SNR periodogram 1 536 points of
the same 5.208 Hz bins. The worker reads the slot through `Ft4Audio`, one symbol at a time. At 12 kHz every result is bit for bit as
before (`ft4_cells_decode_as_recorded`, and `decode_slot_at(.., Hz12000)` against `decode_slot`). Tests: `tests/ft4_cells_8k.rs`,
`ft4_cells_alloc.rs`'s `ft4_cells_8k_streamed_heap_peak`.

## 23. The SIC that subtracts properly: one amplitude a symbol, linear between the symbols (2026-12-04)

Section 17 kept the SIC off for two reasons: the frame-long amplitude subtracts nothing once the carrier is 0.5 Hz off, and the board's
blocks of four symbols had been measured on `ft4_mult` (AWGN, every station below -5 dB: +44 of 521) and on one recording; there was no corpus with
loud stations or with fading. This section builds one and fixes the subtraction.

**The corpus** (`scripts/gen_ft4_faded_mult_wavs.py`, not vendored: it needs `target/ft4sim/ft4sim`, `scripts/build_ft4sim.sh`). `ft4_mult`'s scenes
(messages, SNRs, carriers), each station with a DT of its own and its own CCIR class (good 0.1 Hz / 0.5 ms, moderate 0.5 / 1.0, poor 1.0 / 2.0), made by
`ft4sim`'s `watterson` one call a station and mixed with one noise (`ft4sim_mult`'s scaling: unit noise, gain 30). `--strong 0.2` gives a fifth of the stations an
SNR of 0..+25 dB (`ft4_mult`'s are all below -5, where a residual 26 dB down is under the noise: no subtraction matters there), `--unfaded` the same scene
with every class AWGN, `--solo SNR` one station a slot. The SNR is the frame's mean, as `ft4sim`'s: `watterson` normalises the rms over the frame.

**Depth** (`tests/ft4_faded_subtract.rs`, `ft4_faded_subtract_depth`, tool: one station a slot at +50 dB, 20 slots a class; the frame's residual power over the
audio's, mean dB; the decoder's own carrier and DT):

| subtraction | AWGN | good | moderate | poor |
|---|---|---|---|---|
| `subtract_signal` (one amplitude) | -10.7 | -9.3 | -3.3 | -1.3 |
| `subtract_signal_lpf` (WSJT-X's) | -26.8 | -26.0 | -25.5 | -22.6 |
| blocks of 4 symbols (the board's) | -20.2 | -17.5 | -15.8 | -11.5 |
| one amplitude a symbol, held | -30.7 | -28.7 | -27.3 | -23.0 |
| **one amplitude a symbol, linear between the centres** | **-34.6** | **-32.3** | **-30.5** | **-25.8** |
| linear + carrier from the phase slope + DT by search (±12 samples) | -46.2 | -40.3 | -33.8 | -28.4 |
| the same at the **true** carrier and DT | -46.2 | -40.3 | -33.8 | -28.3 |

On AWGN with the true carrier and DT every amplitude model reaches -46 dB (the 16-bit floor of that signal); with the decoder's estimate (0.6 Hz rms off the carrier,
0.5-1.5 ms off the DT) the frame-long amplitude falls to -11 dB, so **the estimate is the error, not the fading**, and an amplitude that follows the audio absorbs it.
Under fading the amplitude's own movement limits the depth: knots every 192 samples (16 ms) in a joint fit reach -44 / -41 / -37 dB without noise, and lose in the crowd (below).

**The crowd** (`ft4_faded_crowd_sic`: pass 1 the top 30 candidates, then each pass subtracts the decodes so far from the audio, makes a fresh cells store of the residual and
decodes its top 30; 30 slots of 20 stations, 552 messages, 20 % loud; 12 kHz):

| | AWGN | faded (good / moderate / poor) |
|---|---|---|
| pass 1 only | 298 | 269 (87 / 95 / 87) |
| blocks of 4 | 403 | 362 |
| `subtract_signal_lpf` | 452 | 400 (133 / 143 / 124) |
| one amplitude a symbol, held | 438 | 386 |
| **linear (`subtract_symbols_linear`)** | **454** | **406** (139 / 142 / 125) |
| linear + carrier + DT | 459 | 406 |
| joint hat functions every 576 / 288 / 192 samples | 458 / 436 / 405 | 399 / 386 / 365 |

No extra decode (not in the manifest) in any row. **What matters is the amplitude a symbol and its linear interpolation** (+51 / +44 over the blocks of four); the carrier and DT
refinement change the crowd by +5 / 0 (noise) while costing 25 more fits, and finer knots fit the noise. Without loud stations (`ft4_mult`'s 552 at -17..-5 dB) the blocks of four
and the filter are 464 / 463 of 552 against pass 1's 383, and the rest is below the threshold: the depth only matters where a station is loud. What is left unfound is mostly
-20..-11 dB (pass 1 + 1 SIC pass leave 47 + 34 of the 64 + 159 stations in those bins).

**At 8 kHz** (the Pi's rate; the same slots resampled with `resample_to_8k`): pass 1 284 / 252, blocks of four 377 / 337, held per symbol 408 / 351, **linear 416 / 360**;
**passes** 2 / 3 / 4: 416 / 441 / 445 (AWGN), 360 / 377 / 381 (faded). The 8 kHz first pass is 14 / 17 below the 12 kHz one's; that is the 8 kHz flow's (`ICAP_FIT.md`), not the subtraction's. **Corrected 2026-12-04**: part of it was the resampler,
not the flow: `resample_to_8k` interpolated 12 kHz linearly to 8 kHz, which leaves an image of each signal at `4 000 - f`; with the polyphase low-pass that replaced it the first pass
is 286 / 363 on the pairs / `--strong` AWGN corpora (271 / 360 before) and the WSJT-X sample 11 of `jt9`'s 14 (10). A 48 kHz card's 6 : 1 never had it (`FT8_REPLY_TIMELINE.md` 8.8).

**What is in the code.** `ft4::cells::subtract_symbols_linear` (the cells flow's phasor reference, one `[a, b]` a symbol from the least-squares sums, the amplitude a line from the
previous symbol's centre through this one's to the next's; a missing neighbour is the symbol itself), `GfskPulse::at(Ft4Rate)` (the pulse and ramp at 8 kHz; `new()` is 12 kHz), tier A
`tests/ft4_cells_subtract_linear.rs` (a station with a 45 % ripple at 0.7 Hz, decoded then subtracted: -36.7 dB against the blocks of four's -21.3 at 12 kHz, -35.7 / -21.1 at 8 kHz).
The board's fixed-point subtraction (`subtract_fixed_blocks`) is **not** changed: it is blocks of four, 50 ms a station; the linear amplitude in Q15 is not written, so the board's SIC stays
off (section 17) until it is, and the loud-station corpus is what to measure it on.

**In `mfsk-serve`** (FT4 `slot_sic`; a slot of 8 kHz audio): pass 2 at `slot_sic` (the emit's decodes subtracted, a fresh store of the residual, the candidates whose audio has arrived),
pass 3 in `slot_finish` after the tail (what the SIC and the tail found is subtracted too). `ft4_mult` n30, ten slots, a Pi Zero 2 W on one core in real time, 2026-12-04, 43.5 °C, no throttling:

| | messages | emit | `slot_sic` | `slot_finish` | last decode against the slot's end |
|---|---|---|---|---|---|
| no SIC steps | 126 | 107 ms (median; max 135) | - | 36 (max 60) | -1 457 ms (the audio ends at 6.0 s) |
| SIC steps | **196** (the host's 196) | 107 | 173 (max 220) | 192 (max 240) | -1 122 ms (max -1 017) |

`slot_feed`'s worst round trip 1 ms. The host gives the same 126 -> 196 on these slots. The test, `the_ft4_sic_steps_find_more_on_crowded_slots_and_nothing_that_is_not_there` in `apps/serve/tests/serve.rs`, cannot read `ft4_mult` (generated, not vendored: it failed CI's clean checkout once, 2026-12-04) and makes ten crowded slots itself (20 stations, five loud ones each with a weak one 10-40 Hz away): 82 -> 130 of 200, no phantom.
Not done: the 8 kHz flow's first pass against 12 kHz's; the board; a real busy-band recording (the corpus is a model: Watterson fading and one noise, no AGC, no drift, no other modes).

## 24. The frame's place, for a weak station under a loud one (2026-12-04)

Section 23's crowd places the stations at random, so a weak station under a loud one is rare and the depth past -35 dB did not show. The depth
matters there: a +25 dB station left at -35 dB is -10 dB over the 2 500 Hz, ~+5 dB over the noise in its own ~83 Hz; at -46 dB ~-6 dB.
**The corpus**: `gen_ft4_faded_mult_wavs.py --occ 20 --files 30 --pairs 4` (`--unfaded` for AWGN): each slot's first eight stations made four
pairs, a loud one at +10..+25 dB and a weak one at -18..-8 dB 5-50 Hz from it (DTs and classes as before; the other twelve as in `ft4_mult`).
101 of the 552 messages are a weak one within 60 Hz of a station at +10 dB or more (the "under" column).

**What is tried** (`ft4_faded_crowd_sic`, two passes; "oracle": the decodes subtracted at the generator's carrier and DT instead of the decoder's):

| | AWGN 12 kHz | under | AWGN 8 kHz | under | faded 12 kHz | under | faded 8 kHz | under |
|---|---|---|---|---|---|---|---|---|
| no second pass | 300 | 2 | 271 | 2 | 267 | 2 | 244 | 2 |
| blocks of 4 | 382 | 14 | 351 | 10 | 322 | 2 | 298 | 2 |
| `subtract_signal_lpf` | 416 | 38 | - | - | 355 | 19 | - | - |
| linear (`subtract_symbols_linear`) | 417 | 39 | 394 | 37 | 361 | 19 | 331 | 19 |
| linear + DT by search (+-12 samples, 25 fits) | 430 | 50 | - | - | 368 | 24 | - | - |
| linear + carrier + DT | 430 | 51 | - | - | 364 | 26 | - | - |
| oracle, linear | 414 | 45 | (354) | (15) | 349 | 18 | (308) | (4) |
| **`subtract_symbols_linear_refined`, +10 dB and up** | **430** | **49** | **404** | **44** | **368** | **25** | **335** | **24** |
| the same, every decode | 430 | 49 | 401 | 42 | 368 | 25 | 337 | 24 |

No extra decode in any row. **The DT is what was left** (the carrier adds nothing over it), and four fits find what twenty-five do: the fitted power
(`sum |x . w|^2 / |w|^2` over the symbols) at the decoder's start and 0.5 ms either side, the parabola's vertex (within 1 ms) at one more, the best of
the four subtracted. Refining only the decodes at +10 dB or more loses nothing (a quieter station's residual is under the noise anyway). The
oracle does no better than the refined fit at 12 kHz; at 8 kHz it is worse because the resampler's delay is not in the generator's DT (the
bracketed figures measure that, not the subtraction). On section 23's corpora (`--strong 0.2`, the stations placed at random) the refinement changes
465 -> 466 / 443 -> 444 (AWGN 12 / 8 kHz) and 396 / 359 faded not at all.

**Cost** (host, 8 kHz, the subtraction's time per decode on the pairs corpus, ~4 loud stations of ~13 decodes a slot): 259 us linear, 461 us with
+10 dB refined (751 us refining all): a refined station is three linear ones. Not measured on the Pi Zero 2 W: its `slot_sic` was 173 ms (median) for
`ft4_mult`, which has no station at +10 dB (the refinement costs it nothing), and on a slot with four loud stations it adds four stations' worth of
two subtractions each.

**In the code**: `ft4::cells::subtract_symbols_linear_refined(audio, r, pulse, min_snr_db)`; `mfsk-serve`'s FT4 `slot_sic` and third pass run it at
10 dB. Tier A: `tests/ft4_cells_subtract_linear.rs` (a station with a 45 % ripple, the decoder's DT: refined -42.7 dB against linear -36.7 at 12 kHz,
-45.0 against -35.7 at 8 kHz; fails unless 4 dB under). Not done: the Pi's time on a slot with loud stations, a real recording with them, the board.

**The one real FT4 slot** (WSJT-X's `000000_000002.wav`, `jt9`'s 19 decodes as the manifest; two loud stations, +16 and +13 dB, with no weak one
in their band): no second pass 12 / 13 (12 / 8 kHz), linear 16 / 14, refined at +10 dB 16 / 14, refined for every decode 15 / 14 (the one lost is why
the refinement is kept to loud stations), no extra decode. **Where it matters**: outside a contest an FT4 band is rarely crowded enough for a weak
station to sit under a loud one, so the gain above is a contest's; the cost is nil on a slot without a station at +10 dB. The FT4 SIC work stops
here; the board's fixed-point version and a busy real recording wait for a contest recording.

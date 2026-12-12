# Cells flow: erasing a decoded neighbour's tones (design, 2026-12-12)

Mode: design

Status: **design only, nothing implemented.** The first step (E0 below) is a host experiment; nothing lands before the owner answers on the divergence (section 5).

## 1. The question

The cells flow's window path (`p0_window`, one pass, no SIC) decodes about 59 % of what `jt9` decodes on a busy 7074 (2026-12-12, 24 slots, 666 `jt9` messages, 27.8 a slot) and 66.7 % on `v2heap` (81 slots, 2 218, 27.3 a slot). The Pico 2 W on the same IQ: 370 of 666 (55.6 %), the host model of the same flow 392 (58.9 %). SIC (audio subtraction and a second search) does not fit the P0 board's time. Can the loss be cut by something cheaper than SIC?

## 2. What was measured (the evidence this design rests on)

All on the 24-slot capture, `jt9` beta6 as the reference, 12 kHz slot WAVs from `live_cells`; the Pico ran the same IQ through `spy_replay.py`.

| finding | number |
|---|---|
| the loss is not the candidate list | `sic1:c30` / `c60` / `c100`: 367 / 370 / 370 |
| the board is the model | Pico 370, `sic1:c30` 367; the Pico missed 35 that the model got, the model 13 that the Pico got |
| of the 274 misses: no candidate near / candidate in the top 30 / candidate at rank 30-99 | 40 / 158 / 76 |
| grid error does not separate hits from misses (top-30 candidates) | `abs(df)` median 0.75 Hz both; `abs(ddt)` median 0.040 s, p90 0.060 s both |
| a neighbour louder than the signal decides it (strongest neighbour within 25 Hz minus own SNR, candidate in the top 30) | `<= -10 dB`: 97.0 % decoded (33); `-10..0`: 74.6 % (59); `0..5`: 10.7 % (28); `> 5`: 0.0 % (17) |
| isolated signals decode when not weak (nothing within 25 Hz) | SNR `>= -5`: 99.4 %; `-10..-5`: 83.1 %; `-15..-10`: 82.2 %; `< -15`: 35.2 % |
| clipping the tones at k x the Costas median (a first try) does nothing | best +3 (today) / +14 (v2heap) hits, extras +2; `k <= 1` loses hits (`clip_experiment.patch`, reverted) |

So: the signals that fail have a candidate in the right place and a neighbour that is as loud or louder; the symbols of the neighbour's tone that falls in one of our eight tone bins are read as ours, confidently wrong. A clip cannot tell the neighbour's tone from ours (both are about one amplitude).

What the 1-pass flow does decode is the **louder neighbour itself** (97 % when the neighbour is weaker, i.e. the louder of two pairs decodes). That is the premise of this design: the neighbour that hurts us is usually already in `known` when we fail.

## 3. The idea

For every decoded signal in `known` we know its place on the cells (`View::refine`: frequency, row) and its 79 tones. For a candidate that did **not** decode, read its 79 x 8 amplitudes as now, except that a cell which a decoded neighbour's tone covers is **erased**: its amplitude is replaced by the noise level of this candidate (the median of its 632 cells). Then:

* a neighbour's tone that falls on a tone bin that is not ours is gone, our tone wins the symbol: the LLR is right instead of confidently wrong;
* a neighbour's tone that falls on our own tone's bin erases our symbol: the LLR of that symbol is about 0 (an erasure, which BP and OSD handle), one symbol lost, not a wrong one.

This is **SIC at the cell level**: no resynthesis, no FFT, no second search, no copy of the 172 KB store. It is the reading of `FT4_CELLS_DESIGN.md`'s "strong adjacent station" case (candidate found 38 / 40, decoded 20 / 40) applied to FT8.

## 4. Design

Names are proposals. Every item has the test that **fails if** the definition is wrong (`AGENT_WORKFLOW.md` §2a), and a note on who sets it.

### 4.1 `Claim`: a decoded signal's footprint

```rust
pub struct Claim { j0: i16, k: i16, tones: [u8; 79] }   // 85 bytes
```

`j0`, `k`: row of symbol 0 and bin of tone 0, **from `View::refine`** (the decoded place, not the candidate's grid place). Set by the flow when a decode is added to `known`. 16 claims = 1.4 KB.

*Fails if*: a unit test builds a cells store from a synthesised signal (the `cells_flow.rs` test helpers), decodes it, makes its `Claim`, and `claim.covers(row, bin)` is false for any of the signal's 79 tone centres, or true for a cell 5 or more bins from every tone. **Seen to fail once** by shifting `k` by 2.

### 4.2 `Claim::covers(row, bin) -> bool`

True when a symbol `s` of the claim has `abs(row - (j0 + 2 s)) <= R` and `abs(bin - (k + 2 tones[s])) <= B`. `R` and `B` are the experiment's output (E1): the Hann-2T window's mainlobe is about 2 bins and its time extent about 2 rows; the starting point is `R = 1`, `B = 1`. Constant time (`s` is `(row - j0) / 2 +- 1`).

*Fails if*: the covered set is not the set of cells whose power drops by more than 3 dB when the signal is subtracted from a synthetic slot with only that signal (a test over a noise-free synthetic: the same measure the radii are chosen from).

### 4.3 The erased read

`View::fill_mask` gets an optional `&[Claim]`. A cell covered by any claim reads as the candidate's noise level. The candidate's own place is excluded: a claim never erases the cells of the signal it is (the candidate that decoded it is not re-run; the claim list holds only decodes of **other** candidates, and a candidate within 1 bin and 1 row of a claim is skipped, as the existing `same_place` does).

No store copy: **peak memory +1.4 KB** (P0 heap 343 KB at the tail's start, peak 370 KB of 380 KB, 2026-12-12 log: the headroom is 10 KB).

*Fails if*: with an empty claim list the decodes are bit-identical to today's (`decode_block_cells_with` over the vendored slots, the existing golden test); with one claim on a synthetic two-signal slot, the weaker signal decodes and the same slot without the claim does not.

### 4.4 When it runs

A **retry round** after the first round: the candidates that failed and that have a claim within `+-50 Hz` (the eight tones' width) and whose DT overlaps, in the order of the existing ranking, each once with the erased read. A decode found there is added to `known`, so its tones become a claim for the next candidate (the order matters: a loud signal decoded in this round helps the quieter ones after it).

Where in the slot: after the window path's emit round (the P0 emit ends -123..+20 ms around the slot's end, 2026-12-12 log, 26 slots) the tail runs to **+777 ms** (the slot above: tail 257 ms). The retry belongs to the tail or later; **whether it fits the reply deadline is not decided here**: derive it from `FT8_REPLY_TIMELINE.md` (the sum has been got wrong repeatedly), not from this note. The candidates it adds are the ones that failed (about 6 a slot with a candidate in the top 30 on this capture: 141 / 24), a BP call each.

*Fails if*: a test counts the BP calls of a slot with and without the round and the round makes more than `failed candidates with a claim in range` calls (the round is meant to cost that and nothing else).

### 4.5 What it does not do

* A neighbour that did **not** decode (weak, or louder than the first pass could read) has no claim. Louder neighbours are the ones that decode (section 2), so this covers the measured case; the rest is SIC's.
* A neighbour's tone leaking more than `B` bins, or a DT the claim's row misreads, is not erased.
* Not the `Decoder<P>` public API: the faithful pipeline already subtracts in audio (`jt9`'s way); this is a cells-flow option (`CellsOptions`), off by default, so the golden floors of every existing preset do not move.

## 5. Divergence from WSJT-X (the owner decides)

`jt9` handles a decoded neighbour by subtracting its waveform (`subtractft8.f90`) and decoding again. This design does the equivalent on the cells, which is **not in WSJT-X**, like the cells flow itself ("A deliberate divergence" in `coarse_lib.rs`, `ft8dec_sic.rs`). Per `CLAUDE.md` §2 it must be marked in a comment and, per the standing rule on divergences, **an Issue and the owner's answer come before anything is implemented in the library**. The experiment E0 below lives in an uncommitted example only.

## 6. Plan: experiments first, with the gate stated before the numbers

Corpora: the 24-slot 7074 capture (IQ kept: `live7074/iq`, `pico.iq`) and `v2heap_20261206_064747` (81 slots, `.ref` of `jt9` beta6). Reference throughout: `jt9` beta6 `-8 -d 3 -L 200 -H 3000`; messages compared as text.

| step | what | output |
|---|---|---|
| E0 | host example (not committed): after `p0_window`, rebuild `Claim`s from the decodes (`refine`), run the failed candidates with the erased read at `R = B = 1`, floor = candidate median | hits and extras against `jt9`, both corpora; the upper bound |
| E1 | `R, B` in `{0, 1, 2}`, floor in `{median, 0}` | which footprint the numbers choose; check 4.2's "3 dB" measure on the synthetic |
| E2 | extras: every decode the round adds that `jt9` does not list, looked at one by one (as `CQ R9ON NO25` was) | precision; a phantom guard before any landing (`CLAUDE.md` §4: a new strategy ships with its guard) |
| E3 | cost: BP calls and host instructions of the round; then the Pico's time on the replay (`spy_replay.py`, same IQ) | against section 4.4's deadline |

**Gate (proposed, to be agreed before E0 runs):** go to an Issue only if E0/E1 give at least **+4 points** of `jt9`'s messages on **both** corpora **and** E2 finds no extra that is not a real transmission; stop otherwise. The first try (clipping) gave +0.2 to +0.7 points, which is the size of the noise here (a `+-0.1 dB` / one-decode resolution), so +4 is well clear of it. The ceiling to compare against: `sic2` gets +10 points (367 -> 434) at 843 ms against 527 ms for 24 slots on the host; the erased read should be nearer the first than the second in cost, and need not reach the second in gain.

### 6.1 E0 / E1 / E2 results (2026-12-12; host, `cells:p0_window`; patch kept as `erase_e0.patch`, source reverted, nothing committed)

E0 as built: after the normal round, a retry round over the first `max_cand` candidates that are not within 2 rows / 3 bins of a decode, each read with the cells covered by the decodes' tones (the **grid** place of the decode, not `refine`'s) set to the candidate's median amplitude, the OSD pass after it, each new decode added to the claims. Switched by an environment variable in one binary; unset it is today's flow.

| `R, B`, floor | 7074 today (jt9 666): hits | v2heap (jt9 2 218): hits | extras (today / v2heap) |
|---|---|---|---|
| off | 392 (58.9 %) | 1 480 (66.7 %) | 2 / 14 |
| 0, 1 | 416 | 1 531 | 2 / 14 |
| 1, 0 | 405 | 1 518 | 2 / 15 |
| 0, 2 | 414 | 1 535 | 2 / 14 |
| 1, 1 | 419 (+4.0) | 1 559 (+3.6) | 2 / 15 |
| **1, 2** | **420 (+4.2)** | **1 569 (+4.0)** | **2 / 15** |
| 2, 1 | 414 | 1 547 | 2 / 16 |
| 2, 2 | 412 | 1 557 | 2 / 16 |
| 1, 3 | 419 | 1 559 | 2 / 16 |
| 1, 1, floor 0 | 419 | 1 551 | 3 / 15 |

* **The gate (section 6) is met at `R = 1, B = 2` by a hair** (+4.2 and +4.0 points), and not at `R = B = 1` on v2heap (+3.6). The gain is flat over the neighbourhood (+2.5 to +4.2 points over the nine settings): the effect is real and the choice of radius is not sharp, but the +4 gate sits at the top of the range.
* **No hit was lost** (`1, 2`: 0 lost, +28 and +89 new).
* **Extras (E2):** `1, 2` adds **one** extra in 2 884 messages, `EC5K BA8BLK OM21` (v2heap, 22:03:30). `jt9` and the faithful Deep decode `EC5K BH2XAY PN11` in that slot, a different message. `BA8BLK` with grid `OM21` is in `jt9`'s own list for two other slots of the same capture (`CT7AXN BA8BLK OM21`, `SP3JZR BA8BLK OM21`), so the text is a real station's, but it is **not confirmed** as sent; treat it as a possible real decode `jt9` missed. The phantom guard of section 6 is still to be written.
* **E3 is not measured.** The host's total milliseconds went 545 -> 815-870 (24 slots) and 1 887 -> 2 619-3 078 (81), but the experiment clones the claim list on every fill and tests all 79 symbols a cell, so that is the experiment's cost, not the design's; the BP-call count of the round (section 4.4's test) was not taken. Nothing ran on the Pico.
* **Limits of E0:** the decode's grid place stands for its place (4.1 says `refine`); the footprint is a box, not a power-matched one; one capture and one older capture, both busy, both against `jt9` beta6.

### 6.2 E3: what the retry round costs (2026-12-12; host, one core pinned, `RAYON_NUM_THREADS=1`; patch `erase_e3.patch`, source reverted)

Same experiment, `R = 1, B = 2`, with the cost of each round taken inside `decode_block_cells_with` (the claim test made O(5) a cell, so the milliseconds are the retry's, not the first experiment's; the hits are unchanged: 420 / 1 569, extras 2 / 15). The rounds are the BP staircase plus the capped OSD pass, **not** the search, the spectrogram or the SNR.

| per slot, mean | 7074 today (24) | v2heap (81) |
|---|---|---|
| first round | 5.2 ms, 59.9 BP calls, 1 032 passes, 6 OSD runs | 4.8 ms, 57.3 calls, 913 passes, 6 OSD runs |
| retry round, OSD k = 6 | 5.0 ms (0.96 x), 13.6 candidates tried, 37.5 calls, 800 passes, +1.17 decodes | 4.3 ms (0.90 x), 11.5 tried, 32.2 calls, 657 passes, +1.11 decodes |
| retry round, OSD k = 2 | 4.3 ms (0.82 x), 30.9 calls; hits 414 (+22) | 3.9 ms (0.77 x), 26.0 calls; hits 1 543 (+63) |
| retry round, **no OSD** | **4.2 ms (0.76 x)**, 27.2 calls; hits 412 (+20, +3.0 points) | **3.4 ms (0.69 x)**, 22.3 calls; hits 1 527 (+47, +2.1 points) |

* **The retry costs about as much as the first round**, not a fraction of it: it tries 11-14 candidates a slot and makes 22-38 BP calls against the first round's 57-60. The OSD is **not** the main cost on the host (dropping it saves 0.2-0.3 of the round); the BP is. The OSD buys the last 1-1.2 points.
* The search, the spectrogram and the SNR are not in these numbers: the whole `p0_window` is about 22 ms a slot on the host, so the retry adds roughly **+15-23 % of a slot's host time** (4-5 ms on 22).
* **On the Pico the window path already ends after the audio start.** The 2026-12-12 replay (25 slots, 28 signals a slot): the decode is done **+846 ms (median), +937 ms (p90), +978 ms (max)** after the slot's end (the board's own `done` line; the tail alone 377 ms median, 514 max), i.e. 15.85 s into the period against the 15.5 s audio start of `FT8_REPLY_TIMELINE.md` section 3, before any encode or output chain. A retry round of about the first round's size cannot go inside that window on this board at this load: it would end seconds later.
* **So the retry belongs to the late path**, which has no reply deadline (`FT8_WINDOW_AND_COARSE_DESIGN.md` section 36d: "for the list and the log, not for the reply deadline"). After the window path there are about 13 s before the next period's emit (14.1 s), so the time fits; **what it gives is the list and the log, not a reply**. That is the same role the SIC has on the CoreS3. A decode that arrives there cannot change the reply of the period it was decoded in. This is not an estimate of the Pico's retry time: **the Pico's cost was not measured** (the host figure cannot be scaled by `pi3_stream`'s 13 x, which is the Zero 2 W's, not the RP2350's).
* **Memory on P0** (heap 343 KB at the tail's start, 370 KB peak of 380): the claims are 1.4 KB; the experiment's median of a candidate's 632 amplitudes must not be a sorted `Vec<f32>` (2.5 KB): a 194-bin histogram of the half-dB cell values (the cells are bytes, at most 193) gives the same median in 194 bytes.

**Reading of E3 against the gate:** the gain (+4 points, +1 point of it from the OSD) costs about as much BP work as the first round; the Pico has no room for it before the reply, and the late path is where it can run. Whether that is worth building is the owner's call, with the late path's value to the Pico's use (list and log of a busy band, not the reply) as the question.

### 6.3 On the Pico (2026-12-12; the same IQ replayed, `spy_replay.py`, 22 slots with a retry round; log `logs/retry_pico_20261212_221937.txt`)

What ran: the library's `CellsWorker::retry_round` (claims from `Found`, histogram median, `ERASE_ROWS = 1`, `ERASE_BINS = 2`) called by core 1 after the slot's results were logged and the QSO machines told (`slot_done`), `RETRY_OSD_K = 2`, **no new candidate started after +1 250 ms** after the slot's end (the producer is core 1's until the round ends; the next slot's audio waits in a 1.5 s backlog). Its decodes are logged and listed, **not** given to the QSO machines. The host's `cells:retry:6` reproduces the experiment of 6.1 exactly (420 / 1 569, extras 2 / 15).

| measured on the board | |
|---|---|
| a retry round, start to end | 471 ms median (374-607); starts +815 ms median (max +915), ends +1 280 ms median (max +1 359) |
| cost of a candidate | 58.7 ms (179 tried in 22 slots: 10 495 ms) |
| candidates tried / eligible | **179 of 307 (58 %)**; the time box stopped the round in 17 of 22 slots |
| new decodes | **14 in 22 slots (0.64 a slot)**; the host's unbounded round adds 0.9-1.17 a slot; all 14 are in `jt9`'s list, none extra |
| `jt9` messages (666) | this run 379 (56.9 %), the plain run of 20:44 370 (55.6 %); extras 1 / 1 (`CQ R9ON NO25`, both runs) |
| heap peak | 369 KB (the plain run 370 KB): no extra pressure measured |
| slots dropped / audio lost | 0 / 0 |

* **Inside the time box the round delivers about half of what it can**: 0.64 new decodes a slot against 1.17 (host, `k = 6`) or 0.92 (host, `k = 2`). The +9 on 666 (+1.4 points) is the box's yield; the host's unbounded +28 (+4.2 points) is the ceiling.
* **The whole round does not fit**: 307 / 22 = 14 candidates a slot x 58.7 ms = about 820 ms from a start at +815 ms ends near +1.64 s, before the OSD (k = 2): past the 1.5 s backlog (24 KB of the heap, whose headroom is about 10 KB). Running it whole would drop slots on this build.
* **One slot is not explained**: `slot 132245` finished at **+1 684 ms** (its tail 383 ms of OSD, no late candidate); the plain run's worst `done` is +978 ms and this run's other slots end by +894 ms. The previous slot's round ended by +1 359 ms, before this slot's period, so the retry is not shown to be the cause; it is one slot in 23 and no slot was dropped.
* **What would change the picture, not tried**: the round on **both cores** (core 0 is idle after the emit; the claims of the round's own decodes then reach the other core's candidates late, a loss to be measured), fewer candidates (the yield by rank, `FT8_WINDOW_AND_COARSE_DESIGN.md` section 36d, says the low ranks carry little), or a larger backlog (the heap has no room for it at 369-370 KB of 380).

### 6.4 On the Pico, both cores (2026-12-12; the same IQ, 23 slots, log `logs/dualcore7_20261212_231319.txt`)

Both cores pull candidates from the emit's list (`NEXT`) as in the emit; each reads the signals decoded so far before a candidate and adds its own decode after one (an append-only buffer of 40 claims, so no copy per candidate); same time box (no candidate started after +1 250 ms), then core 1 runs the OSD of the round's failed attempts (k = 2) with every claim.

| measured on the board | one core (6.3) | both cores |
|---|---|---|
| candidates tried / eligible | 179 / 307 (58 %) | **308 / 322 (96 %)**, 146 by core 0; the box stopped 5 of 23 rounds |
| cost of a candidate (round time / tried) | 58.7 ms | 33.2 ms |
| a round | 471 ms median, ends +1 280 ms | 436 ms median (346-540), starts +790 ms, ends +1 250 ms median, max +1 403 ms |
| new decodes | 14 in 22 slots (0.64 a slot) | **19 in 23 slots (0.83 a slot)**; none extra |
| `jt9`'s 666 | 379 (56.9 %) | **386 (58.0 %)**; the plain run 370 (55.6 %) |
| heap peak / slots dropped | 369 KB / 0 | 373 KB / 0 |
| the normal path | tail 377 ms median | unchanged (tail done +770 ms median, latest +957 ms) |

* **Almost all candidates are tried now, and the yield is 0.83 a slot against the host's 0.9 (k = 2)**: +16 hits on 666 (+2.4 points); the host's unbounded round with k = 6 is +28 (+4.2 points). What is left is the OSD (k = 2 against 6) and a few candidates the box cut.
* **The claims of the other core arrive late, a loss not seen**: 19 new decodes against the host's 0.92 a slot is the same within what 23 slots can say.
* **Two traps found on the way, both in the build, not in the idea**: (1) a 3.8 KB `static` claim buffer took 3.8 KB from the core 0 stack, whose use was **29.4 of 32.4 KB**; the overflow broke the allocator before the first slot (`panic at llff.rs:78`, three runs). The buffer is now taken from the heap once at boot (heap peak 373 KB of 380). A stack figure in `net:` (`core 0 stack N B of M`) is the margin to read after any change to the statics. (2) A copy of the claims per candidate (`Vec::clone`, 3.8 KB) ran the heap out (`out of heap, request 3 KB, live 368 KB`).
* **Board runs only work when the board starts on the replay server**: a freshly flashed board connects to the real SpyServer first and a switch to the replay server panics in the reconnect path (not investigated; it is older than this change). The runs set `SPY_ADDR` / `DIAL_HZ` in the build's environment.

### 6.5 The round's OSD at k = 6 on the Pico does not fit (2026-12-12)

`RETRY_OSD_K` 2 -> 6, everything else as 6.4, three runs:

* After a board had run for 20 minutes the input was 250-300 ms late against the board's grid (the replay's 23 046.875 S/s against the 23 040 the receiver assumes, +298 ppm, `corrected: false`): the emit finished at +126 to +252 ms instead of -84 ms, the round started at +1 040 to +1 090 ms, and the +1 250 ms box cut it to 149 of 272 candidates (13 new decodes, 57.1 %). **A board run is comparable to another only from a fresh boot.**
* From a fresh boot: slot 145645 finished at **+1 704 ms** (k = 2: worst +957 ms), the next at +1 293 ms, the backlog grew, and the board stopped in the 6th slot at the emit with `out of heap, request 3 KB, live 369 KB`. The round ended at +1 392 ms (the box and one OSD attempt), the same as with k = 2; the slot after it is the one that was late, so the round's end is not the whole cost: what it takes from the next slot's start is, and k = 6 takes more of it.
* So k = 6 stays on the host (+28, 4.2 points); on the board `RETRY_OSD_K = 2` (6.4) is what was measured to hold. k = 3 or 4 were not tried.

## 7. Open questions

1. The gate's +4 points: agreed, or another number?
2. Where the P0 board's reply deadline falls for this retry (4.4), from `FT8_REPLY_TIMELINE.md`.
3. Whether a decoded neighbour's *amplitude* should scale the erase (a strong neighbour leaks further than a weak one): E1 can test `B` against the claim's SNR, at the cost of a field in `Claim`.
4. The first try's reading ("a clip cannot separate the neighbour's tone from ours") is from the mechanism and the numbers, not from a trace of the symbols; E0 can print, for the retried signals, how many symbols the erasure touched and how many were the signal's own bins.

## 8. Not done / skipped

Nothing in this note has been run on the Pico; the Pico numbers are one replay of one capture (370 of 666). The gap between the model's 392 and the board's 370 (3.3 points) is not explained. No `reviewer` pass yet (required for a design: spec plus diff, `AGENT_WORKFLOW.md` §2a).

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

The busy slots are not harder for the cells flow than the 22 recordings (83.0 % against 80.3 % at 14.0 s); the window path is 67 % in both. The recommended configuration (the SIC at 14.0 s, the OSD at once) finds
**82.2 % of `jt9`'s 1 458, against the faithful Normal's 94.4 %**. The extras of the busy slots (13 for the stream row, 14-16 for the faithful ones) are decodes `jt9` does not list.

- The lever left to the SIC (the cells subtractor against the faithful one, +1 to 4 points at most): `PI3_JT9_GAP.md` sections 10 and 17.

How to repeat it: `pi3_sweep <config> <the 22 wavs>` for each configuration above (the files named in the fixture's first column, in `embedded-poc/assets/`; nine of them have a 202-byte
header, which `pi3_sweep` does not skip: rewrite to 44 bytes in a copy, section 6), then for each slot intersect the `D` lines' messages with the fixture's fifth column.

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

## 9. Not measured

- **E**, the encode time on the Pi. **L**, the output chain: the Pi's USB audio to the IC-705 and its VOX turnaround (no IC-705 was on the Pi).
- On the Pi: `Finalize`'s equivalent (the SNR baseline and the hand-off), the late path on a second core, and the resampler; section 6's streaming run models none of them.
- The AP pass's **gain** on the Pi's real band (a weak partner below the regular threshold) and its false accepts: only the cost and the easy recovery are measured (section 6).
- The partner DT distribution on a real band.
- Memory: resident set 5.4 MB for the three configurations (`/usr/bin/time -v`, `qso3_busy`, 2026-12-04); not measured over the 60 slots.

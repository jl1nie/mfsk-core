# P1 / P2 decoder: why the structure is lopsided, and what is left to design (2026-11-30)

Mode: design

Status: **an analysis with measurements; no architecture is proposed.** The first version of this note proposed "the cells flow plus a non-incremental subtraction"
as the P1 / P2 decoder. A review (a `reviewer` agent, 2026-11-30, section 8) found that the data does not support it, and the owner asked for the cause of the
structure to be analysed first. The proposal is **withdrawn**; section 3 is now the centre. Nothing in the library or an application changes with this note; it adds
two measurement configurations to `mfsk-core/examples/pi3_sweep.rs` (`hybrid3`, `hybrid4`). Written in a Sonnet session; `AGENT_WORKFLOW.md` section 2a asks for an Opus
plan and a `reviewer` before anything is built from it (a reviewer read the first version; this version has not been reviewed).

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

## 5. Measurements

Host (x86-64), one thread pinned to a core, an idle machine (my runs and the reviewer's re-runs; the first timings of this work, taken under load, are discarded). **60 slots**: the 22
vendored recordings (references `jt9` beta6) and ft8_lib's 38 `20m_busy` slots at 9fec6ca3 (references its lists): **1 338 reference messages**. `hits` = reference messages decoded,
`extras` = decoded messages in no reference. The decode is deterministic: one run a configuration. **Scoring**: a per-slot set of normalised messages, so nothing is counted
twice and a union of two stages cannot double-count. **The `<>` columns** normalise a hash `<...>` / `<CALL>` to one token on both sides: the cells flow prints `<...>` where
7 reference lines carry a resolved hash, which scores 3-7 hits against the cells rows (0.2-0.5 points) in the plain columns. **The faithful rows are the host's `Decoder<Ft8>`** (a `full,cells-flow` build; decoupling plan S5, 2026-11-30). The first version of this note measured them in a `fixed-point` build, which is not the host's pipeline
(its coarse search runs on the old S3 flow's `u16` spectrogram: 393 of `jt9`'s 402, section 3); those rows are kept in 5.1's last paragraph. Every cells and hybrid row is **identical in the two builds** (11 configurations, same session). `qso3_busy` instruction counts are one slot, callgrind, one thread (0.5 M of start-up).

### 5.1 Recall, precision and cost, side by side

| configuration | hits | extras | hits `<>` | extras `<>` | host ms a slot | M instr (`qso3_busy`) |
|---|---|---|---|---|---|---|
| cells `p0_window` (the window path: 1 pass, 30 candidates, OSD capped at 6) | 960 | 25 | 961 | 24 | 30 | 327 |
| cells `p0_late` (the board's late path: 2 passes, capped OSD) | 1 143 | 55 | 1 146 | 52 | 57 | 639 |
| cells `sic1osd` / `sic2osd` / `sic3osd` (OSD at once, no cap: what P1 / P2 may run) | 975 / 1 160 / 1 171 | 32 / 65 / 68 | 976 / 1 163 / 1 176 | 31 / 62 / 63 | 40 / 74 / 106 | — / — / 1 414 |
| cells `sic5osd` | 1 171 | 68 | 1 176 | 63 | — | — |
| hybrid: `p0_late`, then faithful Deep on 10 failed candidates, 2 rounds (`hybrid2:10:0:2`) | 1 205 | 77 | 1 208 | 74 | **83** | — |
| hybrid 10 + 10 candidates, the `known` within 30 Hz subtracted (`10:10:2:near30`) | 1 243 | 102 | 1 246 | 99 | 158 | — |
| hybrid 30 + 30, within 30 Hz | 1 263 | 116 | 1 267 | 112 | 230 | — |
| hybrid 30 + 30, all of `known` (`30:30:2:known`) | 1 266 | 121 | 1 270 | 117 | 267 | 2 588 |
| cells `sic3osd`, then the 6 strongest subtracted (plain low-pass, the cells' own places), a 2-pass cells stage (`hybrid4:3:6:lpfonly:2`) | 1 210 | 85 | 1 217 | 78 | 200 | 2 685 |
| the same, all (about 20) subtracted | 1 221 | 86 | 1 226 | 81 | 229 | 2 821 |
| the same, all subtracted with the place refined (`exact`), 1 pass | 1 213 | 98 | 1 220 | 91 | 846 | 10 062 |
| faithful Fast / Normal / Deep, AP off (the host's pipeline) | 1 138 / 1 297 / 1 320 | 28 / 95 / 121 | 1 139 / 1 298 / 1 321 | 27 / 94 / 120 | 108 / 370 / 587 | 1 265 / 3 848 / 7 568 |

The first version's faithful rows (the `fixed-point` build, same corpus, same machine): Fast / Normal / Deep 1 116 / 1 245 / 1 299 hits, 28 / 86 / 117 extras, 110 / 372 / 594 ms, 1 360 / 3 912 / 7 455 M: the host's pipeline finds **+22 / +52 / +21** more and costs about the same
(the instruction counts differ by -7 % / -2 % / +2 %). The `PROFILES.md` section 8 counts for the f32 faithful, 7 280 / 13 050 M for Normal / Deep, are 1.9 / 1.7 times this build's: not reconciled (another slot or build; not checked).

**Reading (corrected 2026-11-30: against the host's faithful pipeline).** The first version found the hybrid *above* faithful Normal (1 266 against 1 245) at 72 % of its time; **that came from the weaker `fixed-point` faithful: against the host's, the largest hybrid is 31 hits *below* Normal (1 266 against 1 297) with 26 more extras (121 against 95), at 72 % of Normal's time (267 against 370 ms) and 67 % of its instructions (2.59 against 3.85 G)**. The hybrids sit on the cheap part of the same cost-recall curve (57 ms 1 143; 83 ms 1 205; 158 ms 1 243; 267 ms 1 266; Faithful Normal 370 ms 1 297; Deep 587 ms 1 320), and Normal continues it (+31 hits for +103 ms). Faithful Fast (108 ms, 1 138) is dominated by `p0_late` (57 ms, 1 143) and by every hybrid. What stands: the cheap hybrids reach the recall of "cells plus subtraction" faster. On this host, at one thread: the hybrid with a few faithful candidates reaches the recall of "cells plus subtraction" in **41 % of its time** with fewer extras
(`10:0:2`: 1 205 / 83 ms against 1 210 / 200 ms), and the 10 + 10 hybrid beats it on hits and on time (1 243 / 158 ms). The instruction counts of the two agree (2.59 G and 2.69 G for the
largest of each). **Cost and recall do not argue against the hybrid; the argument against it is the structure of section 3.** The ratio of an ARM core's cost for the faithful f32
pipeline against the cells flow's fixed-point one is **not measured** and could change this.

### 5.2 Is a message to a station easier than a CQ? (no)

The references split by their first word: `CQ` 481, the rest 857 (replies, reports, RR73 / 73: a stand-in for "addressed to someone", not for "addressed to MyCall").

| configuration | CQ | not CQ |
|---|---|---|
| cells `p0_window` | 71.9 % | 71.6 % (614 / 857) |
| cells `p0_late` | 87.1 % | 84.5 % |
| faithful Fast / Normal / Deep (the host's) | 85.0 / 95.8 / 97.7 % | 85.1 / 97.5 / 99.2 % |

The window path alone reaches about 72 % of the addressed messages: a reply deadline cannot rest on it alone. The QSO-context AP at the partner's place is `PI3_JT9_GAP.md` sections 22-25.

### 5.3 What the hybrid's gain is made of

`hybrid3`: the cells flow (`p0_late`), the faithful *subtractor* on its decodes, the cells flow again on the residual (no faithful ladder). Against `p0_late` = 1 143:

| second stage / subtraction | hits | extras |
|---|---|---|
| `p0_window` 30 candidates, `exact`, all | 1 184 (+41) | 78 |
| `p0_late` 30 candidates, `exact`, all (about 20) | 1 202 (+59) | 89 |
| `p0_late`, the 3 / 6 / 10 / 15 strongest | 1 177 / 1 182 / 1 187 / 1 197 | 74 / 76 / 78 / 86 |
| `p0_late`, all: the cells' own place, plain low-pass (`lpfonly`) | 1 192 (+49) | 67 |
| `p0_late`, all: the frequency refined (`refinefreq`) | 1 192 (+49) | 66 |
| the hybrid of 5.1 (faithful ladder on 30 + 30 failed candidates) | 1 266 (+123) | 121 |

The subtraction accounts for +41 to +59 of the hybrid's +123 (a third to a half; the range is the choice of second stage, and it assumes the gains add, which was not tested: the hybrid's
faithful pass decodes the failed candidates, not a fresh search). A refined **frequency** gives nothing; a refined **DT** gives +10 hits and +22 extras on this baseline and nothing on the
`sic3osd` baseline (`exact` 1 213 / 98 against `lpfonly` 1 215 / 84), at 15 times the subtraction's time (35.5 against 2.3 ms a signal) and, in callgrind, 64 % of that run's instructions in `refine_freq`.
Of the rest of the hybrid's gain (the faithful pass's own decode: its ladder, its rounds, the depth) nothing is separated here. More candidates for the second stage give nothing (30 -> 100: +1; measured for this stage only).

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
Which is nearer is unknown (an ARM run decides it); on a 32-bit Cortex-A9 `rustc` offers NEON only as an unstable feature (`MANUAL_SERVE.md`), so the FFT-heavy subtraction would be scalar. `PI3_JT9_GAP.md` section 13 measured 1.07 times from four threads for the **faithful** pipeline (the `fixed-point` build's, before 2026-11-30's re-measurement) (it concluded the hybrid must cost less than the faithful pipeline and that the application deals candidates out to the cores); for the cells flow it is not measured.

## 6. What follows

1. **The recommendation of the first version is withdrawn.** On cost and recall at the host, the cheap hybrids are better than the cells-plus-subtraction composition; the case against the hybrid is structural. **Re-measured against the host's faithful pipeline (2026-11-30): the hybrid no longer beats faithful Normal on recall** (1 266 against 1 297); it is a cheaper point on the same curve, at 72 % of the time, and the question for a class is where on the curve its time budget ends, not which composition is better. For a P2 (the Pi 3B) the faithful Normal at about 370 ms a slot on this host is 25-40 times that on the Pi by the section 5.5 extrapolations (9-15 s), which is why the cheap end of the curve is the question: that is unchanged, and unmeasured on ARM.
2. **The design question is not "which composition" but "what are the stages, and which of their choices are values."** If the stages (search, cell / spectrogram representation, BP kind, OSD, subtraction, number of passes) were
   parameters of one pipeline, the hybrid, the cells-only flow and the faithful pipeline would be **schedules over it** (for a class: a window schedule, a late schedule), and the cost-recall trade-off would be a choice of schedule. The decoupling plan's
   S1-S5 (the BP kind as a value, the step as a value, additive features) are steps in that direction; they were planned to make the hybrid buildable, and they would stay useful on this reading.
3. **The next design step** (not done): list the stages and which knobs exist now (from the inventory's classes), mark which must be a type (a number representation) and which can be a value, and write the schedules of the classes as data,
   with the cost model of 5.1 (instructions) as the arbiter.
4. **Measurements that could change the picture**: faithful f32 against cells fixed-point on an ARM core; the hybrid on a `sic3osd` first stage (never run); the control of 5.4; a precision set for the extras.
5. For `mfsk-serve` (the owner's end goal): a feature that names a pipeline is meaningful only when there are two pipelines to choose from; with the faithful alone, a class preset names nothing. No feature is proposed now.

## 7. Open, and not done

No Pi / A9 run (every Pi figure is an extrapolation); the faithful rows were re-measured once (2026-11-30) after the first version's review, with one run a configuration; Deep's remaining gain (the faithful pass's own decode) is not decomposed; the hybrid on a `sic3osd` first stage; the control of 5.4; **a precision set**: of the 18 extras the late stage of
`hybrid4:3:99:lpfonly:2` adds over `sic3osd` (the reviewer's count, re-checked: 86 against 68), 11 are also extras of faithful Normal or Deep (probably gaps in the reference lists), 7 are unattested (for example `b_03 CQ RX3ASQ KO95`, `b_38 <...> ZY50Y 73`), and for the 38 `b_*` slots an extra cannot tell a phantom from a missing reference line;
`CLAUDE.md` section 2.5 asks for the precision side with every recall figure, and a noise-only / attested guard must exist before any new stage does. One corpus. The cells baseline drifted (1 143 here, 1 169 in an older note; the `d` floor of issue #765, the AP rung: not traced). Intent of the time (section 3's causes): not checked with the owner.

## 8. Review of the first version (a `reviewer` agent, 2026-11-30) and what was done

Every table number matched the raw files; the scoring and the subtraction's inputs (DT convention, the 77 bits, the order) are sound. Findings and their disposition in this version:

| finding | disposition |
|---|---|
| 1 (high): the proposal was never compared on cost with the hybrid, which is cheaper at the same recall | 5.1 has the cost columns and says so; the recommendation is withdrawn (6.1) |
| 2 (high): the Pi time for K = 6 counted the subtraction only | 5.5: the late stage as a whole, two extrapolations that disagree |
| 3 (high): the decoupling plan's pointer said "most of the hybrid's gain" | reworded to "a third to a half", and to what the note now says (this commit) |
| 4: "the refined place gives nothing" | 5.3: frequency nothing, DT +10 hits and +22 extras on `p0_late`, nothing on `sic3osd` |
| 5: the mechanism of the late stage is not established (`sic1osd` / `sic2osd` controls) | 5.4 |
| 6: the proposal brought back the flaws charged to the hybrid ("one numeric path" was false; a bit-equality test over an f32 rustfft path is infeasible) | 3 (last paragraph); no architecture is proposed |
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

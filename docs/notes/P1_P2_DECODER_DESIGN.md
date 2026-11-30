# P1 / P2 decoder design, from the goals (2026-11-30)

Mode: design

Status: **a proposal with measurements, not reviewed.** Nothing in the library or an application changes with this note; it adds two measurement configurations to
`mfsk-core/examples/pi3_sweep.rs` (`hybrid3`, `hybrid4`). The architecture in section 6 is a hypothesis that the measurements of section 4 support and that no
board or Pi has run. Written in a Sonnet session; `AGENT_WORKFLOW.md` section 2a asks for an Opus plan and a `reviewer` before anything is built from it.

## 1. Why this note

The "hybrid" of `PI3_JT9_GAP.md` sections 15-16 (the cells flow decodes, then the faithful `Decoder<Ft8>` decodes the candidates the cells flow failed, on audio from
which the cells flow's decodes were subtracted) was built to answer one question: does a faithful pass on top of the cells flow reach the faithful pipeline's recall in a
fraction of its time? It does (section 4.1). It was not designed as an architecture; it reused what existed. Reviewing it (2026-11-30) found:

1. **Two complete decoders in one binary**, with different numeric paths (the cells flow's `fixed-point`, min-sum; the faithful f32), two candidate searches, two
   spectrogram representations (8 kHz cells and 12 kHz audio), two subtractors (the light streaming one and the exact one), two SNR scales.
2. **The same signal is subtracted twice**: the cells flow subtracts what it decodes from its own copy, the faithful pass subtracts it again from the original.
3. **Building it needs the decoupling of `FIXED_POINT_DECOUPLING_PLAN.md`** (the faithful pipeline and `fixed-point` in one binary): the architecture fights the build.
4. **What in the faithful pass pays was not known.** Section 4.3 splits it.

## 2. Goals (the owner's, 2026-11-30)

- **Classes**: P1 (Cortex-A9, Linux, 1-2 cores) and P2 (Raspberry Pi 3B class, 4 cores) of `PROFILES.md` section 1.
- **Uses**: (a) a **receiver / logger** (no reply deadline: as many of the slot's messages as the slot's time allows), (b) an **auto-QSO** station (a reply deadline:
  boundary + 0.5 s, for the message addressed to this station; the rest may come later). Not an operator console, not a skimmer.
- **The faithful pipeline is not assumed for P2.** `PROFILES.md` section 8 extrapolates the faithful Normal at 2.3-4.9 s on four Pi 3B cores (the host's instruction count
  at 1.0-1.5 ns an instruction, plus or minus 50 %: not a measurement); a report the owner was given says a Pi 3B is too tight for it and a Pi 4 is needed (no number).
  Taken as: faithful is P3 (Pi 4 and later). The figures here are extrapolations too; the owner chose to go on those.

## 3. What a hybrid is, as built (`pi3_sweep hybrid2`)

```
12 kHz audio
 |- (1) the cells flow, at 8 kHz: search, BP / capped OSD from half-dB cells, the light streaming subtraction (ft8dec's), 2 passes
 |        -> known (decoded), open (candidates that no decode sits on)
 `- (2) the faithful pass: subtract `known` from the 12 kHz audio with the exact subtractor; decode `open` through the faithful ladder (Deep, 2 SIC rounds)
```

## 4. Measurements

All on the host (x86-64), one thread, **60 slots** (the 22 vendored recordings, references `jt9` beta6; ft8_lib's 38 `20m_busy` slots at 9fec6ca3, references its
lists), **1 338 reference messages**. `hits` = reference messages decoded, `extras` = decoded messages that are in no reference. The decode is deterministic: one run
a configuration. Reproduction in section 8. **A baseline caveat**: `cells:p0_late` is 1 143 here, 1 169 in `PI3_JT9_GAP.md` section 16 (the cells flow has changed since:
the `d` floor of issue #765, the AP rung; not traced); every comparison below is within one table's runs.

### 4.1 Recall of the existing configurations

| configuration | hits | % | extras |
|---|---|---|---|
| cells `p0_window` (1 pass, 30 candidates, OSD capped at 6: the window path) | 960 | 71.7 | 25 |
| cells `p0_late` (2 passes, OSD capped at 6: the board's late path) | 1 143 | 85.4 | 55 |
| cells `sic3osd` (3 passes, OSD at once, no cap: what P1 / P2 may run) | 1 171 | 87.5 | 68 |
| cells `sic5osd` | 1 171 | 87.5 | 68 |
| faithful Fast / Normal / Deep, AP off (`fixed-point` build) | 1 116 / 1 245 / 1 299 | 83.4 / 93.0 / 97.1 | 28 / 86 / 117 |
| the hybrid: `p0_late`, then faithful Deep on 30 + 30 failed candidates, `known` subtracted | 1 266 | 94.6 | 121 |

The faithful rows are the `fixed-point` build's (min-sum BP, no xsnr2 gate), not the host's `Decoder<Ft8>` (`FIXED_POINT_DECOUPLING_PLAN.md`: 393 of 402 against 402). The
same condition as `PI3_JT9_GAP.md` sections 15-16, so the comparison is fair; the absolute faithful figures are not the host's.

### 4.2 Is a message to a station easier than a CQ? (no)

The references split by their first word, `CQ` (481) and the rest (857: replies, reports, RR73 / 73: a stand-in for "addressed to someone", not for "addressed to MyCall").

| configuration | CQ | not CQ |
|---|---|---|
| cells `p0_window` | 71.9 % | 71.6 % (614 / 857) |
| cells `p0_late` | 87.1 % | 84.5 % |
| faithful Fast / Normal / Deep | 83.8 / 92.5 / 95.8 % | 83.2 / 93.3 / 97.8 % |

The window path alone reaches about 72 % of the addressed messages: **a reply deadline cannot rest on it alone**. What the QSO-context AP adds at the partner's place is
`PI3_JT9_GAP.md` sections 22-25 and is not repeated here.

### 4.3 What the hybrid's gain is made of (`hybrid3`: the cells flow, the faithful *subtractor*, the cells flow again)

First stage `p0_late`; the K strongest decodes are subtracted from the 12 kHz audio; the second stage is the cells flow on the residual (no faithful ladder).

| second stage / subtraction | hits | vs 1 143 | extras |
|---|---|---|---|
| `p0_window` 30 candidates, exact, all | 1 184 | +41 | 78 |
| `p0_window` 100 candidates | 1 185 | +42 | 79 |
| `p0_late` 30 candidates, exact, all (about 20 signals) | 1 202 | +59 | 89 |
| `p0_late` 100 candidates | 1 203 | +60 | 89 |
| the hybrid of section 4.1 (faithful ladder on the failed candidates) | 1 266 | +123 | 121 |

Subtracting only the K strongest (`p0_late`, 30 candidates, exact): K = 3 +34, 6 +39, 10 +44, 15 +54, all +59 (hits 1 177 / 1 182 / 1 187 / 1 197 / 1 202).
**How much of the subtraction's quality matters** (all decodes subtracted): the cells flow's own place and the plain low-pass subtraction (`subtract_tones_lpf`, `lpfonly`):
**1 192 (+49, extras 67)**; the frequency refined first (`refinefreq`): 1 192 (66); the frequency and DT refined (`exact`): 1 202 (+59, extras 89).

So the subtraction is **a third to a half** of the hybrid's +123 (+41 to +60); the rest is the faithful pass's decode (its ladder, its own rounds, Deep's depth), **not separated here**.
More candidates do not help (30 -> 100: +1).

### 4.4 The two ideas of the owner, on the baseline a P1 / P2 may run (`hybrid4`; first stage `sic3osd` = 1 171)

(i) More passes of the light streaming SIC: **none** (3 passes and 5 passes: 1 171 and 1 171; `PI3_JT9_GAP.md` section 6 found the same plateau).
(ii) A non-incremental subtraction (the whole signal's low-pass amplitude, all decodes at once, `lpfonly`), then the cells flow on the residual:

| K strongest subtracted | second stage | hits | vs 1 171 | extras | subtraction, host ms a signal |
|---|---|---|---|---|---|
| 0 (control) | 1 pass | 1 171 | 0 | 68 | |
| 3 | 1 pass | 1 185 | +14 | 73 | 3.8 |
| 6 | 1 pass | 1 189 | +18 | 75 | 2.9 |
| 10 | 1 pass | 1 199 | +28 | 74 | 2.5 |
| all (about 20) | 1 pass | 1 215 | +44 | 84 | 2.3 |
| **6** | **2 passes** | **1 210** | **+39** | 85 | 2.3 |
| **all** | **2 passes** | **1 221** | **+50** | 86 | 2.3 |
| all, `exact` (place refined) | 1 pass | 1 213 | +42 | 98 | **35.5** |
| first stage `sic1osd`, K = 6 / all | 1 pass | 1 005 / 1 060 | (no `sic1osd` control run) | 36 / 45 | 2.8 / 2.5 |
| first stage `sic2osd`, K = 6 | 1 pass | 1 180 | (no control run) | 72 | 2.6 |

Against the faithful rows of section 4.1 (Normal +74, Deep +128 over 1 171), K = 6 with a two-pass second stage closes about 30 % of the way to Deep and half of the way
to Normal; all signals with two passes, 39 % and two thirds. **Refining the place does not pay**: `exact` is slower by 15 times, has more extras, and is not better than `lpfonly`.

**The subtraction's cost, as measured**: 2.3-3.8 ms a signal on the host with the planner and buffers warm (`PI3_JT9_GAP.md` has two other figures that this does not match:
about 18 M instructions, which at 0.04 ns is 0.7 ms, and 4.4 ms for a signal handed to the faithful pass, which includes other work). **Timing caveat**: taken while the last
stages of `scripts/verify.sh --all` ran on the same machine (a light load, not none): repeat on an idle machine before relying on a millisecond. On a Pi 3B at `PROFILES.md`
section 8's 25-40 times (an extrapolation; this code is FFT work, and the host's AVX FFT against a Pi's NEON FFT is not the ratio of general code): 60-120 ms a signal, 0.35-0.7 s for K = 6.

## 5. What follows

1. **A third to a half of what the hybrid gains needs no faithful decoder**, and for a P1 / P2 baseline of `sic3osd` the cells flow plus a non-incremental subtraction
   reaches 90.4-91.3 % (against the faithful Normal's 93.0 %). (Measured, one corpus.)
2. **More light SIC passes, more candidates, a refined place: none pays.** (Measured.)
3. **The deadline cannot rest on the window path alone** (72 % of the addressed messages), and the late path's gain is substantial (about +4 points). (Measured.)
4. **What the rest of the faithful pass gives (Deep's remaining 78 hits over the best cells figure) is unexplained** and may be worth a cost on a P3 only.
5. Consequence for the build plan, **not a decision**: if section 6 holds, a P1 / P2 binary needs the cells flow and `subtract_tones_lpf` but not `Decoder<Ft8>`, and
   the coexistence the decoupling plan's S5 provides stops being on the critical path for P1 / P2 (it stays for a host that wants both).

## 6. A proposed architecture (hypothesis)

One decoder (the cells flow), one numeric path, one added step:

- **Window path** (the reply deadline): the cells flow, 1 pass, the OSD at once on P1 / P2 (capped on P0), the QSO-context AP at the partner's place (`ApContext`).
- **Late path** (the slot's remaining time; the heard queue of `PROFILES.md` D8 takes what it decodes): the K strongest decodes of every pass subtracted **at once from the
  12 kHz audio with the plain low-pass subtraction at the cells' own places**, then the cells flow again on the residual, 2 passes; K from the time the class has
  (K = 6 for the first cut: two thirds of the gain at 0.35-0.7 s on a Pi 3B, an extrapolation).
- **The faithful pipeline** only where the class has the time (P3), as the existing `Decoder<Ft8>`.

Open before anything is built: (a) **the subtraction's FFT**: `subtract_tones_lpf` uses `rustfft` with `fft-rustfft`, and without it falls back to a direct convolution
(`subtract.rs`: "no embedded caller uses either path"); P1 / P2 are Linux and may take `std`, but the profile, not the application, has to say so (the owner's point: an
application chooses a class, not `std` or `fft-rustfft`); (b) memory: a 12 kHz `i16` copy of the slot (360 KB) beside the cells store; (c) the time budget as a number
(`PeriodBudget` exists; it is not wired to this); (d) the QSO-context AP's recall with this late stage; (e) the precision guard for the new stage (noise-only slots, attested
extras), which **must exist before the stage does** (`CLAUDE.md` section 2.5); (f) a Pi or an A9 to measure on; (g) other corpora (fading, a busy band).

## 7. Acceptance (design mode) and what is not done

- No public item is proposed, so there is no new definition to pin; the tests that would **fail if** section 6 is wrong, to be written when it is built: a recall floor for the late
  stage on the 22 recordings (it fails if the subtraction is replaced by the light one), a noise-only phantom ceiling, and a bit-equality of the stage between the host and the
  board build. None exists yet, so none was seen to fail.
- Consumers that would accept it: the CoreS3 build (P0 keeps its capped OSD and does not take the stage), `hosttest/embedded-host`, a Linux P1 / P2 application (none exists).
- **Not done**: a Pi / A9 run; Deep's decomposition (section 4.3's other half); an idle-machine timing; a second corpus; a `reviewer`; an Opus plan.

## 8. Reproduction

```sh
git clone https://github.com/kgoba/ft8_lib && git -C ft8_lib checkout 9fec6ca3      # MIT; the 38 busy slots and their lists
python3 scripts/cands-corpus.py slots ft8_lib                                         # a_* (22) and b_* (38) are the 60 slots
cargo build --release -p mfsk-core --features full,fixed-point,internal-testing --example pi3_sweep
cd slots && RAYON_NUM_THREADS=1 ../target/release/examples/pi3_sweep <config> a_*.wav b_*.wav     # last line `T <decodes> <hits> <extras> <ms>`
# configs: cells:p0_window  cells:p0_late  cells:sic3osd  fast:off  normal:off  deep:off  hybrid2:30:30:2:known
#          hybrid3:late:30[:K[:exact|refinefreq|lpfonly]]   hybrid4:<p1>:<K>:lpfonly:<p2>
```

`cands-corpus.py` also builds the generated sets under `embedded-poc/assets` when they exist; take `a_*` and `b_*` only. The `.ref` files are the references.

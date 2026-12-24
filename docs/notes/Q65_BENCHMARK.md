# Q65 decode-speed investigation

New investigation (2026-07-20), same "diagnose against WSJT-X reference,
profile, fix, verify no regression" methodology as
`FT4_BENCHMARK.md`/`FST4_BENCHMARK.md`'s speed sections. Prompted by
`BENCHMARKS.md`'s "Decode speed" table showing Q65-60A (1.57 s),
Q65-60B (1.89 s), Q65-30A (2.55 s) far slower than Q65-120D (0.15 s) /
Q65-60D (0.39 s) despite similar or shorter audio — counter-intuitive,
since 120D/60D use the fast-fading metric (presumably more expensive
per candidate) while 60A/60B/30A were assumed to be doing cheaper
"plain BP".

## Scope note

This investigation covers two of the three reported-slow sub-modes:
**Q65-60B and Q65-30A** (both routed through `decode_multi_period_for`).
**Q65-60A** (routed through `decode_scan_for`/`decode_scan_with_ap_for`)
has a different, larger root cause — see "Q65-60A: deferred" below —
and was deliberately left for a follow-up pass rather than bundled into
this one, given the size and blast radius (`decode_scan_for` is also
the baseline for `q65_sim_sweep.rs`'s AWGN sensitivity sweep across all
10 Q65 sub-modes).

## Root cause 1: redundant FFT extraction in the b90×model sweep

`decode_multi_period_for`'s per-candidate stage C tries the fast-fading
metric across `b90 ∈ {3, 8, 15} × model ∈ {Gaussian, Lorentzian}` (6
combinations). Each combination called `decode_averaged_fading_for`,
which internally called `averaged_data_energies_wide` — an FFT-based
extraction *and* multi-slot averaging step — from scratch, even though
extraction depends only on `(audio_slots, start_sample, base_freq_hz)`,
never on `b90`/`model`. All 6 combinations were re-doing bit-identical
extraction work.

**Fix**: split `decode_averaged_fading_for` into `averaged_data_energies_wide`
(unchanged, already existed) + a new `decode_fading_with_energies`
that takes pre-extracted energies. `decode_multi_period_for` now calls
`averaged_data_energies_wide` once per candidate and reuses the result
across all 6 sweep combinations. Pure refactor — same math, same
results, verified bit-identical (same messages, same frequencies, same
BP iteration counts) on both golden tests.

**Measured** (`q65_multi_period_speed_diag`, `tests/q65_wsjtx_samples.rs`):
Q65-60B 947.2 ms → 849.7 ms, Q65-30A 1654.1 ms → 1536.6 ms (~8-10%) —
real but modest; extraction was not the dominant cost.

## Root cause 2: candidate count, not per-candidate cost

Profiling (`q65_multi_period_candidate_count_diag`) found
`max_candidates=32` (the golden tests' own `SearchParams`, wider than
the library's own `q65::search::default_search_params()` of `8`) hit and capped at
**every single slot** — all 4 ionoscatter slots for Q65-30A. Each of
those 32 candidates pays for the full decode ladder (AP-list + 6-way
fading sweep + plain Bessel fallback = up to 8 decode attempts) before
being accepted or rejected — the same "candidate explosion" pattern
FT4's coarse-sync investigation found, just in a different function.

**Calibration, not a guess** (`q65_candidate_score_calibration_diag`):
raised `max_candidates` to effectively unbounded (100 000) to see the
full score-sorted candidate list. Q65-30A's real signal (confirmed
golden message "K1JT K9AN R-16") ranked **#0 — the single highest-scoring
candidate — in all 4 slots**, with a healthy margin over the next tier
(e.g. slot 0: real signal scores 0.90-0.97, next distinct signal cluster
at 0.86 and below). This is real off-air data, not synthetic, so the
margin is meaningful evidence, not a guarantee for every future
recording — first cut `max_candidates` 32→16 (still 2× the library's own
default of 8), verified bit-identical recall, then re-profiled with
temporary per-stage timing (`Q65_MPF_DEBUG_TIMING` env-gated
instrumentation, added and reverted within this pass): the fast-fading
BP stage (up to 6 attempts/candidate) was still ~79% of total
wall-clock even after the extraction fix, confirming candidate *count*
— not per-candidate cost — remained the dominant lever. Given the same
#0-with-margin evidence, cut further to `max_candidates=8`, matching
`q65::search::default_search_params()` exactly rather than an arbitrary number —
verified bit-identical recall again (same message, freq, dt, and — for
Q65-30A — the exact same BP iteration count, 37) before settling there.

**Measured**: golden-message recall bit-identical at every step (same
message, frequency, dt, BP iteration count throughout the 32→16→8
progression, confirming the identical candidate was found and decoded
each time).

**Combined result** (both fixes, real golden-test wall-clock, matching
`BENCHMARKS.md`'s methodology):

| Sub-mode | Before | After | Speedup |
|---|---:|---:|---:|
| Q65-60B | 1.89 s | 0.49 s | ~3.9× |
| Q65-30A | 2.55 s | 0.64 s | ~4.0× |

Full non-ignored suite (922 tests) and `-D clippy::perf -D warnings`
green throughout. `q65_sim_sweep.rs` (the AWGN sensitivity sweep) does
not call `decode_multi_period_for` at all, so this change has zero
blast radius there.

## Q65-60A: `(Δf, Δt, b90)` grid-search rewrite (2026-07-20)

Profiling (`q65_speed_diag_coarse_vs_finetiming`) found coarse search
itself cheap (~10-13 ms) for both Q65-60A and Q65-60D; the cost gap is
per-candidate: Q65-60D (fading path) ~3.7 ms/candidate vs Q65-60A
(plain path) ~24 ms/candidate. Root cause, confirmed against WSJT-X's
actual reference (`lib/qra/q65/q65_loops.f90`): WSJT-X has **no**
separate "plain BP" code path for Q65 at all — `q65_dec2` always calls
the fast-fading intrinsics (`q65_intrinsics_ff`), swept over a
submode-specific `b90` range (`ibwa` table in `q65_decode.f90:168-178`:
A=1, B=3, C/D/E=8, `ibwb=min(15,ibwa+6)`), combined with a
distance-pruned `(Δf, Δt, b90)` grid whose depth is gated by `ndepth`
(shallow/`Fast` = single-shot no retry even at low depth; the full 5×5
grid is explicitly commented `"Use 'Deep' for manual Q65 decodes"`,
i.e. never the automatic per-slot default).

Our `decode_scan_for`/`decode_scan_with_ap_for` diverged from this into
a **narrow-window, AWGN-only Bessel metric** wrapped in a **time-only**
±3-step retry (`decode_at_with_fine_timing_for`) — missing the
frequency-offset dimension, missing the b90 sweep entirely, and paying
up to 7 full decode attempts per candidate regardless of how far that
candidate is from a real signal.

### The fix: `decode_at_grid_for`

`decode_at_with_fine_timing_for` now calls `decode_at_grid_for`, a new
WSJT-X-faithful `(Δf, Δt, b90)` grid search (`src/q65/rx.rs`) reusing
`extract_data_energies_wide` + `intrinsics_fast_fading` + `Q65Codec`,
gated by a `GridDepth` enum mirroring `ndepth`'s bit field
(`Fast`/`Normal`/`Deep` ↔ `iand(ndepth,3)` 0-1/2/3). Only `Fast` is
wired in — WSJT-X's own automatic per-slot decode always runs at Fast
(confirmed independently: `jt9`'s CLI default is `-d 1`, which maps to
the same `iand(ndepth,3)!=2,3` branch).

Landing this surfaced two real, WSJT-X-faithful bugs the naive port
missed:

1. **Missing the full, unpruned `ibw` sweep at the origin cell.**
   `q65_loops.f90`'s `(Δf,Δt,b90)` grid — the only thing a literal
   reading of that file describes — prunes `ibw` by
   `ndist=ndf²+ndt²+(ibw-ibw0)²≤maxdist` at *every* cell including
   `(Δf,Δt)=(0,0)`, which for `Fast` (`maxdist=4`) excludes `ibw` more
   than 2 away from `ibw0=(ibwa+ibwb)/2` — for wide-`ibwa` sub-modes
   (C/D/E, `ibwa=8..14`, `ibw0=11`) this silently drops `ibw∈{8,9,14}`,
   including the *lowest* (least-fading-tolerant, best-for-pure-AWGN)
   end. But `q65_loops` is WSJT-X's **fallback** stage — `q65_dec0`
   calls `q65_dec_q012` (`lib/qra/q65/q65.f90:381`) *first*, at the
   sync-detected position with **no** `Δf`/`Δt` retry but the **full,
   unpruned** `ibwa..ibwb` sweep, and only falls through to
   `q65_loops` if that fails. `decode_at_grid_for` now matches this:
   the ibw loop is unpruned when `(Δf,Δt)=(0,0)`, pruned by `maxdist`
   otherwise (also added the retry-only `b90>345` cap from
   `q65_loops.f90:73`, absent from `q65_dec_q012`).
2. **Coarse-sync time resolution 4× coarser than WSJT-X's own.**
   `Spectrogram::build_for` (`src/q65/search.rs`) stepped the sync
   spectrogram at `nsps/2` — half a symbol — against WSJT-X's own
   `NSTEP=8` (`lib/qra/q65/q65.f90:3`, "Number of time bins per symbol
   in s1, s1a, s1b"). Widening to `nsps/8` alone regressed a real
   off-air multi-signal recording (`ionoscatter_6m_120e_decodes_with_
   fading_metric` stopped finding `KB7IJ N0AN`) — the finer resolution
   let a single true peak's neighbourhood flood the
   `max_candidates`-truncated list with near-duplicate rows, crowding
   out a distinct weaker signal. Fixed by restructuring
   `coarse_search_on_spec_for` to match `q65_ccf_22`'s own shape
   (`lib/qra/q65/q65.f90:506-574`): collapse over time *first* per
   frequency bin (keep only the best-scoring row, like `ccf2(i)=max
   over lag,idrift`), apply frequency-domain local-max suppression
   (`±mode_q65` bins, i.e. `±bins_per_tone`), and admit candidates via
   a **noise-adaptive** threshold — 50th/84th percentile of the
   per-frequency score curve → `rms`, admit if `(score-ave)/rms≥6.0`,
   OR'd with the pre-existing fixed `score_threshold` so a clean/strong
   signal is never rejected by a percentile baseline distorted by
   something atypical (e.g. a hard on/off edge in a synthetic test
   buffer). This is additive engineering on top of a literal
   `q65_ccf_22` read, not itself directly from the Fortran, but every
   individual piece (time-collapse, frequency NMS, percentile
   admission) mirrors a specific line range there.

### Verification: real `jt9`, and a false lead it caught

Per this project's "diagnose against WSJT-X reference" discipline, the
above wasn't shipped on code-reading alone. Built `jt9` from WSJT-X
source (`~/wsjtx-build/jt9`) and ran it (`-3 -p <period> -b <letter>
-d 1`, matching `GridDepth::Fast`) across the same `q65sim` AWGN
corpus used by `q65_sim_sweep.rs`, generating extra fine-grained SNR
trial points (1 dB steps) to resolve crossings precisely.

First pass (coarse SNR sampling) showed what looked like a
sub-mode-specific catastrophic bug: Q65-60C/60E appeared to fail
*completely* down to -34 dB and then jump straight to ~90%+ at -21 dB
— a step function, not the smooth sigmoid every other sub-mode showed
— while Q65-60D looked comparatively fine. Tracing this (candidate
dumps, per-decode debug instrumentation, a controlled clean-signal
test) ruled out every mechanism it was tempting to blame: `es_no`
metric (confirmed a *fixed per-codec constant* in the real C source,
not a bug), the coarse-search restructure above (candidate dump showed
it finds the correct `(freq, start_sample)` with an near-identical
score for both a "broken" and a "working" sub-mode), window-index
overflow in `intrinsics_fast_fading` (checked the exact bin arithmetic
against `GAUSS_LEN`'s real max of 65 — nowhere close to overflowing
even the narrowest sub-mode's window), and a structural extraction bug
(a controlled *clean*, zero-noise synthetic signal decoded correctly
through the identical grid-search code path for every sub-mode tested).
**The "cliff" turned out to be the same sparse-SNR-sampling artifact
this investigation had already found once this session** (in the
`q65_sim_sweep.rs` corpus's own fixed offset grid) — the existing
1 dB-step corpus simply didn't have trial points in the 3 dB gap where
the *new* crossing landed for the wide-`ibwa` sub-modes, so the true
(smooth) curve was invisible. Generating trials at the missing SNR
points confirmed Q65-60C/60D/60E all behave consistently and smoothly.

With that resolved, the real (smaller, coherent) picture: sub-modes
with `ibwa=1` or `3` (A, B) now track real `jt9` closely — e.g.
Q65-60B's CQ-AP crossing matches `jt9`'s own to within the sweep's own
±0.5 dB granularity. Sub-modes with `ibwa=8` (C, D, E, plus
Q65-120D/120E which share the same letters) sat a real ~2.5-3 dB behind
`jt9`.

Two hypotheses for this residual gap were checked against the actual
`decoder.f90`/`q65.f90` source and **ruled out**: (1) WSJT-X's
`q65_dec_q3` full-AP-list stage (`q65_ccf_85`, an 85-symbol
cross-correlation) running before `q65_dec_q012` — traced the call
chain (`decoder.f90:210` hardcodes `nqd=1` on every decode, which
looked promising, but `q65_set_list.f90:14` bails with `ncw=0`
immediately when `hiscall` is blank, which it is for a bare `jt9 -3`
invocation with no `-x`, so this path never actually activates for the
comparison being made); (2) `q65_ccf_22`'s drift dimension
(`max_drift`) — this is a caller-supplied argument
(`decoder.f90:214`/`q65_decode.f90:34`, ultimately a GUI/CLI option),
not something `jt9 -3` enables by default either.

**The real cause**: `q65_dec1` and `q65_dec2` (`q65.f90:598`, `:627`
— the two entry points both `q65_dec_q012` and `q65_loops` call) each
hardcode `nFadingModel=1` locally, i.e. **every real Q65 decode always
uses the Lorentzian fading model**, never Gaussian.
`decode_at_grid_for` used `FadingModel::Gaussian`. Gaussian and
Lorentzian barely differ at the narrow `b90` values Q65-60A/B's `ibw`
sweep ever reaches (`ibwa=1..7`, max `b90≈44 Hz`) — which is exactly
why those sub-modes had looked fine — but diverge sharply at the wide
`b90` values Q65-60C/D/E's full sweep reaches (`ibwa=8..14`, up to
`b90≈2 kHz`). Switching to `FadingModel::Lorentzian` closed the gap:
all ten sub-modes now sit within ~1 dB of `jt9`'s own crossing (e.g.
Q65-60C mfsk-core ≈−25.2 dB CQ-AP vs. `jt9` ≈−25.4 dB; Q65-120E
mfsk-core ≈−27.6 dB vs. `jt9`'s previously-documented ≈−27.6 dB almost
exactly). See `BENCHMARKS.md`'s Q65 section for the full table.

### Outcome

- Golden-WAV Q65-60A decode: 1.57 s → 1.49 s at first (the cost moved
  from candidate-count to `intrinsics_fast_fading` calls, so the
  rewrite's own speed goal didn't show up as a dramatic number yet) —
  but real-recording recall *improved*: `eme_6m_sample_yields_decode_
  with_ap` now recovers 4 messages instead of 3 (`W7GJ N0TB -15`,
  previously missed). A follow-up `max_candidates` calibration (same
  score-distribution-profiling methodology as the Q65-60B/30A cut
  earlier in this doc) found all 4 real signals in this recording
  ranked within the top 8 of 530 total coarse candidates, but the
  golden test's own `SearchParams` used `max_candidates: 32`. Cut to
  `16` — 2× headroom above the weakest signal's observed rank 7, since
  its score margin over the next (noise) candidate is thin (~0.002),
  unlike the Q65-60B/30A case's healthy #0-ranked margin — dropping the
  row to **0.69 s** (~2.2×) with bit-identical recall.
- The same calibration extended to the four fading-metric golden tests
  (`decode_scan_fading_for`, which don't go through `decode_at_grid_for`
  but do share the coarse-sync overhaul's `coarse_search_for`, and had
  gotten slower from it): real signals ranked within the top 3 of
  94-3094 total candidates in all four recordings (Q65-60D rank 1,
  Q65-120D rank 0, Q65-120E rank 2, Q65-300A rank 9 — with a thin
  ~0.0004-score margin over the next candidate, so its cut kept more
  headroom than the others' generous margins). Cutting each test's
  `max_candidates` (100/30/30/200 → 8/8/8/20) dropped all four rows
  well below where they started: Q65-60D 0.39 s → **0.08 s**, Q65-120D
  0.15 s → **0.12 s**, Q65-120E 0.32 s → **0.26 s**, Q65-300A 1.05 s →
  **0.34 s** — bit-identical recall throughout.
- Every real off-air Q65 golden test (`q65_wsjtx_samples.rs`, including
  the ionoscatter/tropo/rainscatter/EME/optical-scatter recordings)
  passes; full non-ignored suite (948 tests) and
  `cargo clippy --workspace --all-targets --features full -- -D
  warnings` clean throughout.
- AWGN sensitivity: see `BENCHMARKS.md`'s Q65 section for the full
  before/after/jt9 table.

## The `s3lim` clip: 0.3 s of late edge for 0.1–0.4 dB (2026-09-30)

#521 (`accdbd4e`) added `q65_loops.f90:64-68`'s conditioning of the symbol
spectra: passband equalisation, division by `pctile(s3, 40)`, a clip at
`s3lim = 20`, and `q65_bzap`. The release sweep before 0.12.0 showed small
moves on the Q65 groups. They came from that one commit, and from the clip
alone. Kept, because the clip is also what #521 was for.

**Which step.** On a `q65sim` AWGN corpus three of the four steps do nothing
that matters. The equalisation and the percentile division are one scale
factor over a flat passband, and B-60 does not move at all. There are no
birdies to zap. The clip is the only step whose effect depends on SNR.
Measured by setting `S3LIM` to infinity at `accdbd4e`, 60 trials per cell on
B/C/D/E-60 and D/E-120: 11 of 12 groups returned to the pre-#521 crossing
within 0.08 dB, and trials lost against gained from pre-#521 were 40/35
(p = 0.64).

**What it costs.** The clip caps the correct tone's bin. After normalisation
a noise bin averages about 2 and exceeds 20 with probability about 4e-5. A
signal bin averages about 2(1 + S), with S the per-symbol, per-bin SNR at the
crossing. So the loss follows S: about 7.5 for D/E-120 plain, about 5.5 for
C/D/E-60, and about 2.9 for B-60. At 60 trials per cell, #521 against its
parent `c73da50a`:

| group | before | after | move | lost / gained | `jt9 -3 -d 1` |
|---|---|---|---|---|---|
| B-60 plain / cq | −27.14 / −28.14 | −27.19 / −28.14 | −0.05 / 0.00 | 1/2, 1/1 | −25.61 / −27.24 |
| C-60 plain / cq | −24.56 / −25.41 | −24.49 / −25.30 | +0.07 / +0.12 | 7/0, 8/2 | −23.80 / −24.74 |
| D-60 plain / cq | −24.43 / −25.30 | −24.29 / −25.10 | +0.15 / +0.20 | 10/0, 12/0 | −23.34 / −24.21 |
| E-60 plain / cq | −24.47 / −25.27 | −24.38 / −25.11 | +0.10 / +0.16 | 8/0, 6/0 | −22.48 / −23.41 |
| D-120 plain / cq | −26.76 / −27.66 | −26.36 / −27.44 | +0.40 / +0.22 | 31/0, 19/0 | −26.44 / −27.29 |
| E-120 plain / cq | −26.85 / −27.71 | −26.51 / −27.51 | +0.34 / +0.20 | 26/0, 16/1 | −25.88 / −26.93 |

Every group still sits at or above `jt9` (2b9d654, whose `q65_loops.f90` has
the same clip), and each move is toward it. The 5- and 15-trial release
corpus could not show this: D-120 plain read ±0.00 there and moves 0.40 dB
here. Under `q65sim` Doppler spread (`fDop`, 60 trials) the clip costs
0.04–0.18 dB at 5 Hz and nothing at 20 Hz, where the spread keeps any one bin
below the cap. It never helped.

**What it buys.** The late edge of the default window. Q65-120D at −12 dB,
six noise seeds per Δt:

| Δt (s) | 1.80 | 1.85–2.00 | 2.05 | 2.10 | 2.15 |
|---|---|---|---|---|---|
| before #521 | 4/6 | 0/6 | 0/6 | 0/6 | 0/6 |
| #521, clip | 6/6 | 6/6 | 5/6 | 3/6 | 0/6 |
| #521, no clip | 4/6 | 0/6 | 0/6 | 0/6 | 0/6 |

`jt9` reaches +2.0 s. Without the clip, `dt_window`'s
`q65_120d_default_window_reaches_reference_late_edge` fails.

What was not measured: robustness against birdies, impulsive noise or QRM,
which may be what upstream added the clip for (`s3lim` dates from the
2020 QRA64/QRA66 work, `dd471c6b5` at 10, later 20, with no stated reason).
The comparison at 20 Hz also found a gap unrelated to the clip. On
D/E-120 this crate trails `jt9` by 0.17–0.69 dB, clip or not; see issue
#551.

## A second sync on smoothed spectra: wide Doppler spread (#551, 2026-10-01)

On a `q65sim` corpus with 20 Hz Doppler spread, D/E-120 trailed `jt9 -3 -d 1` by
0.17–0.69 dB. It was the only condition where this crate was behind. The
cause was the coarse sync, not the decoder. Decoding at the true position with sync
bypassed beats `jt9` on every group. Restricting the scan to `jt9`'s
`nfqso ± ntol` changed no trial, so the candidate was found; its (Δt, Δf) was
what degraded.

`q65_symspec` (`q65.f90:292-295`) smooths every symbol spectrum `nsmo` times
(`smo121`; `nsmo = int(0.5·mode_q65²)`: B 2, C 8, D 32, E 128) before
`q65_ccf_22` syncs on it, and `q65::search::build_spectrogram` did not.
Syncing on the smoothed spectra alone closes the 20 Hz gap and costs narrow
signals 0.15–0.38 dB on AWGN D/E-60. The same smoothing is also why this crate
was ahead of `jt9` on AWGN: decoding on the smoothed `s1`, as
`q65_dec_q012` does, reproduces `jt9`'s AWGN and 5 Hz crossings within
0.3 dB.

So `q65::rx::scan_with` keeps the unsmoothed sync and adds a second one on the
smoothed spectra. It skips a candidate already tried, and one at a frequency
already decoded. This is a deliberate divergence: upstream uses the smoothed
sync only. Measured at 60 trials per cell against the single sync:

| corpus | groups | lost / gained | crossing move |
|---|---|---|---|
| 20 Hz, D/E-60 | 4 | 0 / 85 | −0.20 to −0.42 dB |
| 20 Hz, D/E-120 | 4 | 0 / 171 | −0.40 to −0.79 dB |
| 5 Hz, D/E-60/120 | 8 | 0 / 71 | −0.03 to −0.27 dB |
| AWGN, B/C/D/E-60, D/E-120 | 12 | 0 / 9 | 0.00 to −0.08 dB |
| release corpus, B–E | — | 0 / 3 | |

No trial was lost anywhere. At 20 Hz, D/E-120 now reads −25.73 / −26.54
(D plain / cq) and −26.12 / −26.93 (E), against `jt9`'s −25.63 / −26.51 and
−25.62 / −26.69. Every group measured is at or ahead of `jt9`. There were no
unexpected decodes on any of these corpora, nor on 400 noise-only frames
(D/E-60/120 at −50 dB).

Time: the second sync doubled decode time when it landed, 1.65–2.17× per file
on D-60 and E-120. A first timing reported 0–2 %. Both of its sides had run
one binary, built by two worktrees into a shared `CARGO_TARGET_DIR`, so it
compared the build with itself. What the dual sync costs now is in the next
section.

## Candidate admission as `q65_ccf_22` does it: 3.4–11× faster (#552, 2026-10-01)

Timed against `jt9` on the same sequence the scan was slow, and had been before
#551. The sequence is what one `jt9 -3 -d 1` run does: a no-AP decode, then CQ-AP
only if nothing decoded. Both sides were single-threaded over 120 files, `jt9`
from `timer.out`'s `dec_q65` (no process start, FFTW wisdom warm). Before #551
it was 1.5–2.3× `jt9`, after it 2.8–4.5×.

**Where the time went.** A profile put 68–84 % in BP (`QraCode::extrinsic`).
Counting per file showed why: every scan decoded `max_candidates` = 8
candidates, each with the full 7-step `b90` sweep, and a noise-only frame ran
112 BP decodes across its no-AP and CQ-AP scans. `jt9` decodes only candidates
whose `q65_ccf_22` sync SNR is at least 6, plus the best sync near `nfqso`.

**Why the relative test never gated.** The coarse search already had
`(score − ave)/rms ≥ 6`. It also had a fixed floor, `score ≥ 0.1`, OR'd in beside
it, on a score of `sync / (sync + noise floor)`. On noise that score is about 0.5,
so the floor admitted every bin. Dropping the floor alone was not enough either.
A steady carrier scores near 1 on that ratio. On `samples/Q65/300A_Optical_Scatter`
the top twelve bins were carriers at 885, 1740 and 2594 Hz. The signal, at
1002 Hz, was not among them, and nothing reached SNR 6. Upstream's curve subtracts
the bin's average over the whole spectrogram, `ccft − (22/jz)·s1avg(i)`, which
takes a carrier to about zero. With that curve the signal ranks second at 9.8.

**What changed.** `q65::search::coarse_search_drift_on_spec_for` ranks on
upstream's mean-subtracted curve, and admits SNR ≥ 6 plus the curve's highest
point. That highest point stands in for upstream's `nfqso ± ntol` pick: a plain
scan has no Rx frequency. It is a deliberate divergence, and it is needed.
Without it, E-120 at 20 Hz spread fell from 9/10 to 0/10 at −26 dB.

| files (ms per file) | `jt9` | before #551 | #551 | now | now / `jt9` |
|---|---|---|---|---|---|
| D-60 AWGN −24 dB | 178 | 259 | 498 | 47 | 0.26 |
| D-60 AWGN −27 dB | 207 | 453 | 863 | 139 | 0.67 |
| D-60 noise only | 200 | 457 | 905 | 165 | 0.83 |
| D-60 20 Hz −23 dB | 147 | 274 | 490 | 53 | 0.36 |
| E-120 AWGN −26 dB | 187 | 286 | 601 | 142 | 0.76 |
| E-120 AWGN −30 dB | 264 | 505 | 1083 | 311 | 1.18 |
| E-120 noise only | 265 | 504 | 1088 | 318 | 1.20 |
| E-120 20 Hz −26 dB | 208 | 420 | 680 | 167 | 0.80 |

Decode counts on the crossing files are unchanged from #551 (D-60 20/20 and
10/10, E-120 20/20 and 9/10; `jt9` 12, 9, 19, 8). Across the 60-trial corpora
(AWGN, 5 Hz, 20 Hz, B/C) and the release corpus, 15 840 trials, every group's
crossing is within 0.05 dB of #551. 21 trials were lost and 8 gained, which is
detectable (p = 0.02) but spread across the fading cells. There were no
unexpected decodes, including on 400 noise-only frames. Tier A+B passes, and
with it the real recordings in `q65_wsjtx_samples` and `iq_receiver_modes`.
`SearchParams::score_threshold` is no longer read by the Q65 search.

E-120 below the crossing is the one case still slower than `jt9`, at about
1.2×. It is not profiled yet. The E sub-mode's 128 smoothing passes for the
second sync are the obvious suspect.

## The receiver as `q65_dec0` (#796, 2026-12-11)

The scan, the averaging and their options follow `q65_decode.f90` / `q65.f90` of v3.3.0-beta13. The sections above
that describe the crate's two-stage sync (#551), the highest-point admission (#552) and the averaged-energy ladder
describe what are now the options `unsmoothed_sync`, `admit_sync_peak`, `averaged_ap_list` and `averaging_ladder`
(default off). Where each lead over `jt9` came from, measured one stage at a time: D/E the unsmoothed first sync; B60
decoding on unsmoothed spectra (gone: it is not an option); averaging the AP list on averaged narrow energies (0 of
3 000 noise-only groups decoded). q3 alone and q3 on averaged spectra already equalled `jt9`.

**Against `jt9` v3.3.0-beta13, file for file** (`scripts/upstream-baseline.py compare q65/t1`, `q65/t2`; `jt9 -3 -d 1
-f 1500 -F 20`, the crate given `.rx_freq(1500).ftol(20)`, which the task says: the Rx frequency known): 1 320 AWGN
files and 640 Doppler-spread files, **no file `jt9` decodes is missed**; 4 files only the crate decodes (E60); 0
unexpected decodes either side. The first sweep of this port was 1.0-1.6 dB behind on C/D/E and 0.4 dB on A15 (6
files of `a15/cq`): the start sample was `(j0 + lag) * istep` with `j0` truncated, up to a third of a column before
`q65_dec0`'s `(xdt + 0.5) * fs`; with the latter the `(0,0)` cell of `q65_loops` finds them. Without an Rx frequency
the crate is behind `jt9 -f 1500` (the signal at `nfqso`) by 1-1.8 dB on C/D/E, and equal to `jt9 -f 2400` (the signal
away from `nfqso`, the same condition: upstream decodes only the `nfqso` signal with `q65_dec_q012` and a sync window of
its own, every other candidate with SNR >= 6 and `q65_loops`) within 0.2 dB. Measured, not adopted: `q012` on every
candidate plus the sync peak admitted below SNR 6 equals `jt9 -f 1500` with no Rx frequency (no group behind, 0
unexpected decodes, same sweep time); that gives every signal `nfqso`'s treatment, which upstream does not, so it is
not the default.
The E60 lead measured with the old rc1 CSV was that CSV's age, not a lead.

**The options on** (`MFSK_Q65_SWEEP_OPTIONS=unsmoothed,admit`, same files, 0 unexpected decodes): D60 plain -26.44 ->
-27.25, cq -27.12 -> -28.44; E60 plain -25.12 -> -27.25, cq -25.56 -> -28.30; D120 cq -29.75 -> -32.17; E120 cq
-28.83 -> -32.38; B60 cq -27.44 -> -27.81. Against the baseline of 2026-11-14: D60 -2.0, D120 -4.0, E60 -0.8, E120
-1.9 dB better (the beta13 port); B60 +1.5 dB worse (no option restores it).

**Real recordings**: 60A EME 6 m, `jt9 -3 -p 60 -b A` at `-d 1` 3 stations, `-d 2` and `-d 3` 4; the literal scan at
`GridDepth::Normal` with the EME delay 4 of 4 (the earlier test's +-30 s window added noise lags and lost `N0TB`).
60B 1296 troposcatter, averaged: `q65_dec_q012` on `s1a` at the Rx frequency decodes `VK7MO VK7PD QE38`; without an Rx
frequency, only with `averaging_ladder`.

**Time** (`q65/t1`, one file at a time, single thread): the crate 0.32-0.39 of `jt9`'s (47 / 41 ms against 148 / 106 ms
a file); `q65/t2` 0.40-0.41. DT: the lag grid is `nsps / 8`, so a noise-free frame between two columns is reported up
to a column off (Q65-60: +0.075 s), as `jt9`'s `xdt` is.

## Q65 by use case, against `jt9` b13 under the same conditions (#796, 2026-12-11)

Twice in #796 a comparison went wrong from the environment, not the decoder: the crate swept without an Rx frequency against `jt9 -f 1500`
(a false 1-1.8 dB deficit and a proposed divergence), and the stored `jt9` CSV was rc1 (a false E60 lead). The first corpora also
repeated one signal (`CQ JL1NIE PM95`, on the Rx frequency to the hertz, DT 0) 15 times per SNR. Now one task per use
(`scripts/upstream_tasks.json`, corpora `q65_u1_sweep`..`q65_u6_sweep`, 4.2 GB, `scripts/gen_q65_usecase_wavs.py`), **every file its own
pattern**: message (CQ with / without DX, a QSO between others, the QSO's own grid / report / R-report / RRR / RR73 / 73, callsigns drawn
from a pool), frequency (80 % `near` = within +-16 Hz of the Rx frequency, 20 % `far` elsewhere in the band, top tone under 2.9 kHz), DT,
Doppler spread, drift, its own noise (numpy, seeded by the file name; checked against `q65sim`'s own noise, residual std 100.07 for 100).
`truth.tsv` records each file; both sides get the same Rx frequency (1500 Hz, F Tol 20), depth, AP and EME search:

| task | use | `jt9` b13 | files | result |
|---|---|---|---|---|
| `q65/u1` | Rx known, CQ / others' messages, AWGN, 10 sub-modes | `-d 1 -f 1500 -F 20` | 816 | equal in every group, 0 unexpected |
| `q65/u2` | EME: a QSO message to the Rx station, DT 1.5-3.2 s (0-0.8 s at 120 s), spread 0.1-1.2x the tone spacing | `-d 3 -c -x -g` of the file, EME search on | 540 | equal in every group against b14, 268 files decoded on each side, 0 unexpected (grid +12..-4 dB, 2026-12-24) |
| `q65/u3` | ionoscatter / rainscatter: A30, C60, D60, spread 0.2-1.2x | `-d 2` | 504 | equal in every group against b14, 0 unexpected (2026-12-24, after #817: before it A30 near was 10 files `jt9`-only against 1). The 2026-12-11 "equal" was vacuous: see below |
| `q65/u4` | averaging: 162 five-period sequences, own calls / frequency / DT / spread each, 2-12 dB under the single-period threshold | `-d 17`, one process per sequence | 810 | equal file for file at every period against b14, 231 rows on each side, 0 unexpected (grid +4..-6 dB, 2026-12-24) |
| `q65/u5` | a crowded band, no Rx frequency: the weakest of 2-5 stations is the target | `-d 1 -f 3500` | 252 | equal, 0 unexpected |
| `q65/u6` | drift -8..+8 Hz/min, near the Rx frequency | `-d 1 -f 1500 -F 20`, `MFSK_ORACLE_MAX_DRIFT=50` | 294 | crate ahead in A60 at 4 Hz/min or more (9 files crate-only against 0-1, p 0.008-0.02, +1.7..2.0 dB); explained below: `jt9` b13's Max Drift does nothing; other groups equal, 0 unexpected |

The crate runs the four options of #796 off (`unsmoothed_sync`, `admit_sync_peak`, `averaged_ap_list`, `averaging_ladder`).

**A30 was behind by the half-bin cells (#817, fixed 2026-12-24).** A traced `jt9` b14 decodes all 10 of the files it alone read in
`q65_loops` at the Rx frequency's sync point (the crate's `f0` and DT equal `jt9`'s on each), every one at `ndf = +-1`. `twkfreq` mixes
`f0 + 0.5*baud*ndf` exactly; the crate rounded it to the nearest bin, so its odd `ndf` cells repeated on-bin ones. With the mix, A30 near
`plain` is 0 `jt9`-only against 1 crate-only. Only the Normal and Deep grids have such cells (Fast is `ndf = 0`): u1, u5 and u6 are
unchanged, u2 and u4 stay equal. The Deep sweep (u2) takes about 4 % longer (23.6 to 24.6 s).

**u3's first grid measured nothing (found 2026-12-24).** Its cells stopped at +4 dB over the AWGN threshold, and with Doppler spread
neither side decoded any of the 576 rows (b13 and b14 alike), which the table above recorded as "equal". The grid is now +4..+12 dB
with 24 files per cell. u2 (22 of 1080 rows decoded by `jt9`) and u4 (9 of 810) sat near the floor too; their grids are raised the same way
(u2 +4..-12 to +12..-4 dB, u4 -2..-12 to +4..-6 dB of the AWGN threshold), and both stay equal, before and after #817.

**u2 runs through `Decoder<Q65*>` (2026-12-24).** On the raised grid `jt9` alone read 4 `far` D / E files, all `q2`, its AP pass
"MyCall ? ?", which a `DecodeRequest` with the CQ hint does not run. The decoder now builds `q65_ap.f90`'s passes from the station and
QSO (#704), and u2 decodes through it: 268 files each side, the same ones.
Cost of the passes, D60, 80 files each, one decode at a time: 20 -> 24 ms a file on the band with no Rx frequency (u5), 127 -> 333 ms
at an Rx frequency on weak spread signals (u3); AP off against `Full`.

**Against `jt9` v3.3.0-beta14 (2026-12-24, u1-u5).** `jt9`'s u1-u5 rows on the 2026-12-11 corpora are identical to b13's, and the
crate's are identical before and after the beta14 port (#816): the wider D / E blind pass changes no row here. u6 stays on b13.

**u6: `jt9` b13's Max Drift has no effect (2026-12-11).** `jt9` gives byte-identical decodes with `MFSK_ORACLE_MAX_DRIFT` 0 and 50 on all 46
A60 `hi` files, and its results equal the crate's with `max_drift(0)` file for file (A60 `hi`, `plain`: 0 0 1 5 7 4 4 of 8 6 8 7 8 4 5 from -29 to
-17 dB), while the crate with `max_drift(10)` or `(50)` gets 0 0 5 7 8 4 5 (+2 dB). Cause, read in the b13 source: `q65_decode.f90:377`
(`max_drift=max_drift0`) sets a variable local to `decode` (`q65_decode` imports nothing of that name from `q65`), while `q65_ccf_22`'s
`do idrift=-max_drift,max_drift` (`q65.f90:910`), its window narrowing (`:877`) and the w3sz stage 5 (`:539`) read `state%max_drift`
(`q65.f90:243`), which nothing ever assigns, so it stays 0. Only the call of stage 5 (`q65_decode.f90:551`, `max_drift.eq.50`) sees the
value, and inside it the body is skipped. The crate's `max_drift` does what those lines intend (`q65_ccf_22`'s search and `twkfreq`), so it
leads `jt9` wherever there is drift. Decision (the user's, 2026-12-11, Issue #797): keep it, a deliberate divergence from b13's actual behaviour; default off. The `q65_max_drift.rs` gate (a synthetic drifting frame) is unaffected.

**What the corpora found about `jt9` b13 itself** (not the crate; recorded so that nobody compares through it again):
- `jt9`'s command line sets `emedelay = 2.5` for a 60 s Q65 and 0 otherwise (`jt9_params_init.f90`, `apply_per_mode_policy`), so a 60 s
  comparison needs the crate's `eme_delay(true)` (the window is -1..+5.5 s, not -1..+1 s); a 120 s EME signal needs the oracle build.
- A 120 s slot's data is cut short: E120 at -30 dB with the EME search on decodes 23/24 at DT 0, 21/24 at DT 1.0, 3/24 at DT 1.5, none at
  2.0 (24 files each, measured on the earlier corpus). The crate reads the whole slot, so the 120 s cells of u2 use DT 0-0.8 s.
- A Q65 whose top tone is above about 3.1 kHz is decoded only at the Rx frequency (`-L` / `-H` do not change it). Not traced to a line of
  `q65.f90`; the corpora keep every top tone under 2.9 kHz.
- `jt9` prints an averaged decode as `q3<n>` and 30 s times as `hhmmss`; `upstream-baseline.py` read neither at first, which showed as a
  2-4 dB crate lead and 43-51 `jt9` "unexpected" decodes that were its own correct decodes.

The old `q65_sweep` / `q65_fading_sweep` corpora, `q65_sim_sweep.rs`, and the tasks `q65/t1`..`t3` are gone (2026-12-11, the user's call):
`sweep-baseline.json` has no Q65 entry until the next full tier-C run writes the u1..u6 ones.

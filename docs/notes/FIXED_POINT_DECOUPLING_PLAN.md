# Plan: the host's faithful FT8 next to the embedded flows, unchanged (2026-11-30)

Mode: design

**Goal.** One build can hold the cells flow (the main flow of P0, the window-path option of P1 / P2: `PROFILES.md`) **and** the
host's faithful `Decoder<Ft8>` exactly as the host runs it. That is the precondition of the middle class (a Pi 3 class Linux host:
the cells flow in the window path, the faithful decode of the candidates it fails in the late path, `PI3_JT9_GAP.md` sections
15-16). Embedded flows may keep implementation-dependent divergences; the host code goes in **without changing its structure or
its results**.

**Evidence that it is needed** (`FIXED_POINT_CFG_INVENTORY.md`): with `fixed-point` the faithful pipeline finds 393 of `jt9`'s 402 on
the 22 recordings with 7 unattested extras, against 402 and 0 in the f32 build. The causes are class D of the inventory: the BP
becomes min-sum, the xsnr2 SNR and gate are compiled out, `NSTEP` halves. The cells flow runs the same staircase, so its measured
results (board, floors) are min-sum ones; with `fft-rustfft` it also runs the blind-CQ AP rung the board does not.

## 1. What is guaranteed (replaces `PROFILES.md` section 4's "a profile changes how long they take, not what they decode")

A profile does change what is decoded: deadlines are wall clock (`PeriodBudget::within`, `decoder/budget.rs`), the board's input is
decimated during capture and decided on partial cells (row pair 87), `exp` / `ln` / `tanh` / `atan2` come from each platform's libm
(newlib on ESP-IDF `std`, glibc, the `libm` crate without `std`), the f32 FFTs differ in operation order, and two cores or rayon
change the order of work. So three levels:

| level | guaranteed | judged by |
|---|---|---|
| **bit-exact** | (a) the same build on the same architecture: the same rows run to run and for any thread count; (b) on one host, the faithful pipeline's rows are the same with or without the embedded flows compiled in; (c) on one host, the cells flow's rows are the same with `fft-extern` (the host shim) and `fft-rustfft`; (d) an embedded flow's rows are the same before and after this plan | tier A |
| **equivalent** | across architectures and input chains, a flow with given options, run without a deadline: recall floor and phantom ceiling | tier B (`assert_golden`) |
| **time-dependent** | what a deadline cuts: tested in virtual time (`CLAUDE.md` section 4); what a real Pi decodes is the user's measurement | virtual-time tests; users |

(c) is weak evidence for the board: the host shim is not esp-dsp. The board's equality to the host's `i16` FFT stays unmeasured
(`band_bb.rs:105`) and needs one run on a CoreS3.

## 2. The steps (one commit or PR each, in order; each revertible on its own)

**S0. Tests first** (they define "unchanged"; each is seen to fail where stated before S1 starts).
- **T1 faithful**: `ft8_real_recordings_vs_jt9.rs` loses its `not(feature = "nstep-half")` and runs in `full` and in
  `full,fixed-point`; plus a rows digest (message, frequency, DT, SNR bits) of `Decoder<Ft8>` on the 22 recordings, committed from the
  f32 build on x86-64 Linux, checked on that target only. **Fails if** the faithful pipeline in a build with the embedded flows is not
  the host's: today it fails in `full,fixed-point` (393 / 402, seen 2026-11-30).
- **T2 cells backends**: `p0_window`, `p0_late` and FT4 `p0()` on the vendored recordings, rows digest, in the host's `fft-extern` build
  (`embedded-host`) and its `fft-rustfft` build, the same resampled input. **Fails if** a backend feature changes the cells flow's
  behaviour: expected to fail today (the AP rung under `fft-rustfft`); to be seen failing before S4.
- **T3 embedded snapshot**: rows digests, taken **before** any change, of the cells flows (the three presets) and the old S3 flow
  (`process_candidates_into` / `refine_candidates_into` as `embedded-host` drives them) in the host fixed-point build. **Fails if** S1-S5
  change an embedded flow's decodes; seen to fail once by flipping the BP kind of the old flow to sum-product in a scratch build.

**S1. The BP kind as a value.** `PassCtx` carries the kind (`BpKind` already exists, `engine/protocol.rs:412`, and
`bp_decode_generic_kind_with_scratch` takes it at run time); `bp_step_select` drops its cfg pair (`process_candidates.rs:1274, 1306`).
`Decoder<Ft8>` (`ft8::decode`) sets sum-product, the cells flow min-sum (`NMS_ALPHA`); every other caller (the public
`decode_block` family, `decode_block_low_mem`, the old S3 flow's entries) keeps what its build chose (`StaircaseBp::BUILD_DEFAULT`):
a first version that set sum-product in the `decode_block` family moved the boards' `decode_block` from 131 to 129 of `jt9`'s 402
(`embedded_profile.rs`), and T3 now covers that entry and `decode_block_low_mem`. Sum-product needs `f32` LLRs: with
`LlrT = Q11i16` (`fixed-point-llr`, Core2) asking for it is a compile-time error, not a fallback. Judged by T3 (unchanged). **Measured
2026-11-30:** T1 does not move (403 rows in `full,fixed-point` before and after; sum-product and min-sum give the same rows in both
builds on the 22 recordings): S1 makes the faithful BP WSJT-X's by construction, the corpus does not tell them apart. Cost: one match per BP call (0.41 ms a pass on the S3): predicted not measurable; the CoreS3 `.stack_sizes` of the
staircase and the window time are checked on the board (the frame is tight: 11 kB).

**S2. The cells flow's step is its own.** *Revised 2026-11-30 before implementing:* `Spectrogram` does not carry its step; its
readers (`coarse_sync`, `NSSY`) take the build's `NSTEP`, so a per-flow step for the faithful pipeline and the old S3 flow in one
binary would thread a new field through a public struct. That pair in one binary is not a target (section 4, as for class C), so
their step stays the build's and is re-keyed with class C in S5 (`nstep-half` -> `old-s3-flow`). What a build without `nstep-half`
(the Linux middle class) does need is the **cells flow** at its measured step: `Ft8Rate::cells_nstep()` (NSPS/2, no cfg) now feeds
its framer (`spectrogram_cells*` take the step), producer, search, SIC and SNR; the u16 path passes `nstep()`. Same value in every
build that has the cells flow today, so judged by T3 (1 293 rows unchanged), T2 (still 611 against 635: the AP rung, S4) and the
cells flow's tests. `ft8::params::NSTEP` / `NHSYM` are untouched.

**S3. xsnr2 belongs to the faithful callers.** `sbase` / `compute_xsig_wsjtx` / `apply_wsjtx_xsnr2` lose `not(fixed-point)`
(`decode.rs` 10 sites, `process_candidates.rs:392-538, 716-838`) and run where the faithful pipeline calls them; the old flow's entries
do not call them. Their `fft-rustfft` gate stays (they use its FFT cache; the faithful pipeline under `fft-extern` is out of scope,
section 4). Judged by T1, T3. **T1 need not pass after S3:** class C also reaches the faithful pipeline under
`fixed-point` (its spectrogram is `u16`, its coarse sums the sliding ones), and that is re-keyed only in S5; T1's 402 / 402 is the
end of S5.
**Done 2026-11-30.** `sbase` / `compute_xsig_wsjtx` / `apply_wsjtx_xsnr2` run in every build with `fft-rustfft` (so with `std`), `fixed-point` included: `decode.rs`'s 10 sites (`ft8::decode`, the faithful pipeline) and `decode_block_multipass`'s three call sites in `process_candidates.rs` (the host's `decode_block*` entries) lose `not(fixed-point)`, and the three definitions and the re-export need `fft-rustfft` only. **The boards are not touched, and could not be**: they build `fft-extern` without `fft-rustfft` and compile the other body of `decode_block_multipass`, which has no xsnr2 in any build. (A first version of this step left the three call sites of `decode_block_multipass` gated, for the wrong reason (the boards); the review caught it: it left the host's `decode_block*` on the adjacent-tone SNR beside `Decoder<Ft8>`'s xsnr2.) **Measured** (`ft8_real_recordings_vs_jt9` in `full,fixed-point,internal-testing`, 24 tests): failures 21 -> 12, none newly failing. **What fixed what**, from a per-recording count on all 22 recordings (a reviewer's scratch test): the SNR rows more than 4 dB off `jt9`'s went from 229 to 0, and eight of the nine recordings that now pass (`191111_110145 / 110215 / 110615 / 110630`, `websdr_test7 / 8 / 9 / 12`) failed on the SNR tolerance alone; **the gate removed one phantom** (`websdr_test11`'s `LZ3CQ K8JDC R-08`: unattested extras 7 -> 6) and no real decode; recall is unchanged (393 of 402, the same missing messages: class C, S5). So the xsnr2 *SNR value* is what S3 gives back, and the plan's hypothesis that the missing gate lets the seven unattested extras through holds for one of them. The host's `full` build is unchanged (24 of 24, `decode_snapshot` 15 of 15); the `fixed-point` FT8 floors of `pre-push-check.sh`, `--lib` under `fixed-point`, the no-`fft-rustfft` driver and the T3 snapshot pass (T3 and the boards cannot see this change either way: neither enables `fft-rustfft`).

**S4. The cells flow's AP rung is an option.** The faithful ladder's AP step (`process_candidates.rs` "Step 4": the blind CQ
pass, `fft-rustfft` builds only) runs for a cells candidate only if `CellsOptions::ladder_ap` / `CellsWorker::with_ladder_ap`
say so: off in every preset and by default, the board's behaviour. It has its own `PassCtx::ladder_ap` flag because `PassCtx::ap`
also gates the cells flow's QSO-context rung (`ApContext`), which the board runs. **Done 2026-11-30:** T2 passes (611 rows bit for
bit) and joins `scripts/pre-push-check.sh`; T3 unchanged. **A floor moved:** `cells_flow_accuracy.rs`'s 2-pass SIC from 300 to 297
(and the plain flow's 260, unchanged, sits at it): 300 had been measured on the host with the rung, which matched five more weak
`CQ` calls (`iaptype` 1), all `jt9`'s, with the same 4 extras; owner's decision (a): floors measure the board's flow. Reviewer:
with S6, which moves the other gates. The rung as a P1 / P2 option needs its own precision guard first (blind CQ is
phantom-prone in general; none seen here).

**S5. The features.** `cells-flow` (the FT8 and FT4 cells flows, the `i16` FFT planner, the cells' own auto-gain moved out of the
`spectrogram_gain` / `Gain` pair it shares a name with today): adds code only. `old-s3-flow` (the old flow's entries and the
representation only it reads: `SpecCell = u16`, the `i16` spectrogram, the sliding sums, `CellScale`): the class C cfgs are re-keyed
to it, not made generic (`old-s3-flow` and the faithful pipeline in one binary is not a target). `fixed-point = ["cells-flow",
"old-s3-flow"]` so the embedded `Cargo.toml`s build unchanged; `nstep-half` stays as a no-op documented as deprecated.
`fixed-point-llr` stays, embedded only. `CLAUDE.md` section 3's trap line and `DEV_CHECKS.md` change with it.
**Fails if** a feature is not additive: the pre-push matrix gains `alloc,ft8,ft4,fft-extern,cells-flow` and `full,cells-flow`, and a
compile-time assertion (`const _: () = assert!(...)`) that `SpecCell` is `f32` without `old-s3-flow`; seen to fail once with
`old-s3-flow` on.

**S5 done 2026-11-30 (two steps).** *S5a*: `cells-flow` and `old-s3-flow` exist; `fixed-point = [cells-flow, old-s3-flow]`, so every board's `Cargo.toml` is unchanged and a `fixed-point` build decodes bit for bit as before (the FT8 floors, `--lib`, the T3 snapshot, the no-`fft-rustfft` driver, the host's `full`: all unchanged). The 109 sites that tested `fixed-point` are keyed by hand: `old-s3-flow` for the old flow's entries and its representation, `cells-flow` for what only the cells flows use, `any(cells-flow, old-s3-flow)` for what both read. `nstep-half` is left as it is (`old-s3-flow` implies it): the plan's "no-op" is not needed, a build without `old-s3-flow` has the host's step. *S5b*: `cells-flow` alone builds. The one coupling was the cells flows' own gain (`CellGain`, `cell_spectrogram_gain`, `cell_gain_for_peak`, `hann_q15`): it shared its names with the f32 build's `Gain = ()`; it is now defined for either flow and the old flow's `Gain` / `spectrogram_gain` / `gain_for_peak` are aliases of it (one implementation). `old-s3-flow` implies `cells-flow` (its 8 kHz gated search is `coarse_lib`). **Measured**: `ft8_real_recordings_vs_jt9` in `full,cells-flow,internal-testing`: **24 of 24** (it is 12 of 24 under `fixed-point`, whose `old-s3-flow` keeps the u16 spectrogram): the faithful pipeline beside the cells flows is the host's. The cells flows' tests (10 files, re-gated from `fixed-point` to `cells-flow`) pass there with the same counts as under `fixed-point` (`cells_ap` 6, `cells_backend_parity` 2, `cells_worker_reuse` 16, `ft4_cells` 10, ...). Guards: a compile-time assertion that `SpecCell` is `f32` without `old-s3-flow` (seen to fail with the cfg flipped: `expected f32, found u16`), the pre-push matrix and CI build `alloc ft8 ft4 fft-extern cells-flow` and `full cells-flow`, and pre-push and CI run T1 whole and the cells tests under `full,cells-flow`. **Not done**: a board flashed (see the status table); `CLAUDE.md`'s trap line and `DEV_CHECKS.md` are updated, the plan's S6 (T1 replaces the fixed-point floors) and S7 (docs and re-measurement) are next.

**S5 revised 2026-12-01 (a reviewer's finding, and the owner's decisions).** (1) **`cells-flow` was not additive**: S5a keyed two 8 kHz choices (`symbol_hann_2t`, the `ft8_lib` branch of
`coarse_sync_gated`) to `any(cells-flow, old-s3-flow)`, on the reading that both flows share them; the cells flow reads its symbols from the half-dB cells, never calls the Goertzel, and has its own
search entries (`coarse_sync_gated_cells`, `search_cells`), so both belong to `old-s3-flow`. With them re-keyed, the whole suite in `full,cells-flow` passes every test `full` passes (1 530 results in `full`, 1 615 in `full,cells-flow`;
`ft8_rate_8k` had failed one of 8; the intermediate whole-suite run had failed `coarse_lib::the_cells_search_returns_the_gated_candidates`, an old-flow property, now gated). The guard that let it through was a *selected list* of tests run under `cells-flow` (T1 and the cells files): it is the whole suite now (pre-push, and its
own CI job), and the tests keyed on `fixed-point` for the old flow's expectations (17 files) are keyed on `old-s3-flow`. (2) **`fixed-point = ["cells-flow"]`** and **`old-s3-flow` is deprecated** (owner, 2026-12-01: so that
`mfsk-serve` can ask for `fixed-point` and get the cells flows without the old flow's number type; the old flow goes with `PROFILES.md` section 9, D6 / D7): the four board crates and
`embedded-shared` name `old-s3-flow` beside `fixed-point` (the decodes are bit for bit as before), `embedded-host`'s `fixed-point` keeps meaning the boards' build. The two Goertzel `_at` entries
and the 8 kHz low-memory entries stay public in both: the f32 8 kHz low-memory decode is a path for an FPU core (P1 / P2) and has tests in `full`; what `old-s3-flow` changes is what they compute.
(3) `Tol::PLATFORM` in T2's `compare` is recorded (`cells_backend_parity.rs`, CHANGELOG): CI's runner differs from the machine that wrote the rows by 1 ulp of an SNR.

**S6. The gates.** The pre-push "FT8 recall floors under fixed-point" (#359) measure the faithful pipeline in the fixed-point build;
after S3 that build *is* the host's, so T1 replaces the faithful part and the cells floors stay. **Caveat (2026-11-30)**: after S3 that build is *not yet* the host's (T1 still fails 12 of 24: the step and class C, S5), so S6's premise holds only after S5. Moving a gate: `reviewer`.

**S7. Docs and re-measurement.** `PROFILES.md` section 4 rewritten to section 1 above; `PI3_JT9_GAP.md` sections 1 and 15-16 marked
as measured with the fixed-point faithful pipeline, and the hybrid's table re-run on the host with the host's one (decodes and ms);
`CHANGELOG`.

## 3. Consumers (the oracle of a design change)

| consumer | acceptance |
|---|---|
| `m5stack-cores3-app`, `m5stack-s3-app`, `m5stack-core2-app`, `embedded-shared` | build unchanged (`fixed-point` alias); T3; the CoreS3 flashed and its window time, `.stack_sizes` and flash size compared (on the machine the board is attached to: not this container) |
| `hosttest/embedded-host` | its tests and floors unchanged |
| skimmer, `mfsk-serve`, `mfsk-ffi`, Kotlin / Swift | no `fixed-point`: nothing changes; CI as usual |
| crates.io users of `nstep-half` / `fixed-point` on a host | results change (toward the host's): **a minor release** (`CLAUDE.md` section 6: structural), `CHANGELOG` says so |

## 4. Not in this plan

The hybrid composition and a bench users run on a Pi (next plan, on top of this; **under review 2026-11-30**: `P1_P2_DECODER_DESIGN.md` finds that on the host the hybrid reaches more recall than the cells flow plus a non-incremental subtraction at less cost, that the subtraction explains a third to a half of its gain, and that the case against the hybrid is the build structure this plan removes, so S1-S5 stay useful on that reading; not decided); the faithful pipeline under `fft-extern` (its own
`fft-rustfft` behaviour gates, inventory section 5); deleting the old S3 flow (`PROFILES.md` section 9, D6, D7); making class C generic;
any Pi timing.

## 5. Review and risks

`reviewer` is required (design, a gate moved in S6, the embedded runtime path in S1-S2). Risks: S1's match changing the inlining and
the stack of the CoreS3's staircase (measure on the board); a T1 digest that differs between x86-64 hosts (pin the target, compare
the bits of what `jt9`'s comparison already reads); S5 leaving an item under the wrong feature (the matrix builds catch the
compile half, T1-T3 the results half).

## 6. Status (2026-11-30, handing over to the machine the CoreS3 is attached to)

Branch `claude/happy-fermat-v2tzsm`, on `main` at 8594e1e. Done and pushed: the inventory (8df9a49), this plan (af2d4ac), S0
(f8bfbd4 T3, f28dc18 T1, 54086b9 T2), S1 (e45a331), S2 (8b05aa3), S4 (the commit after 6beba20).

| test | now | becomes green at |
|---|---|---|
| T3 `hosttest/embedded-host/tests/embedded_rows_snapshot.rs` (1 293 FT8 rows), `ft4_cells_decode_as_recorded` (60: 59 at `nsync > 11`, one row added at P0's gate 10, `1ac11e7`) | green | (must stay green) |
| T1 `ft8_real_recordings_vs_jt9.rs` in `full` | green (24) | |
| T1 in `full,fixed-point` | 12 fail (21 before S3; 403 rows before S3, not re-counted) | S5, in a `full,cells-flow` build (`full,fixed-point` = the alias with `old-s3-flow` stays non-host by design) |
| T2 `cells_backend_parity.rs` (`full,fixed-point`) | green since S4 (611 rows), in pre-push | |

**On the board, before S3** (S1 put a `match` and the sum-product arm into the CoreS3's staircase; S2 changes no value there).
Build `embedded-poc/m5stack-cores3-app` twice, at 8594e1e and at the branch head, `--features ft8-cells-flow` with
`MFSK_CORES3_FORCE_MODE=decode` and the `wav_sim` `qso3_busy` feed as in `PI3_JT9_GAP.md` section 19, and compare:
1. the decodes a slot (window path and late path): **must be equal** (the library's rows are bit-equal on the host, T3);
2. the window path's time after the slot's end (439-446 ms with the real sink, 378-380 with `wav_sim`; FT8 design note 36e, 36j);
3. `.stack_sizes` of the staircase (`process_one_candidate_inner`'s frame, 11 kB noted) and the image's flash size;
4. optional, open since `band_bb.rs:105`: the esp-dsp 16-bit FFT against the host's `Plan3840Sc16` bit for bit (no bench for it yet).
Prediction: 1 equal, 2 within noise (one `match` per BP call, 0.41 ms a pass), 3 the flash grows by the sum-product kernel, the
frame unchanged. A miss of 25 % on 2 or a larger frame stops the plan (`AGENT_WORKFLOW.md` stop rule).

**Next:** S3, S5, S6 (reviewer: S4's floor move goes with it), S7. S4 changed nothing on the board (the step is not in an
`fft-extern` build), so the board check above still isolates S1. `scripts/agent-log.sh` is not run yet: the
task is not finished.

**The board check before S3, done (2026-11-30, the CoreS3 on this machine; predictions written before the runs).** `m5stack-cores3-app`
at `8594e1e` and at `ca45b4b` (the branch merged into `main`), each `--features ft8-cells-flow` with `MFSK_CORES3_FORCE_MODE=decode`
(the baked `qso3_busy` through `wav_sim`), 200 s, 9 slots each, the same board; the base built in a worktree (`bootstrap-sdkconfig.sh`
rewrites `sdkconfig.gen.defaults` for its path, and `cfg.toml` is copied: it is not in git).

| | predicted | `8594e1e` | `ca45b4b` |
|---|---|---|---|
| window path decodes a slot | equal | 11 (9 of 9 slots) | 11 (9 of 9) |
| window + late path | equal | 13, 2 new (9 of 9) | 13, 2 new (9 of 9) |
| window path, ms after the slot's end (`wav_sim`) | within noise | mean 272.4 (270-277) | mean 273.1 (270-279) |
| late path's SIC | | mean 3 765 ms | mean 3 768 ms |
| `process_one_candidate_inner`'s frame (`entry a1`) | unchanged | 0x2630 (9 776 B) | 0x2630 |
| `bp_decode_generic_kind_with_scratch` / `_nms_` frames | | 160 / 112 B | 160 / 112 B |
| image (`App/part. size`) | grows by the sum-product kernel | 2 825 088 B | **2 818 256 B (6.8 kB smaller)**: not predicted, not explained |

No panic in either run; the stop rule (25 % on the time, a larger frame) is not met. **Not done:** the esp-dsp 16-bit FFT against
`Plan3840Sc16` bit for bit (no bench); the real sink's time (the numbers above are `wav_sim`'s, which section 6 above gives as 378-380
ms for the base on an earlier day: different run, not compared in absolute terms); the frame is 9 776 B here, the "11 kB" noted
above is not reproduced (another function, or an older figure: not traced). One board, 9 slots a side.

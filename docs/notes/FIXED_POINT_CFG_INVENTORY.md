# `fixed-point` / `nstep-half` / `fixed-point-llr`: what each cfg switches (inventory, 2026-11-30)

**What this is.** A read-only inventory, step 1 of the plan to let the host's faithful FT8 pipeline (`Decoder<Ft8>`) be built
**unchanged** next to the embedded flows (the cells flow, the old S3 flow) in one binary: the middle class of `PROFILES.md`
(P1 / P2, a Raspberry Pi 3 class Linux host running the cells flow's window path and the faithful decode in the late path,
`PI3_JT9_GAP.md` sections 15-16). Today `fixed-point` is a crate-wide cfg, so turning it on for the cells flow also rewrites
code the faithful pipeline runs. This note says where. Line numbers are of `main` at 8594e1e. No code was changed.

## 1. The measurement that motivates it

`Decoder<Ft8>`, `Depth::Deep`, `ApMode::Full`, band 200-3000 Hz, on the 22 recordings of `ft8_real_recordings_vs_jt9.rs`
(`jt9`'s 402), host, the same source, only the feature set differs (a throw-away copy of that test with its `cfg` widened and the
assertion replaced by a count; not committed):

| build | of `jt9`'s 402 | extras | not attested (`ATTESTED`) |
|---|---|---|---|
| `full,internal-testing` | **402** | 6 | **0** |
| `full,fixed-point,internal-testing` | **393** | 10 | **7** |

The tree already knows: `ft8_real_recordings_vs_jt9.rs:41` is `#![cfg(all(feature = "fft-rustfft", not(feature = "nstep-half")))]`,
and `scripts/pre-push-check.sh` keeps separate "FT8 recall floors under fixed-point" (#359) for the faithful pipeline in that build.
**Consequence:** the faithful halves of `PI3_JT9_GAP.md` sections 1 and 15-16 (`scripts/pi3-sweep.sh` builds `full,fixed-point`)
were this 393-of-402 variant, not the host's pipeline. Which of the class-D switches below accounts for how much of the 9 and the
7 is **not measured**.

## 2. Classes

| class | meaning | what the plan does with it |
|---|---|---|
| **A** old S3 flow | an entry or helper of the 12 kHz `sync8` / Goertzel flow of the boards (`PROFILES.md` section 9) | stays embedded-only; gated by the (narrowed) feature; **not** deleted first: `m5stack-s3-app`, `m5stack-core2-app`, `embedded-shared`, `hosttest/embedded-host` use it (D6, D7) |
| **B** cells flow | an item only the cells flows (FT8, FT4) use, or an option field they alone set | stays embedded-only behind an additive feature; options keyed on the flow (`Ft8Rate::Hz8000`) rather than on the build |
| **C** representation | the same algorithm with another number type or memory layout, chosen crate-wide | a type or const parameter the flow instantiates (the pattern exists: `CellOut`, `LlrScalar`, `SpecScalar`) |
| **D** faithful behaviour | a cfg that changes what `Decoder<Ft8>` decodes | removed: the faithful pipeline always runs the host's; the embedded flows that want the other behaviour pass it as a parameter |

## 3. The sites (144 in `mfsk-core/src`)

### Class D: changes the faithful pipeline's results

| site | with the feature | without | the faithful pipeline reaches it through |
|---|---|---|---|
| `process_candidates.rs:1274` / `:1306` `bp_step_select` | **normalised min-sum** (`bp_decode_nms_with_scratch`, `NMS_ALPHA`), generic over `LlrScalar` | **sum-product** (`BpKind::SumProduct`, `bpdecode174_91`'s), f32; `MFSK_BP_KIND=nms` switch | `process_one_candidate_inner` (every BP step of the staircase) |
| `process_candidates.rs:716, 760, 838` (the definitions) and `:392, 504, 538` (the call sites in `decode_block_multipass`: **the host's `decode_block*` entries**, not `ft8::decode`; the boards compile the other body); `decode.rs` 10 sites (around 719-748, 1016-1131, 1712-1750: `ft8::decode`) | no `sbase` (Nuttall baseline), no `compute_xsig_wsjtx` / `apply_wsjtx_xsnr2`: **neither the WSJT-X SNR nor its xsnr2 gate** | both | `ft8::decode`'s every single pass and SIC round, and the host's `decode_block*` |
| `params.rs:25, 27` `NSTEP`, `types.rs:69, 71` `NSTEP`, `types.rs:223, 227` `Ft8Rate::nstep` (`nstep-half`) | NSPS/2 (960): half the coarse search's time resolution | NSPS/4 (480), `sync8.f90`'s | `compute_spectrogram` / `coarse_sync` |
| `coarse_sync.rs:565, 570` (`nstep-half`) | `jstrt`, `jz` rounded | truncated, `- 1` (WSJT-X) | `coarse_sync` |
| `coarse_sync.rs:1597, 1599` (`nstep-half`) | test constant: the grid's rows (184 / 372) | | test only |

Hypothesis, not measured: the sum-product to min-sum switch and the coarser step take the recall (9 of 402), the missing xsnr2 gate
lets the 7 unattested extras through. **Refuted for the BP (2026-11-30, after the plan's S1):** with the BP a value, sum-product
and min-sum (`MFSK_BP_KIND=nms`) give the same rows bit for bit on the 22 recordings in **both** builds (408 in `full`, 403 in
`full,fixed-point`; the sum-product arm was seen to be reached). The difference is the step, the xsnr2 gate and class C (the
faithful spectrogram is `u16` under `fixed-point`), not yet apportioned.
**After S3 (2026-11-30)**: with the xsnr2 SNR and gate back under `fixed-point`, T1 fails 12 of 24 (21 before) and the unattested extras are 6 (7 before). A per-recording count on all 22 recordings (a reviewer's scratch test) apportions it: the SNR rows more than 4 dB off `jt9`'s go from 229 to 0 and fix eight recordings; the gate removes one phantom and no real decode; recall (393 of 402) does not move. The rest is the step and class C (S5), not yet apportioned between them.

### Class C: representation chosen crate-wide

| site | what | note |
|---|---|---|
| `spectrogram.rs:51, 53` `SpecCell` | `u16` / `f32` | the type the faithful spectrogram is made of; `coarse_sync`'s thresholds read it |
| `spectrogram.rs:70` `FP_SPEC_SHIFT`; `:241-275` and `:354-400, 479` the two `compute_spectrogram*`, `Gain`, `spectrogram_gain`, `gain_for_peak`; `:27-43` imports | the f32 FFT spectrogram / the `i16` FFT with an auto-gain and a shift | one function name, two bodies; with `fixed-point` the faithful pipeline gets the `i16` one |
| `coarse_sync.rs:440, 469` | sliding-window sums (exact on integer cells) / direct sums (no f32 drift) | follows `SpecCell` |
| `band_bb.rs:74-107` `CellScale`, `FIXED_FFT_SCALE` | follows `SpecCell` | `band_bb` is experimental (`MIDRANGE_EMBEDDED_EVAL.md`) |
| `engine/fft.rs:558` `default_planner_16` | the `i16` FFT planner exists | needed wherever an `i16` flow is compiled |
| `types.rs:315, 317` `LlrT`; `process_candidates.rs:2136-2159, 2244, 2490, 2494` (`fixed-point-llr`) | the staircase's LLR scalar `Q11i16` / `f32` | `LlrT` is also read in `decode.rs` (7 uses): with `fixed-point-llr` (Core2 only) the faithful staircase is `Q11i16` too |
| `process_candidates.rs:2178, 2191, 2388-2425` (`full_set`, `llrb_arr`, `llrc_arr`) | keep `llrb` / `llrc` for the OSD / recompute them | stack layout (0.7 kB each of the CoreS3's 11 kB frame); the code says the results are the same, **not checked here** |

### Class B: the cells flows only

| site | what |
|---|---|
| `decode_block.rs:61-98, 133` | the modules `ap_context`, `cells_flow`, `cells_options`, `cells_producer`, `coarse_lib`, `ft8dec_sic`, `pre_bp_gate` and their re-exports |
| `ft4/mod.rs:61` | `ft4::cells` |
| `types.rs:183, 196, 218, 242` | `Ft8Rate::coarse_hann_2t`, `coarse_ft8lib`, `symbol_hann_2t`, `input_gain`: already keyed on `Hz8000` **and** the build |
| `types.rs:355-455` | `PassCtx::gate`, `ap_ctx`, `GateCtx`, `with_gate`, `with_ap_context`, `with_osd_mode`, `with_osd_seeds`, `skip_d` |
| `process_candidates.rs:2330, 2532, 2788, 2858` | the pre-BP gate, the deferred OSD's rank, the cells AP rung (`ap_rung_cells`) |
| `osd_emb.rs:216, 231` | `OsdWork::deferred` |
| `coarse_sync.rs:1316` | `coarse_lib::search` at 8 kHz |
| `spectrogram.rs:413-857` | `hann_q15`, `LinearShift`, `HalfDb`, `half_db`, `compute_half_db_bytes_*`, `CellOut`, `ByteCells`, `Framer`, `demux_pair`, `spectrogram_cells*` (FT4's producer uses `demux_pair` too) |
| `spectrogram.rs:875, 935`; `fill_symbol_spectra.rs:782` | tests of either build |

### Class A: the old S3 flow

| site | what | users outside `mfsk-core` |
|---|---|---|
| `process_candidates.rs:952, 976` `decode_block_into*` | | none (`msg/decode_request.rs` and an `engine/dsp` test inside the crate) |
| `process_candidates.rs:1089, 1099` `refine_candidates_into*` | | `m5stack-s3-app`, `embedded-shared` (`dual_core`, `gate_bench`, `old_s3_bench`), `hosttest/embedded-host` |
| `process_candidates.rs:1655-1737` `process_candidates_into*` | | `m5stack-cores3-app` and `m5stack-s3-app` `decode_pipeline.rs`, `embedded-shared`, `hosttest/embedded-host` |
| `process_candidates.rs:31` | `fill_symbol_spectra_goertzel` import (no `fft-rustfft`) | |

The old flow's entries are fixed-point-only, but the flow itself also depends on class D (min-sum, NSPS/2): those must become
parameters it passes, not values it loses.

## 4. Who builds what

| crate | `mfsk-core` features | FT8 flow |
|---|---|---|
| `m5stack-cores3-app` | `fixed-point`, `nstep-half`, `fft-extern`, `hash-table-small`, `internal-testing`, ft8, ft4 | old S3 flow (default), cells flow (`ft8-cells-flow`), FT4 cells (`ft4-cells-flow`) |
| `m5stack-s3-app` | `fixed-point`, `nstep-half`, `fft-extern`, `hash-table-small`, `internal-testing` | old S3 flow |
| `m5stack-core2-app` | the same + **`fixed-point-llr`** | old S3 flow |
| `m5stack-s3` | `fixed-point`, `nstep-half`, `fft-extern`, `internal-testing` | |
| `embedded-shared` | `fixed-point`, `nstep-half`, `fft-extern`, `dotprod-extern` | benches, `dual_core` |
| `hosttest/embedded-host` | `fft-extern`, `internal-testing`, `fixed-point` behind its own feature | the board's flows on the host |
| skimmer, `mfsk-serve`, `mfsk-ffi` | no `fixed-point` | faithful |

## 5. Outside this inventory

`fft-rustfft` acts as "host" in decode behaviour as well (44 sites in `process_candidates.rs`, 10 in `decode.rs`, 6 in
`fill_symbol_spectra.rs`, 3 in `cells_flow.rs`): the blind-CQ AP rung on cells candidates (`PI3_JT9_GAP.md` section 21), the
`MFSK_BP_KIND` switch, the boxed `full_set`. A cells flow built with `fft-rustfft` (the Pi) is therefore not the board's either.
Classifying those is the same exercise, not done here.

## 6. What it means for the plan

- Class D is the work: the faithful pipeline keeps sum-product, xsnr2 and NSPS/4 in every build; the old S3 flow gets min-sum and
  NSPS/2 as parameters of its own entries (`Ft8Rate::nstep` and `PassCtx` are where they would go).
- Class C becomes type / const parameters, so that `u16` and `f32` spectrograms (and `Q11i16` and `f32` LLRs) coexist.
- Classes A and B stay embedded-only. `fixed-point` then means "compile the embedded flows and the `i16` FFT", and adds code only;
  `nstep-half` is no longer a feature (the "`fixed-point` implies `nstep-half`" trap of `CLAUDE.md` section 3 goes with it).
- Acceptance: (i) `ft8_real_recordings_vs_jt9.rs` passes (402 / 402, no unattested extra) with its `not(nstep-half)` removed, in
  a `full,fixed-point` build, and its rows equal the f32 build's bit for bit; (ii) every embedded flow decodes bit-equal before and
  after on the host's fixed-point build (`embedded-host`, the pre-push fixed-point tests), and the CoreS3's flash size and window
  time are compared on the board.
- The pre-push "recall floors under fixed-point" measure the faithful pipeline in the fixed-point build, a combination that would no
  longer exist: re-pointing or retiring them moves a gate (reviewer, `AGENT_WORKFLOW.md` section 4).

**After S5 (2026-11-30)**: the `fixed-point` sites of this inventory are keyed to `old-s3-flow` (classes A and C), `cells-flow` (class B) or `any(cells-flow, old-s3-flow)` (shared: `CellOut`, `Framer`, the 8 kHz window choices, the `i16` planner); `fixed-point` is their umbrella. In `full,cells-flow` T1 passes 24 of 24: classes A and C were the whole of the remaining difference under `fixed-point` (S3 had given back the SNR and the gate, S1 the BP, S2 the cells step).

**Correction (2026-12-01)**: the paragraph above lists `symbol_hann_2t` and the `ft8_lib` branch of `coarse_sync_gated` under `any(cells-flow, old-s3-flow)`; they belong to `old-s3-flow` alone (the cells flow neither calls the Goertzel nor `coarse_sync_gated`), and `fixed-point` is now `cells-flow`: see the plan's S5 revision.

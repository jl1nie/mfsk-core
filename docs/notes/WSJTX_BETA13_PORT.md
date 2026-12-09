# WSJT-X v3.3.0-beta11 -> beta13: Q65 (#786, step 1)

Oracle: `lib/qra/q65/{q65.h,q65.c,q65.f90,q65_loops.f90}`, `lib/q65_decode.f90`, `lib/spec64.f90` at `v3.3.0-beta13`
against `v3.3.0-beta11`. Upstream's own measurement for the width-list change (`ef9daffe0`): paired 60 s and 120 s
simulations, correct decodes 1 027 -> 1 375 of 2 400 periods. **Not reproduced here yet**: see "Not measured".

## What was ported

| upstream | here | note |
|---|---|---|
| `Q65_GUARD_BINS=128`, `Q65_FASTFADING_MAXWEIGTHS=129` (`d91be9f8e`) | `fec::qra::{Q65_GUARD_BINS, Q65_FASTFADING_MAXWEIGHTS, wide_row_len}`; rows `64 x bpt + 2 x 128` in `fast_fading.rs`, `q65/rx.rs` (`wide_layout`, `snr_db_wide`), `q65/q3.rs` (`s1_to_s3`), `q65/stream.rs` | breaking |
| analytic taps past row 63, `B90Metric` clamp, guards (`5fba54a51`, `cc8b7351c`) | `fast_fading.rs`: `analytic_taps`, `scaled_es_no_metric`, uniform probabilities for a frame with no energy, `esnodb` denominator >= 1e-4 | `libm::erff` / `atanf`; the clamp's lower bound moves A/B too (`B90 < 1`, i.e. `b90_ts < 0.576`, which every sub-mode's `ibw = 1` reaches) |
| `q65_likelihood_width`, `ibwa` D/E 8 -> 1 (`ef9daffe0`, `60c48d3bb`) | `q65::rx::likelihood_width`, `ibwa_for_submode` | D/E sweep `1.72^{1,3,5,6,7,8,10,11,12}`, `ibwa..=ibwb` = 1..=7 (Deep 1..=9) |
| no (0,0) prune and a 700 Hz cap (`0e7e292d3`) | `decode_at_grid_for` | the 345 Hz cap stays for A-C |
| q3 on `raw_prepared` first (`852a9ce79`, `cb9d2e56e`) | `q65::q3::symspec` returns the unsmoothed spectra for `nsmo >= 8`; `decode_q3_on_s1` tries them, then the smoothed | `iavg = 0` and no drift only, as upstream |
| `nsmo >= 32` alternating-buffer smoothing | nothing | the same Jacobi update: `smo121` x `nsmo` (test `the_vectorised_smoothing_is_smo121_nsmo_times`) |

## Deliberate divergences

- **A carrier within 128 bins of DC** (Q65-30A below about 420 Hz): the window starts below bin 0. `spec64` reads those
  bins of the analytic signal's negative side; a real FFT has no such side, so the bins take the row's mean over the bins
  that exist (`WideLayout::lead`), as `q65_s1_to_s3` does for a window off the spectrum. Before, such a candidate was
  not decoded at all (`wide_layout` returned `None` for `base_bin + bpt < 64`; 400 Hz decoded because 121 >= 64, and
  `q65_roundtrip::scan_finds_signal_at_low_dial_frequency` is the test that caught the new 128).
- **`FadingRow` / `intrinsics_fast_fading` panic on `b90_ts <= 0`** where C returns `Q65_DECODE_INVPARAMS`; the decoder
  never passes one.

## Not ported

- `q65_ccf_22_wide` (`82d56ac1f`): the wide acquisition is tied to `nfqso +/- ntol`; a plain scan has no Rx frequency
  (`q65::search::select_candidates` already takes the best over the window instead). Deferred until a tier C sweep says
  how much of its gain the scan's second, smoothed sync (a standing divergence, `Q65_BENCHMARK.md`) already holds.
- Sub-mode F in `q65_dec_q012` (`e7cf287ec`): there is no F sub-mode here. The metric accepts submode index 5.
- The candidate lists (`q65_set_list`, `stdcall_suffix`): step 2.

## Status

- Tier A: the `q65*` integration tests and the library's `q65` / `fast_fading` unit tests pass (89 + 20). New tests, each
  seen to fail once by a mutation (the `B90` lower clamp, the analytic path, the `ibwa` table): `the_wide_taps_continue_the_table_and_flatten`,
  `es_no_metric_is_bounded_both_ways`, `the_trial_widths_follow_beta13`.
- Tier B: `q65_wsjtx_samples` (the vendored golden set, `MFSK_REQUIRE_CORPUS=1`) passes with its floors and
  `max_extra` unchanged.

## Not measured

- **Tier C** (`scripts/run-sensitivity-sweeps.sh q65`) is run on another machine and not recorded here yet. What to
  compare against the previous build (a git worktree of `main`, back to back on the same machine, never numbers from
  different hours): the AWGN / 5 Hz / 20 Hz crossing per group (B / C / D / E-60, D / E-120); the unexpected decodes
  per SNR cell (the `B90` floor and the wider trial lists are the phantom-prone parts); decode time of D / E.
- The effect of the `B90Metric` floor on A / B / C alone (it changes every `ibw = 1` trial).
- Memory: the wide row is larger (A: 192 -> 320 bins, E: 1 152 -> 1 280). `FastFadingStream` keeps 16 128 B whatever the
  sub-mode, so the streamed decode does not grow; a decode that holds the whole spectrogram is 80 KB (A) to 322 KB (E),
  was 48 to 290 KB.

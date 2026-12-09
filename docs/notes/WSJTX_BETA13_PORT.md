# WSJT-X v3.3.0-beta11 -> beta13: Q65 (#786, step 1)

Oracle: `lib/qra/q65/{q65.h,q65.c,q65.f90,q65_loops.f90}`, `lib/q65_decode.f90`, `lib/spec64.f90` at `v3.3.0-beta13`
against `v3.3.0-beta11`. Upstream's own measurement for the width-list change (`ef9daffe0`): paired 60 s and 120 s
simulations, correct decodes 1 027 -> 1 375 of 2 400 periods. **Not reproduced here yet**: see "Not measured".

## What was ported

| upstream | here | note |
|---|---|---|
| `Q65_GUARD_BINS=128`, `Q65_FASTFADING_MAXWEIGTHS=129` (`d91be9f8e`) | `fec::qra::{Q65_GUARD_BINS, Q65_FASTFADING_MAXWEIGHTS, wide_row_len}`; rows `64 x bpt + 2 x 128` in `fast_fading.rs`, `q65/rx.rs` (`wide_layout`, `snr_db_wide`), `q65/q3.rs` (`s1_to_s3`), `q65/stream.rs` | breaking |
| analytic taps past row 63, `B90Metric` clamp, guards (`5fba54a51`, `cc8b7351c`) | `fast_fading.rs`: `analytic_taps`, `scaled_es_no_metric`, uniform probabilities for a frame with no energy, `esnodb` denominator >= 1e-4 | `libm::erff` / `atanf`; the clamp's lower bound (`B90 < 1`, i.e. `b90_ts < 0.576`) is reached only by 15A (`ibw` 1, 2: `b90 / baud` 0.26, 0.44) and 30A (`ibw` 1: 0.52), and by a caller's own `.fading()` value; no 60x / 120x / 300A trial and not the multi-period ladder (3 / 8 / 15) |
| `q65_likelihood_width`, `ibwa` D/E 8 -> 1 (`ef9daffe0`, `60c48d3bb`) | `q65::rx::likelihood_width`, `ibwa_for_submode` | D/E sweep `1.72^{1,3,5,6,7,8,10,11,12}`, `ibwa..=ibwb` = 1..=7 (Deep 1..=9) |
| no (0,0) prune and a 700 Hz cap (`0e7e292d3`) | `decode_at_grid_for` | the 345 Hz cap stays for A-C |
| q3 on `raw_prepared` first (`852a9ce79`, `cb9d2e56e`) | `q65::q3::symspec` returns the unsmoothed spectra for `nsmo >= 8`; `decode_q3_on_s1` tries them, then the smoothed | `iavg = 0` and no drift only, as upstream |
| `nsmo >= 32` alternating-buffer smoothing | nothing | the same Jacobi update: `smo121` x `nsmo` (test `the_vectorised_smoothing_is_smo121_nsmo_times`) |

## Deliberate divergences

- **A carrier within 128 bins of DC** (Q65-30A below about 420 Hz): the window starts below bin 0. `spec64` reads those
  bins (`if(i.lt.0) i=i+nsps`) from the negative side of `q65_analytic`'s 6 kHz signal, which that routine zeroes
  (`analytic(nfft2/2+1:nfft2-1)=0`, `q65.f90:167-210`); only the symbol window's leakage from the positive side is
  there, a few bins from DC at most. A real FFT has no negative side (its mirror is the signal itself), so the bins are
  set to 0 (`WideLayout::lead`) and the leakage is ignored. Not measured beyond
  `q65_roundtrip::scan_finds_signal_at_low_dial_frequency` (400 Hz, 7 bins) and `the_bins_below_dc_are_zero`; for a
  carrier closer to DC the leakage is not nothing. (A first version filled the row mean, as `q65_s1_to_s3` does for what
  runs off `s1`: that raises `noise_var` by `lead / bins_per_symbol` against upstream's zeros, 21 % at 200 Hz.) Before, such a
  candidate was not decoded at all: `wide_layout` returned `None` for `base_bin + bpt < 64`, and the 128 guard made
  400 Hz fail until this.
- **`FadingRow` / `intrinsics_fast_fading` panic on `b90_ts <= 0`** where C returns `Q65_DECODE_INVPARAMS`; the decoder
  never passes one.

## Review (`reviewer`, c5f8b57f) and what became of it

Faithful by its reading: the analytic taps, `hidx`, `B90Metric`, the `q65_loops` gates, the `ibwa` table, `s1_to_s3`'s
offsets, `raw_prepared`. Fixed after it: a bad `b90_ts` (zero, negative, NaN, infinite) is no longer a panic the C ABI can
reach (`spread_is_valid`; the decoders return `None`, the FFI reports `invalid`); a frame with no energy skips the decode
as `q65.c` returns an error there (it was uniform probabilities into BP); `analytic_taps` no longer overflows on a huge
spread; `analytic_fading_taps` / `fading_row_is_analytic` are public, so a `with_taps` caller can reproduce `new` past row
63; the raw-then-smoothed q3 has noise and recall tests for C, D and E (`q65_q3`, seen to fail with the `plog` floor
removed); the docs named above. Upstream's `q65_s1_to_s3` also feeds `raw_prepared` to the q012 `s3`; here the q012 grid
reads unsmoothed rows from the audio already (`Q65_BENCHMARK.md`), so nothing changes there.

Open, from the same review: the D/E grid-path changes (`ibwa` 1, the width list, the unpruned (0,0) cell, Deep's analytic
windows at 390-671 Hz) have a real-data guard only in `decode_snapshot`'s `q65_60d_plain` (Fast depth, one recording);
the tier B D/E golden tests go through `.fading()` and so bypass `decode_at_grid_for`. Tier C's unexpected decodes per
SNR cell is the guard, and it is owed. Upstream's high side (past Nyquist) is padded or wrapped; `wide_layout` still
refuses it, 64 bins lower than before (Q65-15A: above about 4.71 kHz, was 5.14 kHz).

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

- **Tier C, run 2026-12-09 on the 3700X box** (`main` cc2542d5 and this branch back to back, one corpus, one `Cargo.lock`; `jt9` v3.3.0-beta13 built with `-DWSJTX_QT_MAJOR=5`):
  AWGN 50% crossing, branch minus `main`: A, B, C unchanged (a30 plain +0.08 dB); D60 -3.1, E60 -3.1, D120 -4.8, E120 -4.3 dB. `main` was behind `jt9` on all four
  D/E groups (paired McNemar); the branch is behind in none (0.9-3.5 dB ahead). Doppler spread 5 and 20 Hz (`q65_fading_sweep`, #787): `main` behind on d60/f5 and e60/f5 plain,
  the branch behind in none. Unexpected decodes: 0 in AWGN for both builds and `jt9`; 2 in the Doppler corpus (d120 and e120, 20 Hz, -24 dB) in both builds, not examined.
  Numbers and caveats: the #786 comment "Step 1 tier C". Still not measured: D/E decode time, Doppler for A-C and 15/30 s, `q65_ccf_22_wide` (no reason found to port it).
- The effect of the `B90Metric` floor on 15A and 30A (their `ibw` 1-2 trials).
- Memory: the wide row is larger (A: 192 -> 320 bins, E: 1 152 -> 1 280). `FastFadingStream` keeps 16 128 B whatever the
  sub-mode, so the streamed decode does not grow; a decode that holds the whole spectrogram is 80 KB (A) to 322 KB (E),
  was 48 to 290 KB.

# WSJT-X v3.3.0-beta13: the WSPR changes (Issue #786, step 3)

`git -C ../WSJT-X diff v3.3.0-beta11 v3.3.0-beta13 -- lib/wsprd/`. Mode: port.

## Ported

- **The fading trial's frequency refinement** (`97ff38da6`, `wspr_demodulation.c` `refine_fading_phase` / `consensus_frequency`; class A). `wspr::demod::fading_bit_metrics` rotates tone 0's symbol-boundary phasors by the
  estimate (lag 1-4 correlations of the sync-allowed tones, grid -0.15..0.15 Hz, shrunk when three time segments disagree). The C rotates all four tones' phasors into a scratch copy and the metric reads only tone 0's, so only
  those are rotated, on read, and nothing is copied (`IsQs` is 10 KB; the added stack is the 162-point `f64` sequences, 2.9 KB by count, not measured). Tier A, bit for bit against the C: `tests/wspr_fading_oracle.rs` (the oracle `#include`s
  `wspr_demodulation.c`: `refine_fading_phase` is static), now ten records: four with a frequency error (+0.10, -0.12, a faded one, a step of 0.14 Hz mid-frame), the old six unchanged. Mutations seen to fail: the sign
  of the angle, the shrink. The `f32` rounding of the rotated phasors is faithful but not observable in the 8-bit symbols (a mutation without it passes).
  *Seen:* of the old six records, only the noise-only one changes (46 of 162 symbols): the estimate is not zero on noise. That is the phantom-prone part; tier C's unexpected decodes per SNR cell is the guard and is owed.
- **Upper-casing of the call field before packing** (`76207a835`, `wspr_pack.c`; class B). `msg::wspr::pack_message` folds the first field, so `k1abc`, `pj4/k1abc`, `<k1abc>` pack and hash as their upper-case spellings
  (beta11 hashed the original bytes and refused `pj4/k1abc`, `k1abc/p`). Fixture `wspr_pack_beta13.tsv`: 2 250 messages (the 2 226 of before and 24 lower-case spellings: `corpus.messages_beta13()`), from the C's own
  `wspr_pack_message`; bit for bit. 14 of the old 2 226 messages change: 12 lower-case compound calls go from `reject` to `ok`, and the two lower-case hashed calls (`<k1abc>`, `<Ja1abc>`) are `ok` with another hash. `wsprd_unpack_beta13.tsv` is regenerated for the new payloads (26 094
  rows; no existing (payload, seed) pair changed its answer: `unpk_` is untouched since beta6).

## Checked, not ported (class C, "bit-exact" in the claim)

- **`fano.c`** (response-vector ranking): `scripts/wsprd/fano_diff.sh` builds both tags' `fano.c` into one harness and compares 60 000 inputs (clean, noisy, no signal, all-tie, saturated ties, time-outs at 20 and 10 000
  cycles per bit): return, metric, cycles, `maxnp` and the decoded bytes are identical. (A first run showed 23 426 differences: the harness read an uninitialised `mettab`; fixed.)
- **`osdwspr.f90`, `wspr_decoder.c`** (bucket heads, the sqrt of the ps rows done once): `wsprd` built at beta11 and beta13 (`scripts/wsprd/build_wsprd_modern.sh`, which the old `build_wsprd.sh` could not do:
  the decoder moved to `wspr_decoder.c` and friends in beta11) writes the same `stdout.txt`, `ALL_WSPR.TXT` (sync, pass, blocksize, jitter, hard errors, Fano cycles and metric), `wspr_spots.txt` and `hashtable.txt` for
  all 28 cases of `tests/fixtures/wsprd/`, byte for byte, including the synthetic `t3`, `far*` and `fade`. The beta11 build reproduces the committed fixtures first, so the build is the one that made them.
  Not covered: options and recordings outside those 28 cases; a bit-exact claim about the OSD rests on them.
- **Not exercised by any decode-level fixture:** the frequency refinement. The `fade` case decodes the same with and without it; the oracle (above) is the only bit-exact guard, and the tier C sweep is the measurement.

## Tier C (2026-12-09) and what is still not measured

Ryzen 7 3700X, `main` (cc2542d5) and this branch (c97e307f) back to back, `wsprd` built from v3.3.0-beta13 (Qt 5 build), the 260-file `wspr_sweep` corpus, `scripts/upstream-baseline.py` `wspr/t1` (regenerated on this corpus):

- AWGN 50% crossing: -31.62 dB (`main`), -31.67 dB (this branch); the -31 dB cell 15/20 and 16/20. Against `wsprd`: no file it decodes that the crate misses, in either build; 1 phantom trial in the sweep in `main`, this branch and `wsprd` alike.
- Noise only: 2 000 slots (`wsprsim` at -80 dB, one corpus for every run): 0 decodes in `main`, this branch and `wsprd` (the same binary decodes `wspr_awgn_m20_01.wav`, so the run is live). That bounds the false-decode rate per slot at about 0.15% or lower (rule of three, 95%); a small rise would not show.

Not measured:

- Sensitivity and phantoms **under fading**, where the refinement acts. `wsprsimf.f90` applies `watterson` only to the `*.c2` output, so the WAV files of a fading run are byte for byte the same at `fspread` 0 and 2 Hz; upstream's own simulator does not fade WAV output either, so no upstream-side figure exists. The simulator was not patched. The guard is the bit-for-bit comparison with the C above.
- Decode time. `embedded-poc` WSPR boards run `fading_bit_metrics`: not flashed.

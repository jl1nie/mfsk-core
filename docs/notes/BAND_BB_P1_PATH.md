# The band baseband decode as the P1 low-memory path

**Mode: design** (a promotion of an experiment, `MIDRANGE_EMBEDDED_EVAL.md`, to a public entry). 2026-12-01. Every figure below is **x86-64** (this Linux box, WSL2) unless it says
otherwise; **nothing has been run on a Cortex-A** (an Apple Silicon run of `scripts/arm-profile.sh` is pending, and it gives instruction ratios, not a Pi's time).

## 1. What is what (a correction first)

`decode_block_low_mem` is **not** the Goertzel flow: its stage 3 cuts each candidate's 200 Hz baseband from the audio with the FIR chain of `cd0_fir.rs` (no 192 000-point FFT) and takes the
symbol spectra from it (`fill_from_cd0`). The Goertzel (`fill_symbol_spectra_goertzel*`) is the **old S3 flow's** (`decode_block`, the StickS3 / Core2 boards); it is deprecated (0.17.0).
What `decode_block_low_mem` pays is **audio re-reads** (a sweep per group of four candidates, 13 in all). `band_bb` (method C of the evaluation) keeps the whole band as one 3 kHz complex
baseband (180 KB), reads the audio **once**, and runs the **same candidate loop** (`decode_from_basebands`) from it, with the subtraction between passes done on the baseband.

**Update 2026-12-01: the entry is internal again.** It was made public (`decode_band_low_mem`, `BandMem`) and taken back the same day: the MCU class's floor is an RP2350, which runs the cells flow (`PROFILES.md` section 0), so this is a `std`-free option above the floor (Teensy 4.1 / STM32H7 class: 92.8 % against the late path's 85.7 %), not the P1 path. It is `__internal::ft8_band_bb`; `decode_block_low_mem` is `__internal::ft8_low_mem`. The text below says "public" where it was.

## 2. What this step did

- **A public entry**: `ft8::decode_block::decode_band_low_mem(src, &GatedSearch, DecodeDepth, BandMem)`, `BandMem { coarse_bands, group, passes }` (default 4, 4, 3: what was measured), the shape of `decode_block_low_mem` / `LowMem`.
  Input is **12 kHz** `i16` (8 kHz as it is cannot be read: 8000 / 3000 is not an integer; resample first, as WSJT-X's flow does). `BandStream` and the rest stay `__internal::ft8_band_bb`, experimental.
- **The precision side**, which the evaluation had not measured (`hosttest/embedded-host/tests/band_noise_guard.rs`), and a test that the public entry decodes what the floors measure.
- A divergence from WSJT-X, off by default like every divergence (not reached by `Decoder<Ft8>`).

## 3. Measured

**Recall** (the evaluation's, 22 recordings against `jt9`'s 402, 8 kHz input): 334-353 in three passes at 15-30 candidates against `decode_block_low_mem`'s 274 (one pass), the audio read once against 13 sweeps.
Re-run here (60 slots: the 22 and ft8_lib's 38 busy ones, 1 338 references, f32, three passes, 30 candidates): 1 310 decodes, **1 241 of them references**, 69 not in a list (the busy slots' lists are incomplete: an extra there is not a phantom).

**Phantoms in noise** (10 000 slots of white Gaussian noise, fixed seed, three passes, 30 candidates; `band_noise_guard.rs`): f32 **21** decodes, fixed-point **17**; with three strong carriers in the slot 18 and 17.
About one slot in 480. Of the 10 looked at: all **OSD**, all in the **first pass** (the subtraction's residue makes none), at a sync score of **1.33-1.46** against the search floor of 1.3. `decode_block_low_mem`, which shares the loop, has the same rate
(9 in 3 000 slots at 30 candidates, 4 at 15; the old S3 flow's `DecodeDepth::EMBEDDED`, no OSD: 0). **The crate does not filter** (the application does, owner's decision): the guard is a regression ceiling at the measured count of
the first 2 000 slots (f32 5 and 2, fixed-point 4 and 2), not a zero.

**What a filter would cost** (so the application can choose): the true OSD decodes of the 60 slots (99 of them, 8 % of the 1 241 true decodes) have a sync score of at least **1.79**; none below 1.6, 2 below 1.8, 6 below 2.0. An OSD result under about 1.5 costs none of the 99 (95 % upper bound about 3 %) and covers every phantom looked at.

**The three decodes no list has** (`band_baseband.rs`'s `UNEXPLAINED_DEBT`): all OSD, hard errors 19-31, sync 2.3-4.4, found at 30 candidates only: inside the range of the true OSD decodes (hard errors 10-36, sync down to 1.6), so **no threshold separates them without losing true decodes**; kept as measured debt.

**Cost** (`qso3_busy.wav`, ms a decode, one thread, this box; instructions are for the Mac run): `decode_block_low_mem` 35 / 52 (15 / 30 candidates), `band_bb` 97 (one pass, 30) / 148 / 207 (three passes, 15 / 30),
faithful Normal 276, cells `sic3osd` 104.

## 4. Not done, and what it is worth

- **Any Cortex-A9 / A53 figure.** The instruction counts of the evaluation (Apple M, `time -l`) say the saving is the audio reads, not the multiply-adds (3-21 %); a Pi's L2 (512 KB, shared) against the 0.33 MB (fixed-point) / 0.59 MB (f32) working set is **a guess**.
- **8 kHz input as it is** (an ICAP-class stream): the baseband rate would have to change (4 kHz from 8 kHz); a different design.
- Within one pass a message found twice is kept twice (across passes: once, the first); the stronger copy is not chosen. Not measured.
- The band's last ~100 Hz at each end (the first filter stage's transition); the golden sets have no signal there.
- Subtraction without `f64` (`SubMode::F32`) is not in the public entry (a target with soft `f64` is not P1).

## 5. Reproduction

```sh
cargo test --release -p embedded-host-hosttest --test band_noise_guard                       # the guard (f32; --features fixed-point for the other)
BAND_NOISE_SLOTS=10000 cargo test --release -p embedded-host-hosttest --test band_noise_guard -- --nocapture   # the 10 000-slot counts (about 12 minutes)
cargo test --release -p embedded-host-hosttest --test band_baseband                          # the floors and the public entry
scripts/arm-profile.sh arm-profile.tsv                                                       # cost per slot on this machine (run it on an ARM Mac)
```

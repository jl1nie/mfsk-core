# Changelog — 0.16.x history (0.16.0 – 0.16.2)

0.16.0 to 0.16.2, split out from the top-level `CHANGELOG.md` when 0.18.0 was prepared. `CHANGELOG.md`
keeps the unreleased section and the two latest minor series; the release PR of each new minor
moves the oldest series here (`CLAUDE.md`, "Releases"). Full detail preserved verbatim, just
relocated. See [`../../CHANGELOG.md`](../../CHANGELOG.md) for 0.17.0 onward,
[`CHANGELOG-0.15.md`](CHANGELOG-0.15.md) for what came before.

## 0.16.2 — FT8 decodes 35-41 % faster on x86 (one thread) and faster on Apple arm64: BP tables and a rational `tanh`, real-input FFTs, `subtract` (a reference recurrence, buffers kept per thread, an aarch64 FFT length), `refine_dt` in parallel; `mfsk-serve`; WSPR follows `wsprd` (#760, #761, #762)

### Subtract keeps its two largest buffers per thread, so a decode does not depend on glibc's `mmap` threshold (#761)

- `subtract` allocated `cfilt` (1.44 MB for a slot) and rustfft's scratch on every call. Above glibc's `mmap` threshold each call takes fresh pages and page-faults on all of them; the threshold had been raised past `cfilt` by the old complex downsample cache's temporaries until `405f6e08` made them smaller, and then x86's `Fast` decode went 52 -> 60 ms with `subtract` 18 -> 26 ms (17 calls). Bisected to that commit, to its `downsample.rs`, and by sweeping `MALLOC_MMAP_THRESHOLD_` (the step is between 1.0 and 1.5 MB). Both buffers are per-thread work buffers now; `cfilt` is zeroed each call and rustfft runs on `process_with_scratch`, so every sample is unchanged (a test runs a subtract after others of other lengths against a fresh thread; tier A+B: no fixture moved).
- Measured (x86, one thread): `Fast` 59.8 -> 51.0 ms, the same as with the threshold fixed at 1 GB; `Normal` 185.5 -> 174.3, `Deep` 385.3 -> 383.6. Not done: the reference waveform, `dphi` (0.6 MB each), `refine_dt`'s trial copies and the spectrogram are above the default 128 KB threshold too (`Fast` is 58.0 ms at a 256 KB threshold); they are for when they are found to matter. Linux/glibc only; not measured on Apple or a Pi. Detail: `docs/notes/FT8_SLOT_PROFILE.md`.

### Review of the #761 work: `tanh_approx` clamped to `[-1, 1]`, tests for the tables and the FFT length, comments corrected

- `tanh_approx` returned 1.0000001 near its input clamp; its output is clamped now. Over every `f32` in `[0, 9]` exactly one input gave more than 1 (7.9037843, and its negative); only that output changes (1.0000001 -> 1). A product that has it as a factor moves by one ulp; the sweeps for this release run on the clamped version. Its stated error was wrong: every `f32` in `[0, 9]` gives at most 4.95e-7 (at 5.7797), not 3.5e-7, and libm `f32` 4.87e-8; the test checks that point and a 1e-5 grid instead of a 1e-3 grid that missed it.
- New tests: `sum_product_tables_match_the_searches` (the BP index tables against the `mn` / `bit != j` searches for LDPC(174,91), (240,101), (240,74), (128,90)); `fast_fft_len_is_the_next_2a_135` (the aarch64 subtract length, now a function every target tests). Corrected comments: `platanh`'s doc was attached to `tanh_approx`; `fft_len` is not only rounding for a buffer no longer than the frame (unpadded, the kernel wraps there); `residual_band_power` scores the whole buffer where `sqf` scores the frame-aligned residual (pre-existing, now marked); the `BpScratch` and min-sum test notes; `u16` table indices have a compile-time bound. Found by the reviewer agent; none of it changes a decode except the clamp.

### Real-input FFTs where the input is real: the FT8 spectrogram, the downsample cache, the `refine_dt` score (#761)

- Three transforms took a real signal through a complex FFT with a zero imaginary part: the FT8 spectrogram (372 rows of 3840 points a call), `build_fft_cache` (the downsample spectrum, 192 000 points for FT8; shared by FT4, FST4 and the engine pipeline) and `refine_dt`'s residual score. They are real-input FFTs now (`realfft`, already a dependency), half the work, as the WSJT-X sources do it (`four2a(..., 0)` in `sync8.f90`, `ft8_downsample.f90`, `subtractft8.f90`). The cache keeps its full length: the negative half is filled with the conjugates. Values differ from before by rounding.
- Measured (Apple arm64, one thread, `qso3_busy.wav`, base and new alternated three times): `Fast` 63.2 -> 59.8 ms, `Normal` 227 -> 206 ms (last checkpoint 82.3 -> 75.7), `Deep` 423 -> 401 ms (last checkpoint 179 -> 175). FT8 and FT4 over the 26 vendored recordings at three depths: the same message set in all 156 runs. Tier A+B: 172 binaries, 1402 passed. **Tier C (FT8, FT4, FST4 sweeps) is not run here.**

### `[profile.dist]`: fat LTO and one codegen unit for installed binaries (#761)

- `cargo install --profile dist` builds with `lto = "fat"` and `codegen-units = 1` (the workspace had no release profile settings; `release` is unchanged, so the merge gate's test builds do not slow down). Measured on `mfsk-serve bench qso3_busy.wav` (Apple arm64, one thread, three alternations): `Fast` 63.8 -> 61.1 ms, `Normal` last checkpoint 83 -> 80 ms, `Deep` last checkpoint 181 -> 172 ms; output identical on 26 recordings x 3 depths. `MANUAL_SERVE.md` / `.ja.md` and the serve README install with it. Not measured on a Cortex-A72.

### `mfsk-serve --threads N` (#761)

- Every command takes `--threads N` or `MFSK_SERVE_THREADS=N`, which builds rayon's global pool with `N` threads (`0` or absent: rayon's default, every core). The decoder's threads (candidate-parallel work, the three `refine_dt` trials) are otherwise unbounded, which matters on a board shared with other processes. Output does not depend on it. Checked: `--threads 1`/`2`/`4`/`0` on `qso3_busy.wav` at `Deep`, same user CPU time (0.43-0.45 s), wall 0.74 s on one thread against 0.39-0.40 s on two or more; a non-number is an error. Manual: `MANUAL_SERVE.md` and `.ja.md`.

### `subtract_tones_lpf_refine_dt`: the three trials run in parallel (#761)

- The -90 / +90 / 0 sample trials (each: copy the audio, subtract at its offset, score the residual: a forward and an inverse FFT, then a forward FFT) share only the read-only audio and reference, so with `parallel` they run on separate threads (`rayon::join`); the last, best-offset, application needs their scores and follows. Each computation is the same as before, so the output is **bit-identical** (26 recordings x `Normal`/`Deep` with 4 threads: all 52 outputs equal to the last digit; tier A+B green). The 11 FFTs of one call become 5 in sequence.
- Measured (Apple arm64, `RAYON_NUM_THREADS=4`, base and new binaries alternated twice): `Normal` 227 -> 193 ms, `Deep` 425 -> 381 ms, the checkpoint that only subtracts (B) 66 -> 33 ms at `Normal`, 85 -> 43 ms at `Deep`. With one thread nothing moves. **The last checkpoint, the one after the period ends, does not move** (82 ms `Normal`, 180 ms `Deep`): it subtracts with the plain, sequential call. Not run on a Cortex-A72.

### SumProduct BP (FT8, FT4, FST4, FST4W, MSK144; the embedded FT4 path too): index tables and a vectorisable `tanh` approximation (#761)

- `bp_decode_generic_kind_with_scratch` and `bp_llr_zsum_ap_with_scratch` searched `mn` for the edge to subtract and tested `bit != j` on every term of each check's product. Both are now tables built once per `BpScratch` (padded with a `1.0` slot, so each product has a fixed length): the same arithmetic in the same order, **bit-identical**. The `tanh` of the half-message cache is a rational approximation with no libm call (`tanh_approx`, Eigen's coefficients, absolute error at most 4.95e-7 over every `f32` in `[0, 9]` against 4.87e-8 for libm `f32`, output clamped to `[-1, 1]`), one loop over all edges that vectorises. **A divergence from the WSJT-X BPs, which call `tanh`**, marked in the code; it is the same on every target.
- Measured (Apple arm64, one thread, `qso3_busy.wav`, base and new binaries alternated three times, repeatable to 1 ms): `Fast` 68 -> 63.5, `Normal` 240 -> 228, `Deep` 474 -> 426 ms. The BP split before: `tanh` 38 %, the product 31 %, the check-to-variable update 20 %. Over the 26 vendored recordings at three depths, the decoded message set is identical in all 78 runs (the tables alone: rows identical to the last digit). Tier A+B green on aarch64. Not run on x86 or a Cortex-A72; **the tier C sweeps are not run here**: this is every protocol's default BP (`FecOpts::default()`), so `ft8 ft4 fst4 fst4w msk144` before the release this is in. It also runs on the CoreS3 FT4 ship path (`embedded-shared` `ft4_rx` -> `engine::pipeline`): **not flashed**, no board timing.

### Subtract on aarch64: the FFT is zero-padded to a length rustfft's NEON path is fast at (#761)

- `subtract` and its residual score ran a 180 000-point FFT pair (`2^5 3^2 5^4`, `NFFT = NMAX` in `subtractft8.f90`). On an Apple M-series core rustfft's NEON path takes 1.2-1.5 ms for that length and 0.47 ms for 196 608 (`2^16 * 3`); the pair was 97 % of a warm `subtract` call there (20 % on x86). On aarch64 the buffer is now zero-padded to the next `2^a * {1, 3, 5}` (a pure power of 3 measured slower); other targets are unchanged and bit-identical. **A divergence from `subtractft8.f90`**, marked in the code: same taps, more zero tail, so the output differs by float rounding.
- Measured (Apple arm64, AC, one thread, `qso3_busy.wav`, base and new binaries alternated three times): one FFT pair 2.4 -> 1.0 ms, `refine_dt` 14.3 -> 6.4 ms; a whole call `Fast` 99 -> 68-97, `Normal` 398-780 -> 240-315, `Deep` 638-698 -> 476-544 ms, the same rows. This Mac swings by up to 2x between runs; read the direction, not the ratios. Tier A+B green on aarch64. Not measured on a Cortex-A72; x86 not re-run.

### FT8's subtract reference: a phasor recurrence, a deliberate divergence from `gen_ft8wave.f90` (#762)

- `synth_complex_f32_into` takes the reference's `cos`/`sin` from a phasor recurrence anchored every 256 samples by an exact `f64` phase (one rotation per sample, the carrier's and the modulation's multiplied into one first), where `gen_ft8wave.f90` and this crate called `cos` and `sin` on an `f32` phase for every sample. The reference is within 1.7e-5 of the exact waveform where it was within 7e-4; 0.607 -> 0.389 ms, one `subtract` 1.25 -> 1.04 ms (x86, one thread). A shape with modulation above 0.1 rad per sample (either sign) and a build without `std` keep the loop, bit for bit. The M5Stack apps enable `std` and so take the recurrence, but their FT8 decode runs no subtraction; an `f64` add per sample and an `f64` `sin_cos` per block would be software on an `f32`-only FPU, and are not measured on any board. Accepted on the condition that the tests show no problem; the divergence is marked in the code and recorded in #762.
- What moved: `full_slot_output_is_pinned` re-recorded (2 821 of 180 000 samples, each by 1) and `ft8_eme_delay.txt` (its faintest row, `K1BZM DK8NE -10`, 244.75 -> 244.25 Hz, 15 -> 17 hard errors; `jt9`: 18). Over the 26 vendored recordings at three depths the decoded messages are the same in all 78 runs, no frequency or DT moves, and the SNR against `jt9` on 389 rows is +0.196 -> +0.195 dB, SD 1.744 -> 1.746 (`scripts/compare-serve-decodes.py`; `MFSK_WRITE_SUBTRACT_PIN=1` re-records the pin). **Run the tier C FT8 sweep before the release this is in** (`scripts/run-sensitivity-sweeps.sh ft8`): it is not run here.

### Subtract: the end-correction table is built once, and `refine_dt` builds its reference once (#761)

- `subtract_tones_lpf` (FT8, FT4, and every other user of `engine::dsp::subtract`) rebuilt `end_correction(lpf_half)` on every call: `lpf_half + 1` sums of up to `lpf_half + 1` taps, about two million sequentially dependent f32 adds for FT8's 2000, for a table that depends on nothing but `lpf_half`. `subtractft8.f90` builds it once; so does this now, by the same function, so every value is bit-identical (a test pins the bits; tier A+B: 172 binaries, 1397 passed, no fixture moved).
- Measured against `MFSK_TRACE_STAGE_FT8`'s split (`qso3_busy.wav`, x86, one thread): one `subtract` 2.41 -> 1.35 ms; a whole call at `Fast` 79 -> 67 ms, `Normal` 293 -> 239 ms, `Deep` 594 -> 533 ms, the same rows. `subtract` had been 45 % of `Fast` and 57 % of `Normal`; the table was 29 % of one `subtract`. A Cortex-A72's add latency is longer, so the share there is probably larger; not measured.
- `subtract_tones_lpf_refine_dt` (the checkpoints and `sic_early`) applied the subtraction four times, offsets -90, +90, 0 and the best, and each application rebuilt the GFSK reference, which does not depend on the offset: 0.69 ms of each. It is built once now; every sample is unchanged (a test compares against the old four-build search on a full slot, a frame that starts before the buffer, a buffer shorter than the frame and no filter; tier A+B: 172 binaries, 1398 passed). One `refine_dt` call 8.9 -> 6.55 ms; the checkpoint that only subtracts (B) 65 -> 43 ms at `Normal`, 85 -> 57 ms at `Deep`; a whole call at `Normal` 243 -> 217 ms and at `Deep` 540 -> 507 ms; `Fast` does not use it.
- `synth_complex_f32_into` (the subtract reference) built its phase-rate array with a bound test on every element that was always true (a pulse ends at `(nsym + 2) * nsps` at most); the `zip` form, as `synth_f32_lead_tail_into` already had it, has none and vectorises, with the same additions in the same order, so every value is bit-identical (a test pins FT8's, FT4's and FST4's shapes and one- and two-symbol frames; tier A+B: 172 binaries, 1399 passed). The reference 0.695 -> 0.607 ms, one `subtract` 1.35 -> 1.25 ms (x86, one thread).

### FT8 — `MFSK_TRACE_STAGE_FT8` says where a call spends its time (#761)

- With the variable set, every `Decoder<Ft8>` call (`decode`, `decode_prefix`) prints one `TRACE_STAGE_FT8_ALL` line on stderr: wall time, the time put to stages, and each stage's time and count, largest first (spectrogram, coarse sync, FFT cache, downsample, fine refine, symbol spectra, the LLR metrics, BP, OSD, subtract, baseline, SNR). Times are exclusive and summed over threads, so use `RAYON_NUM_THREADS=1` for one core's split. Measured on `qso3_busy.wav` (x86, one thread) the stages account for 92-100 % of a call; unset, a stage costs one relaxed atomic load. No result changes; the stage list and the first split are in #761.

### `mfsk-serve` — a resident decode/encode process on JSON lines (`apps/serve`, #760)

- One process keeps a decoder per mode, so what a `Decoder` holds between calls (callsign hash table, the two latest periods, a period's checkpoint state) lives across requests. Requests are JSON lines on stdin: `decode` (`wav`/`.raw`, `depth`, `band`, `period`, `budget_ms`, `learn`, `prefix` + `samples` for `decode_prefix`), `encode` (`encoder::encode` to raw s16le; what the message sends as hashes is learned). Answers are `row` / `done` / `encoded` / `error` lines; a bad line never ends the process.
- `mfsk-serve bench FILE` times a recording per depth (cold, warm, and at the decoder's checkpoints): the measurement #761 needs on a Raspberry Pi. No speed claim is made for any board; on x86 a warm process saves 10-21 ms of an 82-620 ms call, so the point is the kept state.
- Sample app, `publish = false`, installed with `cargo install --git`; no library change, no tag. Tier A in `apps/serve/tests` (state across requests, checkpoints end with the whole period, encode→decode, error lines). Manual: `docs/reference/MANUAL_SERVE.md`.

### Docs — `DESIGN_RATIONALE.md` leads with the design, history goes to the changelogs

- Part I explains why the crate is built as it is (purpose, WSJT-X as reference, the `Protocol` trait, the `jt9`-shaped API, the
  three tiers, wide-band as the main path, measurement and precision, Rust); Part II keeps the embedded PASS1 decision and the not-ported list.
- The AP-coupling and 0.12 accounts now live only in `docs/historical/`; Q65's front-end notes moved to `LIBRARY.md` §2.5 (and `.ja.md`).
- Shared-code share re-measured at `f0e8dcc6`: `engine` + `fec` + `msg` are 47.2k of 108.0k lines (44 %). No code change.

### Changed — rustc 1.100.0; the 1.99.0 `black_box` workaround is gone (#757, #758)

- rust-lang/rust#163626 (1.99.0's aarch64 `loop-vectorize` hang on FT8's Costas phasor table) is fixed upstream and ships in 1.100.0. The host pin
  (`rust-toolchain.toml`, every `dtolnay/rust-toolchain@`) moves 1.98.1 → 1.100.0, and the `black_box` in `ft8::refine_fine` is removed; the table is bit-identical.
- Measured on 1.100.0 without the workaround: the standalone loop compiles in ~0.1 s (1.99.0: killed at 30 s); `--features full` release builds for aarch64
  apple-darwin / apple-ios / linux-gnu take 15-17 s; merge gate 1395 passed; CI green incl. Android, iOS, Swift, Kotlin.
- **A downstream build on rustc 1.99.x for aarch64 at opt-level 3 hangs again** (1.98.x and 1.100+ are fine). Use 1.100.0 or later.

### Added — `wsprd` v3.3.0-beta6 output through the public API

- `WsprExtras::wsprd()` and `Option` fields per `wsprd` flag (`passes`, `subtraction`, `jitter`, `more_candidates`, `osd: WsprOsd`,
  `freq_span_hz`, `dial_error_hz`, `fano_bias`, `replica_from_text`, `wsprd_gates`); new `WsprResult` fields (`sync`, `pass`, `blocksize`,
  `jitter`, `decode_type`, `nhardmin`, `cycles`, `metric`, `f1_hz`); `hashtable.txt` read / write; `Decoder::state()`; `wspr::wsprd_fmt`.
- Measured: 24 golden cases and 4 synthetic ones byte-equal to `wsprd` (`tests/wsprd_beta6_parity.rs`, `docs/notes/WSPRD_PARITY.md`).

### Fixed — fidelity to `wsprd.c`; **default-path results can change**

- `-s`, `-B` (pass 1 skipped only with `npasses > 2`), `-o n` (`osdwspr` ported, every rung of every pass), `fmin`/`fmax` with `-e` once per pass, `-z`.
- Also on the `Depth` path, plainly: (a) subtraction takes `f1` itself, not `1500 + f1` rounded to `f32`; (b) a decode `unpk_` will not print
  stops the ladder; (c) the callsign table is 32768 buckets, a colliding call evicts, the whole run's table is handed back; (d) `Depth::Fast`
  runs pass 1 after an empty pass 0. Merge gate and snapshots unchanged; tier C (`wspr`) on `main` at `4b4d5ac0` (that change included): -31.40 dB, +0.00 dB against the baseline.

### Fixed — WSPR scan matches `wsprd`'s candidates: coarse values kept at or below `minsync1`, no front padding; **default-path results can change**

- `refine_candidate` keeps the coarse frequency, shift, drift **and sync** of a candidate whose refined sync is at or below `minsync1`, and
  `minsync2` is tested on the coarse sync (`wsprd.c:1325-1343`); the crate dropped it. And `decode_scan` no longer prepends 3.072 s of zeros
  (`wsprd` has none; it reaches a negative shift directly, `wsprd.c:278,1250`): the pad changed the coarse sync of the same alignment.
- Measured (WSPR AWGN sweep, 260 files): the decoded files equal `wsprd` v3.3.0-beta6's on all 260 (0.16.1 missed one at -32); crossing
  -31.40 → -31.44 dB (`wsprd` -31.44). The reported SNR of all 9 golden decodes now equals `wsprd`'s to 4 decimals (was 0.01-0.12 dB off with the pad; why
  is not measured); DJ6OL still at dt -1.94 s, parity 32/32. The four `wspr_*` snapshots move in `snr_db` only. Detail: `docs/notes/WSPRD_PARITY.md`.
- **Breaking (source):** `BasebandCandidate` gains the pub field `lag_baseband` (signed `shift`; `start_sample` still clamps at 0), so a struct
  literal outside the crate stops compiling. `NEGATIVE_DT_PAD` stays, unused; `WSPRD_NPOINTS` (114 s) is new and `decode_scan` cuts its audio to it
  (`NPOINTS_MAX` is unchanged). Embedded: the pipelines pad their own buffer; the literal in `wspr_dual_core.rs` is updated, not built or flashed here.

### Skimmer

- **Skimmer 1.1.1 is the skimmer on `mfsk-core` 0.16.2** (tag `skimmer-v1.1.1`; the four version files and `package.json` agree; no skimmer code change). It takes the library by path, so its decode side gets 0.16.2's: FT8 decoding 35-41 % faster on x86 at one thread (SumProduct BP's index tables and rational `tanh`, real-input FFTs, `subtract`'s reference recurrence, its work buffers kept per thread, `refine_dt`'s parallel trials; on aarch64 `subtract`'s FFT length), WSPR following `wsprd`, and the three deliberate divergences from WSJT-X the release notes name (#761, #762).
  Checked: `skimmer-core` and `sdr-io` tests (release), `cargo check` of the workspace; not checked: a live SpyServer / rtl_tcp session, the GUI build, the installers (the tag run builds them), a Raspberry Pi.

## 0.16.1 — FT4 is sent where WSJT-X sends it: `tx_buffer_start` is `Modulator.cpp`'s `delay_ms` (3600 samples, 0.300 s), not the DT = 0 placement (#749)

### Changed — transmit

- **FT4 `tx_buffer_start` is WSJT-X's own start, 3600 samples (0.300 s), not 5424** (#749): `Modulator::start` plays FT4
  from `delay_ms = 300` (`Modulator.cpp:167`); 0.16.0 placed it at DT = 0 instead, a divergence chosen without asking.
  `FrameLayout::TX_DELAY_MS` (default `None`, FT4 `Some(300)`) carries it; every other mode is unchanged. Over a chain
  with no latency an FT4 frame now decodes at DT -0.152 s (this crate's decoder, `tests/encoder.rs`; `jt9` not run).
  A simulator wanting DT = 0 uses the new `engine::tx::dt0_buffer_start` (FT4 5424). C / Swift / Kotlin: same field.

### Skimmer

- **Skimmer 1.1.0 is the skimmer on `mfsk-core` 0.16.1** (tag `skimmer-v1.1.0`; the four version files and `package.json` agree). It takes the library by path, so its receive side gets 0.16.0's: a reported FT8 SNR fitted over the decode band as `jt9` does (SD against `jt9` 1.29 → 0.35 dB on ft8_lib's 22 recordings, #747), FT4 subtraction of `gen_ft4wave`'s frame (#739), JT9 candidates picked as `jt9` does and JT9/JT65 `dt` from 1.0 s (#742), JTTY alias frames refused (#728). Transmit changes do not reach it. Also: the SpyServer and rtl_tcp clients now live in the std-only `sdr-io` crate (no behaviour change intended).
  Checked: `skimmer-core` and `sdr-io` tests (release), `cargo check` of the workspace; not checked: a live SpyServer / rtl_tcp session, the installers (the tag run builds them).

## 0.16.0 — every transmit waveform is WSJT-X's own generator's, and one value, `tx_buffer_start`, says where to place it in every mode (breaking for FT4 hosts); JT9 picks its candidates as `jt9` does and JT9/JT65 report DT from WSJT-X's 1.0 s; FT4 subtracts `gen_ft4wave`'s frame; WSJT-X v3.3.0-beta4 → beta6 ported (#726)

WSJT-X v3.3.0-beta4 → beta6, ported (#726): every transmit waveform now follows WSJT-X's own generator, and JT9 decodes as `jt9`
does. Measurements behind each entry: [`docs/notes/WSJTX_BETA6_PORT.md`](docs/notes/WSJTX_BETA6_PORT.md).

### Changed — what a host must change (this is why 0.16 is a minor)

- **Place every transmission at `tx_buffer_start`** (#743): the slot sample the synthesised buffer's first sample goes to, so the
  frame lands at DT = 0 on a WSJT-X receiver. FT4 5424, FT8 6000, the 1 s modes 12 000 (`Encoded::tx_buffer_start(rate)`,
  `ModeMeta::tx_buffer_start_samples_12k`, appended to C `MfskModeInfo`, Swift and Kotlin `txBufferStartSamples12k`).
  `tx_start_offset_s` is the DT reference only. **An FT4 host that placed by it now sends 48 ms late**: FT4's frame is 105 symbols,
  60 480 samples, a ramp symbol before the tones (`gen_ft4wave`). WSJT-X itself starts FT4 at 0.300 s, ~150 ms earlier (marked).
- **JT9 and JT65 `tx_start_offset_s` is 1.0 s, not 0.0** (#742), where WSJT-X starts them (`Modulator.cpp:163`); `Decoder`'s DT was 1.0 s
  above `jt9`'s, and a host placing by it keyed up 1 s early.
- **Types:** `Waveform` is `#[non_exhaustive]` with `Ft4` and `Fst4`; `GfskParams` gains `frame_ramp: bool` (a struct literal needs it);
  `Jt9Extras::search` supplies only the band. `mfsk_synth_lead_len` and the other lead helpers were added and removed within this cycle.
  `FrameLayout::N_RAMP` is the one definition of the lead (`N_RAMP / 2` symbols, registry and engine alike): it must be 2 exactly
  for `Waveform::Ft4`, which `tests/protocol_invariants.rs` checks for every protocol.

### Fixed — transmit

- **FT4, FST4, FT8 match WSJT-X's generators** (#729, #736): FT4 is `gen_ft4wave`'s 105-symbol frame, FST4 `gen_fst4wave`'s (no
  extended first and last symbol, a half-symbol ramp), and the phase is a `u64` turn accumulator (no `f64` per sample, which the
  LX7 cannot afford). Against beta6's own generators on a fixed tone list: FT8 -68 → -95 dB, FT4 -21 → -95 dB, FST4-15 -16 → -88 dB
  (new tier A `tests/gen_wave_vs_wsjtx.rs`). The CoreS3's live `GfskStream` is unchanged.
- **WSPR, JT9, JT65, Q65 match `Modulator::modulate`** (#737): `sin` of a phase advanced first, the same accumulator, per-symbol
  frequency in `f64`. Was `cos` before the advance in `f32`: -35 dB on a 110 s WSPR frame. Within 2e-4 of an `f64` reference.

### Fixed — receive

- **FT8 SNR follows `jt9` on real recordings** (#747): the spectrum baseline `xsnr2` divides by is fitted over the decode band
  (`get_spectrum_baseline.f90` → `baseline.f90`, `nfa..nfb`, 0 outside), not 0-6000 Hz; white noise could not tell the two apart. On
  ft8_lib's 22 recordings against beta6's `jt9`: SD 1.29 → 0.35 dB, rows past 4 dB 7 → 0 (largest 6.4 → 3.4); `qso3_busy.wav` 7.3 →
  0.4 dB. No decode gained or lost (snapshots, tier C FT8 +0.00 dB). The fixed-point (embedded) path has its own SNR, unchanged.
- **JT9 picks its candidates as `jt9` does** (#742): `sync9`'s 0.732 Hz bins walked upwards, the first that passes `ccflim`/`red2lim`
  decoded (`jt9::sync9`), not this crate's own search in score order cut at 32. On `130418_1742.wav` the same rows as beta6's `jt9`
  at `-d 1`/`-d 3`, 1050-1550 and 200-4000 Hz, with and without an Rx window (DT within 0.1 s, SNR 0.5 dB); two DTs were 0.2 s off.
  The crate's own `peakdt9` gate is gone. Tier C now decodes as its `jt9 -d 3` side: -26.58 dB (baseline -26.64), `jt9` only 3 of 300.
- **FT4 subtracts `gen_ft4wave`'s frame** (#739, #734), as `subtractft4.f90` does: the residue of a clean signal goes from -20 dB to
  -29 dB. Three marginal messages leave `ft4_eq_local` (Rust-only equaliser), now guarded by a recall floor of 12 of `jt9`'s 14.
- **Q65 decodes a noiseless frame** (#740, #735; **marked divergence**): the `s3lim` clip base is floored at the range `int16` audio
  carries. On float input with no noise the 40th percentile was f32 rounding and the clip flattened the tones' sidelobes; WSJT-X's
  `int16` input cannot reach that. The floor never engages on the vendored recordings.
- **JTTY refuses a misaligned view of a decoded frame** (#728; upstream PR #702, `is_frame_alias`): upstream's own case went from 4
  false frames in 24 trials to 0, with 24/24 still decoded in full.
- **C: a JT9 decoder refuses `t_early_s`, `t_late_s`, `score_threshold` and `max_cand`** (#744, `MFSK_STATUS_UNSUPPORTED`), as
  every option a mode lacks is: its scan reads none of them since #742, and they were accepted and ignored.
- **WSPR refuses an out-of-range type-2 suffix and type 63** (#727; upstream `ffa884606`), as beta6's `wsprd` does: `unpackpfx` no
  longer wraps. 1 488 rows of the 26 046-row `unpk_` fixture, rebuilt from beta6, change.

### Performance

- **GFSK pulse and NCO `sin` are beta6's polynomials** (#738): no `exp`, division or libm `sin` per sample; within about 1 dB of the
  `erf`/`sinf` form against beta6's generators (FT8 -94 dB, FT4 -96 dB). FT8 `synthesize` on x86_64: 704 → 535 µs. Not measured on
  the LX7.

### Tests

- **All 22 of ft8_lib's real FT8 recordings are tier B**, against every line v3.3.0-beta6's `jt9` prints (402; rc1 401): 15 more
  vendored (`embedded-poc/assets/`, MIT), so the comparison `bench/ft8-compare` made by hand runs on every PR. 402 of 402 found;
  the six outputs `jt9` lacks are named, with their evidence, and any other fails as a phantom; every SNR within 4 dB of `jt9`'s.

### Docs

- **README shortened, 823 → ~230 lines, and its Japanese twin now mirrors it** (was a 58-line summary). It leads with what an operator
  can run and states each fact once. Corrected on the way: FST4W was missing from the protocol and feature tables; FST4 has seven
  periods; the WSJT-X speed column reads `UPSTREAM_EVALUATION.md`'s 2026-10 ratios; the Swift binding is built and tested by CI; the
  design diagram's `core` box is `engine`. Design text moved to `DESIGN_RATIONALE.md` §7.
- **The beta6 port is recorded in `docs/notes/WSJTX_BETA6_PORT.md`**, and the reference docs follow it: TX placement in `LIBRARY`,
  `BINDINGS` and `EMBEDDED` (FT4's citations at beta6's lines), JT9's scan and `SearchTuning` in `LIBRARY` and `CANDIDATES.md`.

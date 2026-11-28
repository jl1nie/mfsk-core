# WSJT-X v3.3.0-beta6 → beta11: what was ported and what it measured (#767)

The audit of `release/3.3` from v3.3.0-beta6 to beta11 (349 commits) and the changes it led to. The classification (A alters results / B real
bug fix / C refactor) is in #767. The reference `jt9` and `wsprd` are beta11's, built by `scripts/build_jt9_upstream.sh ../WSJT-X v3.3.0-beta11`.
The OSD oracle (`scripts/osd-upstream/run.sh`) builds beta11's Fortran too (`first_call_tsan`, `fst4_osd_workspace`, `osdwspr`'s `boxes`).

## B1: the OSD's missed pivot (`08534063d` FT8 / FST4, `fd0fe8fc6` WSPR)

**Upstream.** The OSD looks for a pivot only in columns `id..k+20` of the reliability order. When a row finds none the basis is nonsystematic, and the
shortcut the candidates are scored by (`d1 + sum(e2 * absrx(k+1:N))`, which charges the intended flips and the parity only) misstates the distance, so a
better candidate can lose. beta11 tracks `systematic` and scores a candidate of a nonsystematic basis by the encoded word's own distance
(`dd = sum(nxor*absrx)`). The bit-packed `osd174_91_fast` of the same release is speed with identical results: not ported.

**Ported** to `osd_npre.rs` (FT8 / FT4 / FST4, `ndeep` 2 and 3), `osd_emb.rs` (the CoreS3's `osd174_91_into`) and `wspr/osdwspr.rs`. Not touched:
`osd.rs`'s `osd_decode_generic` and `wspr/osd.rs` (the crate's own searches, not ports).

**Judged by the oracle.** Real LLRs almost never miss a pivot (0 of about 500 real vectors of `tests/fixtures/osd_upstream`, 5 of about 22 000
synthetic words and noise), so `tests/osd_pivot_gen.rs` builds inputs that do: a codeword of weight `w <= N-(k+20)` whose support is the *least reliable*
positions vanishes on the `k+20` most reliable columns, so a row finds no pivot. beta11's own Fortran and rc1's, on the same inputs:

| code | records | outputs differ (rc1 against beta11) | decode / no decode flips | controls (one in five, no light codeword) |
|---|---|---|---|---|
| `osd174_91` (FT8 / FT4) | 300 | 142 | 34 | 0 of 60 differ |
| `osd240_101` (FST4, `Keff` 91) | 200 | 102 | 19 | 0 of 40 differ |
| `osdwspr` | 300 | 120 (the codeword on 50) | | 0 of 60 differ |

The fixtures (`osd*_pivot_{in,out}.bin`; the outputs are beta11's) **fail before the change and pass after it**, for `osd_npre`, `osd_emb` (`tests/osd_embedded.rs`)
and `osdwspr` (`wspr::osdwspr::tests`); each was seen to fail with its change taken out. The committed rc1 fixtures give beta11's answer too, byte for byte.

**Gate**: tiers A + B, 184 test binaries, 0 failed, under `full,internal-testing` and under `full,fixed-point,internal-testing`; clippy `-D warnings` on both with
`--tests --examples`.

**The reference `jt9` on the golden corpora, beta11 against beta6** (`jt9 -8 -d 3 -L 200 -H 3000` on the 22 recordings, `-7 -p 60 -b A -d 3` on the FST4-60 golden):
**whole lines identical** (402 and 2), with beta11's blank default `hiscall` and with beta6's (`-x W9XYZ -g EN37`). `ft8_lib_jt9_beta6.tsv` and the FST4 golden stand.

**CoreS3** (`ft8-osd-bench`, 44 real LLR vectors, one core; log `ft8-osd-bench_b1_pivot_2026-11-29.log`): `osd174_91_into` 5 106 µs a call against 5 131 before
(predicted 5.6 ms, +-2 %), agreement 44 of 44, decoded 6 of 44, stack free 46 544 B (unchanged). `ft8-stage-bench` stage 3 with the capped OSD: decodes
11 / 5 / 5 and BP passes 1 240 / 951 / 995 as before, 763 / 646 / 648 ms against 774 / 705 / 660.

## B2: WSPR's `-e` applied once (`0d77a1b5a`; ported)

`wspr/decode.rs`: the window is shifted by `-e` before the first search and no longer again before every later pass. The three cases below that it explains (`f_e45`, `far_e10`,
`far_B_e10`) are beta11's in `tests/fixtures/wsprd_beta6/` (`SOURCE` says so): they **failed before the change and pass after it**, the other 29 parity cases did not move.

## WSPR against beta11's `wsprd`

`scripts/wsprd/gen_fixtures.sh` run with beta11's `wsprd` (its own procedure: the hash table of `f` seeds the `pre*` cases, `t3*` and `far*` run on the synthetic
recordings of `gen_wsprd_t3_wav`): **24 of the 28 cases are identical to `wsprd_beta6`**. The four that are not:

| case | beta6 -> beta11 | cause |
|---|---|---|
| `f_e45` (`-e 45`) | `G8VDQ IO91` at -23 dB **appears** | **B2** (`0d77a1b5a`): the dial correction was added to `fmin` / `fmax` on *every pass*, so the window drifted by `-e` each pass; beta11 shifts once. Our `wspr/decode.rs:1840` ported the accumulation on purpose ("fixture `f_e45`": the comment predicted this) |
| `far_e10`, `far_B_e10` (`-e -10`) | `K1ABC FN42` **disappears** | **B2**: a call at -126 Hz was brought inside the +-110 Hz window by two accumulated shifts of -10 Hz; with one it stays outside |
| `t3` (synthetic: Type 3 + a -27 dB `W1AW`) | `W1AW FN31` at -27 dB **appears** | **not A2** (an earlier version of this note said so, wrongly): a `CAND` trace of beta11's own `wsprd` shows `W1AW` (f1 2.147) found in **pass 1 by its first trial** (`trials=1`), after pass 0 decoded and subtracted the strong Type 3. beta11's `f28bd7b43` (B3) subtracts from the *received bits* where beta6 rebuilt the signal from the printed text, which for an unresolved `<...>` call is another hash: the strong signal was not removed and hid `W1AW`, 3 Hz away. This is B3's, not yet ported |

(An earlier quick comparison that ran the cases without the seeded tables and synthetic recordings showed 12 differing: that was the harness, not beta11.)
B3 (`f28bd7b43`, one C packer, malformed messages refused) has no golden case: it shows in `wspr_pack_rc1.tsv`-style packing fixtures.

**Sizes.** B2: remove the per-pass `shift_window` (one line) and rebuild `f_e45`, `far_e10`, `far_B_e10` from beta11. B3 (a decode change after all, see `t3`): `lib/wsprd/wspr_pack.c` against `msg/wspr.rs`, and the subtraction's source (`replica_from_text`, `wsprd_gates`: beta6's replica from the printed text is a deliberate port of what beta11 changed); `t3` is its test. The WSPR golden (`wsprd_beta6`) is rebuilt from beta11 once B3 is in (`t3`; the other 27 cases are beta6's and beta11's).

## A2: the fifth demodulation trial, the seven-symbol fading likelihood (`b7cf7fdf7`, `184381a6f`; ported)

**Upstream.** From pass 2, WSPR-2 tries five trials on a candidate (`wspr_demodulation.c`: block 1, 2, 3 by magnitude difference, block 1 normalized, **fading 7**; `trial_count = wspr_type == 15 ? 4 : 5`,
`wspr_decoder.c:1086-1092`). The fading trial scores the 128 data hypotheses of a seven-symbol window by the likelihood of a correlated-Rayleigh channel (`wspr_fading_soft_metrics`,
`wspr_noncoherent.c`). Fano / OSD acceptance, the jitter ladder and the RMS gate are unchanged: it is tried only after the four earlier trials failed.

**Ported** as `wspr::demod::fading_bit_metrics` and the rung `FADING_RUNG` (7) of `FINAL_PASS_RUNGS` (`wspr/decode.rs`), in the C's precision (`f64` arithmetic, `f32` tones and metrics).
Not changed: the embedded top-N path (`wspr-pass2-topn`, `deep_decode_pass2_candidate`) keeps its four rungs: it is this crate's own cheaper path, and the fifth rung's cost there is not measured.

**Against the C, bit level** (`tests/wspr_fading_oracle.rs`; `scripts/wsprd/build_fading_oracle.sh` builds beta11's `wspr_noncoherent.c` from `git archive`): five records of 375 Hz
baseband as `i16` (noise only, clean, two low levels, faded, with drift, other lags): on the C's own tones the 162 soft symbols are **identical**; on this crate's tones within one step
(the tones differ from the C's by up to 1e-5 relative: both run the same 256-step oscillator recurrence, but the C takes each step's `cos` / `sin` in `double` and this crate in `f32`: an
existing small difference of every rung's tones, not made here). The 7 x 7 kernel's 49 digits equal the C source's. A wrong window placement or a missing `ln` term fails the test.

**Against the C, decode level** (`tests/wspr_fading_scan.rs`, `#[ignore]`: `K1ABC FN42 37` at 1500 Hz in noise with a slowly varying complex gain (Rayleigh-like, below 0.3 Hz), 40 seeds a level, decoded
as plain `wsprd` by beta6's, beta11's and this port):

| SNR in 2500 Hz | recordings | decodes: beta6 | beta11 | this port | other lines (phantoms) |
|---|---|---|---|---|---|
| -29 dB | 40 | 40 | 40 | 40 | 0 |
| -30 dB | 40 | 35 | 38 | 38 | 0 |
| -31 dB | 40 | 25 | 27 | 27 | 0 |
| -32 dB | 40 | 14 | 20 | 20 | 0 |
| -33 dB | 40 | 6 | 9 | 9 | 0 |
| all | 200 | 120 | **134** | **134** | 0 / 0 / 0 |

The port equals beta11 on **every** one of the 200 recordings; the 14 that beta11 decodes and beta6 does not, it decodes too. Sixty noise-only slots (`WSPR_FADE_SNRS=-90`): 0 decodes in all three. The 33 parity cases of
`wsprd_beta6_parity` are unchanged (A2 does not touch the 24 beta6 / beta11 identical cases above), and one is new: **`fade`** (`wspr_t3::build_fade(1, 75)`: `K1ABC FN42 37` under a slow random amplitude envelope, integer
noise, no libm), where beta11's `wsprd` decodes `K1ABC FN42 37` at -31 dB and beta6's does not; of 64 such recordings (4 levels, 16 seeds) beta11 decodes 10 that beta6 does not, **the port equals beta11 on all 64**.
`fade` is the **wiring** guard: with the fifth rung taken out it fails (checked).

**Precision through this crate's default extras** (its own OSD and float RMS gate, a table holding `K1ABC`, `W1AW`, `JA1ZZZ`, so an OSD codeword for those calls can be accepted; the scan above ran `WsprExtras::wsprd()`, which has no OSD):
200 faded recordings: 176 decodes of the message, **0 other lines**, none twice; 60 noise-only slots: 0; the 64 deterministic recordings: 42 decodes, 0 other lines. `tests/wspr_fading_phantoms.rs` keeps it in CI
(six noise-only slots decode nothing; the `fade` recording decodes its message once and nothing else: through these extras the OSD finds it with or without the fifth trial, so that test guards precision and not the
wiring). **Not measured**: the cost (the final pass pays a fifth rung on every candidate that fails the first four; in this port each rung recomputes the tones per jitter position, where beta11 caches them), and the
embedded budgets of `WSPR_EMBEDDED_MEASUREMENT_RESULTS.md`, which assume four rungs (the embedded top-N path keeps four, with a comment at its call).

**Reproducing the tables.** `WSPR_FADE_DIR=<dir> WSPR_FADE_SEEDS=40 WSPR_FADE_SNRS=-29,-30,-31,-32,-33 cargo test -p mfsk-core --release --features full,internal-testing --test wspr_fading_scan write_wavs -- --ignored`; for each wav
copy it to `250101_0000.wav` in an empty directory and run `wsprd -a . 250101_0000.wav > <name>.<v>.txt` with beta6's (`scripts/wsprd/build_wsprd.sh`) and beta11's (`scripts/build_jt9_upstream.sh ../WSJT-X v3.3.0-beta11`);
then `WSPR_FADE_DIR=<dir> cargo test ... --test wspr_fading_scan decode_wavs -- --ignored` writes `<name>.port.txt` (`WSPR_FADE_EXTRAS=default WSPR_FADE_TABLE=1` for the default path).
the first four; in this port each rung recomputes the tones per jitter position, where beta11 caches them), and the embedded budgets of `WSPR_EMBEDDED_MEASUREMENT_RESULTS.md`, which assume four rungs.

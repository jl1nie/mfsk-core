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
| `t3` (synthetic: Type 3 + a -27 dB `W1AW`) | `W1AW FN31` at -27 dB **appears** | **not A2** (an earlier version of this note said so, wrongly): a `CAND` trace of beta11's own `wsprd` shows `W1AW` (f1 2.147) found in **pass 1 by its first trial** (`trials=1`), after pass 0 decoded and subtracted the strong Type 3. beta11's `f28bd7b43` (B3) subtracts from the *received bits* where beta6 rebuilt the signal from the printed text, which for an unresolved `<...>` call is another hash: the strong signal was not removed and hid `W1AW`, 3 Hz away. This is **B3**, ported (below) |

(An earlier quick comparison that ran the cases without the seeded tables and synthetic recordings showed 12 differing: that was the harness, not beta11.)
B3 (`f28bd7b43`, one C packer, malformed messages refused) has no golden case: it shows in `wspr_pack_rc1.tsv`-style packing fixtures.

**Sizes.** B2: remove the per-pass `shift_window` (one line) and rebuild `f_e45`, `far_e10`, `far_B_e10` from beta11.  The WSPR golden directory `tests/fixtures/wsprd_beta6/` now holds beta11's output for every case (`SOURCE` says which; 24 of the 28 original cases are byte-identical between beta6 and beta11); its rename to `wsprd` / `wsprd_parity.rs` is the last cleanup of the audit.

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

## B3: subtract the decoded bits, and one packer that refuses malformed messages (`f28bd7b43`; ported)

**Upstream.** `wspr_decoder.c:1332-1352`: the replica that is subtracted is the symbols of **the decoded bits** (beta6 rebuilt it from the printed text: an unresolved Type 3 prints `<...>`, whose hash is not the
one sent); a Type 1 or 2 decode whose printed text `wspr_pack_message` refuses is neither subtracted nor printed, and the pass goes on (beta6's refusal ended the pass's candidate loop). `lib/wsprd/wspr_pack.c`
(new) is the one packer of `wsprd`, `wsprsim` and the generators (`genwspr`): it refuses a malformed text where rc1's `wqencode` aborted, read uninitialised memory or packed garbage.

**Ported.** `msg::wspr::pack_message` is `wspr_pack.c` line for line (`pack_base_call`, `pack_compound`, `pack_hashed`, `pack_power`; the same accept / refuse decision and the same `ntype` and bits), the error variants
classify the one refusal; `wspr/decode.rs`: always subtract `d.info_bits`, gate by `text_is_encodable` (with `wsprd_gates`), `continue` on refusal; `WsprExtras::replica_from_text` and `with_replica_from_text` are
**removed** (public API, 0.x: they selected beta6's text rebuild). The error enum's variants stay (`#[non_exhaustive]`): there were no "abort" / "undefined" variants to remove (those were fixture statuses), only reasons, now
documented as this crate's classification of beta11's single refusal.

**Against beta11's own C.**
- *Packer* (`tests/wspr_pack_message.rs`, fixture `wspr_pack_beta11.tsv` from `scripts/wspr/gen_cases_c.sh`, oracle `scripts/wspr/build_pack_c_oracle.sh` from `git archive`): the 2 226 messages of `scripts/wspr/corpus.py`
(the corpus of rc1's fixture, now shared). rc1 against beta11 on them: 1 289 pack to the same bits; **292 that rc1 packed beta11 refuses** (`K1ABC FN42-5`: no blank before the power; a power of `37,` or `3*5` or with a tab;
`CQ FN42 37`), 213 aborts and 66 uninitialised reads of rc1 are refusals, **6 pack to other bits** (Type 3 with a 4-character locator: the padded form is kept), 3 messages beta11 packs that rc1 did not
(`K1ABC  FN42 37`: two blanks). The port failed 301 of them before the change and matches all 2 226 after. The test that compared the text with `wqdecode`'s is gone with its fixture column (the unpacking is
`wsprd`'s `unpk_`, below).
- *Unpacking* is not changed by beta11: its `unpk_` (now a wrapper of `wsprd_interpret`) gives the same answer as beta6's on all 26 046 rows of the earlier fixture; `tests/fixtures/wsprd_unpack_beta11.tsv` is that
fixture made by beta11's oracle (`scripts/wsprd/build_oracle.sh` now exports `DecoderEngine.h`), plus the 8 payloads beta11's packer adds.
- *Decode level*: the parity case **`t3` is beta11's** (the weak `W1AW FN31`, -27 dB, found in pass 1): it failed before the change and passes after; the other 32 cases are unchanged. The old test that pinned the
divergence ("the `Depth` path decodes `W1AW`, `wsprd`'s replica does not") now asserts that both paths do (`both_paths_subtract_the_decoded_codeword`). The encodability gate's definition is a unit test
(`the_gate_takes_the_texts_wspr_pack_message_takes`); that the refusal `continue`s and no longer `break`s is by reading: no fixture reaches it (a false decode with such a text).

## A1: JT9's half-symbol count and the Low sidelobes window (`0e8d977d8`, `1124765a3`; ported)

**Upstream** (`lib/jt9_decode.f90`): `half_symbols = min(181, max(0, count/3456))` (beta6: `(count-2048)/3456`), and `prepare_spectra` takes an optional `low_sidelobes` that multiplies each
16384-sample row by `nuttal_window` (the GUI's Low sidelobes, `jt9 -l`, `ndepth` bit 256). **The plan's third item was wrong**: `npts8 = count/8` is what beta6 passed to `decode` as well (beta11 only adds the
comment), so nothing changes there. The combined JT9+JT65 mode's removal (`nmode == 65+9`, `nfsplit`) does not touch JT9 alone.

**Ported.** `jt9/sync9.rs`: the count, and the window (`engine::dsp::window` Nuttall, periodic form: `nuttal_window.f90` divides by `n`); `DecodeRequest::low_sidelobes` and `Jt9Extras::low_sidelobes` (default off).

**Against beta11's own `jt9`** (`scripts/build_jt9_upstream.sh ../WSJT-X v3.3.0-beta11`, 2026-11-29). The four full-length tables of `tests/jt9_wsjtx_samples.rs` print identically in beta6 and beta11 (a 60 s buffer
gives 181 either way). Cut at 20, 25, 35, 40, 45, 52, 55 and 58 s: the same too. **At 30 s they differ** (`G7CNF N4HFA EL89` 1461 Hz, DT -0.1 in beta6, 1460 Hz, 0.0 in beta11: 360 000/3456 = 104 against
(360 000-2048)/3456 = 103), and `-l` moves `K1JT KF4RWA 73` to -20 dB and `G7CNF` to -0.2 s, -15 dB on the full recording. The new test `jt9_wsjtx_sample_beta11_half_symbols_and_low_sidelobes` pins those four tables
(full band `-d 3 -l`, `-d 1 -l`, the 30 s cut with and without `-l`); with the old formula its 30 s row fails (`G7CNF` missing: 1461.02 Hz is 1.02 Hz from 1460), and without the API it does not compile.
Tier A + B green; the FFI / Kotlin / Swift bindings do not expose JT9's extras, so nothing there.

## B4: Reed-Solomon refuses invalid erasure lists (`8bda56e12`, `039429674`; ported)

**Upstream** (`lib/ftrsd/decode_rs.c`): `decode_rs_int` returns `-1` for `nroots` outside `0..=51`, `no_eras` outside `0..=nroots`, a null `eras_pos` with `no_eras > 0`, or an erasure position outside `0..NN`,
**before** the syndromes; valid input is unchanged. beta6 read `eras_pos` unchecked.

**Ported.** `fec/rs/mod.rs::decode_native_erasures` returns `None` for a position `>= NN` before the syndromes (it only refused `no_eras > NROOTS`); `decode_jt65_erasures` refuses such a position too, where it dropped it
silently (every caller passes `0..63`: nothing changes in JT65). The other conditions cannot occur through this API (`nroots` is the constant 51; a slice is not null; `u32` is not negative).

**Against beta11's own C** (`scripts/rs/build_oracle.sh`, `decode_rs.c` / `encode_rs.c` / `init_rs.c` from `git archive`, the int build): `tests/rs_erasure_oracle.rs` with `tests/fixtures/rs_erasures/{in,out}.bin`, 800 records
of eight kinds (clean, errors within and past the bound, valid erasures with errors, out-of-range positions on clean and on damaged words, 45-63 erasures, duplicates). **Before the change 100 of 800 differ**
(an out-of-range erasure on an error-free word: the C refuses, the port returned the word); after, 0. Run against **beta6's** `decode_rs.c` the same input does not come back at all: an out-of-range position
on a damaged word is an out-of-bounds index there, which is what the check is for. JT65 tier A+B unchanged.

## A4: JT65 VHF `OOO` (`decoder_callbacks.f90`) — not applicable, nothing ported

beta11 appends ` OOO` to a decoded JT65 message only when `bVHF && nflip == -1 && sync >= minsync`. This crate's JT65 is HF only (`jt65/hint.rs`: "`nflip` is 1. HF JT65 has one sync pattern"; `jt65/averaging.rs`:
the `nflip` sync-type test is not ported; no JT65B/C, no `bVHF`), so the condition cannot be true. (`msg/jt72.rs`'s `OOO` is the unpacker's `c3 == "OOO "` free-text form, a different thing.) No code, no test.

## A3: JTTY's fixed search channels (`39c908026`, `51d4d2a56`, `73bd04940`; ported)

**Read in full** (`git diff v3.3.0-beta6 v3.3.0-beta11 -- lib/jtty`, 546 lines of `jtty_mdecode.f90` and the rest). **What changes results: one thing**: `nchan = max(2, min(16, nint((nfb-nfa)/300)))` side channels tile `nfa..nfb`
(`rjtty` has 200-2800 Hz: nine of 289 Hz), channel `k` at `fc = nfa + (2k-1)*fwid`, `fwid = (nfb-nfa)/(2*nchan)`, searched `fwid + 10` Hz either side ("a signal just over a boundary is found at its peak"); rc1 and beta6 had two, 1350 and
1650 Hz +-150. **What does not** (class C, not ported): the analytic-signal and sync-surface caches, the per-column peak cache (`refresh_peak_columns`: `maxloc`'s ties kept), `jtty_frequency_mixer` (an oscillator that
"retains `twkfreq`'s accumulated oscillator rounding"), `merge_two_predecessors` in the TBCC list decoder (guarded against rounding ties), `peakup`'s unused `xnorm` and `c1=0`, `normalize_serials`'s slice, the `sync-gate` /
`symerr-gate` debug lines (the symbol-error gate is reported only: "genuine and false decodes overlap at every value").

**Measured before porting** (2026-11-29, `scripts/jttysim/boundary_sweep.sh`; `CQ K1ABC CQ`, -16 dB, 10 noise realisations at each of 17 carriers from 1100 to 1900 Hz, 170 recordings). Both `rjtty` built from `git archive`
(`JTTY_TARGETS="sjtty rjtty" JTTY_TAG=<tag> scripts/build_jttysim.sh ../WSJT-X <dir>`; the script now takes `JTTY_TARGETS`, and the CMake the crc C++ files only where the tag has them):

| decodes of 170 | `ftol` 50 | `ftol` 1000 |
|---|---|---|
| beta6 `rjtty` | 52 | 74 |
| this crate before | 52 (carrier by carrier the same) | 75 |
| beta11 `rjtty` | 73 | 85 |
| **this crate after** | **73 (carrier by carrier the same)** | 86 |

The gain is at carriers away from 1350 / 1650 Hz (1100: 0 -> 2, 1190: 0 -> 4, 1802: 0 -> 4, 1900: 0 -> 7 of 10 at `ftol` 50). The +1 at `ftol` 1000 (1900 Hz: 9 against 8) was there before the change (75 against 74, same carrier):
it is not this port's. On the vendored recordings (the real sample, 15 `sim/` and mix files, `ftol` 50 and 1000) beta6 and beta11 print the same messages, frequencies, DTs, SNRs and error counts in 30 of 30 runs, only the debug `ichan` column
differing in 5 (those are at -8 dB, far from the edge).

**Ported.** `jtty/rx.rs` `channels()`: `SideChannels::Upstream` is the tiling above (`UPSTREAM_CHANNEL_WIDTH_HZ` / `UPSTREAM_MAX_CHANNELS` / `UPSTREAM_MIN_CHANNELS` / `UPSTREAM_CHANNEL_OVERLAP_HZ`); channel-0-only
(`Params::embedded`) is untouched. Tests: `edge_recordings_decode_as_beta11s_rjtty_does` (new; `golden/jtty/edge/`: six recordings, four that only beta11 decodes; **fails without the change**, passes with it);
`upstream_sample_recording_precision`: the known phantom `4>-P'` is on channel 6, as `rjtty`'s `ichan` column says; the tier-C-style `sweep_recall_matches_upstream_cell_by_cell` now reads `UPSTREAM_RECALL.tsv` made by beta11's `rjtty`
(`scripts/rescore_jtty_sweep.sh`; two cells of 18 differ from rc1's: `awgn` -15 dB 17 -> 16, `mid_moderate` -16 dB 7 -> 5, and this crate gives the beta11 numbers). `tests/jtty_boundary_sweep.rs` is the port's side of the wide measurement
(`#[ignore]`, `JTTY_SWEEP_DIR`). **Not measured here:** the embedded profile (channel 0 only, unaffected by construction), and the cost of nine side channels on a Pi (the host default now searches nine surfaces' worth of bins where it had two:
`jtty_band_scan` prints the cost, not run for this change).

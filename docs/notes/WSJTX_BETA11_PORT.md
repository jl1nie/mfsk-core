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
| `t3` (synthetic: Type 3 + a -27 dB `W1AW`) | `W1AW FN31` at -27 dB **appears** | consistent with **A2** (`wspr_noncoherent.c`, the fifth metric trial for WSPR-2, `b7cf7fdf7` / `184381a6f`); not isolated |

(An earlier quick comparison that ran the cases without the seeded tables and synthetic recordings showed 12 differing: that was the harness, not beta11.)
B3 (`f28bd7b43`, one C packer, malformed messages refused) has no golden case: it shows in `wspr_pack_rc1.tsv`-style packing fixtures.

**Sizes.** B2: remove the per-pass `shift_window` (one line) and rebuild `f_e45`, `far_e10`, `far_B_e10` from beta11. A2: `wspr_noncoherent.c` is 267 lines
(`wspr_fading_soft_metrics`, shared tone correlations) plus its place in `wspr_decoder.c` (1 452 lines, the decoder moved out of `wsprd.c`); `t3` is its test. B3:
`lib/wsprd/wspr_pack.c` against `msg/wspr.rs`. The WSPR golden (`wsprd_beta6`) is rebuilt from beta11 once these three are in.

# `grid_rr73`: does it let phantoms through? (2026-12-20)

The divergence was accepted by the maintainer on 2026-12-20 (#809 merged, CI #1909 green); this note is the measurement
that the review asked for.

`grid_rr73` (#781, off by default) adds a-priori pass 13 (`... RR73` with RR73 as the grid 32373) and one more
message in FT8's a7 and a8 lists. It is a divergence from every WSJT-X version, so the question is whether the
extra hypotheses accept a message that is not there. Each run below decodes the same slots with the switch off and
on, with a **wrong** hint pair (`K1ABC`, `W9XYZ`) at the signal's frequency (`freq_hint`), so the heavy hypotheses
are allowed to run. Counters in a scratch copy of the code showed how often pass 13 was reached and run.

| set | slots | pass 13 reached / run | results, off vs on |
|---|---|---|---|
| FT8, `ft8_sweep` corpus (AWGN + `ccir_*`, -26..-15 dB) | 880 | 19 062 / 1 657 | identical (recall 433 / 433, 0 unexpected) |
| FT4 `ft4_u1`, FST4 `fst4_u1` 15 / 30 / 60 s | 4 x 384 | 113 / 64, 134, 246, 383 (all run) | identical (recall 200, 177, 179, 146; 0 unexpected) |
| FT8 noise | 600 | 20 786 / 781 | identical, 0 decodes |
| FT4 noise (`sync_min` 0.2, 100 candidates) | 600 | 4 670 / 186 | identical, 0 decodes |
| FST4-15 / 30 / 60 noise (same) | 480 / 360 / 240 | 11 982, 9 938, 5 748 (all run) | identical; 9 / 10 / 5 decodes in both, 11 of them name the hint pair (other passes' phantoms, not new) |
| FT8 a7 + a8 lists, noise, previous cycle `K1ABC W9XYZ -10`, 3 hints (the pair, another MyCall, a `/R` DX call) | 300 x 3 | grid message evaluated 900 times each in a7 and a8; a7's best fit 9 times, none accepted | identical, 0 decodes |
| same, corpus signals at -17, -19, -21, -23, -25 dB | 400 x 3 | 1 200 each; best fit 0 times | identical (206, 206, 208 decodes) |

Not measured: FST4-120 / 300, FT4 / FST4 beside a signal other than the corpus' own messages, noise that is not white
Gaussian, the benefit of the switch (the contributor's recordings and the test of `ft8_list_decode.rs`). At the FT4 and
FST4 defaults (`sync_min` 1.2) almost no noise candidate reaches the a-priori rung (3 to 20 visits in a run), so
those noise runs use `sync_min` 0.2 and 100 candidates, which is looser than any caller's default.

The guard in the tree is `tests/grid_rr73_guard.rs` (smaller runs of the same shape: same results, no pass 13).

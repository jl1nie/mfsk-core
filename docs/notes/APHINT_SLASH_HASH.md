# `ApHint` and `/P`, `/R`, `<CALL>`

The host half of #812. Upstream was read at WSJT-X v3.3.0-beta13 (`4f5ace673`); `ft8b.f90` and `ft8apset.f90` are
unchanged in beta14 (#816). First written on the branch `feat/aphint-slash-hash` (`bc0b83ae`), ported onto `main`
after #810 and #819.

## Upstream

- `CALL/P` is a standard call sent as type 2 (`i3 = 2`, the flag after the call set); `/R` is type 1 with the flag; a call
  such as `JA1ABC/1` is non-standard (type 4, or a 22-bit hash when a standard station replies to it).
- `ft8b` (`lib/ft8/ft8apset.f90`): `MyCall HisCall RRR` is packed, a non-standard MyCall as `<MyCall>`, and must come out
  as `i3 = 1`, else AP types 2 and up are skipped. So it locks `/R` and a hashed MyCall (#819 does this in the QSO
  context) and gives up for **`/P`** and for a non-standard HisCall.
- FT4 / FST4 (`ft4_decode.f90`, `fst4_decode.f90`): no brackets, `i3 = 1` only: no `/P`, no non-standard MyCall.
- `ft8var` (`lib/ft8var/ft8apsetvar.f90`, multithreaded decoder, off by default): `i3 = 1` or `2`.

## What changed

- `ApHint::build_bits`: `/P` and `/R` set the flag (`ApCall`, shared with the cells flow's `ApContext`), `/P` locks
  `i3 = 010`, `<CALL>` locks the call's own hash. Before, such a call locked `i3 = 001` and nothing of the call.
- A call with no 28-bit form locks nothing; two calls no message carries (a hash beside a suffixed call, `CQ` then a
  hash, `/R` with `/P`) lock neither. A hypothesis that locks nothing is no AP pass.
- `ApHint::hashed_calls_hold`: the FT8 validator checks a locked hash by its 28 bits (the text is `<...>`). A
  consistency check, not an independent test of the call: the hash is 22 bits.
- FT4 / FST4 / Q65: `/P` and hashed calls are dropped from a caller's hint (`i3_1_calls_only`); upstream Q65 builds
  its AP by `ft8apset` too. A hint whose calls all drop keeps no grid or report.
- FT8's a8 list decoder now runs for a `/P` QSO that has a `qso.his_grid` (the hint has its calls; `ft8_a8d.f90`
  does not depend on `apsym`). Noise guard: `list_decoders_find_nothing_in_noise` with a `/P` DX call. The review of
  this change measured, -22 dB, 16 slots with the grid: 0 -> 16 and 1 -> 16 decodes (2 and 3 of them from a8).
- `qso_hint`, FT8 only: a `/P` partner or `/P` MyCall runs the AP (**a divergence**, marked in `decoder/frame.rs`).

## Measured

`tests/ap_slash_hash.rs`, FT8, AWGN (SNR in 2 500 Hz, not calibrated to WSJT-X), -22 dB, the same 16 slots without and with:

| case | without | with |
|---|---|---|
| `JA1ABC/P K1XYZ FN42`, `ap_hint` both calls | 0 | 12 |
| `<JA1ABC/1> K1XYZ FN42`, `ap_hint` both calls | 2 | 13 |
| `JA1ABC/P K1XYZ FN42`, QSO context, MyCall `JA1ABC/P` | 0 | 14 |

No other decode from the signal slots, and none from noise in the same test.

On `main`, 32 seeds, `ap_hint` with the DX call alone, `/P` prototype: `CQ JA1ABC/P PM95` 4 -> 28,
`K1ABC JA1ABC/P -10` 6 -> 13; 1 000 noise-only slots: no row naming the hinted call.

## Not done

- Type 4 locks (`CQ JA1ABC/1`, `<HisCall> MyCall RR73`).
- A `/R` message is still dropped by FT8's default filter outside a contest (`ft8b.f90`), hint or not.
- The blind CQ pass for a `/P` CQer stays `i3 = 001`.
- Tier C. A noise measurement for FT4 / FST4 (their `/P` and hash are dropped, so no new lock there).
- No board run. The boards' AP is `ApContext` (#810); `embedded-shared`'s FT4 path builds an `ApHint`, which keeps
  `i3 = 1` calls only.

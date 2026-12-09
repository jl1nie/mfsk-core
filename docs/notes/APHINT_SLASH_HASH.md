# `ApHint` and `/P`, `/R`, `<CALL>`

What `ft8b` (WSJT-X's default FT8 decoder) and the opt-in `ft8var` do with a `/P` or non-standard call in the AP,
what `mfsk-core` did, what was measured, and what changed. Issue #463 (ft8md not ported), #786.

## Upstream, read at v3.3.0-beta13 (`4f5ace673`)

- A callsign ending in `/P` is a standard call sent as Type 2 (`i3 = 2`, the flag after the call set); `/R` is Type 1 with
  the flag; a call such as `JA1ABC/1` is non-standard (Type 4, or a 22-bit hash when a standard station replies to it).
- `ft8b` (`lib/ft8/ft8apset.f90:44-57`): the dummy message `MyCall HisCall RRR` is packed, with `MyCall` as `<MyCall>` when
  it is not a standard call (`:46`), and must come out as `i3 = 1`, else the AP is given up (`apsym(1)`, `apsym(30)` stay 99,
  `ft8b.f90:333-335` skips every `iaptype >= 2`). So `ft8b` **locks a `/R` call and a hashed non-standard MyCall** (Type 1),
  and gives up for **`/P`** (`i3 = 2`) and for a non-standard HisCall (Type 4). Every AP type fixes the type bits to 001
  (`ft8b.f90:348-350`).
- FT4 / FST4 (`ft4_decode.f90:179-184`, `fst4_decode.f90:379-384`): `MyCall HisCall RR73` is packed with no brackets and the
  AP is given up unless `i3 = 1`: no `/P`, no non-standard MyCall.
- `ft8var` (`lib/ft8var/ft8apsetvar.f90`, "Use multithreaded FT8 decoder", default off): `i3 = 1` or `2` accepted, the
  type bits follow the suffix (`aptypebitsmy`, `aptypebitsdx`), templates for a non-standard MyCall
  (`apsymmyns*`, `<MyCall> HisCall ..`). The `/P` part is in `730110112` and `dee5ef90e` (2026-11-29/30), first in
  beta13; the non-standard templates are in v3.0.0.

## What `mfsk-core` did before

`ApHint` packed a call by `pack28`, which refuses `/P`, `/R` and a hash, and locked `i3 = 001` and the flag 0 whenever a
call was named. `qso_hint` offered MyCall's passes for a standard MyCall only, so a `/R` call and a non-standard MyCall,
which `ft8b` locks, were dropped. The AP validator rebuilt the message with an empty hash table, so a locked hash came back as `<...>`.

## Measured before the change (probe, not kept)

FT8, one signal at 1 500 Hz, AWGN (SNR in 2 500 Hz, not calibrated to WSJT-X), 40 trials a cell, paired noise, hits of 40
at -22 dB, no decode that is not the transmitted message anywhere:

| signal | no hint | MyCall | both calls | DX call |
|---|---|---|---|---|
| `JA1ABC K1XYZ FN42` | 3 | 6 | 34 | 13 |
| `JA1ABC/P K1XYZ FN42` | 1 | 1 | 1 | 1 |
| `CQ JA1ABC PM95` | 12 | 12 | 30 | 30 |
| `CQ JA1ABC/P PM95` | 4 | 4 | 4 | 4 |
| `<JA1ABC/1> K1XYZ FN42` | 3 | 3 | 3 | 15 |

The hint did no harm for `/P` (the same hits with and without), and gave nothing. With a temporary patch that locked the
hash and let the validator pass `<...>`: `<JA1ABC/1> K1XYZ FN42` 3 / 10 / **36** / 15. These tables are not reproducible from
the tree; the kept test is `tests/ap_slash_hash.rs` (16 slots, the same with and without: `/P` 0 -> 12, hash 2 -> 13).
Not measured: Type 4 messages (`CQ JA1ABC/1`, `<K1XYZ> JA1ABC/1 RR73`), whose layout `ApHint` cannot express; fading.

## What changed

`msg::ap::lock_call` (`/P`, `/R`, `<CALL>`), `pair_packs` (two calls no message carries lock neither: a hash beside a
suffixed call, `CQ` then a hash, `/R` with `/P`; `packjt77_grammar.f90:905-918`), `ApHint::build_bits` (flag, `i3 = 010`
for `/P`, `i3` locked only when a call is), `ApHint::hashed_calls_hold` (the validator's consistency check of a hash by its
28 bits; not an independent test, the hash is 22 bits), `ap_bits_for` (FT4 / FST4: `i3_1_calls_only`), `qso_hint` (FT8: a
`/P` partner, a non-standard MyCall by its hash; FT4 / FST4: `/R` only), and a hypothesis that locks nothing is no AP pass.
Tests `tests/ap_slash_hash.rs` (the locked bits equal `pack77`'s; the pair rule; recall at -22 dB with a `/P` and a
hashed call; noise, and a standard signal hinted as another suffix or hash, make no other message), `ap_tests` in
`decoder/frame.rs`, `i3_1_only_tests` in `msg/pipeline_ap.rs`.

## Not done

- Type 4 locks (`ft8var`'s `apsymmynsrrr`, `<HisCall> MyCall RR73`: what a standard partner sends to a non-standard MyCall);
  with a non-standard MyCall the RRR / RR73 / 73 passes lock Type 1 `<MyCall> HisCall RRR`, which is `ft8b`'s and which
  nobody sends, so they can only waste a pass.
- A hash table (the hash is the call's own; a table is needed to print it, not to lock it).
- The blind CQ pass for a `/P` CQer (it stays `i3 = 001`, as `ft8b`'s).
- The FT8 boards (`ApContext` locks standard calls only) and the FT4 board path (`embedded-shared`'s `ft4_rx.rs` builds an
  `ApHint` of its own call; FT4 keeps `i3 = 1` only, so a `/P` MyCall locks nothing there, as upstream): nothing built or flashed.
- Tier C; a precision test for FT4 / FST4 through `ApHint` (their `/P` and hash are dropped, so there is nothing new to guard).

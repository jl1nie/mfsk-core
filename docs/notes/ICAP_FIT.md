# FT8 and FT4 in ICAP's app window: what the cells flows cost, measured

ICAP (icap-sdk) loads an app as one image linked at 0 and relocated by `R_ARM_ABS32` entries alone (`tools/mkapp.py`; a
`MOVW`/`MOVT` pair is refused), into a code window of 76 KiB (IC-9700) or 80 KiB (IC-705), with the data region beside it: 296 KB
(IC-9700) or 240 KB (IC-705). The audio is 8 kHz and arrives a block at a time. Q65.APP fits as one relocatable image of 74 864 bytes
(`docs/reference/EMBEDDED.md`, "A loadable app"); its C shell is about 22 KB, which leaves a decoder about 54 KB of code.

This note records what the FT8 window path and the FT4 cells flow cost against those numbers, and what each change moved. Nothing
here has run on a radio: the numbers are a Cortex-M33 under QEMU for the heap and an armv7a link for the code.

## How it is measured

- **Code**: `embedded-poc/armv7a-size/run.sh` builds one `probe` entry per flow as a `no_std` staticlib for `armv7a-none-eabihf`
  (`opt-level = "z"`, LTO, `-Cpanic=immediate-abort`, `-Ctarget-feature=+no-movt`: Rust's `-mword-relocations`), links it at 0
  with `--gc-sections`, and prints `.text` + `.rodata` and the relocation types. The FFT planner is a stub (the app brings its own),
  the allocator and the panic go to the host (`host.s`: an allocator that returns null lets LLVM delete everything after the first
  allocation, and the image comes out small).
- **Heap**: `embedded-poc/rp2350-qemu/run.sh measure` runs the FT8 window path on `qso3_busy` at 8 kHz on a Cortex-M33 under QEMU,
  the audio fed as a sliding window (at most 4 800 samples held), with a counting allocator: the peak after the producer, after the
  search, with the worker ready, and over the whole decode.

## FT8, window path (`CellsOptions::p0_window`, 200-3000 Hz, 8 kHz)

| | heap peak | after the producer | after the search | decodes | instructions |
|---|---|---|---|---|---|
| 0.17.0 + unreleased (2026-12-03) | 279 KB | 221 KB | 279 KB | 12 | 193 878 552 |
| bounded selection, `into_store` | **223 KB** | 221 KB | 221 KB | 12 (the same) | 193 400 857 |

What the 279 KB was: the store (`HalfDbCells`, 167.6 KB for 200-3000 Hz, proportional to the band), the producer's FFT and frames
(about 46 KB, plus the caller's 9 KB audio window), and the search's temporaries on top of both: a score per position (54 KB), every
position above a histogram's cut (about 3 600 of 16 bytes, 58 KB), the stable sort's scratch, and the merge's copy of every part.
The search now keeps the best `keep_raw` (3 600) in a bounded heap of 6-byte entries (21.6 KB) and merges the parts without a copy,
and the harness frees the producer before the search (`CellsProducer::into_store`). The peak is now the producer's phase: the store
plus the producer's buffers. Narrowing the band shrinks the store in proportion.

Code, the same build at both rows (2026-12-03): `ft8w` 86 429 bytes (`.text` 67 788, `.rodata` 18 641), with the decodes'
text 86 697; `ft4c` 72 581, with the text 72 493 (the decoders already call `unpack77` inside, for the plausibility checks). No
`MOVW`/`MOVT`. Both are above the 54 KB a decoder has.

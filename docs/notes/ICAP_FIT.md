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

## FT4 at 8 kHz (`Ft4Rate::Hz8000`, 2026-12-03)

The FT4 cells flow ran on 12 kHz audio only. At 8 kHz a symbol is 384 samples, and the row transform is 768 points
(`engine::dsp::fft_mixed_768_sc16`: 128 x 6, gain 1/128, as the 1152-point one). The store's grid does not change: a bin is 10.42 Hz
and a row is 24 ms at both rates, so the store, the search and a candidate's rows are the same code. The SNR periodogram
(`Ft4SavgBuilder::with_nsps(384, ..)`) has the same 5.208 Hz bins, 768 of them. A candidate's decode reads the slot through
`Ft4Audio` one symbol at a time: 16 symbols for the refinement and 103 for the spectra. So a receiver can keep the slot on SD or in
SDRAM and give the decoder the symbols it asks for.

| measured on the host | 12 kHz (`p0`) | 8 kHz (`p0_for(Hz8000)`) |
|---|---|---|
| WSJT-X sample (resampled to 8 kHz with `resample_to_8k`) against `jt9`'s 14 | 9, no phantom | **10**, no phantom (`W9JA PY2APK RRR` also decodes) |
| noise only, 10 000 slots, gate `> 10`: plain / own-call AP | 0 / 1 (FT4 design note section 21) | 1 / 4 |
| the same at gate `> 11` | 0 / 1 | **0 / 2** |
| the WSJT-X sample, decodes at gate `> 10` / `> 11` / `> 12` | | 13 / 13 / 12 (with the three above 2 700 Hz) |
| heap peak, the slot streamed in 100 ms blocks, the worker reading through `Ft4Audio` | | 161 kB (153 kB at the end of the capture; store 86 kB for 7.5 s) |
| image (`armv7a-size`) | 73 525 B (72 581 before the rate was a parameter) | 73 541 B |

The 8 kHz preset is `p0` with `nsync > 11`. The one plain phantom at `> 10` (seed 824) is an OSD decode with 41 hard errors at
`nsync` 11. The heap peak is the host's, with rustfft's plans for the 768- and 1 536-point transforms. A board's planner, and a
store cut to its band, give less; that has not been measured on a target. The subtraction (`subtract_fixed_blocks`) is 12 kHz only,
and P0 runs none.

## The FFT in the image (`engine::fft::BuiltinPlanner`, 2026-12-03)

The rows above stub the FFT (the app brings its own). An ICAP app has no FFT library, so mfsk-core now has its own: `BuiltinPlanner`
(f32, `2^a x {1,3,5,9,15}`: radix-2 columns, a twiddle, direct short DFTs) and `BuiltinPlanner16` (the host's sc16 plans; each
`Plan*Sc16` is also an `Fft16` on its own). Measured with `armv7a-size`, the same build on the same day:

| | FFT stubbed | `BuiltinPlanner16`, all four sc16 plans (probe `fft-all`) | the one sc16 plan the flow needs (probe `fft`) |
|---|---|---|---|
| `ft8w` (2 560-point sc16 only) | 87 361 | 96 977 | **90 897** (+3.6 KB) |
| `ft4c8` (768-point sc16, 1 536-point f32) | 73 549 | 87 417 | **81 373** (+7.8 KB) |

`BuiltinPlanner16` chooses by length at run time, so all four mixed plans are linked (about 6 KB): an app that runs one flow returns its
one plan. The FT4 8 kHz golden through the built-in planners (`tests/ft4_cells_8k_builtin_fft.rs`, a build without `fft-rustfft`, run
by CI's cells-flow suite) decodes the rustfft run's 10 of 14, each with its DT and SNR within 0.05, 0 extra; the test holds those 10.
The noise-only guard has not been run on the built-in FFT (the f32 transform only feeds `snr_db`; the store and the decode gates come
from the sc16 rows, which are the host's plans bit for bit). The heap with the built-in planners has not been measured: the
1 536-point f32 plan holds about 15 KB of tables and 12 KB of scratch, the 768-point sc16 one its own tables. ft8w's stubbed size moved
from 86 429 to 87 361 between the two days' builds without a change to the FT8 code measured here; not investigated.

## Where the bytes are, and what came out (2026-12-03)

Attributed with the linker map and the kept relocations of the `armv7a-size` images (`--emit-relocs`: each anonymous constant to the
functions that load it) and `nm`; a one-off build with inlining off (`-Cllvm-args=-inline-threshold=-1000`, 135 KB, proportions only)
to see inside `probe`. Each change below leaves the results bit for bit, with the test that holds it:

| change | `ft8w` | `ft4c8` | held by |
|---|---|---|---|
| start (FFT in, one plan) | 90 897 | 81 373 | |
| the LDPC encoder (a decode's tones) reads `GEN_PARITY_PACKED` (u128 rows) instead of `GEN_PARITY`, 83 x 91 bytes = 7 553 | 84 872 | 74 012 | `packed_encoder_is_the_byte_matrix_encoder` (all four codes) |
| `BuiltinPlanner`'s twiddles in f32 (no f64 `sin` / `cos` / `rem_pio2`) | 84 496 | 71 764 | `builtin_f32_matches_rustfft`, `ft4_cells_8k_builtin_fft` |
| FT4's unpack check reads `unpack77_fields`, not the rendered text | | 70 394 | (`unpack77` is `unpack77_fields` + `to_string`) |
| FT8's `ft8b.f90` `/R` / `TU; ` drop reads `Wsjt77Fields::standard_pieces`, not a `String` | 82 406 | | `quirky_from_pieces_is_quirky_from_text` (300 000 payloads) |
| the unpack side builds its strings without `format!`; `Wsjt77Fields::render` (what `unpack77` returns) without `core::fmt` | 79 694 | 67 706 | `unpack77_text_digest_is_the_recorded_one` (640 000 payloads) |
| one set of LDPC edge accessors (`mn` / `nm` / `nrw`) over the NMS edge tables BP already links, each table field its own allocation | 78 592 | 67 944 | `accessor_tests::accessors_read_the_raw_tables` |
| `engine::trig`: under no_std, `sinf` / `cosf` are libm 0.2.16's without `rem_pio2_large` (std builds keep `f32::sin` / `cos`) | **75 888** | 65 328 | `port_is_libm_bit_for_bit` (every 7th f32 below 2^28·π/2, both signs, the branch edges) |
| FT4's unpack check is `unpack77_ok`: `unpack77_fields(.., no table).is_some()` without building a `String` (`unpack28`, the grids and the free text read through byte buffers both use) | 75 952 | **55 236** | `lite_is_unpack77_fields` (2 million random payloads, every 28-bit boundary in every call slot, type 4's CQ spellings; 11 mutants caught), `unpack77_text_digest_is_the_recorded_one` |
| FT8's verdicts (the accept, the ladder's AP validator, the cells AP rung) read `unpack77_lite` (`Fields77Lite`: the calls, the pieces and `is_plausible` in fixed 11-byte words on the stack) when the policy cannot reject (`MessagePolicy::CAN_REJECT` false: `DefaultPolicy`, the cells flows'); FT4 keeps `unpack77_ok` | 70 876 | 55 236 | `lite_is_unpack77_fields` (the lite form's calls, pieces and verdict are `unpack77_fields`' on the same payloads), the tier A+B suite |
| the QSO-context AP rung under its own feature `cells-ap` (`fixed-point` implies it); the probe builds `cells-flow` alone, as ICAP does (no `ApContext`, no `ap_rung_cells`, no AP sum-product BP) | 68 368 | 55 236 | by construction: the rung runs only with a context set (`cells_ap` and the whole suite run with `full,cells-ap`; no test runs the FT8 cells flow without it) |
| the lite verdict's callsign checks read the word's bytes: no `trim` (Unicode whitespace tables), no `split('/')` into a `Vec` (`is_valid_callsign` and the public functions unchanged) | `ft8win` 62 056 | 55 236 | `lite_is_unpack77_fields`, the `is_valid_callsign` unit tests |
| type 4's base-38 call unpacked with 16-bit steps on `u32` (`divmod38`), not `u64` `/` and `%` (no `__aeabi_uldivmod`) | `ft8win` 61 436 | 54 572 | `divmod38_is_u64_division` (10^6 values and the edges) |
| the two short stable sorts (the search's hard-sync order, the OSD attempts' rank) by `engine::small_sort::insertion_sort_by`, not `core`'s driftsort | `ft8win` 60 360 | 54 572 | `insertion_sort_is_stable_sort` |
| `Word::as_str` without UTF-8 validation (`Word::push` stores ASCII only) | `ft8win` 59 656 | **53 812** | `lite_is_unpack77_fields` |
| the search's best positions drained from the heap by `pop`, not `into_sorted_vec` (its `ptr::swap` of the 6-byte `Pos` linked `memmove`) | `ft8win` 59 104 | | the tier A+B suite (the FT8 cells goldens, `ft8_cells_bounded_selection*`) |
| `bp_step_select` `#[inline(always)]`: inlined where the cells worker asks for min-sum, the sum-product arm folds away (`bp_step_select`, 2 888 bytes, leaves the image; `platanh`, `tanh_approx`, `ensure_tanhtoc` stay: the OSD fallback calls them) | `ft8win` **57 644** | | the tier A+B suite |
| FT4's search drains its bounded heap by `pop`, written from the back, instead of collecting it and `sort_by` (the heap's key is the sort's order reversed, and total) | | 53 020 | `ft4_cells_decode_as_recorded`, the FT4 search's bounded-vs-full tests |
| `callok` and `unpack28_word`'s blank tests as byte loops, not `contains` (`memchr`) | `ft8win` **57 380** | **52 772** | `lite_is_unpack77_fields`, `unpack77_text_digest_is_the_recorded_one` |

The edge accessors cost FT4 238 bytes: the two BP algorithms (FT8's AP rung runs the sum-product, the cells flows NMS) give different
results, so only their tables could be shared, and FT4 does not link the sum-product's. `engine::trig`'s two functions are never
inlined: inlined into `ft4::cells::decode_slot_at` (through the Nuttall window) they cost 2.5 KB there, and one `cos` left on libm is
inlined whole into its only caller, large reduction included. `ft8win` is 70 680 after both.

FT4 does not take `unpack77_lite`: through it FT4's image was 4.6 KB larger than through `unpack77_ok` (the lite form keeps the
words the verdict reads, FT4's check needs only whether the bits unpack). After the FT8 row, `ft8win` is 65 712, and **63 252** without the AP rung (`cells-ap`, the next row), **57 380** after the rows below it (`ft8w` 64 100 before the last row; without the OSD, `ft8n`, 45 804); FT8 with no text at
all (no verdict) would be 56 004, so what is left of the text is the verdict itself (`is_plausible_call` 1.5 KB, `call28_word` 1.2 KB).

**FT8 without the OSD** (2026-12-03, probe `ft8n`: `OsdOptions::Off`, no `mfsk-core/osd`, no AP): **52 064** (`.text` 44 376,
`.rodata` 7 688), 11.2 KB less than `ft8win` (63 252). With the 19.3 KB C shell assumed above, 71.4 KB: inside both windows. What it
costs, on the 22 recordings of `ft8_lib_jt9_beta6.tsv` (402 jt9 decodes; `pi3_sweep cells:o:c30,k<K>,p<P>`, host):

| window path | hits of jt9's 402 | not in jt9 |
|---|---|---|
| `p0_window` (OSD capped at 6) | 270 | 2 |
| no OSD | 260 (-10, -3.7 %) | 1 |
| with one subtraction pass, OSD 6 / none | 316 / 297 (-19, -6.0 %) | 7 / 3 |

Not measured: the AWGN threshold without the OSD (tier C; the corpus is generated, not in this checkout).

Turning inlining or unrolling off for the whole image does not help (2026-12-03, `EXTRA_RUSTFLAGS` of `run.sh`, before the FT8 row):
`-Cllvm-args=-unroll-threshold=0` and `-Zinline-mir=no` change nothing (`opt-level = "z"` already keeps both down), and
`-Cllvm-args=-inline-threshold=0` makes `ft8win` 70 744 -> 71 716 and `ft4c8` 55 236 -> 56 180 (calls kept, constants no longer
folded). What helps is `#[inline(never)]` on the one function a single caller would take whole, as for `engine::trig`.

The last row is FT4's largest: with no text built, the image drops `unpack28_h` and the rest of the rendering, `String` and its
UTF-8 checks and `trim` (`.text` 58 880 -> 51 660), and 2.9 KB of `.rodata` (6 448 -> 3 576): 10.1 KB in all. With the
text rendered in the image (`text`, a caller that shows it) FT4 is 69 264. FT8 cannot take the same cut: its plausibility checks
read the calls' text (`standard_pieces`); the next row reads that text from stack words instead.

No `core::fmt` is left in either image. With the text rendered in the image (`text`): `ft8w` 80 766, `ft4c8` 69 342.

`ft8w` drives `decode_block_cells_with`, whose options are a run-time value, so it carries the subtraction passes (`ft8dec_sic`) as well:
it is the window path and the late path. `ft8win` drives the window path alone, as `rp2350-qemu` does: **74 482** (75 530 with the
text). The subtraction is 5.2 KB.

What is left, largest first (`ft8w`, after the above): the flow's own code inlined into the entry (the producer, the search, the
driver: about 13 KB), `unpack77_fields` with `unpack28_h` and the plausibility checks (about 9.5 KB, its tables 2 KB), BP (NMS 1.6 KB
with 3.4 KB of edge tables, and the AP rung's sum-product, 1 KB with 1.2 KB of tables), the OSD (2.9 KB, its column table 2 KB, the
fallback 1.2 KB), the 2 560-point FFT 1.6 KB, the encoder 1.4 KB. icap-sdk's FT8.APP (below) does the same work in about 32 KB of C.

## For comparison: icap-sdk's own FT8.APP (2026-12-03)

`apps/ft8` (`ft8dec.c` around ft8_lib, MIT; built with `sh build.sh compile`, arm-none-eabi-gcc 12) is one image of 61 196 bytes on the
IC-705 (`.text` 56 484 + `.rodata` 4 540; `.bss` 12 724) and 56 104 on the IC-9700. Its decoder is `ft8dec.o` 19 812 bytes plus the
ft8_lib objects it links (`message` 7 065, `constants` 2 235, `text` 1 722, `port` 736, `crc` 272): about 32 KB, with the message
unpacking. The app shell (`digiapp.c`) is 19 342. What the decoder does, from `ft8dec.c`'s header and `ft8_tune`: 300 candidates,
BP then OSD (order 1 and pairs among the 60 least reliable bits), a retry with interpolated tone powers, three passes with
subtraction streamed from the SD capture, SNR. No a-priori decoding. So a decoder with subtraction and OSD fits in about 32 KB of
Thumb-2/ARM C; `ft8w` is 86 KB for the window path without subtraction.

## What is not done

- 54 KB is not ICAP's limit; it is the app window (IC-9700 76 KiB, IC-705 80 KiB) less about 22 KB for the app's C, measured on
  Q65.APP (FT8.APP's shell, `digiapp.c`, is 19 342 bytes). The real test is the decoder plus its own shell against the window, and
  that shell is not written.
- FT4 at 8 kHz is 55.2 KB with no text in the image; FT8 is not under 54 KB. The decoders call `unpack77` inside (the plausibility checks), so leaving the text to the caller saves
  nothing: `ft8w` and `ft8w,text` differ by 268 bytes. The next cut has to come out of the decoder itself (the plausibility checks
  without strings, the ladder's rungs a target does not use), measured one change at a time with `armv7a-size`.
- Nothing here has run on an ICAP radio or on an armv7a target. The heap numbers are a Cortex-M33 under QEMU (FT8) and the host (FT4).

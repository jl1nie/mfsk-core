# rp2350-qemu: the FT8 cells flow's window path on a Cortex-M33

The RP2350 (a Raspberry Pi Pico 2) has two Cortex-M33 cores (single-precision FPU, DSP extension), 520 KB of SRAM and no PSRAM. QEMU has no RP2350 machine, but
`mps2-an505` is a Cortex-M33 with the same instruction set: this crate builds the library for `thumbv8m.main-none-eabihf` without `std`, runs one slot through the
cells flow **as the CoreS3 app drives it** (`CellsProducer` -> `search_cells` -> `merge_cells_parts` -> `CellsWorker::decode_candidate_hs` -> the deferred OSD pass;
not `decode_block_cells_with`, which builds the whole band in one call for the host), and prints what the run decoded, the **peak heap**, and the **instructions**
(a TCG plugin, `tools/insncount.c`). No time: QEMU does not model the core's clock, caches or flash; instructions divided by an assumed throughput is the estimate
(`docs/notes/P1_P2_DECODER_DESIGN.md` section 0).

```sh
./run.sh fit        # RAM 512 KB, heap 360 KB: does it fit a Pico 2
./run.sh measure    # RAM 2 MB: the peak is printed whatever it is
FRONT=f32 ./run.sh measure   # the front end's 2560-point FFT with an f32 inner kernel (microfft)
```

Measured 2026-12-01 (`qso3_busy`, `p0_window`, the library's software i16 FFT, `microfft` for the f32 planner that the window path never asks for):

| | front end i16 | front end f32 |
|---|---:|---:|
| decodes | the host's 11 messages (`embedded-p0 window`) | the same 11 |
| peak heap, **slot audio included** (240 KB at 8 kHz) | **514 KB** (527 204 B); without the audio 280 KB | the same within 0.1 % |
| instructions | 232.3 M | 198.4 M (-14.6 %) |
| i16 FFT kernel, 256 points | 49.7 k instructions | f32 `microfft::cfft_256`: 18.2 k |

The window path makes **92 i16 2560-point FFTs and no f32 FFT**: the front end is integer, the back end (LLR, BP, OSD) f32. The ten inner 256-point FFTs of each
2560-point transform are the part that moves to f32; the outer stage is f32 in the library already.

**Does it fit a Pico 2 (520 KB SRAM)?** With the whole slot held, no: `CellsProducer::finish(&audio)` reads the slot from its start, so the slot's 240 KB (8 kHz) sits beside the 172 KB cell store: **514 KB** of heap. With the producer fed a **sliding window** (`advance_window` / `finish_window` / `first_needed`, blocks of 800 samples as a CoreS3 chunk), the audio held is at most 4 800 samples (9 KB) and the peak heap is **280 KB**; `./run.sh fit` (heap 360 KB, RAM 512 KB) runs and decodes the same 11 messages. (A first version of this note said 280 KB for the whole-slot flow: that figure left the audio out of the count.) Instructions: 251.6 M with the window against 231.1 M with the whole slot (+3.6 M the producer; about 14 M sits in the code after it and is not explained); the front end's f32 kernel takes 14.6 % off.

256-point FFT kernel, instructions each (M33, QEMU, `RP2350_BENCH`, a fresh input every time, the refill subtracted): library i16 46 385; CMSIS-DSP `arm_cfft_q15` 18 552; CMSIS-DSP `arm_cfft_f32` 17 659; microfft f32 16 271. CMSIS-DSP (`cmsis/build.sh`, clang, Apache-2.0, not vendored) does not beat the pure-Rust f32 kernel on the M33, so it is not used. Cycles are not known: the Cortex-M33 TRM (r1p0) has no per-instruction timing table (checked 2026-12-01: in-order pipeline, limited dual issue of 16-bit pairs, FPv5 single precision with fused MAC, DWT `CYCCNT` / `CPICNT` / `LSUCNT`), so the order of the kernels in time is for a board to say.

Not measured: a Pico 2's time (no board), the late path, CMSIS-DSP's q15 (SIMD) against this Rust i16 kernel (it could reverse the comparison), 60 slots with an
f32 front end (one slot here).

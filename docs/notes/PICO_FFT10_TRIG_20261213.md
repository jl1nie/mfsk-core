# Pico 2 W: `fft_10` recomputed its twiddles on every call (2026-12-13)

**Symptom.** `rp2350-wifi` at `554fc1b4` (FT4 added, `rx::Slotter`) lost about 20 % of the IC-705's audio packets (`lost` ~150 a slot, 13-14 KB/s of 17.2)
where `1749c342` lost 2-3 a slot. `Slotter::push` took ~10x as long.

**Cause.** `fft_mixed_2560_sc16::fft_10` made its ten twiddles `w^k` with `trig::cosf` / `sinf` on every call (20 trig calls; the Cortex-M33 has no
double FPU, so each is ~11 us in soft double), and the front end calls it 256 times a transform. At `1749c342` the optimiser inlined `fft_10` into
`F32Plan2560::process` and hoisted the constant-argument trig out of the loop (6 us a column). At `554fc1b4` the image had grown (FT4) and `fft_10` stayed a
call: 228 us a column. No source of the library or of `F32Plan2560` changed between the two commits (`git diff 1749c342 554fc1b4 -- mfsk-core/src` is the FT4
worker only), which is why reading the diff found nothing.

**How it was found** (bisect by measurement, in this order):

| step | result |
|---|---|
| bisect `1749c342 .. 554fc1b4` on the board, dummy load | the loss starts at `554fc1b4` (app changes only) |
| `feed()` split | `est.push` 13 ms in both; `slotter.push` 520-620 ms -> 5.7 s |
| XIP counters around `push` | misses equal (~0.4 M); accesses 54 M -> 555 M: **10x the instructions**, not slower ones |
| `rp2350-pico` (library only, no Wi-Fi, no embassy) | producer 542 ms: the library is fine; a spinning core 1 adds only +14 % |
| `rp2350-wifi` `bench` build (recorded slots, no Wi-Fi) | 527 -> 5 717 ms: reproduces without the radio |
| `F32Plan2560::process` split | first half 251 -> 204 ms; **the `fft_10` half 144 -> 5 376 ms** (92 transforms either way) |

**Fix.** `twiddles_10()` makes the table once; `fft_10_with(x, &w)` uses it; `fft_10` stays as the one-shot (it makes the table per call). `Plan2560Sc16`
holds the table. `rp2350-wifi` and `rp2350-pico` call `fft_10_with`. The arithmetic is the same operations on the same values, so the output is bit for bit
the old one (tier A+B green, 198 test binaries ok).

**After** (Pico 2 W, `bench/v2heap10.raw`, 15 s windows): `advance_window` 494 ms (`1749c342`: 527 ms, `554fc1b4`: 5 716 ms). On air (IC-705, 7041 kHz, 3 min):
17 KB/s, `lost` 17..36 cumulative over the first four reports instead of ~150 a slot.

**Not done.** `embedded-poc/embedded-shared/src/esp_dsp_fft.rs` (CoreS3) and `rp2350-qemu` still call `fft_10` per column: not built or measured here. The same
trap is possible on Xtensa (its image, its inlining); check before relying on it. The 1152- / 768-point plans build their twiddles once per plan (not affected).
A change that grows the image can move such a hoist again: a per-call `trig` in an inner loop is a latent cost wherever it is.

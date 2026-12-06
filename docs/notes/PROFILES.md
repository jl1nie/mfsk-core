# Profiles: which implementation, OSD and SIC options for which class of hardware

**What this is.** A design note on the *variants* to build: for four classes of hardware, which decoder flow, which OSD option and which SIC option each gets, and what of that exists today.
It is **not** a performance claim. Only the ESP32-S3 (CoreS3) has been measured (`ESP32S3_TWO_CORE_BEHAVIOUR.md`, `FT8_WINDOW_AND_COARSE_DESIGN.md` sections 28-30, `S3_CELLS_IMPLEMENTATION_PLAN.md`);
there is no Cortex-A9, Raspberry Pi 3B or Pi 4+ here, so no figure below for those classes is a measurement, and none should be quoted as one. Where a cell says "not built" or "to measure", that is the work this note
exists to plan. Normative rules stay in `CLAUDE.md`; WSJT-X remains the reference (principle 1): every divergence below is an *option*, off by default, marked in code and in Issue #766.

**The labels changed on 2026-12-06: read section 0's first paragraph before any "P0" or "P1" below.**

## 0. Update 2026-12-01: three classes, and the reply deadline

**Labels (owner, 2026-12-06): by what fits.** **P0** = the boards without PSRAM, which run the window path alone: the **RP2350 Pico 2 W** (2 x 150 MHz, 520 KB;
the QSO context fits) and **ICAP's Cortex-A9** (an IC-705 app: 80 KiB code window, 240 KB data; IC-9700 76 KiB / 296 KB; the window path's heap peak 223 KB
fits, its code `ft8win` 59.1 KB without the AP is about 5 KB over the 54 KB a decoder has beside the app's C shell, `ICAP_FIT.md`; FT4's `ft4c8` 53.8 KB fits).
Preset `CellsOptions::p0_window()` (30 candidates; 1 012 of the 60 slots' 1 458). **P1** = the **CoreS3** (ESP32-S3, 2 x 240 MHz, 8 MB PSRAM: the slot's audio
for the late SIC): `p1_window()` (24 candidates; 985) before the reply deadline and `p1_late()` (two SIC passes; 1 217) after the slot. **P2** = the Pi Zero 2 W
(`p2_late`; 1 293), **P3** = Pi 4 and later (faithful), as before. P0 and P1 are class 1 (MCU) below; FT4's presets (`Ft4CellsOptions::p0` / `p0_for`) are one
configuration for both (ICAP at 8 kHz, the CoreS3 at 12 kHz). **Before 2026-12-06** "P0" in this note and the others meant the CoreS3 (and the classic ESP32,
"P0-lite"), "P1" a Cortex-A9 class dissolved on 2026-12-01; the dated records keep their words. `CellsOptions::p0_late()` is the deprecated name of `p1_late()`.

**Three classes** (owner's decision, 2026-12-01). The four profiles of section 1 stay below as the history of how they were reached; where they disagree with this section, this section holds.

| class | was | hardware (floor first) | build | decoder |
|---|---|---|---|---|
| **1. MCU** | P0 (RP2350, ICAP's A9) and P1 (CoreS3) since 2026-12-06; before: P0 (the CoreS3), P0-lite, and the P1 once pictured as a Cortex-A9 without Linux | ESP32-S3 (CoreS3, **measured**); RP2350 (Pico 2: 520 KB SRAM, no PSRAM; **Pimoroni Pico Plus 2: 8 MiB PSRAM**); Teensy 4.1 | `no_std` (`alloc` + `fft-extern`) | the **cells flow**: window path (72 % of the references; Cortex-M33 under QEMU, `embedded-poc/rp2350-qemu`: **280 KB peak heap** with the producer fed a sliding window, 514 KB with the whole slot held), late path (85.7 %; needs the audio, so PSRAM on a board with 520 KB) |
| **2. Small Linux** | P2 | **Raspberry Pi Zero 2 W** (4 x Cortex-A53 1 GHz, 512 MB) as the floor; Pi 3B | std, **64-bit OS** (faithful's instruction count is 2.7 times lower than on 32-bit armv7) | the **cells flow alone** (no faithful pass, no hybrid): the SIC (the OSD at once) started at 14.0 s on a copy of the store, the tail after the slot's end, the QSO-context AP pass; **measured on a Zero 2 W, 2026-12-04** (`FT8_REPLY_TIMELINE.md` sections 6-8) |
| **3. Large Linux** | P3 | Pi 4 and later | std, 64-bit OS | faithful, up to Deep |

Why P1 dissolves: the cells flow's options are bit-defined, so its window path decodes the same rows on an RP2350 as on an ESP32-S3 (72 %, 85.7 % with the late path): the two differ in **speed and memory**, not in recall; and a Cortex-A9 with Linux is not a target (ICAP, the A9 with 240 KiB inside an IC-705, is an exception).
**Measured 2026-12-01** (details and logs: `embedded-poc/rp2350-qemu/README.md`, `FT8_WINDOW_AND_COARSE_DESIGN.md` section 36h). *RP2350 (Cortex-M33 under QEMU, no board, instructions only):* the window path over 64 real slots is **175 M instructions median (208 M worst), peak heap 295 KB** with the producer fed a sliding window (`CellsProducer::advance_window`), the decodes those of the host's flow; the late path is **488 M median, 624 KB peak**, so it **does not fit 520 KB** and wants PSRAM. At the assumed 0.12-0.17 G instr/s the work after the signals' end is 0.7-1.3 s of the 1.86 s before the slot's boundary; cycles per instruction are not known (the Cortex-M33 TRM has no per-instruction table). *CoreS3 (board, the looped `qso3_busy`):* the decodes reach the QSO logic **230 ms after the slot's end, 396 ms at the start of that day** (the decode log after the hand-off, the SNR baseline summed during the reception, the emit's search and the ready decodes shared with core 1), the same decodes, at the price of 4 of 939 window-path hits (-0.4 %: every range of the search is scored at 174 rows); the late path's subtraction 3.83 -> 3.44 s.
The recall each board reaches by the boundary and after it, the instruction counts (x86, Apple M5, 32-bit ARM under QEMU) and the estimate that joins them: `P1_P2_DECODER_DESIGN.md` section 0.

**Update 2026-12-05: the RP2350 measured on a Pico 2 W** (150 MHz, code in flash through the 16 KB XIP cache, the slot `qso3_busy` at 8 kHz in flash, fed in 100 ms blocks to `CellsProducer::advance_window`; `p0_window`; TIMER0;
`embedded-poc/rp2350-pico`, logs in its `logs/`; every configuration run at least twice in one boot, repeats within a few ms):

| | one core | two cores |
|---|---:|---:|
| the producer, during the reception | 545 ms in all, at most 6.1 ms per 100 ms block (6 % of a core) | (core 0) |
| **work after the producer** (search, candidates, OSD pass): window path | **1.02 s** (search 262, BP 589, OSD 169 ms) | **0.67 s** (search 144, BP 411, OSD 111 ms) |
| the same with the QSO partner pass (`decode_partner`, context only on the pass) | 1.34 s (pass 339 ms) | 0.86 s (the pass on core 0 while core 1 takes candidates) |
| the same with the QSO context also in the rounds | 1.63 s (BP 870 ms) | not run |
| peak heap | 221 KB | 227-232 KB |

- **The decodes are the QEMU build's** (12 rows, 11 messages; 13 with the partner `K1JT HA5WA 73` at -19.6 dB), and the same on one core and two (message sets compared run by run).
- Throughput: QEMU's 197 M instructions in 1.68 s, about **0.12 G instr/s (0.78 instructions a cycle)**: the low end of the assumption above.
- **The XIP cache is not the limit on one core**: after the producer 0.15 % of the fetches miss (162 000), a miss costs about 350 ns (`EBh` quad read at clkdiv 3, 50 MHz; 376 ns against 28 ns for SRAM, a read per 8-byte line): about 57 ms, under 6 %.
- **Two cores from flash: 1.55 x, not 2.** Each core is slower when both run (the partner pass 338 -> 461 ms, a candidate about 19 -> 27 ms), with more XIP misses (165 000 -> 218 000-262 000).
- **The cause is the XIP: with the library's code in SRAM, two cores give 1.87 x.** `PICO_RAMFUNC=1` links mfsk-core's functions and read-only data, microfft and the front end's FFT (139 KB) into SRAM (copied from flash at boot; heap arena 290 KB, core 0's stack about 50 KB). Misses after the producer 2 700-15 000.

  | work after the producer | flash, 1 core | SRAM, 1 core | flash, 2 cores | **SRAM, 2 cores** |
  |---|---:|---:|---:|---:|
  | window path | 1.03 s | 0.94 s | 0.67 s | **0.505 s** |
  | with the QSO partner pass | 1.34 s | 1.25 s | 0.86 s | **0.67 s** |

  One core gains 9 % (BP 589 -> 528 ms, OSD 169 -> 144 ms; the search stays at 269 ms), more than the misses' count times 350 ns predicted (6 %). On two cores the partner pass costs 329 ms against 310 alone (+6 %, against +36 % from flash). The decodes do not change.
- ~~Against the 1.86 s from the signals' end (13.14 s) to the boundary: two cores leave about 1.35 s.~~ **Corrected 2026-12-06**: that sum assumed the decode starts at the
  signals' end, as an emit would; this bench decodes after the whole slot has been produced (no emit). The board with an emit is the Wi-Fi prototype below: its decodes
  are out 0.16-0.28 s before the boundary at the median.
- **The Pico is a QSO terminal, not a skimmer** (owner, 2026-12-05). The band baseband's whole-band SIC (`band_bb`, method C of `MIDRANGE_EMBEDDED_EVAL.md`) was run on the board for the record: the host's 19 decodes, peak heap 338 KB, but **98 s for three passes** (a pass: the 960-point FFT 22 s, done again for each of the 16 coarse bands, 3.7 ms each with the firmware's plain mixed-radix FFT; the subtraction 7.3 s for 14 signals): not a reply-deadline path.
- **A targeted SIC fits (2026-12-05)**: the QSO partner's reply beside a strong signal is decoded only after the neighbour is subtracted (no SIC: 0 hits), and the
  whole-band late path does not fit. The board subtracts only the window's decodes within 60 Hz of the partner, from a 1 kHz baseband round the partner made
  during the reception (`NbBuilder`, 65 taps, 60 KB) and read back as 8 kHz audio for the SIC's later passes (`SicScratch::gain_shift` keeps the store's scale),
  decodes the later rounds within 25 Hz of the partner (with the QSO context), and splits its own 2560-point FFT over the two cores while the SIC runs. Host,
  this numeric path (`ap_busy_cells`, `NB_BOARD`): the reply 25 Hz from the strongest signal, `RR73` 23 and `-15` 18 hits of 450 / 470 (whole-band SIC 24 / 18),
  no false accept in 360 slots. Board, `qso3_busy`, the partner's context at 2597 Hz (25 Hz from W1FC), an injected `RR73` (`PICO_INJECT`): **1.70-1.72 s after
  the signals' end** (window and the partner pass on the original store about 1.0 s, the SIC 0.72 s: read back 238 ms, FFT 168 ms, rounds 4 ms), peak heap
  366 KB (arena 420 KB, the hot loops in SRAM 15 KB), stacks 37 / 17 KB. At amplitudes 120 and 70 the reply is decoded in the two-core runs (with the SIC) and
  not in the one-core runs (without it). The margin is about 0.15 s at DT = 0. Dropped after a board run: the partner pass on the residual store (about 1 s
  there, one hit of 470 on the host) and decoding every candidate near the subtracted signal (1.47 s of rounds). Logs: `embedded-poc/rp2350-pico/logs/inj*_r25_*`.
- **Not measured**: other slots (one recording only), a live audio input (the slot is read from flash), the whole-band late path (does not fit 520 KB), a clock
  above 150 MHz.

**Update 2026-12-06: the RP2350 on live IQ (`embedded-poc/rp2350-wifi`):** a SpyServer's IQ over Wi-Fi, `IqReceiver` straight to 8 kHz, the
cells flow on two cores: the emit at 174 rows (`EMIT_ROWS`; core 1 searches, both cores decode the ready candidates), the tail decodes the emit's not-ready list (the
CoreS3's tail, no second search), the OSD capped at 6, the QSO context on core 1's rounds, the partner pass in the tail only when the partner was not heard. Decoder work
on recorded slots replayed from flash (`BENCH`, `docs/notes/EMBEDDED_WORKFLOW.md`, "Developing a decoder on a board"):
- **The board decodes what the host decodes** on the same audio: 178 against the host's 172 of `jt9`'s 270 (10 slots); on a recorded 7041 kHz IQ replayed over Wi-Fi
  392 against 395 of 508 (22 slots; the Zero 2 W with its SIC 500 of 540 on the same IQ). Live 7074 kHz (quiet at noon): 20 = 20.
- **Times** (bench / IQ replay / live): emit -0.23 / -0.16 / -0.28 s median, all before the boundary; tail +0.27 / +0.45 / +0.51 s median (the IQ's own latency in the
  last two). **Heap** arena 380 KB: 331-339 KB between slots, peak 361-372 KB (the emit); the callsign table at 64 entries (1.8 KB; 256 left 8 KB) and nothing
  allocated per slot but bounded temporaries. Stacks: core 1 22-27 of 32 KB, core 0 29 of 36 KB (`MSPLIM` guard on both).
- **The QSO context** (partner injected at -18..-24 dB, `jt9`-calibrated): the partner in the same slots as the host predicts, at the emit, -24 dB only with the context
  (the RR73 lock in the rounds; the rung needs its OSD). Its cost: one heavy slot in 10 (many failing candidates near the partner) had its emit +0.09 s after the boundary;
  kept (owner). The partner pass at the emit (260-280 ms where the partner is absent) put 3 of 10 emits past the boundary: moved to the tail.
- **The blind-CQ rung does not fit**: on both cores the emit went 0.65 -> 1.44 s and 28 of 79 slots were dropped; in the tail only it decoded nothing in 80 slots.
- **Time varies between builds of the same code**: the bench's emit took 765 / 652 / 1 006 ms (slots 1-3, one build) and 878 / 766 / 1 135 ms (a later build whose
  changes do not touch core 1's work; the decodes identical). The XIP cache counters (now in the report): 310 000-500 000 misses an emit, at the measured 350 ns
  about 0.11-0.18 s (15 % of the emit), 0.3 % of the accesses. That is not the whole 110 ms difference unless the earlier build missed almost never (it had no
  counters); the rest is **not explained**. Kept as it is (owner): the Wi-Fi builds' emits were all before the boundary (-0.004 s and -0.007 s at most). The hot
  code in SRAM (`rp2350-pico`'s 15 KB of loops) would take the misses out, and needs SRAM this build does not have spare: a design item of its own.
- Live 7041 kHz (busy, daytime, 47 slots, after the review fixes): the board 492 of `jt9`'s 562, the host's cells 494, 0 not in `jt9`'s list (hashed calls compared
  as `<...>`: the board learns them across slots, `jt9` on one slot's WAV cannot); emit -0.17 s median, -0.007 s at most; heap peak 365 KB. SNTP again after 605 s:
  the offset moved +2.3 ms, the crystal +3.9 ppm (14 ms an hour).
- **No targeted SIC on the Pico 2 W (owner, 2026-12-06)**: it does not fit beside Wi-Fi and the IQ front end. The heap (380 KB of the 512 KB; `.bss` also holds
  core 1's 32 KB stack, the 16 KB log pipe and the 16 KB TCP receive buffer, and core 0's ~35 KB stack is the rest) is 365 KB live at the emit and 338 KB at the
  tail's start; the SIC needs the narrow band round the partner live the whole slot (60 KB), `SicStorage` (39 KB, 32 of them the residual ring of 8 192 `f32`) and
  about 47 KB more at its peak (the 2560-point FFT's 20 KB, the cells made again; `rp2350-pico/logs/heap_tsic_20261205_234617.log`: 315 -> 354 -> 401 KB): about
  45 KB short at the emit and 100 KB at the SIC. Had it fitted, its 0.72 s after the tail ends about 1.1 s after the boundary, past the reply deadline. **The Pico
  2 W's QSO limit** is therefore the context: a reply in a free spot to -24 dB, one 25 Hz from the strongest signal of the slot rarely (`RR73` at -16 dB 19 % with the
  context alone, 8.10's table; the targeted SIC on the host model: 23 of 450 trials over -16..-24 dB, the whole-band SIC 24). The targeted SIC stays the `rp2350-pico` bench's (no Wi-Fi, arena 420 KB)
  and an option for a board with PSRAM (Pimoroni Pico Plus 2).
- Not measured: a long run.
- **The IC-705's own audio over its network remote (`source icom`, same day)**: 8 kHz PCM straight to the slotter, no IQ front end: emit -356 ms median
  (-234 at worst), tail +351 ms, heap peak 346 KB (20 KB under the IQ's); the frequency and mode set over CI-V when asked. Transmitting through the same
  protocol (host client) and what it showed: `docs/notes/IC705_NETWORK_REMOTE.md`.

**Update 2026-12-07: FT4 on the RP2350 (P0, `embedded-poc/rp2350-wifi/src/ft4.rs`).** The library's FT4 cells flow at 8 kHz (`Ft4Rate::Hz8000`,
`p0_for`), modelled first on the host (`mfsk-core/examples/pico_ft4.rs`: the board's slot buffer, producer, periodogram and worker made once; the same
decodes as `decode_slot_at` on 250 `ft4_mult` scenes and the WSJT-X sample, 2 384 of their 3 624, none outside the truth; closing the capture at 6.775 s
as the CoreS3 does decodes the same as 7.5 s; heap peak 268 KB). On the board, both cores dealing the 30 candidates through one counter (core 0 between
its network messages), the slot switched at run time (`proto ft4`, `rx.rs`: one protocol's memory at a time):

| input | decodes | after the capture's close (median / max) | heap peak | core 0 stack |
|---|---|---|---|---|
| 8 recorded slots from flash (`BENCH`, no Wi-Fi), one core | 84 of 7 slots (host 85) | 1.47 / 2.37 s | 311 KB | 4 KB |
| the same, two cores | 96 of 8 (host 97), none dropped | 0.67 / 1.20 s | 339 KB | 23.8 KB |
| 14 synthesized slots over Wi-Fi (`synth_iq.py` + `spy_replay.py`), 30 candidates | 143 of 205, all in the truth | 1.06 / 1.46 s | 362 KB | 27.3 of 33.2 KB |
| the same, 24 candidates (`ft4cand 24`) | 138 | 0.89 / 1.43 s | 362 KB | |
| the same, 20 candidates | 134 | 0.72 / 1.11 s | 362 KB | |

A candidate was 41 ms at first, 19 of them the refinement's ~1 000 `cosf` / `sinf` (double precision in software on the M33): the library now makes its
coarse grid once (bit for bit the same results, CHANGELOG). The CoreS3's budget (1 025 ms after the close) is met by 6, 11 and 12 of the 14 slots at 30,
24 and 20 candidates; the count stays 30 until FT4's transmitter sets the deadline. On air: one real station decoded (7 047.5 kHz); our own FT4 frames
into the dummy load did not leave the radio (PTT answered, ALC 0, Po 4: the radio's state, not checked yet).

**Update 2026-12-06: the CoreS3 (P1) onto the same named parts.** `m5stack-cores3-app/src/cells_pipeline.rs` and `cells_sic.rs` now take the library's
`CellsOptions::p1_window()` (then named `p0_window_esp32s3`), `options.search()`, `EMIT_ROWS` (the `MFSK_EMIT_ROWS` knob kept) and `ApContext::rows_needed` in place of literals that equalled
them, and **12 -> 8 kHz through `Polyphase12To8k`** in place of `LinearResamplerI16To8k` (the images at `4000 - f`, `FT8_REPLY_TIMELINE.md` 8.8), its buffers kept
by the task (a chunk's are over 2 KB: PSRAM). On the board (decode mode, `qso3_busy` looped, 6 slots each, logs `p0u_a_head_*`, `p0u_c_poly_*`): every decode of
before in every slot, plus `W0RSJ EA3BMU RR73` (`jt9`'s, -16 dB, 400 Hz) in 5 of 6 slots; done 190-215 ms after the end (217-225 before); free internal DRAM
145.0 KB at the slot's end (143.5 before). The host model of the same WAV did not predict the extra decode (the window path 11 either way): the board's split
emit / tail is not the host's whole-slot call. Not run: a radio (UAC).
Kept, with their reasons in `cells_pipeline.rs`'s doc: the gain from the slot's own first second (8.10's loss came from a gain taken from the slot before), the
emit's search shared in ranges, `Ft8ChunkSink`'s grid, the QSO parity counted from the slots (the transmit scheduler's choice). **The review's "the CoreS3 shares the
store the same way" was wrong**: the CoreS3 holds `advance` back while core 1 reads the store (`search_busy`, `ready_busy`) and gives the AP and the late path
copies, so it never writes what is being read; the RP2350's emit did (core 0 advanced while core 1 searched). **The RP2350 now takes the CoreS3's way** (same day:
`rp2350-wifi/src/ft8.rs`, the audio waits in the backlog from the emit's post until core 1 is done, a slot that closes meanwhile is finished after it). Bench, the same
10 slots with the QSO context against the build before: the same 198 messages slot by slot (the partner in slots 1, 3, 9); the emit 646-1 041 ms (708-1 135), done
-202 ms median after the end (-79), one slot of 11 past it (+128; +223 before); core 0, no longer writing rows, decodes more of the ready list; the tail +345 ms median
(+310: the waiting audio goes in first), +816 at most (+752).

**P2 after the same day's changes** (`live_cells` on the Zero 2 W: `SlotGrid`, `SlotLevel`, `Polyphase12To8k`, the one-a-second `AnchorEstimate`; the recorded `iq41` IQ,
6 min, replayed in real time, `--sic 13.4`): against the 2026-12-05 build on the same IQ, 570 messages against 575 on the 8 kHz path and 572 against 579 on 12 kHz, the SIC
done at 14.37 / 14.32 s at worst (14.90 before). The difference is the blind CQ AP, on in the old build and off by default since (8.10): the new build with it on
(`--ladder-ap`) gives 575, one message traded for another (not looked into), and the SIC at 14.95 s at worst (14.90).

**Each class's preset on one footing (2026-12-06, host model, `pi3_sweep cells:<preset>` whole slot, the 60 slots against `jt9`'s 1 458, hashed calls as `<...>`)**:
`p1_window` (P1, the CoreS3's window) 985 (67.6 %), `p0_window` (P0, the RP2350) 1 012 (69.4 %), `p1_late` (P1 after the slot) 1 217 (83.5 %), `p2_late` (P2, the Zero 2 W) 1 293
(88.7 %); not in `jt9`'s list 9 / 9 / 17 / 27 (not judged beyond the 22 recordings' guard). The boards against these: the RP2350 equals the host on the same audio
(above); the Zero 2 W streaming 1 279-1 284 (8.10); the CoreS3 not run on these 60. The section's table above (72 %, 85.7 %) was on another reference and build.

**The reply deadline is the slot boundary, not boundary + 0.5 s** (`embedded-poc/embedded-shared/src/dual_core.rs` 448-500, `embedded-poc/m5stack-cores3-app/src/decode_pipeline.rs` 296-317): WSJT-X commits the next message at the boundary, the 0.5 s after it is the transceiver's (PTT, rig turnaround,
modulator padding), and the CoreS3's 500 ms is its audio pipeline's allowance ("the number to watch once the board transmits is `post_slotend` against 0"). On air the CoreS3's window path ends 0.3-0.5 s **after** the boundary (median 332 ms, 2026-09-19): by this reading it is a decode for the log today, and the board does not transmit.
Sections 1, 8 and 10 below say "boundary + 0.5 s": read it as the audio pipeline's bound.

**Update 2026-12-04: P2 measured on a Raspberry Pi Zero 2 W** (4 x A53 at 1 GHz, 64-bit Raspberry Pi OS Lite; one core; 60 slots of ft8_lib; every figure and the way to repeat it in `FT8_REPLY_TIMELINE.md`):
- **Structure (decided 2026-12-04, owner): the cells flow alone.** No faithful pass (Normal is 9.55 s and Deep 14.7 s on one core, against a 2.36 s budget; four threads give 1.1-1.2 x) and no hybrid (two decoders glued).
  The SIC (two passes, **the OSD at once** as WSJT-X runs it, not the board's capped one: a Pi has no such budget) is started **before** the slot's end, at **14.0 s**, on a copy of the store: it costs 0.52 s
  (the cells are built during reception), so its decodes are out 0.47 s before the end, and the tail **and the QSO-context AP pass** are done **15.14 s into the period at the latest** (15.07 s median; the 15.5 s audio start
  leaves about 0.36 s for the encode and the output chain, **not measured**). An ordinary partner is decoded by the AP pass before the slot's end (-0.43 s median, -0.20 s at most).
  **The QSO context must be set on the worker for the SIC's rounds** (not only for a separate pass on the original store): a reply overlapped by a strong neighbour is decoded only after the subtraction, and then
  the AP adds (`FT8_REPLY_TIMELINE.md` sections 8.6, 8.7: it costs nothing at the median, 15.15 s at the latest for everything); in a clear spot the AP pass alone gives +2.6 to +4.1 dB and the SIC +0.3 dB.
- **Recall** with `jt9` as the reference, all 60 slots (1 458 references: the 22 recordings and ft8_lib's 38 busy ones, whose reference `scripts/jt9_reference_tsv.py` now makes; today's build): 67.1 % for the window path alone; the SIC with the board's capped OSD 80.9 % at 14.5 s; **with the OSD at once 82.2 % at 14.0 s** (82.5 % at the slot's end); 94.4 % / 97.5 % for the
  faithful Normal / Deep (`FT8_REPLY_TIMELINE.md` section 7.1; on the 22 recordings alone 80.3 % at 14.0 s). The cells flow with the OSD at once reaches `ft8dec`'s list on `qso3_busy` (16 of 16 with three passes); the cap was the gap (`FT8_REPLY_TIMELINE.md` section 8.5). The 60-slot SIC figures of `PI3_JT9_GAP.md` section 1 (88-90 %) are higher: they ran the blind-CQ AP rung the board does not have (that note's section 21), and the busy slots' reference was ft8_lib's incomplete list (936 entries against `jt9`'s 1 056); the board figures of this section (72 %, 85.7 %) were not re-measured here.
- **A second core barely helps the SIC** (the rounds are 31 % of the capped SIC, 58 % with the OSD at once: at most 1.18 x / 1.41 x), and it is not needed: the SIC at 14.0 s finishes before the slot's end on one core. The cells flow does not scale with rayon threads either (1.0 x).
- **The reply deadline**: the protocol's own bound is the audio start, 15.5 s (`FT8_REPLY_TIMELINE.md` section 4); "the boundary" in this section is WSJT-X's GUI. The note lists where the documents disagree (its section 5).
- **Not measured**: the encode and the output chain (the IC-705's USB audio and VOX), `Finalize`'s equivalent, a live capture.

## 1. The profiles

The class names are the owner's. The descriptions are the public, approximate characteristics of each class (to be replaced by measurements of the actual boards); what matters for the design is the *kind* of constraint.

| | P0 small ESP32 | P1 Cortex-A9 | P2 Raspberry Pi 3B class | P3 Raspberry Pi 4 and later |
|---|---|---|---|---|
| core | Xtensa LX7 (S3) / LX6 (classic ESP32), 240 MHz, two cores, single-precision FPU, no OS threads beyond FreeRTOS | ARMv7, about 1 GHz, 1-2 cores, VFP / NEON, Linux | Cortex-A53, 4 cores, about 1.2 GHz, AArch64 NEON, Linux | Cortex-A72 / A76, 4 cores, 1.5-2.4 GHz, AArch64 NEON, Linux |
| memory | 512 KB SRAM (about 280 KB usable on the classic ESP32), 8 MB PSRAM: **the binding constraint** (internal-DRAM floor of the running firmware 15.8 KB; a PSRAM miss is 1.1 us and two cores do not get two) | hundreds of MB; caches 32 KB + L2 | 1 GB | 1-8 GB |
| deadline | the radio's reply: the next message is committed **at the boundary** (section 0; the CoreS3's boundary + 0.5 s is its audio pipeline's bound, not the reply's) | typically a receiver / logger: no reply deadline, or an auto-QSO host with one | receiver / skimmer; an operator console with a deadline is possible | skimmer, multi-band, heavy modes; operator console |
| today | **built and measured** (cells flow, OSD options, two cores) | nothing built for it; the host library builds for it in principle (unverified) | the same | the same; `apps/skimmer` runs on desktop-class hosts |

P0 is the CoreS3 (the main embedded target). The classic ESP32 (LX6, Core2) is P0 with less memory and no measurement of the cells flow: **P0-lite** below.

## 2. The axes along which an implementation varies

Every one of these is a knob that already exists, or would be one. A profile is a choice of value on each.

| axis | values (existing -> to build) |
|---|---|
| flow | **cells flow** (8 kHz, fixed-point, half-dB byte cells from the producer: `decode_block_cells[_sic]`, `CellsWorker`) / **faithful pipeline** (12 kHz, f32, `Decoder<Ft8>` through `engine::pipeline`) / the old S3 flow (12 kHz, `sync8`, Goertzel: **to be replaced wholesale by the cells flow**, section 9) |
| numeric path | `fixed-point` (`nstep-half`, LLR in f32 or `fixed-point-llr`) / f32 with `fft-rustfft` |
| FFT backend | esp-dsp (`fft-extern`) / rustfft (scalar on armv7, NEON on aarch64: **to verify**) |
| candidates | 15 / 30 (cells) / the WSJT-X count (faithful) |
| pre-BP gate | none / `CELLS_GATE` (OSD off) / `CELLS_GATE_OSD` (OSD on); fitted on generated sets, real slots held out |
| variant `d` floor | `CELLS_D_MIN_SCORE` (16) / none |
| OSD | off / **faithful** (`osd174_91`, ten runs a candidate) / **embedded** (`osd174_91_into`, bit-equal, caller's memory) x seeds (`OsdSeeds::Faithful`, `AD`) x timing (`OsdMode::Inline`, `Defer` + `osd_pass(k)`) |
| OSD parallelism | one worker / two workers (`take_osd_attempts`, `rank_osd_attempts`, `run_osd_attempt`) / **a thread pool: not built** |
| SIC | none / `sic_passes` N passes / `sic_passes_osd` (the OSD's decodes subtracted for the next pass) / the faithful pipeline's own SIC strategy (non-default, `CLAUDE.md` section 4) |
| AP | off / blind CQ + QSO context (the faithful ladder, host f32) / the cells flows' own: FT8's partner AP from the QSO stage (`ApContext`, on core 1 in the CoreS3 app), FT4's blind CQ and `MyCall ??? ???` (`Ft4CellsWorker::set_ap`) |
| threading | one core / two (round and OSD pass dealt out) / rayon |
| modes | the ten modes of `CLAUDE.md` section 1; MSK144 and JTTY sit outside the `Protocol` trait |
| FT4 flow | faithful (`Decoder<Ft4>`: `getcandidates4`, a baseband and `sync4d` per candidate) / **FT4 cells flow** (`ft4::cells`, `fixed-point`: half-dB rows from a producer, a direct DFT per candidate, the faithful ladder and SNR; in the CoreS3 FT4 receiver behind `ft4-cells-flow`, section 10) |

## 3. The assignment

`built` = in the tree and tested on the host; `S3` = measured on the CoreS3; `to build` = does not exist; `to measure` = exists, no figure for this class.

| axis | P0 small ESP32 (S3) | P0-lite (classic ESP32) | P1 Cortex-A9 | P2 Pi 3B class | P3 Pi 4+ |
|---|---|---|---|---|---|
| flow | cells flow (built, S3) | cells flow, fewer candidates (built; to measure on LX6) | faithful pipeline as the default; cells flow as the low-latency option (built on the host; **cells flow needs `fixed-point` and has never been the Linux target: decision D1**) | as P1 | faithful pipeline; cells flow not needed |
| numeric / FFT | `fixed-point`, esp-dsp | same | f32, rustfft scalar (armv7: to verify) | f32, rustfft NEON | same |
| candidates | FT8: 24 in the window path, 30 in the late path; FT4: 30 (section 10) | 15 | WSJT-X's | WSJT-X's | WSJT-X's, deeper depth available |
| pre-BP gate | `CELLS_GATE` / `_OSD` (built, S3) | `CELLS_GATE` | not used (the faithful pipeline has no gate) | not used | not used |
| OSD flavour | embedded, seeds `AD` (built, S3) | embedded, seeds `AD`, K small or off | faithful `osd174_91` (built) | faithful | faithful |
| OSD timing | deferred, capped K (**K = 6 on one core is the default**; two cores are optional, for latency margin and not for recall; built, S3) | deferred, K = 2-4 or off | inline (the WSJT-X order; built) | inline | inline |
| OSD parallelism | one / two workers (built, S3) | one | one worker or a pool (**to build**) | a pool (**to build**) | a pool |
| SIC | FT8: none in the window, `sic_passes_osd` in the late path on core 1 (S3); FT4: off (measured: no gain inside the budget, section 10) | none | the faithful SIC strategy, or `sic_passes_osd` over the cells flow (built on the host) | same, more passes | same |
| AP | FT8: the partner's, on core 1; FT4: blind CQ + MyCall (section 10) | off | on (built) | on | on, with QSO context |
| threads | 1 or 2 (round and OSD pass dealt out; built, S3) | 1 | 1-2 | 4 (rayon: to build for the cells flow, built for the faithful pipeline) | all |
| modes | FT8, FT4, JTTY (WSPR bench only) | FT8 | FT8, FT4, WSPR, JT65 | + FST4, Q65 | all, including MSK144 in real time and the long-period modes |
| role | operator terminal with a reply deadline | simple monitor / demo | receiver, logger, auto-QSO host | receiver, small skimmer | multi-band skimmer (`apps/skimmer`), operator console |

Reading the matrix:

- **P0 is a different decoder, not a smaller one.** It buys its fit by changes that are WSJT-X divergences (the cells flow's search and stage 3, the `d` floor, the gate, `OsdSeeds::AD`, the capped OSD pass). Each is an option measured against the real slots (decodes **and** phantoms), not a default.
- **P1-P3 should not need the divergences.** Their budget lets the faithful pipeline run as WSJT-X does; the OSD options there are the faithful ones and inline. The embedded OSD (`osd174_91_into`) is still the better *implementation* for them (bit-equal, no heap), and may replace the host port where a host measurement agrees (an open item in section 5).
- **SIC and OSD are independent options on every profile**, with one measured interaction: the OSD's decodes are worth subtracting (design note section 29: of the 71 decodes the OSD adds on the 60 real slots, K = 6 a round in the SIC keeps 50, one pass after the SIC 29). On P0 that makes the SIC a post-window path whose results feed the auto-QSO's waiting queue, not a reply-deadline path.

## 4. The OSD and SIC option sets, per profile

What each option is for, and where it belongs. Decodes below are the host, 60 real slots, 30 candidates (truth = jt9), as in design note sections 28-29 and the ft8dec comparison of 2026-11-27; they are the *same* on every profile, because the options are bit-defined: a profile changes how long they take, not what they decode.

| option | what it does | decodes (real 60) | for |
|---|---|---|---|
| OSD off | BP only | 974 (1 pass) / 1 121 (SIC 2 passes) | P0-lite; any profile with no time left |
| OSD inline, faithful seeds | `ft8b.f90`'s ten runs a candidate, at once | 1 024 / 1 192 | P1-P3 default |
| OSD inline, seeds `AD` | `a1 a2 d1 d2` (the other six never returned on 4 780 slots) | identical to the above on all 143 400 candidates | the cheaper equivalent; candidate for P1-P3 as well once reviewed |
| OSD deferred, cap K | BP first, then the K best-scored attempts of the slot (`OsdRank`) | K = 6: 1 007; K = 10: 1 018 (1 pass) | **P0**: the window decides K |
| OSD deferred, K split over two workers | the same, the attempts dealt out | the same decodes | P0 on two cores, P2-P3 with a pool |
| SIC off | one pass | | P0 inside the window; P0-lite |
| SIC N passes, OSD off | `sic_passes` | 1 121 (2) / 1 130 (3) | P1-P3 as a cheap SIC |
| SIC N passes, OSD per round capped K | `sic_passes_osd` | K = 6: 1 171 (2) / 1 183 (3) | P0 after the window |
| SIC N passes, OSD per round at once | | 1 192 (2) / 1 206 (3) | P1-P3 |

(ft8dec, 30 candidates, OSD, 2 / 3 passes: 1 036 / 1 053; its default, 300 candidates, 3 passes: 1 204.)

## 5. What to build, and in what order

None of this is begun unless listed under "exists".

1. **Profile presets as data, not code paths.** A `Profile` is a named set of values on the axes of section 2 (flow, candidates, gate, OSD flavour / timing / K, SIC passes, AP, threads, modes). Where it lives is **decision D2**: in `mfsk-core` as documented constants next to the flows (so that `mfsk-ffi` and the bindings can name a profile), or in each application. Whatever the choice, a preset must be expressible with the options that exist; **a preset that needs a new code path is a sign the option is missing**.
2. **A conformance test per profile** (tier B, vendored corpus): the preset's decodes meet a recall floor **and** a phantom ceiling against jt9 on the real slots, through `assert_golden`. The P0 preset already has its numbers (above); the P1-P3 presets would pin the faithful pipeline's.
3. **OSD on a thread pool** (P2, P3; P1 with two threads): the attempts of `take_osd_attempts` / `rank_osd_attempts` / `run_osd_attempt` already separate *which* attempts run from *where*; a rayon `par_iter` over the ranked list is the whole change. Test: the decodes equal the one-worker pass (the two-worker test of `tests/cells_worker_reuse.rs`, with threads).
4. **The cells flow on Linux (D1).** It runs on the host today (`embedded-cands`, `embedded-sic`, `ft8-*-bench` are the embedded twins) but is `fixed-point`-only and its search is the board's. Whether P1 / P2 want it as the low-latency option (a reply-deadline host on a Cortex-A) or the faithful pipeline alone is enough is the question; the numbers that decide it do not exist yet.
5. **An armv7 build** (`armv7-unknown-linux-gnueabihf`) of the host library and of `embedded-host`, run under QEMU for equality (tier A) before any real board: **to verify**, including which FFT path `rustfft` takes there.
6. **AP and OSD in the fixed-point build**: the faithful ladder's AP (step 4) is still host f32 only, but the cells flow has its own QSO-context AP rung (`ApContext`, 2026-11-28, `PI3_JT9_GAP.md` section 24: masked NMS BP and OSD on the candidates near the partner; not on the board yet, no blind-CQ pass). P0 without a context decodes as before.
7. **Replacing the host's `osd174_91` by `osd174_91_into`** in the faithful pipeline: bit-equal on 22 000 inputs; the host's instructions are 7 % *higher* with `u32` rows (x86-64), so it is a P0 gain and a possible P1 / P2 loss: measure on the hardware before deciding (an `u64` build for 64-bit targets is the alternative).

## 6. When hardware is available: what to measure first

The discipline of `AGENT_WORKFLOW.md` holds: host first, predictions written before a board run, the stop rule (25 % off prediction). Per profile, in this order:

1. **One core, one recording**: the stage times of the flow (search, band, round, OSD attempt, one SIC pass) for the three vendored recordings. The embedded benches (`ft8-stage-bench`, `ft8-osd-bench`, `ft8-sic-bench`) have Linux twins to write (`embedded-profile`, `embedded-sic` exist for the host).
2. **Two cores against one, the same inputs**: on the ESP32-S3 two cores cost each about 12 % of the work plus 2-3 cycles an iteration, PSRAM / flash misses are served in turn, and the 32 KB data cache is shared; **none of this is assumed to carry over** to a Cortex-A's cache hierarchy. Measure the one-core baseline; never infer it (the old S3 note's "single-core work" was twice the wall time).
3. **The option sets of section 4** on the 60 real slots: the decodes are the host's (bit-defined), so the run is for time and for a check that a different FFT / FPU did not change a decode.
4. **Memory**: resident set of the flow, the cell store / spectrogram, the SIC's second store.

## 7. Open decisions (owner)

- **D1** whether the cells flow is a Linux profile at all. **P2: yes, decided 2026-12-04 (owner)**: the cells flow alone, measured on a Zero 2 W (section 0, `FT8_REPLY_TIMELINE.md`). P1 and P3 are not decided here.
- **D2** where profile presets live (library constants or application configuration). **Decided 2026-11-27: the library; revised 2026-11-29: only for the cells flow.** `CellsOptions::p0_window()` / `p0_late()` stay in `mfsk-core`: they are values of **one flow** that the board, the host floors (`embedded-p0`, the tier B tests) and the benches all run, so they must be the same values. **A named hardware class for the faithful pipeline (P1 / P2: `Depth`, AP, lanes, a share of the period) is an application's policy, not a decoder's**: the library holds the knobs (`DecodeParams`, `Depth`, `ApMode`, `PeriodBudget`), the application (skimmer, `mfsk-serve`) or this document holds the recipe. A `mfsk_core::decoder::Profile` was written (commit 51bc9003, branch `wip/profile-p1-p2`) and **left out of `main`**: its values are extrapolated from the host's time, not measured on an A9 or a Pi 3B, and a public type would fix them in the semver. Take it up again when a Pi has measured them.
- **D3** whether `OsdSeeds::AD` and the capped OSD may become the default on any profile (Issue #766: all are options, off, until the owner agrees and a reviewer has seen the public API).
- **D4** whether P0 keeps the post-window SIC (needs the second cell store and the held audio, plan section 14) or stays inside the window.
- **D5** the classic ESP32 (P0-lite): worth a measurement of the cells flow on a Core2, or left as a documented variant.

## 8. Extrapolation from P0 to P1 (Cortex-A9) and P2 (Pi 3B class)

**An estimate, not a measurement.** There is no A9 or Pi here. The method: the CoreS3 measurements give a cost in nanoseconds per host (x86-64) instruction, the host gives the instruction count of each flow, and a class's cost per instruction is
reasoned from its core type. Error bars are wide (plus or minus 50 % is honest); a first measurement on the real board replaces every figure here.

**Measured on P0 (CoreS3, one core).** BP pass 37 600 host instructions in 0.41 ms (10.9 ns an instruction); the band search 42.4 M in 0.46 s (10.8 ns); the embedded OSD call 0.76 M in 5.13 ms (6.7 ns: the hand-tuned
loops). So the S3 costs **about 10-11 ns per host instruction** (about 2.5 cycles at 240 MHz: single-issue, the FPU and PSRAM latencies).

**Reasoned for the other classes (one core).** A Cortex-A9 (about 1 GHz, 2-wide, out of order, 512 KB L2) and an A53 (1.2 GHz, 2-wide in order) run this kind of code at an IPC of about 0.7-1.2; ARM needs 20-40 % more instructions than x86 for the
same work (no memory operands): **about 1.0-1.6 ns per host instruction** per core, i.e. **7-10 times the S3 per core**. The cells (172 KB) fit the L2, so the PSRAM-bound phases of the S3 (the band search) should gain more than the
compute-bound ones. The S3's two-core costs (section 3 of `ESP32S3_TWO_CORE_BEHAVIOUR.md`) are **not** assumed to carry over to a Cortex-A's cache hierarchy.

**Host instruction counts (x86-64, `qso3_busy`, 30 candidates; the faithful rows measured on 2026-11-27 with callgrind, the cells rows from design notes sections 26-29).**

| flow | M instructions | decodes on `qso3_busy` | A9, one core (1.0-1.6 ns) | Pi 3B, one core (1.0-1.5 ns) | Pi 3B, four cores (60-80 % efficiency) |
|---|---|---|---|---|---|
| cells, OSD off, 1 pass | 312 | 9 | 0.31-0.5 s | 0.31-0.47 s | |
| cells, OSD seeds `AD` at once, 1 pass | about 430 | 13 | 0.43-0.69 s | 0.43-0.65 s | |
| cells, SIC 2 passes, OSD `AD` at once | about 700-850 | 14-16 | 0.7-1.4 s | 0.7-1.3 s | about 0.3-0.7 s |
| cells, SIC 3 passes, OSD `AD` at once | about 1 000-1 200 | 15-17 | 1.0-1.9 s | 1.0-1.8 s | about 0.4-0.9 s |
| faithful `Decoder<Ft8>`, Normal | **7 280** | 21 | **7.3-11.7 s** | 7.3-11 s | **2.3-4.9 s** |
| faithful `Decoder<Ft8>`, Deep | **13 050** | 21 | 13-21 s | 13-20 s | 4.1-8.7 s |

The cells rows beyond the first two are the least certain (the SIC's passes were last counted before the BP speed-ups: 628 / 930 M for 2 / 3 passes with the OSD off; the OSD adds about 120-250 M a round).

**What it says for the assignment.**
- **P1 (A9)** (a class that no longer exists, section 0; kept as the extrapolation it was): the cells flow with the SIC and the OSD `AD` *at once* (no deferral, no cap, no gate) fits a deadline of boundary + 0.5 s (**the boundary, by section 0**) on **one core** for the 1-pass flow (finishing about -0.1 s) and plausibly for a 2-pass SIC (about +0.1-0.6 s); the
  cap K and the deferral that P0 needs are unnecessary there. The faithful pipeline (Normal) takes 7-12 s on one core: inside the 15 s slot, outside any reply deadline: a logger / receiver option, with two threads about 4-7 s.
  Deep (13-21 s on one core) does not fit a slot on one core.
- **P2 (Pi 3B)**: the same flows; with four threads the faithful pipeline (Normal) is 2-5 s and Deep 4-9 s: **host-equivalent decoding (the faithful pipeline, equal to jt9 on the golden tests) fits a slot on this class**; the cells flow with a 3-pass SIC
  and the OSD is about 1-2 s on one core and finishes around the reply deadline with threads.
- **How much the cells flow gives up against the faithful pipeline**: on the 60 real slots the cells flow with a 3-pass SIC and the OSD finds 1 206 of the 1 338 references (about 90 %); the faithful pipeline is the reference (on `qso3_busy` 21 decodes against 16-17).
  That is the price of the cells flow's divergences (the search, 30 candidates, no AP); P1 / P2 can avoid it by running the faithful pipeline whenever the reply deadline allows.

**Measured on an ARM core: Apple M5 (2026-12-01).** `scripts/arm-profile.sh` (macOS `/usr/bin/time -l`, instructions retired; `qso3_busy`, 10 repeats, the cost of one slot is (11 slots - 1 slot) / 10, AC power, branch `impl/decouple-s5` at 1d2137d3 plus the `embedded-profile --reps` fix). Run twice: the rows agree within 2 %. Instructions are the figure; the time is an M-series core's (wide, out of order) and is **not** an A9's or a Pi 3B's.

| flow | M instructions (AArch64) | ms on the M5 |
|---|---|---|
| cells `p0_window` (the CoreS3's window path) | 262 | 8 |
| cells `p0_late` | 500 | 15-16 |
| cells, 3-pass SIC and OSD (`sic3osd`) | 1 139 | 39-40 |
| `decode_block_low_mem`, 8 kHz, 15 / 30 candidates | 633 / 855 | 24 / 32 |
| `band_bb`, 1 pass, 30 candidates | 1 154 | 35 |
| `band_bb`, 3 passes, 15 / 30 candidates | 1 883 / 2 458 | 61 / 79 |
| faithful `Decoder<Ft8>`, Fast / Normal / Deep | 1 203 / 4 039 / 7 584 | 54-55 / 154-156 / 296-298 |
| hybrid (cells pass, then 10 faithful candidates) | 893 | 33-35 |

- **The "ARM needs 20-40 % more instructions than x86" above is not seen here.** The cells 3-pass SIC with the OSD is 1 139 M against the table's 1 000-1 200 M (x86, callgrind): the same. The faithful Normal is **4 039 M against 7 280 M**. The two are **not the same configuration** (the table's candidate count and its callgrind count against `pi3_sweep`'s defaults and instructions retired), so this is a pointer to re-measure the table on one tool, not a correction of it. Until then the 1.0-1.6 ns per instruction above stays as written; only its instruction count has a measured ARM neighbour.
- **Ratios between the pipelines** on AArch64: `p0_window` is 1/4.6 of faithful Fast; `band_bb` 3 passes is 2.1 times its 1 pass; `low_mem` 30 candidates is 1.35 times 15.
- **Not measured**: the same script on the Ryzen 9 (the x86 column is the table's); a 32-bit ARM core; the decodes (this run is for cost).

**Instruction counts on 32-bit ARM, no NEON, under QEMU (measured 2026-12-01, `qso3_busy`, `armv7-unknown-linux-gnueabihf`, `RAYON_NUM_THREADS=1`).** The same binary (`pi3_sweep`) and the same slot for every row, so the ratios are between flows, not between machines; a count is **instructions, not time**, and QEMU user-mode models no core (an armv7 board's cycles per instruction are not known).

| flow (`pi3_sweep` config) | M instructions a slot | against `cells:p0_window` | recall, 60 slots (1 338 references) |
|---|---:|---:|---:|
| faithful Fast (`fast:full`) | 3 057 | 9.8 x | n/a here |
| faithful Normal (`normal:full`) | 11 116 | **35.7 x** | 97.0 % |
| faithful Deep (`deep:full`) | 19 924 | 64 x | 98.7 % |
| cells window path (`cells:p0_window`) | **311** | 1 | 73.4 % (982) |
| cells late path (`cells:p0_late`) | 590 | 1.9 x | 87.6 % (1 172) |

On an Apple M5 (NEON) the faithful Normal run is 4 039 M, so the same ratio there is about 15 x: the faithful pipeline is the one NEON helps, which is the 2.7 times of the class-2 row above. **How**: cross-build `pi3_sweep` (`cargo build --release --target armv7-unknown-linux-gnueabihf -p mfsk-core --features full,cells-flow,internal-testing --example pi3_sweep`, linker `arm-linux-gnueabihf-gcc`), run it under `qemu-arm -L /usr/arm-linux-gnueabihf -plugin libinsncount.so` (`embedded-poc/rp2350-qemu/tools/insncount.c`, `qemu-plugin.h` of the same QEMU release) with one slot and with two copies of it, and take the difference, so the process start and the FFT planning drop out. The recall column is `docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md` and `embedded-poc/rp2350-qemu/README.md` (the 22 recordings and ft8_lib's 38 busy slots, message text only). Not measured: faithful Normal on the Cortex-M33 firmware (it needs the host FFT), an armv7 board.

## 9. Replacing the old S3 flow wholesale

Decision of the owner (2026-11-27): the old S3 flow (12 kHz spectrogram, `sync8`, fine sync, Goertzel stage 3, `dual_core.rs`, `decode_pipeline.rs`) is replaced by the cells flow, not kept beside it, because the cells flow is already faster (312 against 423 M
host instructions at 30 candidates, OSD off) and decodes more (974 against 822 of the references with the same knobs; the old flow was the ft8dec-class result). The work, in order (the first two are the plan of `S3_CELLS_IMPLEMENTATION_PLAN.md` section 5, steps 1-3, not yet done):

1. **The app's decode path onto the cells flow**: the producer (the demux into the half-dB cells as the slot is captured), the emit point (pair 87, 0.81 s before the boundary), the search, stage 3 over two workers, the deferred OSD pass (K = 6 on one core, up to 14 on two), the result to the auto-QSO FSM;
   under WiFi and the USB host (the second worker's staging and scratch about 22 KB of internal DRAM against a 15.8 KB floor: **to find or to forgo**).
2. **Parity before deletion**: the app's decodes against the old path's on the 22 vendored recordings and the wav-sim, at least equal on every one (tier B floors exist for the cells flow: `cells_flow_*` tests, `qso3_compare`).
3. **An inventory of what else uses the old flow** (the library's `decode_block`, `decode_block_streaming`, `decode_block_low_mem`, `coarse_sync_gated_spec`, `fine_sync_12k`, the FFI, `gate-bench`, `ft8-bench`, the Core2 app, `m5stack-s3-app`): a read-only pass to decide what is deleted, what stays for another consumer, and what needs a new owner.
4. **Deletion**, as its own change after parity: the modules, the `Cargo` features and the benches that only the old flow used, with `CHANGELOG` and the docs that name them.

New open decisions: **D6** the inventory of step 3 (what the old flow's pieces are still used by); **D7** whether the classic ESP32 / Core2 app moves to the cells flow in the same change or keeps the old flow until D5 is answered.

## 10. P0 as built and measured: the FT8 and FT4 cells flows on the CoreS3 (2026-11-30)

Both are options over the WSJT-X reference, off by default in the library and behind a Cargo feature in the app (`ft8-cells-flow`,
`ft4-cells-flow`), marked and tracked in Issue #766 (FT8). Every figure is from the app on the board with the SIM feed (a recording through
the real sink at real time, WiFi up) unless it says host; the design note section is the source.

| | FT8 cells (`ft8-cells-flow`) | FT4 cells (`ft4-cells-flow`) |
|---|---|---|
| slot / reply deadline | 15 s / the boundary (+ 0.5 s: the audio pipeline's bound; the window path ends 0.3-0.5 s after the boundary on air) | 7.5 s / 1 025 ms after the capture closes (`BUDGET_MS`) |
| front end, during capture | 8 kHz, half-dB byte cells (`CellsProducer`), emit at row pair 87 (14.08 s) | 12 kHz, half-dB byte rows of a 1 152-point FFT of 576 samples (`Ft4CellsProducer`) |
| search | 2-D over the cells; **24** candidates in the window path, 30 in the late path (36d-36e) | the four Costas blocks over carrier x start row, top **30** (FT4 sections 9, 13) |
| refinement, symbol spectra | from the cells | from the 16 sync symbols' phases; a direct DFT of the audio per candidate (FT4 sections 11-12) |
| gate, ladder | `d` floor 16, `CELLS_GATE_OSD`, the faithful LLR and BP | `nsync > 11`, the faithful ladder (`decode_cs_ladder`) and SNR |
| OSD | embedded (`osd174_91_into`), seeds `AD`, deferred, capped **K = 6** | the faithful ladder's (`DecodeDepth::FULL`), inline |
| SIC | none in the window; the **late path** on core 1: 2 passes, the OSD capped at 6 in each, its decodes subtracted (`p0_late`) | **off** (`MFSK_FT4_SIC=1` builds it): near stations in fixed point, 50 ms a station; on the replay 1-2 fit and add nothing (FT4 section 17) |
| AP | the partner's from the QSO stage, on core 1 at the reply-deadline slots (FT8 section 35) | blind `CQ ??? ???` and `MyCall ??? ???`, undecodable bits dropped (FT4 section 16) |
| cores | the window path's tail and OSD on both (36b); the late path on core 1 | the candidates dealt over both (cursor in internal DRAM: FT4 section 15) |
| stacks (PSRAM) | decode 48 kB, late 40 kB (36j) | slot 22 kB, worker 18 kB, from the OSD-depth-3 chain (FT4 section 18) |
| after the end | **439-446 ms** (36e, 36j) | **604 ms** median, 980 at most (FT4 section 18) |
| decodes | ~12 a slot on `qso3_busy`, the late path +2 at 3.9-4.0 s | 14 a slot on the WSJT-X sample (jt9's 14: 11 of them + the 3 above 2 700 Hz) |
| internal DRAM, USB host on battery, no radio | 63.5 kB free, largest block 26.6 kB (36j) | **39.4-39.9 kB** free after the decode (43.8 at the slot's end), largest block **10.8 kB**, flat over 37 slots (FT4 section 19): a device's attach (~21 kB) would leave ~18 kB against the 15.8 kB floor; halving the DFT memory (-23 kB) decoded on the bench and crashed in the receiver, cause open (FT4 section 20) |
| not shown | a radio (a device's attach ~21 kB), a band busier than one looped slot | a radio (the margin above: ~3 kB, and no block over 10.8 kB), a busy band (no FT4 recording of one exists) |

**What the two share and where they differ.** Both make their spectra during capture, search byte cells, and run the faithful ladder on
the few candidates the search returns; both keep hot arrays in internal DRAM and compute stacks in PSRAM, and both deal work to two cores
through an index in internal memory. They differ where the protocols do: FT8's 160 ms symbols at BT 2 leave a magnitude cell enough, so its
candidates decode from the store; FT4's 48 ms symbols at BT 1 need coherent multi-symbol LLRs, so each candidate is refined and its
spectra taken from the audio (FT4 section 8): an FT4 candidate is 16.4 ms on one core (FT4 section 12), most of it the refinement and
the DFT. FT4's SIC is a second pass of such candidates plus a subtraction over the audio, inside a 1 s budget; FT8's runs in the late path,
seconds after its window, inside a 15 s slot.

**FT8's decisions of 2026-11-27, kept.** (The window path was then estimated at the boundary + 0.31-0.42 s on one core from bench
stages; the app measured 378-380 ms with `wav_sim`, 439-446 ms with the real sink, above.) *K = 6*: on the 60 real slots the OSD adds 50 decodes to the BP's 974 (1 024 with every attempt);
K = 6 takes 33 (1 007), K = 14 47 (1 021): +1.4 % for K = 14, and a second core buys latency (the K = 6 pass 0.11 s after the boundary
instead of 0.42 s), not recall. The recall is in the SIC: 3 passes with the OSD at K = 6 find 1 183 (+17 %). The pre-BP gate costs no decode
with the capped OSD (4 780 slots: 7 347 / 1 007 with and without it at K = 6) and takes 16 % off the BP passes. *Against ft8dec* (60 real
slots, jt9's 1 338 references, host): ft8dec 30 candidates 822 / 836 (OSD off / on), 300 candidates 958 / 989; cells 30 candidates 974,
K = 6 1 007, K = 14 1 021; with the SIC ft8dec 1 036 / 1 053 (2 / 3 passes, 30 candidates) and 1 204 (its default), cells 1 171 / 1 183 (K = 6
in every round), 1 192 / 1 206 (the OSD at once). Phantoms: ft8dec 15-19, cells 24-34 (the OSD adds about 10, not all false). *The late
path into the QSO machine*: `Activator::decide` takes every message to this station heard since its last call, late ones included, and
picks the partner's by exchange stage; a late decode is answered one own period later. *D8*: the heard queue is a `heapless` MPMC queue in
`mfsk-app-shared`; producers push without blocking; the QSO task drains it at the reply deadline, drops duplicates by the 77 bits and
anything older than `PENDING_TTL` (2 own periods); a full queue drops the oldest.

**Status of the 2026-11-27 work list.** Done: the `Activator` wired to the cells flow (`qso_activator::QsoStep`, `push_heard` from the late
path); the cells flow in the app (producer, emit, search, the window over two cores, the capped OSD pass); the late path (started first,
stacks in PSRAM, section 36). **Open**: parity against the old S3 flow and its deletion (section 9: `ft8-cells-flow` is still a feature,
the old flow the default); a radio for both flows (the attach's internal DRAM, the real emit time, transmit); for FT4, a busy-band recording for its SIC. Decisions closed: D4 (FT8's late SIC stays in P0), K = 6, D8. Open: D1-D3, D5-D7.

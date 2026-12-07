# A web UI on the Pico 2 W: what it costs in RAM (2026-12-07)

Mode: design

Status: **a measurement of the HTTP layer alone and a derived budget for the rest; nothing is wired into `rp2350-wifi`, nothing ran on a board.** The question
(owner, 2026-12-07): a GUI for the Pico (P0, `PROFILES.md` section 0): a web page, or an SPI LCD. The RAM is what decides, so it was audited first.
Code: `embedded-poc/mfsk-app-shared/src/web_ui.rs` (pure `core`, no `alloc`, no dependency), tests `hosttest/mfsk-app-shared/tests/web_ui.rs`,
the Cortex-M33 measurement `embedded-poc/rp2350-qemu` (`RP2350_WEB=<n> ./run.sh fit`).

## 1. The RAM that is there (read from the ELF of `rp2350-wifi` at `5e265992`, dummy firmware blobs; sizes do not depend on them)

| | bytes | |
|---|---:|---|
| RAM in `memory.x` | 524 288 | 512 KB |
| `.data` + `.bss` + `.uninit` | 491 052 | of it `HEAP_MEM` 389 120 (380 KB), `CORE1_STACK` 32 768, `LOG` 16 416, `RX` 16 385, the USB / net / main-task statics the rest |
| left for **core 0's stack** | about 33 236 | the stack is the RAM's remainder: **every static byte added is taken from it** |

Measured elsewhere (not re-run here): core 0's stack use 30.5 KB of 33.5 KB, an emit's share alone 29.6 KB (`IC705_NETWORK_REMOTE.md`); the heap's peak 361-372 KB on IQ,
346 KB on the radio's audio, 354 KB with the TX stream (arena 380 KB). So a static buffer cannot come from the stack, and the heap's slack is 8-19 KB (IQ) and 26-34 KB (radio audio).
Flash: `.text` + `.rodata` about 813 KB of 4 MB.

## 2. Measured: the HTTP layer (Cortex-M33 under QEMU `mps2-an505`, 2026-12-07; no board)

Ring full of 24 longest messages; four requests in turn (`GET /state.json`, `GET /`, `POST /cmd`, `GET /nope`); the answer written through a writer that keeps nothing.

| | |
|---|---|
| allocation (`LIVE` / `PEAK`, the heap counter) | **0 -> 0 B**: the layer allocates nothing |
| stack used by the calls (painted area scanned after) | **208 B** (inlined at opt-level 3, no socket writer in the chain) |
| largest answer, `/state.json` with 24 rows of 37 characters | 2 592 B (host test: under 3 000 B) |
| the page, in flash | under 2 048 B (test) |
| the ring | 1 160 B (24 rows of 48 B) |
| instructions, by difference of whole runs (n = 1 .. 5) | `GET /state.json` **46 872**; `GET /` 1 153; `POST /cmd` 2 205; 404 1 112 |

46.9 k instructions at the assumed 0.12-0.17 G instructions a second (`P1_P2_DECODER_DESIGN.md` section 0; not measured for a Cortex-M33) is 0.28-0.39 ms.
The writer here counts bytes: a socket's writer adds per-chunk cost and its own frames, **not in these numbers**.

## 3. Derived: the rest of the budget (not measured)

| item | bytes | basis |
|---|---:|---|
| ring (static) | 1 160 | measured above |
| TCP buffers, one connection: rx 1 KB + tx 2 KB | 3 072 | chosen: a head and a command line fit 512 B (`REQ_MAX`); the answer is streamed |
| `StackResources<7>` -> 8 (one more socket) | +598 | 4 184 B / 7 in the ELF |
| the HTTP task's future (`POOL`) | 1-2 K | **guess**: `ntp_task`'s pool is 656 B, `cyw43_task`'s 4 424 B |
| **total, one connection** | **about 6-7 KB** | a second connection adds about 3.7 KB |

Sockets: `StackResources<7>` against DHCP 1 + the radio's UDP 3 (control, audio, CI-V) + SNTP UDP 1 + DNS 1 is 6-7 in the radio mode: **no spare socket, one must be added**.
Whether the SNTP task's DNS and UDP sockets are ever open at the same time as the radio's three was not checked.

## 4. Where the bytes can come from

- **Not the stack** (section 1). **Not `HEAP_KB` on IQ** (slack 8-19 KB against 6-7 KB: no margin left for a transient). On the radio's audio, `HEAP_KB` 380 -> 372 is inside the measured slack.
- **The 8 KB of SRAM that `memory.x` leaves out** (its comment says "SRAM4/5": RP2350 names them SRAM8 and SRAM9). embassy's own `examples/rp235x/memory.x` (commit `07b1da4`) lists them: `SRAM8 : ORIGIN = 0x20080000, LENGTH = 4K` and `SRAM9 : ORIGIN = 0x20081000, LENGTH = 4K`, "direct mapped", beside the 512 KB striped `RAM` (confirmed there 2026-12-07; **not linked in `rp2350-wifi`**, not run): a second region and `#[link_section]` on the HTTP statics would cost the main pool nothing. Untried; the first thing to try.
- The stack depth is a maximum, not a sum, **if** the HTTP task is polled from the executor beside the emit's share (it is a separate task) and not from inside it: derived from the structure, not measured. What it costs is **time**: the emit's share runs from the network loop (`ft8.rs`), so a long HTTP poll delays the audio read (the radio's UDP holds about 1 s).

## 5. Not done

Nothing on a board; no socket, no Wi-Fi, no embassy-net in the measurement; the SRAM8/9 region not linked; the HTTP task's real future size; the emit deadline with HTTP running; the SPI LCD
(**the owner chose the ILI9341, 2026-12-07: it is cheap to get, and wants DMA**). A full RGB565 320 x 240 frame is 150 KB and cannot fit, so a 16-row band (240 x 16 x 2 = 7 680 B) is drawn into RAM and
sent by DMA: `mipidsi` 0.10's `Interface` is blocking, so `mipidsi` does the init only and the pixels go through embassy-rp's `Spi<Async>::write` (`embedded-poc/rp2350-lcd-probe`: **builds, never run**; its
README has the shape and what is unchecked). Derived, not measured: the band could live in SRAM8 + SRAM9 (contiguous, 8 KB, `0x20080000..0x20082000`), which would cost the main pool nothing and keep the DMA's reads off
the striped RAM the cores use, **but those 8 KB are also what section 4 offers the web UI (6-7 KB)**: one of the two. `mipidsi` also has `ILI9225Rgb565` (176 x 220), not used: the shared UI's decode row is 14 + 22 = 36
columns, 216 px at 6 px, wider than its 176. The shared UI's `render` functions take a `DrawTarget` and plain data, but `ui/state.rs` (`std::sync::Mutex`, `std::time::Instant`) holds the types they import: untried on the RP2350.
The page has no login, but the commands that key the transmitter (`is_keying`: `call`, `cq`, `arm`) need an HTTP Basic header that matches the IC-705 account the board already holds (owner, 2026-12-07; `credentials_match`, tested on the host, 6 tests, three mutations caught). **Not done**: the HTTP task that uses it, a browser's behaviour on the 401 (a `fetch` from the page may or may not raise the prompt; not tried), and the plain-text exposure of the account on the LAN. The radio's own login does not protect the page: the board is logged in already.
`web_ui.rs` is in the shared crate's `lib.rs` but the `+esp` crates were not built; the file is `core`-only and is compiled by the host test and the QEMU crate.

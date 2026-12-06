# rp2350-wifi: the FT8 cells flow on a Pico 2 W, fed a SpyServer's IQ over Wi-Fi

A prototype of the class-1 (MCU) QSO receiver on an RP2350 (Cortex-M33, two cores, 150 MHz, 520 KB SRAM, no PSRAM): a SpyServer's int16 IQ over Wi-Fi
(cyw43, embassy-net), `IqReceiver` straight to 8 kHz, slots cut on UTC (`SlotStream`, the anchor from arrival times `AnchorEstimate`, SNTP at boot and every
10 minutes), levelled per parity (`SlotLevel`), and the cells flow (`p0_window`) on two cores: the emit at `EMIT_ROWS` (core 1 searches, both cores decode the ready
candidates), the tail decodes the emit's not-ready list, then the capped OSD; the QSO context (`QSO=...`) on core 1. Results and the design's numbers:
`docs/notes/PROFILES.md` section 0, "Update 2026-12-06"; timing: `docs/notes/FT8_REPLY_TIMELINE.md` 8.11; how to work on it: `docs/notes/EMBEDDED_WORKFLOW.md`,
"Developing a decoder on a board".

The audio comes from a SpyServer's IQ (`source spy`) or from an Icom radio's own audio over its network remote (`source icom`, `src/icom.rs`); the protocol,
the IC-705 measurements and the transmit tests: `docs/notes/IC705_NETWORK_REMOTE.md`. `icom_rx.py` is the host's client of the same protocol (RX to a WAV,
CI-V, one transmitted frame).

## Settings

**At run time** (`src/config.rs`; a line over the USB serial, `./pico.sh send "LINE"` or `pico.sh live`'s options; answered with a `config:` line, or
`config error: ...`; kept until the board reboots):

| line | meaning |
|---|---|
| `dial HZ` | the FT8 dial frequency (the IQ is asked for 5 kHz under it); a change reconnects to the server and drops the open slot |
| `spy A.B.C.D:PORT` | the SpyServer (a change reconnects) |
| `qso MYCALL PARTNER stage freq dt` / `qso off` | the QSO context (stage `calling`, `replying`, `report`, `rogers`, `signoff`) |
| `parity 0` / `1` / `any` | the slots the context applies in (the partner's) |
| `blind off` / `tail` / `all` | the blind-CQ rung (`off`: measured not to fit the emit) |
| `dump on` / `off` | the slots' audio as `A` lines, for the comparison with `jt9` |
| `proto ft8` / `ft4` | the protocol decoded, one at a time (`rx.rs`: the switch waits for the decode in flight, frees one before making the other) |
| `ft4cand N` | FT4's candidates a slot, 1-30 (30: the preset; 24 and 20 trade 0.9 % and 2.3 % of the decodes for time, `PROFILES.md` section 0) |
| `show` | the settings |

A packet that is exactly `B` (one byte) reboots to BOOTSEL (`flash.sh`).

**At build time** (environment): `WIFI_SSID`, `WIFI_PASS` (from `.wifi.env`, not committed, never printed), `HEAP_KB` (380 by default: the measured
peak is 361-372 KB; the arena is a static array), `BENCH=<file>` (the bench build: recorded slots from flash, no Wi-Fi), `RATE_OFFSET` (a development
knob, 167 KB), `NTP_HOST`. `DIAL_HZ`, `SPY_ADDR`, `QSO`, `QSO_PARITY`, `BLIND_CQ`, `DUMP` given at build time become the run-time settings' defaults at boot.

## Tools

- `pico.sh live|bench|watch [options]`: **the one command** to build, flash, capture and show the decodes as they come (UTC, SNR, DT, frequency,
  message, where it was decoded); Ctrl-C or `--minutes N` ends it with a summary (`./pico.sh` alone prints the options: `--dial`, `--qso`, `--parity`,
  `--dump`, `--no-flash`, `KEY=VALUE` build settings). `watch.sh` / `fmt.awk` show a capture; `capture.sh` is the reader both use.
- `flash.sh <tag> [secs] [env...]`: build, UF2, BOOTSEL by `B` on the CDC port, copy, capture the report to `logs/` (the ELF kept beside it).
- `dump.sh <tag> <secs> [env...]`: a `DUMP` run captured to `dumps/`, stopping when the board goes to BOOTSEL or falls silent, then the stop record read.
- `analyze_dump.py <capture>`: the slots' audio to WAVs, `jt9` (beta6) as the reference, the host's faithful (with the CQ AP) and cells flows on the same audio.
- `make_bench_slots.py`, `make_threshold_bench.py` (a partner added at `jt9`-calibrated SNRs), `score_bench.py`.
- `iq_to_pico.py` + `spy_replay.py`: a `live_cells --record-iq` recording turned into this board's SpyServer stream and replayed on its slot phase (under WSL in mirrored
  networking the Hyper-V firewall needs an inbound rule for the port).
- `synth_iq.py OUT SLOT_S DIAL slot.wav...`: slots of 12 kHz audio (FT4's or FT8's) turned into this board's SpyServer stream on the UTC grid, for
  `spy_replay.py` (many stations where the air has none). FT4's bench file: `mfsk-core/examples/pico_ft4.rs --bench OUT` (`BENCH=OUT PROTO=ft4`).
- `get-firmware.sh`: the cyw43 firmware blobs into `fw/` (not committed).

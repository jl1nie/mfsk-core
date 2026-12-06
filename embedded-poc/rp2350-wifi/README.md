# rp2350-wifi: the FT8 cells flow on a Pico 2 W, fed a SpyServer's IQ over Wi-Fi

A prototype of the class-1 (MCU) QSO receiver on an RP2350 (Cortex-M33, two cores, 150 MHz, 520 KB SRAM, no PSRAM): a SpyServer's int16 IQ over Wi-Fi
(cyw43, embassy-net), `IqReceiver` straight to 8 kHz, slots cut on UTC (`SlotStream`, the anchor from arrival times `AnchorEstimate`, SNTP at boot and every
10 minutes), levelled per parity (`SlotLevel`), and the cells flow (`p0_window`) on two cores: the emit at `EMIT_ROWS` (core 1 searches, both cores decode the ready
candidates), the tail decodes the emit's not-ready list, then the capped OSD; the QSO context (`QSO=...`) on core 1. Results and the design's numbers:
`docs/notes/PROFILES.md` section 0, "Update 2026-12-06"; timing: `docs/notes/FT8_REPLY_TIMELINE.md` 8.11; how to work on it: `docs/notes/EMBEDDED_WORKFLOW.md`,
"Developing a decoder on a board".

## Build settings (environment, read at build time)

- `WIFI_SSID`, `WIFI_PASS`: from `.wifi.env` (not committed; `flash.sh` sources it and never prints it).
- `SPY_ADDR` (`a.b.c.d:port`), `DIAL_HZ` (7 074 000 by default; 7 041 000 is the busy daytime frequency here), `NTP_HOST`.
- `HEAP_KB` (380 by default: the measured peak is 361-372 KB), `DUMP=1` (the slots' audio as `A` lines, for the comparison), `BLIND_CQ` (`off` by default:
  it does not fit, measured), `QSO="MYCALL PARTNER stage freq dt"` (+ `QSO_PARITY=0|1`).
- `BENCH=<file>`: the bench build, recorded slots from flash, no Wi-Fi (`make_bench_slots.py`, `make_threshold_bench.py`).

## Tools

- `flash.sh <tag> [secs] [env...]`: build, UF2, BOOTSEL by `B` on the CDC port, copy, capture the report to `logs/` (the ELF kept beside it).
- `dump.sh <tag> <secs> [env...]`: a `DUMP` run captured to `dumps/`, stopping when the board goes to BOOTSEL or falls silent, then the stop record read.
- `analyze_dump.py <capture>`: the slots' audio to WAVs, `jt9` (beta6) as the reference, the host's faithful (with the CQ AP) and cells flows on the same audio.
- `make_bench_slots.py`, `make_threshold_bench.py` (a partner added at `jt9`-calibrated SNRs), `score_bench.py`.
- `iq_to_pico.py` + `spy_replay.py`: a `live_cells --record-iq` recording turned into this board's SpyServer stream and replayed on its slot phase (under WSL in mirrored
  networking the Hyper-V firewall needs an inbound rule for the port).
- `get-firmware.sh`: the cyw43 firmware blobs into `fw/` (not committed).

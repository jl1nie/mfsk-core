# rp2350-pico: the FT8 cells flow on a Pico 2 W, timed

The window path of the FT8 cells flow (`CellsOptions::p0_window()`), as `../rp2350-qemu` runs it, on a real Raspberry Pi Pico 2 W (RP2350, Cortex-M33
at 150 MHz, 512 KB SRAM): the slot `qso3_busy` (8 kHz, in flash) fed in 100 ms blocks to `CellsProducer::advance_window`, the search, the candidates,
the deferred OSD pass and, with a QSO context, the partner pass (`CellsWorker::decode_partner`). Each stage is timed with TIMER0; the runs alternate one
core and two (the search's carriers cut in two, the candidates pulled from one counter, the OSD attempts dealt out). The report is sent over USB CDC.
The Pico is meant as a **QSO terminal** (a reply by the slot's boundary), not a skimmer. Results: `docs/notes/PROFILES.md` section 0 (2026-12-05).

```sh
./flash.sh <log-tag> [build env...]   # build, UF2, BOOTSEL (by `B` on the bench's port, or the button), copy to D:, read the report into logs/
./flash.sh window
./flash.sh sram PICO_RAMFUNC=1 PICO_HEAP_KB=290                                   # the library's code in SRAM (139 KB)
./flash.sh qso PICO_RAMFUNC=1 PICO_HEAP_KB=290 PICO_QSO="K1JT HA5WA rogers 2039.1 0.12" PICO_QSO_ROUNDS=0
./flash.sh band PICO_FLOW=band PICO_HEAP_KB=400                                   # band_bb's whole-band SIC (12 kHz slot): 98 s, not a QSO path
```

Build settings (environment, at build time): `PICO_QSO="MYCALL CALL stage freq dt"` the QSO context; `PICO_QSO_ROUNDS=0` the context on the partner
pass only; `PICO_RAMFUNC=1` mfsk-core's functions and read-only data, microfft and the front end's FFT linked into SRAM (`memory.x.in`, `.ramfunc`,
copied by `main`); `PICO_HEAP_KB` the heap arena (default 360); `PICO_FLOW=band` method C (`band_bb`, `PICO_BANDS`, `PICO_PASSES`).
The targeted SIC (QSO terminal, `docs/notes/PROFILES.md` section 0): `PICO_TSIC=1` (the narrow band round the partner and the SIC on the two-core runs),
`PICO_NB_TAPS` (65 taps at 500 Hz instead of 129 at 450), `PICO_SIC_SPLIT=1` (the 2560-point FFT on both cores during the SIC), `PICO_RAMFUNC=hot` (only the
hot loops in SRAM, 15 KB), `PICO_INJECT="FIELD freq dt amplitude"` (the partner's reply added to the slot as it arrives), `PICO_RESID_PASS` (the partner pass
on the residual store, off), `PICO_NBBENCH` (the narrow band's parts timed alone). The measured configuration:

```sh
./flash.sh tsic PICO_INJECT="RR73 2596 0.0 120" PICO_NB_TAPS=65 PICO_SIC_SPLIT=1 PICO_RAMFUNC=hot PICO_TSIC=1 PICO_HEAP_KB=420 \
    PICO_QSO="K1JT HA0DU rogers 2597 0.02" PICO_QSO_ROUNDS=0
```

An allocation that fails reboots to BOOTSEL too and records the request and the live heap (`LAST RUN STOPPED: kind 3`); the reboot uses SCRATCH2 / 3, so only
SCRATCH0 / 1 survive it. The stacks are painted at boot and their use printed (`stack used`).

WSL specifics: the board is reached through Windows (the boot ROM's drive is `D:`, the bench is a COM port found by its VID/PID), so `flash.sh` drives
PowerShell. A panic or a HardFault reboots into BOOTSEL and leaves its kind, line / column or LR / PC in WATCHDOG SCRATCH0-2, printed at the next
boot (`LAST RUN STOPPED`). `elf2uf2.py` writes the UF2 (family RP2350 ARM secure, `0xe48bff59`) from the flash sections, `.ramfunc`'s load image
included. The f32 FFTs that are not powers of two (`band_bb`'s 960 points) use a plain mixed-radix transform in `main.rs`.

# rp2350-usbhost-probe: what a QDX looks like to a Pico 2 W USB host

A probe, **built but never run on a board** (2026-12-07; no Pico and no QDX were at hand). A Pico 2 W is the USB *host*: it enumerates what is on its USB port
(through an OTG adapter, micro-B to A) and logs each device's **raw configuration descriptor**, so a QRP Labs QDX's UAC version, sample format and endpoint
types (the open questions of `docs/notes/PICO_QDX_USB_HOST.md`) can be read without a PC. The log goes out as defmt frames over UDP, because the USB port is
the host's and there is no console on it.

```sh
./get-embassy.sh                 # embassy at the pinned commit, into ./embassy (git-ignored); unreleased USB host is in it
WIFI_SSID=... WIFI_PASS=... LOG_HOST=a.b.c.d LOG_PORT=9999 cargo build --release     # secrets from the environment, never a file
# flash: BOOTSEL button, then copy a UF2 (../rp2350-wifi/elf2uf2.py makes one from the ELF; the CDC `B` command of rp2350-wifi does not exist here)
# read:  socat -u UDP-RECV:9999 - | defmt-print -e target/thumbv8m.main-none-eabihf/release/rp2350-usbhost-probe
```

- **Power**: the Pico's micro-B has no VBUS output and its ID pin is not wired for OTG. The device needs 5 V on the cable's VBUS from somewhere
  (an OTG Y-cable, or 5 V into the Pico's VBUS pin); the QDX has its own DC jack, and whether it also wants VBUS is not in its manual.
- `src/main.rs` is embassy's `usb_host_enum` (MIT OR Apache-2.0) plus `dump()` (the raw descriptors) and `wifi::start`. `udp_log.rs` is the defmt logger.
- It does not use `rp2350-wifi`'s dependencies: embassy at this commit changed `embassy-net`, `cyw43` and `embassy-usb`'s APIs (measured:
  70+ compile errors moving `rp2350-wifi` to it, `PICO_QDX_USB_HOST.md`).

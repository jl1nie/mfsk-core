# A QRP Labs QDX on a Pico 2 W: the USB host question (2026-12-07)

Mode: design

Status: **an assessment from manuals and source reading, plus one probe that was built and not run** (`embedded-poc/rp2350-usbhost-probe`). No Pico and no QDX were at hand. The owner
plans to connect a QDX (besides the IC-705) to the Pico 2 W (P0, `PROFILES.md` section 0). The Pico's micro-B is a device-side connector; the QDX is a USB device. So the Pico must be the host.

## 1. What the QDX is (its operating manual, firmware 1.10; not checked against a unit)

A USB **device** (Type B socket): one cable carries a **USB sound card, 48 ksps 24-bit stereo**, and a **virtual COM port for CAT** (a Kenwood TS-480 subset: `FA;`, `FR;`, `IF;`, ... and
its own `Q0`..`QB` settings commands). Power is a separate DC jack (9-12 V; 100-150 mA receiving, 1.0-1.1 A transmitting). The QDX **measures the frequency of the audio the PC sends** and
transmits at it, so the Pico would have to send the FT8 tones to it. **Not in the manual**: whether it is UAC 1 or UAC 2, its alternate settings, whether it wants VBUS from the host.

## 2. The Pico side (read from embassy `07b1da4`, 2026-12-07; nothing ran)

| | |
|---|---|
| USB host driver for the RP2350 | **exists in embassy master**: `embassy-rp/src/usb/host.rs`, with isochronous pipes, one packet per service interval, synchronised to the SOF (`iso_sof_sync`) |
| host stack and classes | `embassy-usb`'s `host` module (enumeration, hubs) with CDC ACM, UAC, HID, MSC, MIDI drivers; `test-utils` has `MockHost` for host-side tests |
| UAC host class | **playback only** (`UacOut::output_stream`), PCM, coded for UAC 2 (clock source, feedback). **No input stream**: the QDX's receive audio (isochronous IN) would be written against the pipes directly |
| **released?** | **No**: `Unreleased` in the changelogs of `embassy-rp` and `embassy-usb`; `embassy-usb-driver` is 0.3.0 there (0.2.2 released). `rp2350-wifi` builds on `embassy-rp 0.10.0` / `embassy-usb 0.6.0`, which have no host |
| earlier PR text | embassy PR #7184 (merged 2026-10-07): "isochronous transfers fail at once", before the SOF-synchronised pipes in the changelog; not re-tested |
| other routes | PIO USB (`rp-pio-usb-host`): a whole PIO block and 96 MHz or more, isochronous not stated in its README; RP2040's TinyUSB host: isochronous unconfirmed (forum reports: IN works, OUT needs a per-frame timer) |

## 3. What moving `rp2350-wifi` to that embassy costs (measured, in a copy under the scratchpad; the repository untouched)

All embassy crates on master by path: **70 compile errors in `main.rs` (27) and `icom.rs` (43)**, from `embassy-net` (feature `proto-ipv4` is `ipv4`; `embassy_net::new`, `Config`, `IpEndpoint`,
`Ipv4Address`, `StackResources` gone; `UdpSocket::new` / `TcpSocket::new` changed and fallible), `cyw43` / `cyw43-pio` (`Runner` generics, `control.init`, `PioSpi::new`) and `embassy_usb::class::cdc_acm`
(now `::device`). This is a lower bound: unresolved imports stop the compiler before type checking, and `ft8.rs`, `rx.rs`, `tx.rs`, `qso.rs` were not reached. **Mixing is not possible**:
embassy-rp master with released `embassy-net` / `cyw43` fails in the released `embassy-net-driver-channel` (`embassy-sync`'s `zerocopy_channel` changed). The whole family moves together, or none.

## 4. The probe

`embedded-poc/rp2350-usbhost-probe`: embassy's `usb_host_enum` plus `dump()` (the device identity and the **raw configuration descriptor**, which holds the UAC version, formats, endpoint types) and Wi-Fi with
`defmt` over UDP (`udp_log.rs`: a ring, whole frames, 512 B datagrams paced 5 ms apart: a burst once took the S3 off its network). Independent of `rp2350-wifi`. **Built (release; .text 202 KB, .rodata 247 KB of which the
cyw43 firmware 230 KB; .data + .bss 52 KB); never flashed.** Not tested: the Wi-Fi join, the logger's ring, the descriptor dump, any device.

## 5. What is open (in the order that decides it)

1. The QDX's descriptors (the probe, or `lsusb -v` on a PC): UAC 1 or 2, 24-bit or 16-bit alternates, endpoint types.
2. Whether the RP2350's host does **isochronous IN and OUT** at 48 kHz stereo without loss, with a USB microphone first: not shown by anything read here.
3. The power: VBUS for the QDX through the micro-B (OTG cable and 5 V in), and whether the QDX needs it.
4. Receive is an input stream to write; transmit is the tones sent once per frame (288 B a frame at 24-bit stereo, if that is the format), timed to the SOF: the existing TX stream of `rp2350-wifi` (`tx.rs`) could feed it, untested.
5. The USB port is then the host's: `rp2350-wifi`'s CDC log and `B` (BOOTSEL) command go away; Wi-Fi (UDP log, the web UI of `PICO_WEB_UI_MEMORY.md`) is the way in and out.
6. Until embassy releases the host, a dependency on it means a git or path dependency for the whole family.

The safe alternative stays as it was: QDX on the CoreS3 (USB host with UAC verified on the IC-705, `embedded-poc/CLAUDE.md`) or on a Pi Zero 2 W.

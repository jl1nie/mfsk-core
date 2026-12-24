# IC-705 bring-up on the Zero 2 W and the Pico 2 W: what is unverified and the order to check it (2026-12-11)

Mode: verification. A plan for a bench session, written from the records (`IC705_NETWORK_REMOTE.md`, `ZERO2W_WEB_UI.md`,
`PROFILES.md`, `FT8_REPLY_TIMELINE.md`, the git log up to `18ce2b12`), **before** any of it was run. Nothing below is a result.

Rules that apply (CLAUDE.md section 7 and the notes it points to): a board run is only for what the host cannot measure
(time, stack, heap, the real path); write the question, the metric and the length before each run; one configuration, once;
one UDP listener; capture logs only through `embedded-poc/scripts/flash-monitor.sh` / `rp2350-wifi/pico.sh`; the account
is in `.icom.env` (gitignored; never printed or stored in a note); transmit only into the dummy load, at the power the radio
is set to, unless the operator says otherwise.

## 1. What no radio has seen yet

| what | state in the records |
|---|---|
| `apps/portable` (Zero 2 W activation app) | host and mock radio only; on the board, only the 2026-12-04 decode timings |
| `icomnet` (IC-705 over Wi-Fi / LAN) and the USB path (CI-V serial + the radio's sound card) | against `mockradio` / a mock network remote only |
| the clock from the radio's GPS (CI-V `23 00`), Zero 2 W and Pico | mock only. The date offset (20) is **not seen on a radio**; what a radio with no fix sends is not in the CI-V reference |
| the clock trimmed by the median DT | mock only |
| the Pico's web UI (port 80, HTTP Basic for the keying commands) | "built, never run" (`a23b04ed`) |
| `rp2350-wifi/src/qso.rs` driving `crate::session::Session` | host tests; not known to have been flashed |
| transmit | into the dummy load, 7 FT8 frames decoded in slot (2026-12-06); one PTT-on went unanswered (TOT suspected); FT4 own frames: PTT FB, **ALC 0 / Po 4** twice |
| the Zero 2 W reachable on the LAN now | not checked |

## 2. Order

(2026-12-24: the Zero 2 W's steps, settings and command lines, one list for USB and one for Wi-Fi, are section 9 of `ZERO2W_WEB_UI.md`. What changed since this plan: the IC-705 as the access point takes one device
only, so the phone and the Zero 2 W cannot both join it; the app's reconnection, its clock limit and long runs have been seen against the mock.)

0. **Before the bench (no radio).** Ping / SSH the Zero 2 W; cross-build `portable` for aarch64; build the Pico firmware
   (`rp2350-wifi`); on the radio: network remote on, the user, the IP; the dummy load connected (the operator).
1. **The radio side, from the known-good Pico (about 15 min, no transmit).** Audio over the network remote and CI-V answers
   (`icom_rx.py` also works). This separates a radio fault from a Zero 2 W fault. Then CI-V **reads** only: `23 00` with and
   without a GPS fix, where the date sits (offset 20), and `sync_gps`'s error against a reference clock.
2. **The Zero 2 W on the radio (the main uncertainty, about 1 h).** Boot and Wi-Fi first (which brcmfmac arrangement works:
   client on the LAN, or AP with the radio over USB, is tested on the board, not assumed); then `--radio ic705` receive,
   compared slot by slot with the Pico's decodes; the clock (GPS, then DT trim); the page on a phone and `/events` on two.
   Metrics: the decode finished against the reply deadline (<= 15.15 s worst, `FT8_REPLY_TIMELINE.md`), RSS, clock error.
3. **The Pico's web UI, first run (about 30 min).** Port 80, the Basic-auth gate: a keying command must not pass without it.
4. **Transmit into the dummy load (about 30 min; the first transmit of the day).** A few FT8 CQ frames: is every PTT-on
   answered (check the radio's TOT setting first), ALC and Po (the record: drive amplitude ~4000, ALC ~20, Po ~45). FT4: the
   radio's own settings first, then whether ALC 0 / Po 4 repeats.
5. **If time allows: the Zero 2 W over USB** (CI-V serial + sound card): needs the cable and the OTG port assignment.

A stop condition for each step is a failure that has a cause to find, not a retry: stop, read the log, write the question
again.

## 3. Not in this session

A real QSO (the operator's decision, including taking the dummy load off), repeating a measurement already in the records,
the QDX path, the Tauri question, the waterfall.

## 4. Open choices

- Pico first (a reference for the radio) or the Zero 2 W first; this plan takes the Pico first.
- Network remote only, or the USB path too (step 5).

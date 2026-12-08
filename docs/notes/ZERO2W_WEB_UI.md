# A web / Tauri front end for the Pi Zero 2 W: requirements and the open questions (2026-12-08)

Mode: design

Status: **requirements only (owner, 2026-12-08). Nothing is built, nothing measured.** It starts after the Pico 2 W web UI is done and has run on a board
(`PICO_WEB_UI_MEMORY.md`; `rp2350-wifi` serves a page on port 80, "built, never run" at `a23b04ed`). The Pico's result decides parts of section 4.
P2 is the Zero 2 W, the cells flow alone, measured 2026-12-04 (`PROFILES.md` section 0, `FT8_REPLY_TIMELINE.md`).

## 1. Use case

SOTA / POTA **activation**: portable, outdoors, on a battery, no Internet. The station calls CQ, answers whoever calls, logs, and stops after a set number of
contacts. The CQ-side machine already exists as pure code: `embedded-poc/mfsk-app-shared/src/activator.rs` (WSJT-X's `processMessage` table, host-tested in
`hosttest/mfsk-app-shared`). `adif.rs` writes `MY_SOTA_REF` / `MY_POTA_REF`.

## 2. Requirements (owner's answers, 2026-12-08)

| | |
|---|---|
| terminals | a phone's browser, and an HDMI touch panel (Tauri or a kiosk browser). **Touch only**: no keyboard or mouse assumed. Responsive where possible. |
| main actions, in order | 1 CQ start/stop and the answer to callers (the `activator.rs` machine runs the sequence); 2 TX halt / intervention (a Halt control always in the same place; manual message pick); 3 frequency and mode (the `freq_presets` list) |
| environment | readable in direct sun (high contrast, large type, light/dark, never colour alone); one hand or gloves (large targets, a confirmation or long press on anything that keys, main controls low on the screen); **works offline** (every asset ships on the board, no CDN) |
| receive list | plain. **No** new-DXCC / unworked highlighting. |
| log | stored on the SD card; **downloaded from a phone** through the page. ADIF and ALL.TXT. |
| waterfall | **Zero 2 W only, off by default** (nothing computed or sent while off). Not on the Pico. No click-to-set Tx frequency. |
| not required | low power, a keyboard UI, the Pico showing a waterfall |

Decided 2026-12-08 (owner, one at a time):

| | |
|---|---|
| reference + counter | **both in**: a SOTA / POTA reference field (into `MY_SOTA_REF` / `MY_POTA_REF`) and a QSO count always shown. The activation thresholds (SOTA 4, POTA 10 from memory) **are checked against the programmes' own rules before a number goes into the UI**. |
| time source | **follows the radio / the decodes' DT** (the `time_sync.rs` idea). The first value still needs a means; see section 4, question 6. |
| auth | **as the Pico**: the radio's account, HTTP Basic over plain HTTP (2026-12-07 decision inherited). |
| HDMI | Tauri and a kiosk browser **both measured**; the lighter one against the reply deadline is taken. Tauri is not presumed. |

| modes | **FT8 and FT4**, switched at run time as on the Pico (`554fc1b4`). JTTY and WSPR are not part of the activation UI. |
| radio links | **IC-705 over USB (audio + CI-V)**, **IC-705 over the Wi-Fi network remote** (as `rp2350-wifi`, `IC705_NETWORK_REMOTE.md`), **a QDX-class USB audio rig** (`PICO_QDX_USB_HOST.md`). SDR (SpyServer / rtl_tcp) is not asked for. The Wi-Fi remote and the phone's access need the Zero 2 W's one radio to serve both: **how it does that is open** (section 4, question 8). |
| log files | **one ADIF file per activation**, named by reference and UTC date, uploadable as it is; ALL.TXT per day. |
| dupes | **follow `activator.rs` as it is.** Read at `c4764082`: a caller who repeats R-report gets RR73 again with no second log (`Recent`, line 325); a caller who starts over after being logged **is counted again** (test `a_dupe_who_starts_over_is_counted_again`, line 998), so the QSO counter can pass the number of distinct stations. Whether that is right for a SOTA / POTA count is **not decided**; it is checked against the programmes' rules together with the thresholds. |

Still open: how the log splits across UTC days for a POTA upload (read the upload tool's format first). Portrait and landscape both.

## 3. What exists (read from the sources at `c4764082`)

| need | where |
|---|---|
| CQ-side QSO machine | `mfsk-app-shared/src/activator.rs` (`Activator::decide`, pure) |
| ADIF with SOTA / POTA refs | `adif.rs` (`my_sota_ref`, `my_pota_ref`) |
| ALL.TXT | `all_txt.rs` |
| heard list, TX planning | `heard_queue.rs`, `tx_plan.rs`, `hunter.rs` |
| frequency presets | `freq_presets.rs` |
| web protocol (Pico) | `web_ui.rs`: `no_std`, no `alloc`; `GET /state.json` (status + 24 rows), `POST /cmd` (a settings line), Basic auth for every command but the two reads |
| LCD waterfall | `ui/waterfall.rs` |

**The Pico's page is a 1 KB poller** (`INDEX_HTML`, 2 s `fetch`) inside a RAM budget where core 0's stack is the remainder (`PICO_WEB_UI_MEMORY.md` section 1).
A rich touch UI cannot be the same file. So the earlier idea of "one front end for the Pico, the Zero 2 W and Tauri" does not hold as stated; what can be shared is
**the data contract** (the `state.json` fields and the `cmd` lines), with a minimal page on the Pico and a full one on the Zero 2 W. Decide after the Pico runs.

## 4. Open questions, each with how it is decided

1. **Backend shape on the Zero 2 W.** A std process (the `live_cells` decode path + the shared pure modules) that serves the page and the state. Does it reuse
   `web_ui.rs` (the parser and `state.json`), or a std HTTP stack? Decided by whether `web_ui.rs`'s `Request` / `Status` fit a std server without a fork (no code
   clones, memory: `feedback_no_code_clones`).
2. **Push or poll.** The Pico polls every 2 s. A 15 s FT8 slot with TX state wants push (SSE / WebSocket) for Halt feedback. Measure the latency a poll adds to "TX is off".
3. **Tauri against the slot budget.** WebKitGTK on 512 MB and 4 A53 next to a decode that already takes one core (`FT8_REPLY_TIMELINE.md` sections 6-8). Measured on the board
   with the decode running, comparing a Tauri window with a kiosk browser; the decode's finish time against the reply deadline is the number. Not asserted.
4. **Waterfall transport.** Off by default; when on, what leaves the Zero 2 W (a column per slot or a stream) and what it costs the decode. Measured, off and on.
5. **Auth.** Decided: as the Pico (section 2). State the plain-HTTP trust model in the UI docs, do not widen it silently.
6. **Time without NTP.** Decided to follow the decodes' DT. The Zero 2 W has no RTC, so a cold start has no absolute time: what `time_sync.rs` assumes for the first slot,
   and how the UTC date for the log is obtained, are read from the code before the UI is designed. A DT-following clock cannot name the date by itself.
8. **One Wi-Fi radio, two roles.** With the IC-705 over its Wi-Fi remote the Zero 2 W is a client of the radio's network; the phone also needs to reach it. Options (the radio's
   network and the phone on one LAN; an AP on the Zero 2 W with the radio over USB; both roles on one chip): which the brcmfmac driver on the Zero 2 W supports is **tested on the board**, not assumed.
7. **SD log download.** A page that lists and serves the files on the card; ADIF is split per activation (reference and UTC day). Atomic file writes, since the power can drop.

## 5. Plan (steps; each ends with the test that judges it)

| step | what | **fails if** (the definition is wrong) |
|---|---|---|
| 0 | Pico web UI run on a board; record what it taught | (a precondition, not a test) |
| 1 | Write the contract: the `state.json` fields and `cmd` lines as one table, with a test that parses both ends | a Pico firmware field is missing from the Zero 2 W's output, or the other way round |
| 2 | Zero 2 W backend: decode + `Activator` + state/cmd, no UI beyond the 1 KB page | a recorded slot sequence through `Activator` logs a QSO the host test (`hosttest/mfsk-app-shared`) does not |
| 3 | Touch UI: CQ / Halt / frequency, responsive, offline assets | Halt does not stop a keyed TX within one poll/push interval in the host model; an asset is fetched from outside the board |
| 4 | Log: SD, ADIF with the reference, ALL.TXT, download from a phone | the ADIF a SOTA / POTA upload tool refuses, or a power cut mid-write leaves a truncated file |
| 5 | Tauri trial (question 3) and the waterfall (question 4), measured | the decode's finish passes the reply deadline with either on, against the 2026-12-04 figure |

Acceptance consumers (design mode): `hosttest/mfsk-app-shared` for every pure change; the Zero 2 W built and run (the user has the board: say which steps ran on it
and which did not); the Pico page unchanged in size. `reviewer` (Opus) is required for step 1 (an interface between two targets).

## 6. What this note does not decide

The Tauri-versus-kiosk choice, push-versus-poll, whether a reference field and a QSO counter are wanted, and the activation thresholds. Each is in section 4 with
the measurement that decides it.

# A web / Tauri front end for the Pi Zero 2 W: requirements and the open questions (2026-12-08)

Mode: design

Status (2026-12-24): **the app is built (`apps/portable`: decode, QSO machines, page, log, three radio links, the clock) and runs whole activations on a host against a mock IC-705. No
part of it has met a radio, a sound card or a phone, and on the Zero 2 W only the decoder has been timed (2026-12-04).** Section 4a says what each part has seen, section 7 the long runs
against the mock, section 8 the SOTA / POTA counting, section 9 the bench checklist (**not run**). Sections 1 to 6 are the requirements and questions of 2026-12-08, with
what closed them since.
P2 is the Zero 2 W, the cells flow alone, measured 2026-12-04 (`PROFILES.md` section 0, `FT8_REPLY_TIMELINE.md`).

## 1. Use case

SOTA / POTA **activation**: portable, outdoors, on a battery, no Internet. The station calls CQ, answers whoever calls, logs, and stops after a set number of
contacts. The CQ-side machine already exists as pure code: `embedded-poc/mfsk-app-shared/src/activator.rs` (WSJT-X's `processMessage` table, host-tested in
`hosttest/mfsk-app-shared`). `adif.rs` writes `MY_SOTA_REF` / `MY_POTA_REF`.

## 2. Requirements (owner's answers, 2026-12-08)

| | |
|---|---|
| terminals | a phone's browser, and an HDMI touch panel (Tauri or a kiosk browser). **Touch only**: no keyboard or mouse assumed. Responsive where possible. |
| main actions, in order | 1 CQ start/stop and the answer to callers (the `activator.rs` machine runs the sequence); 2 TX halt / intervention (a Halt control always in the same place; manual message pick); 3 frequency and mode (the `freq_presets` list); **4 calling another activator's CQ from the heard list (added 2026-12-08), then back to CQ** |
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

Still open: how the log splits across UTC days for a POTA upload: the programmes' rules are read, the proposal is section 8. Portrait and landscape both.

## 3. What exists (read from the sources at `c4764082`)

| need | where |
|---|---|
| CQ-side QSO machine | `mfsk-app-shared/src/activator.rs` (`Activator::decide`, pure) |
| ADIF with SOTA / POTA refs | `adif.rs` (`my_sota_ref`, `my_pota_ref`) |
| ALL.TXT | `all_txt.rs` |
| heard list, TX planning | `heard_queue.rs`, `tx_plan.rs` |
| calling a station's CQ (the caller's side) | `hunter.rs` (`Hunter::call`, `decide`: WSJT-X `DecodedMessageReaction.cpp`'s table, the other half of `activator.rs`; one target at a time) |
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
2. **Push or poll.** Closed in 4b: deltas by sequence number, polling only as the fallback.
3. **Tauri against the slot budget.** WebKitGTK on 512 MB and 4 A53 next to a decode that already takes one core (`FT8_REPLY_TIMELINE.md` sections 6-8). Measured on the board
   with the decode running, comparing a Tauri window with a kiosk browser; the decode's finish time against the reply deadline is the number. Not asserted.
4. **Waterfall transport.** Off by default; when on, what leaves the Zero 2 W (a column per slot or a stream) and what it costs the decode. Measured, off and on.
5. **Auth.** Decided: as the Pico (section 2). State the plain-HTTP trust model in the UI docs, do not widen it silently.
6. **Time without NTP.** Closed 2026-12-24 (on a host): the radio's GPS gives the date and the second (`clock::sync_gps`), asked again every minute until there is a fix and every ten
   minutes after; the decodes' DTs trim it inside a limit (`clock::Discipline`, 4a). With no GPS (a QDX) the machine's own clock stands until the DTs move it, and the date is the machine's.
8. **One Wi-Fi radio, two roles.** Read 2026-12-24: **the IC-705 as the access point is out**, since "only one device can connect to the transceiver at the same time" (Icom, IC-705
   information for V1.20, p. 4): the Zero 2 W or the phone, not both. What is left gives the Zero 2 W's radio one role each time: (a) the Zero 2 W is the access point, the IC-705 (Station
   mode, 2.4 GHz only) and the phone join it; (b) the phone's hotspot, the IC-705 and the Zero 2 W join it; (c) the radio on USB and the Wi-Fi for the phone alone. (a) needs no phone to be
   there for the radio link to stand. **Tested on the board**, not assumed: section 9.
9. **Calling other activators (added 2026-12-08).** (a), (c) and (d) are closed: `Session` holds one role at a time, no rule of either programme leaves a contact out because we called
   (section 8), and the page lists the CQ rows with their modifier. (b) stays: the partner's reference is not logged. As written then: `activator.rs` never calls first (its own header); `hunter.rs` does, one target at a time. Open: (a) two machines in one activation: only one owns the TX at a time, and the hand-over
   (CQ -> call -> CQ) is a state the UI shows, not two buttons that can both be live; (b) a standard FT8 message does not carry a SOTA / POTA reference, so the other station's reference is **typed by the operator or not logged**
   (the ADIF fields `SOTA_REF` / `POTA_REF` for the partner exist in the format; whether `adif.rs` writes them is **checked in the code**); (c) whether a QSO made by calling counts towards the activation's total under SOTA / POTA
   rules (summit-to-summit and park-to-park exist in both): **read the programmes' rules**, same as the thresholds; (d) the heard list marks `CQ SOTA` / `CQ POTA` calls (the modifier tokens `activator.rs` parses) so they are easy to find
   without a "new DXCC" highlight, which stays out.
7. **SD log download.** Built (4a): the page lists and serves the files; one ADIF per activation, not split at the UTC midnight (section 8). A record is appended and synced, not
   rewritten: a cut of power loses what the writer still holds.

## 4a. Why it is built on the host first (owner, 2026-12-08)

The host build is for **judging the function: what is missing and what is more than needed**, not for efficiency. The architecture, the Zero 2 W's included, is
tuned **after** the function is settled; Tauri / waterfall load measurements (questions 3 and 4) wait for that. Until then a host number is not a board number and
is not used as one.

The judgement is made against scenarios, one table kept in this note and filled in as the host build runs. Each row is a thing the operator does on a summit;
the columns are what exists (`file:line`), what is missing, and what is more than needed.

| scenario | exists | missing / extra |
|---|---|---|
| the touch page, in a phone-sized Chromium (2026-12-08, `apps/portable/assets/index.html`, `tests/browser/smoke.js`) | `GET /` of `apps/portable` | **seen:** live over `/events`, the status (phase, partner, QSO count / target, next TX, UTC), START CQ (+ arm), HALT (`disarm` + `stop`, 112 px), a tap on a CQ row then a CALL confirm (+ arm) works a QSO to the log, band and FT8 / FT4 buttons, reference, target and station fields, new activation, the log files as download links, a sun / dark toggle, one column on a phone and two from 760 px. No outside resource (a test); no page error. **Found by the first browser run: Chrome with the account got `413`** — `web_ui::REQ_MAX` is 512 B and a browser's head is longer (client hints, accept lists, the account): host servers now parse with `HOST_REQ_MAX` 8 KB (`parse_with`). **The Pico's own page has the same limit and has never met a browser**; its `Mem` is asserted at 4 KB for SRAM8 (`web.rs:74`), so its 512 B is not raised here. Not tried: a real phone, gloves, direct sunlight, the HDMI panel, an FT4 run behind the FT4 button (the host build is FT8 only; the server answers the command with its refusal and the page shows it) |
| set the reference, the band and FT8 / FT4, start the activation | `me`, `target`, `cq TOKEN`, `arm`, `dial`, `mode` in `web_ui::COMMANDS`; `session.rs` | **host run 2026-12-08:** `me` + `target` + `cq POTA` + `arm` runs end to end in the CLI's script and `cq POTA` is asserted on the air in the session test (`the_cq_modifier_is_transmitted`). Missing: a reference-number field (the CQ token is the only carrier), `dial` / `mode` do nothing on the host (no radio), FT4 not wired in `apps/portable` |
| CQ goes out each own period; a caller is answered | `activator.rs` | **seen on the host** at -10 dB through the real cells-flow decode: CQ, report, R-report, RR73, logged (`apps/portable/tests/qso.rs`). Found: `cq POTA` / `cq NNN` went out as a plain CQ (fixed in `session.rs`) |
| two or more callers at once (waiting list, `PENDING_MAX` 8) | `activator.rs`, `air::Crowd` | **host, 2026-12-24:** a pile-up of one to three stations at a time, one in six leaving in the middle and one in eight asking again for the RR73, is worked to the target of 20 in 65 transmissions, every contact once (`a_crowd_is_worked_to_the_target`, virtual time), and for the length of section 7's runs |
| a caller repeats, drops out, or starts over (the counting question, section 2) | `activator.rs` | **seen** (`a_caller_that_repeats_is_logged_again`, the far station set to keep calling after RR73): the same call is logged again and the activation count rises with it: the dupe rule is the activator's as-is (decision 2026-12-08). By default the simulated far station answers once. A caller that drops out mid-QSO: `Crowd`, above |
| tap another activator's CQ in the heard list and call them | `hunter.rs` | the UI to pick the CQ and the way out of the CQ loop |
| leave CQ to call, then return to CQ (one activation, one log) | `Session` role + `Activation` | **built and unit-tested** (`the_count_survives_a_switch_and_the_target_counts_all_of_it`); not run through the air. The activator's dupe memory does not survive a switch |
| the other activator's reference (S2S / P2P) | | whether it is known, typed or not logged (see question 9) |
| Halt during a keyed TX; resume | `stop`, `disarm` (account needed) | **seen:** after `disarm` no further frame is keyed (`halt_mid_contact_keys_nothing_more`). **Found:** an unarmed machine still decides and logs the contact it was in; its RR73 never went out (`Logged.sent`). A `disarm` while our frame is on the air marks it aborted and the far side never hears it (`a_halt_during_our_keyed_slot_drops_the_frame`; before 2026-12-08 the simulated far station heard the cut frame). Resume is `arm` again |
| change the frequency or the mode mid-activation | commands parse | **not exercised**: needs a radio source |
| the count reaches the set number: stop, say so | `activator.rs`, `Activation` | built; `target` / `reset` are refused while a CQ runs (the running machine took its count when it was made: review 2026-12-08); the activation counts only contacts whose closing message went out; `cq` refuses with "the target is reached"; the run to the target: `a_crowd_is_worked_to_the_target`, and in section 7 (no frame in the four slots after it). **START CQ arms 10 transmissions (`ARMED_PERIODS`), about 5 minutes of FT8 with nobody answering, and then falls silent until ARM is pressed**: a choice of 2026-12-08 for a radio nobody watches, to be judged on the bench |
| the radio link drops and comes back (USB, Wi-Fi remote) | `Air::link_up`, `radio::RadioAir`, `audio::{Capture, Playback, TimedQueue}`, `cat::SerialLine`, `icomnet` | **host, 2026-12-24, against the mock.** The page says NO LINK, the slots go on (silence is decoded), and reception is back in the slot after the link is. **Faults the outage tests found, fixed:** each 100 ms of missing audio was waited for 500 ms, so a dead slot took 75 s and the engine never caught up; the stream's old time anchor left the receiver deaf for as long again after the reconnection; a PTT-on asked while the link was down was sent when it came back, with nobody left to unkey it (CI-V requests now expire); a PTT-off whose answer was lost was not repeated (now: until the radio confirms it, and no other transmission before that); the USB side never opened its serial port or its capture program again. **What no client can do: unkey a radio it cannot reach.** The mock stays keyed for the whole outage; the IC-705's own time-out timer is the guard (section 9) |
| the slot clock drifts, or the phone's clock differs | `clock::{UtcClock, Discipline, DtTrim}`, `Engine::next_slot` | **host, 2026-12-24:** the engine's clock follows every change of the offset (before, it copied the offset at the start); a change that moves the grid ends the slot it falls in and the next one is read from its own place (before, a clock moved forward left every later slot late by that much: found by `dt_trim`); setting the machine's wall clock (NTP on a phone's hotspot) moves nothing, since the offset stands on the monotonic clock. The phone's clock is not used |
| the SD card is full, missing or pulled; power is cut mid-write | `apps/portable/src/logbook.rs` | **2026-12-24: the card is written by its own thread**, as 4b asks (until then the slot path waited for each `sync_data`); a card that hangs holds nothing up, `ALL.TXT` lines are lost when 1 024 wait, **a contact never is**: one that could not be written is written with the next record (`a_full_queue_loses_lines_and_no_contact`). **Host, a directory standing for the card:** every write is appended and `sync_data`'d (a cut loses at most the record in flight); the directory is made at the first write; a path that cannot be written is counted in `Logbook::errors` and the QSO goes on (`a_log_that_cannot_be_written_does_not_stop_the_qso`). Not tried on a real card (full, pulled, FAT) |
| download the ADIF / ALL.TXT from a phone, and re-download after more QSOs | `GET /logs`, `GET /logs/<name>`, `ref`, `reset` | **seen over HTTP** (`the_log_is_downloaded_and_downloaded_again`): one `activation-YYYYMMDD-HHMMSS-CALL.adi` per activation (`reset` opens the next), `ALL-YYYYMMDD.TXT` per UTC day in WSJT-X's layout, a longer file on the second download, only those names served, no account (reads). **Decided:** a contact whose closing message was not sent is not written to the ADIF (`Logged.sent`; it stays in memory). `ref SOTA JA/TK-001` / `ref POTA JA-0001` sets the reference written as `MY_SOTA_REF` / `MY_POTA_REF`. Missing: the page's buttons for it, the Pico side (`GET /logs` answers 404 there; its `log_qso` still prints and passes no reference), the heard list as its own export (ALL.TXT has every decode) |
| FT4 | `tx_plan::Timing` (`FT8`, `FT4`), `Session::set_timing`, `Proto`, `proto ft4` | **host, 2026-12-08:** the QSO machines, the transmit plan and the engine now name a slot by its start in **ms** (FT4's 7.5 s slots are not whole seconds); `tx_plan`'s whole-second functions are the FT8 `Timing`, so the Pico's code is unchanged but for its three calls (built, not run). FT4 uses its own cells flow (emit at 5.9 s, SIC at 6.0 s, finish: the figures `apps/serve`'s FT4 SIC test uses), its encoder, ADIF `MODE=MFSK SUBMODE=FT4`, `ALL.TXT` `FT4`, and no AP (`slot_open`: the QSO context is FT8's only). A closed-loop CQ is answered and logged at -10 dB (`an_ft4_cq_is_answered_and_logged`), our frames in the odd 7.5 s slots; 40 noise-only slots decode and log nothing (`ft4_noise_only_logs_nothing`); `proto` is refused while a CQ or call runs and by a source with FT8 slots only. **QSOs completed in 40 slots (16 seeds): 16 / 16 down to -14 dB, 13 / 16 at -16 dB.** **Two limits are choices, not measurements** (`tx_plan::FT4`): the frame may be cut by at most 0.4 s and the key is released at 6.5 s. **Not measured: FT4's decode against the 7.5 s slot** (the host's virtual clock spends no time decoding; the FT4 reply deadline is tighter than FT8's: the decision comes at about 6.2 s of 7.5 s), the Pico or the Zero 2 W |
| a radio: QDX (CAT + USB sound card) | `cat::Kenwood`, `audio::{Capture, Playback}`, `radio::RadioAir`, `--radio qdx`, `Air::{live, chunk, tx_start, tx_abort, set_dial}` | **host, 2026-12-09, from the QDX manual 1.10 (section 4.10), no radio and no sound card on this machine**: CAT is `FA<11 digits>;` (read back after a set), `TQ1;` / `TQ0;` (read back), `IF;`; the sound card through `arecord` / `aplay` child processes (no audio crate), 48 kHz stereo to 8 kHz mono by a windowed-sinc FIR (alias at 5 kHz down to under 2 %, tested); a live source is read in chunks with the decoder's gain from the previous slot of the same parity (first slot of each parity assumes full scale, 32 767: see the mock-radio row for what 3 000 cost). Transmit: PTT on 0.3 s before the audio, the tones streamed into an `aplay` that never stops (silence between frames, as the IC-705 numbers say), a keep-alive command each second (the QDX's CAT timeout is on by default), PTT off after the audio, always, also on abort. Tested against a QDX simulation written from the manual: the order, the keep-alive, abort, a radio that will not key (no audio is played), a dial the radio did not take (an error, not a display), and the engine's live path (QSO completes, keyed only in our slots, Halt tells the radio). **Not run on a QDX or a card.** Open: the QDX's receive audio channels (stereo, which carries the audio is not in the manual: mono is the mean), its transmit level and whether it wants continuous silence, CAT timeout length, Linux ModemManager / brltty, the IC-705 (USB: same module with CI-V, `civ_frame`; LAN: `icom.rs` ported) |
| a radio: IC-705 over Wi-Fi / LAN | `icomnet` (`connect`, `NetIn`, `NetOut`, `IcomCat`), `--radio ic705 --icom-addr HOST`, account in `ICOM_USER` / `ICOM_PASS`; `audio::{AudioIn, AudioOut}` shared with the sound-card path | **host, 2026-12-09**: a std port of the Pico's `icom.rs` (packet layouts, ids, sequences, our own 500 ms pings, idles, token renewal, the CI-V open, stream request for 8 kHz 16-bit PCM both ways, TX buffer 150 ms), threads and channels instead of embassy. Receive audio as 8 kHz chunks; a lost packet is silence of its length (the slot's timeline is kept) and counted; CI-V requests (one in flight, 2 s) give `set_dial` (read back), `dial`, `ptt` (FB, then the radio's `1C 00` read-back), a PTT-off first in every session; transmit audio streamed all the time (blocks of 20 ms, silence when none; lead 190 ms = the radio's buffer + the queue). Reconnects when the stream stops (no audio 5 s, no CI-V 15 s, no stream 45 s: the Pico's rules). Tested against a simulated radio written from `icom.rs`'s reading of the protocol (**the same reading on both sides: this shows the port is consistent with the Pico's client, not that the radio agrees**): login, a refused login, audio in order, lost packets, CAT, the TX stream intact and paced. Seen to fail when the password field is wrong. **Not run against an IC-705.** Not carried over: the meters (ALC / Po), the radio's dial announcements |
| a radio: IC-705 over USB | `cat::CivSerial`, `--radio ic705-usb --serial …-if00 [--baud 115200] --audio-in DEV --audio-out DEV` | **host, 2026-12-09**: CI-V on the radio's USB serial port A (opcodes and framing: `civ_frame`, the CoreS3's, from hamlib's Icom backend), audio through `arecord` / `aplay` (the radio's USB sound card, 48 kHz stereo converted by ALSA `plughw:`), the rest is `RadioAir` as for the QDX. Dial set and read back, PTT acknowledged and read back (`FB` only says understood), USB-data mode at start. Tested against a simulated IC-705 with the USB echo back on and off and with the radio announcing its dial unasked (skipped while an answer is awaited), a PTT the radio acknowledged and did not take, and silence. **Not run against a radio or its sound card.** Open: the radio's `CI-V USB baud rate` and `USB Echo Back` menu settings (115200 assumed), the card's name (`arecord -l`), and the input / output level and the "USB MOD level" setting, which need a measurement. **2026-12-24, the whole path against a mock with a pseudo-terminal and stand-ins for `arecord` / `aplay` (`MockUsb`):** the transmit audio was about 0.7 s late against the 150 ms assumed: a 64 KB pipe (0.34 s of 48 kHz stereo) and `aplay`'s default 500 ms buffer; the pipe is now 4 KB, the buffer asked for 150 ms, and the lead is their sum. The capture's period is 20 ms (it was 125) and the slot is found by the stream's sample clock, as on the network. **The delay is derived, not read from a card**: the bench measures it as the DT of our own frame |
| a mock IC-705 and the whole path over the network | `mockradio` (`MockRadio`, `World`), `mock_ic705` binary, `tests/icom_mock.rs` (the two real-time tests are `#[ignore]`: run them with `--ignored`) | **host, 2026-12-09, real time against the UTC clock**: the mock speaks the radio's side of `icom.rs`'s protocol and is the radio for a *world* (a recording, or the simulated far station): it streams the world's slot as 160-sample packets, one per 20 ms, each at its UTC place (after the radio's 1.4 s burst), takes our transmit packets, places them where a radio with a 150 ms TX buffer would play them, gates them by the CI-V PTT and **decodes them with the library at PTT off**; the text is what the far station hears. **A recorded FT8 slot over the stream** (`191111_110615.wav`): 18 of the reference decoder's 20, no extras, DT against the reference median 5-9 ms, max 35 ms (the slot's first sample is found by the stream's own sample clock, `AnchorEstimate`, as the Pico does: a first version flushed the queue at the boundary and could drop the slot's first packets). **That run found the decoder's gain start**: assumed peak 3 000 gave 11 of 20 (the cells' gain shift clipped a loud slot), 12 000 / 20 000 / 32 768 gave 18 of 20; the first slot of a parity now assumes full scale. **A whole FT4 QSO over the network**, the far station's replies coming back through the radio's audio stream and ours going out through the transmit stream and PTT: CQ, the far call, our report, R-10, RR73, 73, logged (`W1AW`, ADIF and `ALL.TXT` written), 53-59 s. **Our transmit timing as the mock hears it**: DT +0.083 s for every frame; the decoder reports +0.048 s for an FT4 frame placed exactly (-0.025 s for FT8), so our frames are about 35 ms late, inside the transmit queue's 0-40 ms; the PTT went on once per frame, off after, and was left off. The same through the app: `mock_ic705 --sim cq --proto ft4` and `mfsk-portable --radio ic705 --icom-addr 127.0.0.1:50001 ...`, driven by `POST /cmd`. **The mock and the client are two readings of one protocol description by one author**: no radio has agreed with this; the 150 ms TX buffer and the burst are the IC-705 figures of `IC705_NETWORK_REMOTE.md`, the rest is the Pico's reading |
| the clock from the IC-705's GPS | `cat::Cat::gps_utc`, `cat::gps_utc_of`, `clock::{sync_gps, utc_ns, set_offset_ns}`, `--no-gps`, `tests/gps_clock.rs` | **host, 2026-12-09, against the mock radio only**: a Zero 2 W has no RTC and no NTP on a summit, so its clock is wherever it stopped. The radio's `23 00` ("MY position data", IC-705 CI-V reference 2020-07-21 p. 25) answers 27 BCD bytes ending in the UTC date `yyyymmddHHMMSS`; the date offset (20) is the sum of the field lengths, **not seen on a radio**, and what a radio with no fix sends is not in the reference. The date has a one-second resolution, so `sync_gps` polls until the radio's second **ticks over** and takes that edge as the reference (the first change between two reads, at the middle of each request): against the mock, a clock simulated 7.3 s slow, 2 000 000 s fast and 0.4 s fast is put right to 2-5 ms (loopback: the figure is the round trip, over Wi-Fi it is the CI-V round trip, not measured). The offset is one process-wide value (`clock::utc_ns` = the machine's clock + it): the slot grid, the transmit start and `PacedClock::utc` read it; a network radio's stream anchor stays on the machine's clock and is corrected when read. `main` syncs for `ic705` and `ic705-usb` after the dial is read, says the result on stderr, and leaves the machine's clock alone with no fix / no answer. **What this does not remove**: the GPS receiver's and the radio's own latency before the date reaches the CI-V answer (a 300 ms lag shows as exactly 300 ms of error in the mock, `a_gps_clock_that_lags_shows_as_its_lag`) is unknown until measured on a radio; the next stage is the median DT of the decodes (below). The radio's `1A 05 0169` "GPS Time Correct" (Auto) is a menu setting, not touched. QDX has no GPS |
| the clock trimmed by the band's DTs | `clock::DtTrim`, `Engine::dt_trim`, `Proto::dt_bias`, `--no-trim`, `tests/dt_trim.rs` (`#[ignore]`, 90 s) | **host, 2026-12-09, against the mock radio**: every decoded station reports its DT against our slot grid; their own errors scatter around zero and ours moves them all, so the **median DT** is our error (the argument of the Pico's `time_sync.rs`). A live source's engine collects the DTs less the decoder's bias for an exactly placed frame (FT8 -0.025 s, FT4 +0.048 s, measured with `mockradio`'s test), and once it has 3 (a window of 12) moves the clock's offset by 0.7 of their median (at most 0.5 s a round, nothing inside 30 ms), then empties the window. On: radios, off with `--no-trim`. **Measured**: the machine's clock set 0.45 s wrong, a recorded 20-station slot repeated every 15 s over the mock: median DT +0.535 s after round 1, +0.135 s after round 2, -0.025 s (the bias) from round 3 on and still there two slots later (19 decodes each); mutating the correction's sign fails the test. **What it is not**: the recording's stations sit at +0.95 s of the grid (it is a WSJT-X sample, not a synchronized band), so the trim walked the offset to -0.95 s to put them at zero: **on a real band with few or badly timed stations the median is a bad clock, and with the GPS sync done first it should not move far; not measured on a band**. **The guard, 2026-12-24 (`clock::Discipline`):** once the GPS has set the clock, the trim may not take it further from the GPS value than **0.30 s**, plus the GPS reading's own error, plus 50 ppm of the value's age. 0.30 s is what the early decode bears: a clock that is ahead hears every frame late, an FT4 frame ends at 5.54 s and is decoded at 5.9 s, 0.36 s of slack (FT8: 0.96 s), and 0.06 s of that is kept. On the recorded band whose stations sit 0.95 s late (they are a sample file's), twelve slots walk the clock to -0.932 s without the guard and to -0.310 s with it (`tests/clock_guard.rs`). A trim that stands at its limit is said once on stderr, with what it would mean (the radio's GPS time is late: `--gps-lag-ms`). **What the trim listens to also changed:** one opinion per station (one strong station repeating itself moved the clock), and only when more than half of the stations agree within 0.15 s: of at least three when nothing else has set the clock, of at least **eight** once the GPS has. The eight came from a long run (section 7): three callers at a time, each up to 0.3 s off, walked a GPS-set clock by up to 0.17 s and back all the time, once far enough for our own key to fall before the slot's boundary. On 56 recorded slots (1 442 decodes, `examples/dt_scatter.rs`) the median of any three stations is more than 0.35 s off one time in ten, 1.64 s at worst; with the rule, 99 % are within 0.30 s for four stations and 0.12 s for twelve |
| the decoder aimed at the QSO partner (AP) | `Session` ctx -> `ApContext`, given to `Stream.open` in the partner's slots | **measured 2026-12-08 (host, FT8, 2500 Hz SNR):** a standard call: 27 decoded with the context, 21 without over twelve seeds at -20 dB (test: 17 / 14 over eight); the cliff is -20 / -21 dB with or without it. **Found: a portable call (`JL1NIE/P`) never engages it**: `ApContext::new` is `None` for a compound call, so on a summit the AP does nothing, and the first noise-only AP guard was passing without it ever being set (`ap_is_not_engaged_for_a_compound_call` pins this). **WSJT-X does the same** (read 2026-12-08, v3.2.0-rc1 and `upstream/release/3.3` alike): `lib/ft8/ft8apset.f90` makes `msg='<'//mycall//'> '//hiscall//' RRR'` for a call `stdcall` (`lib/qra/q65/q65_set_list.f90:66`) rejects (`JL1NIE/P` has four suffix-side letters, `nslet.gt.3`), packs it as a type-4 message, and returns with `apsym(1)=99` because `i3.ne.1`; `lib/ft8/ft8b.f90:296` then skips every AP type from 2 on ("No, or nonstandard, mycall"). A `/P` is type 2 in `pack77`, never type 1, so it would fail the same test even if `stdcall` passed it. Only the CQ AP (type 1) is left to a `/P` station. **What it costs, measured on the host** (our receiving side only; the far station does not decode in this simulation, so its AP loss is not in the numbers): completed QSOs of 16 seeds in 20 slots, standard call / `/P`: 16 / 16 at -18 and -19 dB, 15 / 11 at -20, 11 / 5 at -20.5, 3 / 0 at -21 (`a_p_call_completes_fewer_qsos_at_minus_20_5_db`). With the standard call's AP forced off the -20.5 dB figure is 8 / 16, so about half of the gap is the AP and the rest is not separated. So it is not a port gap; the way round is the operator's: a standard call where the licence allows it. **Update 2026-12-09: `ApContext` now locks `/P` (#792 step 1), 48 seeds: `/P` 11 -> 23 completed at -20.5 dB; `ACTIVATION_AP_DESIGN.md`** |
| the page is open on two phones at once | `Hub` (one state, N subscribers), `/events` | **seen:** state rendered once, a never-reading subscriber is dropped and the decisions are identical (`a_stalled_display_does_not_move_the_decisions`). |

## 4b. Structures not to build (owner, 2026-12-08)

A shape that the architecture itself makes the limit is not built, and then tuned later. These are judged from the structure, **not measured**; each names what it protects.

| rule | because |
|---|---|
| **The slot path (decode, the TX deadline, the slot clock) never waits on HTTP, the UI or the SD card.** It is its own thread(s), pinned as the 2026-12-04 measurement was (one core, `taskset -c 0`); the UI side reads a snapshot or a bounded channel and a full channel drops the UI's copy, never the slot path's | a slow phone, a pulled SD card or a hung browser must not move the reply deadline (`FT8_REPLY_TIMELINE.md`, about 0.36 s of margin) |
| **No whole-state polling.** State changes go out as deltas keyed by a sequence number (the Pico's `Ring::by_seq` is that idea); a full state is sent only on connect. Polling stays as the fallback for a client that cannot hold a connection | a full 24-row answer every 2 s per client grows with clients x rate, whatever the board |
| **One state, computed once, sent to N clients.** Nothing is derived per client | two phones and the HDMI panel must cost one more write each, not one more computation |
| **The SD write is its own writer thread, append-only; the QSO record is flushed when the QSO completes**, not per message | an `fsync` on the slot path stalls it for as long as the card takes; a record lost to a power cut is the thing the log is for |
| **The waterfall reuses what the decoder already holds** (the cells are built during reception, `PROFILES.md` section 0): **checked 2026-12-08, it holds** (below); a second FFT run for the display is not built. Nothing is computed, kept or sent while no client has it open | a display that doubles the front end's work is a cost on every slot, watched or not |
| **Tauri is a thin client of the same backend on localhost**, not a second process that holds state or decodes | two owners of the QSO state are two truths; the HDMI panel and a phone must show the same one |
| **A command (Halt, a frequency) goes to the slot path through the same bounded channel as any other, and is acted on at the next safe point the slot path itself names**, not through a lock the UI thread takes | Halt must not wait behind a request handler |

**Waterfall source, read in the code (2026-12-08, not run):**
- FT8: `HalfDbCells` (`mfsk-core/src/ft8/decode_block/coarse_lib.rs:71`): the slot's power spectrum as bytes in 0.5 dB units (at most 193), bins of 3.125 Hz, **184 rows a
  slot (one per 80 ms)**, the decoder's 200-3000 Hz band, 172 KB. FT4: `Ft4Cells` (`ft4/cells/store.rs`): 251 bins of 10.4167 Hz, a row per 24 ms, 71.5 kB.
- The store is **filled a row at a time as the audio arrives**: `slot_feed` in 100 ms chunks, `producer.store().filled_rows()` (`apps/serve/src/stream.rs:318`). A display can read a row when it is
  written, so it needs no transform of its own.
- The SIC works on **a copy** of the store (`stream.rs:372`), so the original rows are unsubtracted: what the decoder searched is what the display shows.
- To handle in the design, found while reading: (a) the store covers the decoder's search band, not the whole audio; (b) the store is replaced at the next slot, so a display keeps its own
  few rows or reads each row as it is filled; (c) the byte level is set by the slot's gain shift (`gain_shift_for_peak`; a live caller passes the previous slot's peak), so the level steps at a slot
  boundary and the display normalises; (d) 896 bins a row is more than a phone needs: it is reduced in frequency and in time before it leaves the box. **Not measured**: the cost of copying a row out.

Question 2 (push or poll) is closed by the second row; question 3 and 4 remain measurements, taken after the function is settled (4a).

## 5. Plan (steps; each ends with the test that judges it)

| step | what | **fails if** (the definition is wrong) |
|---|---|---|
| 0 | Pico web UI run on a board; record what it taught | (a precondition, not a test) |
| 1 | Write the contract: the `state.json` fields and `cmd` lines as one table, with a test that parses both ends | a Pico firmware field is missing from the Zero 2 W's output, or the other way round |
| 2 | Zero 2 W backend: decode + `Activator` + state/cmd, no UI beyond the 1 KB page | a recorded slot sequence through `Activator` logs a QSO the host test (`hosttest/mfsk-app-shared`) does not |
| 3 | Touch UI: CQ / Halt / frequency, responsive, offline assets | Halt does not stop a keyed TX within one poll/push interval in the host model; an asset is fetched from outside the board |
| 4 | Log: SD, ADIF with the reference, ALL.TXT, download from a phone | the ADIF a SOTA / POTA upload tool refuses, or a power cut mid-write leaves a truncated file |
| 5 | **After the function is settled (4a):** the architecture's efficiency on the board; Tauri (question 3) and the waterfall (question 4), measured | the decode's finish passes the reply deadline with either on, against the 2026-12-04 figure |

Acceptance consumers (design mode): `hosttest/mfsk-app-shared` for every pure change; the Zero 2 W built and run (the user has the board: say which steps ran on it
and which did not); the Pico page unchanged in size. `reviewer` (Opus) is required for step 1 (an interface between two targets).

## 6. What this note does not decide

The Tauri-versus-kiosk choice, and what section 8 leaves open. Each is with the measurement or the person that decides it.

## 7. Long runs against the mock IC-705 (2026-12-24; a mock, not a radio)

`tests/soak.rs`: the program itself in its own process, driven through its page (`POST /cmd`, `GET /state.json`), a pile-up that never ends, true UTC passing midnight half-way (the
machine's clock is hours off, only the mock's GPS knows), and six outages: 3 s, 30 s, 100 s (longer than the radio's own patience), and 8, 40 and 2 s in the middle of one of our frames. Over the
network 2 % of the packets are lost in each direction all the time and the radio holds a vanished client's session for 20 s; over USB the cable is pulled.

30 minutes each, all four at once on a 4-core x86 host, seeds 1 to 4:

| | network, FT8 | network, FT4 | USB, FT8 | USB, FT4 |
|---|---|---|---|---|
| contacts in the ADIF | 14 | 33 | 17 | 32 |
| stations that logged us and are **not** in the ADIF | 0 | 0 | 0 | 0 |
| contacts twice in the ADIF | 0 | 0 | 0 | 0 |
| in the ADIF and not in the station's log: it had left / our RR73 was cut by an outage / it did not copy the RR73 and its repeat did not get through | 1 / 0 / 2 | 6 / 1 / 1 | 3 / 0 / 1 | 2 / 1 / 0 |
| our frames, of them not readable on the air (each one is an outage in the middle of a frame) | 48, 3 | 102, 3 | 51, 3 | 102, 3 |
| DT of our frames, 5 % / median / 95 % (s, less the decoder's bias) | 0.00 / 0.00 / +0.08 | -0.08 / -0.04 / +0.04 | 0.00 / 0.00 / 0.00 | -0.13 / 0.00 / +0.05 |
| longest key with the link up / with it lost (s) | 13.5 / 55 | 5.9 / 90 | 13.3 / 41 | 5.7 / 41 |
| memory after 1 min / at the end (RSS, MB) | 7.1 / 7.9 | 7.1 / 7.4 | 7.2 / 8.1 | 7.1 / 7.3 |

One ADIF file and two `ALL.TXT` a run (the midnight is crossed), no frame after the target of 8 until the operator starts again. After an outage the page says the link is back within seconds, except once over
the network: up to 80 s, when the radio still held the old session and a packet of the new login was lost too (the client starts a login again after 45 s without a stream, the Pico's rule).

Besides those: the cable pulled 148 times at random moments, for 0.05 to 4 s, keyed or not (`tests/link.rs`, `a_cable_pulled_again_and_again`, eight seeds): the next frame was heard as it was meant every time.

**Found by these runs and fixed:** the sound output was started about seven times a second for as long as the cable was out, two log lines each time; a command given while the engine waited for its first slot was
answered with an error and carried out later; `ALL.TXT` listed frames that never went out; three callers at a time walked the GPS-set clock (4a).

What the runs do not show: anything the mock and the client both read wrongly, the Zero 2 W's speed, a real card's buffers, a real radio's behaviour when its link goes. The log counts a contact when
its RR73 is due and the program is armed; if the link drops in that very frame, the partner may not have it.

## 8. SOTA / POTA: what counts, and the log

Read 2026-12-24:

| | POTA | SOTA |
|---|---|---|
| a valid activation | 10 contacts within one UTC day (rules 1.4, 2026-11-12) | 4 contacts, each with a different station; contacts with stations in the same activation zone do not count (General Rules 3.7.1; the copy read is 1.20 of 2015) |
| the same station again | the upload drops a repeat of call, day, band, mode and park; sending it costs nothing (Activator Guide) | counts once |
| contacts where we called | count; "search and pounce" is encouraged | no rule leaves them out |
| over the UTC midnight | "A single ADIF file may contain multiple UTC days" (Submitting Logs, 2026-07-08); each day needs its own 10 | the activator's choice; one upload is taken apart by the site (SOTA reflector 38635, 2025-08) |

**What stands.** One ADIF file per activation, not split at midnight, and contacts made by calling count: both as proposed on 2026-12-24.

**The two counts are on the page** (owner, 2026-12-24: "add them"; `apps/portable/src/tally.rs`, the `award` object of `state.json`, which the Pico does not have): **different stations** out of SOTA's 4, and
**this UTC day's contacts without repeats of call, band and mode** out of POTA's 10. How they count:

- under the reference that is set, as it is in each ADIF record: a contact made before `ref` was given is not in them, nor in the upload. The programme whose reference is not set is shown too, dim, with "(no ref)";
- a contact belongs to the UTC day it started in, so the POTA count starts from nothing at 00:00 UTC; the SOTA count goes on (contacts of the last 12 h);
- `JA1ABC`, `JA1ABC/P` and `JA1ABC/1` are one station: where the rule is not known, the lower number is shown;
- **after a restart they come back from the ADIF files on the card** once `me` and the same `ref` are given again. The running count and the target do not: they start from 0;
- "new activation" sets the running count to 0 and leaves these as they are while the reference stays the same, as the programmes do;
- not known to the program: whether a station is inside our own SOTA activation zone (it would not count).

Seen in tests only (`tally`'s, `the_award_counts_leave_repeats_out_and_come_back_after_a_restart`, `tests/browser/award.js` on stub elements): **the changed page has not been looked at in a browser.**

**Open: the target ("stop after N QSOs") counts contacts, repeats included, so it can stop the CQ before the activation is valid**: in that test one station that works us three times reaches a target of 3 with one
contact for either programme, and a target of 10 with six contacts before the UTC midnight and four after it leaves POTA with four. Proposed, not built: with a reference set, the target is held against that programme's
count. A SOTA and a POTA reference at once (a summit in a park) is open too: `ref` holds one of the two, and one ADIF record can hold both.

## 9. Bench checklist: **NOT RUN**

Nothing here has been done with a radio. Each step has what to look at and what stops it. Transmit into the dummy load only. Names of IC-705 menus are from general knowledge unless a source is given:
the radio's own screen decides. The account goes into the environment, not on the command line or into a note.

**0. Before the radio.** Raspberry Pi OS Lite arm64, trixie (the binary needs glibc 2.39).

```
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc cargo build --release --target aarch64-unknown-linux-gnu -p mfsk-portable --bin mfsk-portable
scp target/aarch64-unknown-linux-gnu/release/mfsk-portable ZERO:
ssh ZERO 'sudo apt install alsa-utils; ./mfsk-portable --sim cq --http 0.0.0.0:8080 --account test:test --timing'
```

- The page opens on the phone at `http://ZERO:8080`, a simulated contact is logged. Then the same with `--proto ft4`. `--timing`: "tail" is when the slot's work was done, and the reply is keyed after it. **Stop if**
  it is later than 15.2 s of an FT8 slot or 7.7 s of an FT4 slot: the reply's head would be cut (by 0.4 s in FT4 at most, then it is not sent). FT4 on the board has never been timed.
- On the radio, for both links: a GPS fix (position on the screen), `Time-Out Timer` of the CI-V / the transmitter at its shortest if the menu has one (it is the only guard when the link drops while keyed), power
  low, dummy load on.

**A. USB** (the radio on USB, the Wi-Fi free for the phone)

| | |
|---|---|
| radio | `MENU > SET > Connectors`: CI-V USB baud rate 115200 (or give `--baud`), USB echo back either way, DATA MOD = USB, **USB SEND / keying = OFF** (else opening the port can key the radio) |
| Zero 2 W | an OTG cable in the **USB** socket (not PWR), the radio at its other end; `ls -l /dev/serial/by-id/` (two IC-705 ports, `-if00` is CI-V), `arecord -l` and `aplay -l` (the card's name after `card N:`; `CODEC` is expected); `systemctl mask --now ModemManager brltty` if they are installed |

```
./mfsk-portable --radio ic705-usb --serial /dev/serial/by-id/usb-Icom_Inc._IC-705_*-if00 --audio-in plughw:CARD=CODEC --audio-out plughw:CARD=CODEC \
  --me "CALL GRID" --http 0.0.0.0:8080 --account USER:PASS --log-dir ~/logs --timing
```

1. It says the dial and "the radio's GPS: offset". **Stop if** there is no CI-V answer (baud, port) or no time with a fix (the date's place in the answer is not seen on a radio yet).
2. Ten minutes of receiving on a busy band: decodes in every slot, median DT within 0.2 s, no "clock stays ... from the GPS's" line. If that line comes on a busy band, the radio's GPS time is late: note the figure and give it as
   `--gps-lag-ms`.
3. START CQ, one frame into the dummy load: the radio keys, ALC and Po read as in the record (drive 4000: ALC about 20, Po about 45), and **the DT of our frame on another receiver**: within 0.1 s of a good station's. This
   is the one measurement of the sound card's delay.
4. Pull the cable while receiving, put it back: NO LINK, then decodes within two slots. Then in the middle of a frame: does the radio unkey by itself, and is it unkeyed when the cable is back?
5. HALT during a frame: unkeyed at once.

**B. Wi-Fi remote**

| | |
|---|---|
| network, first try | the Zero 2 W is the access point: `sudo nmcli device wifi hotspot ssid NAME password PASS band bg` (its address is 10.42.0.1); the radio's WLAN in **Station** mode joins it (2.4 GHz only), and the phone too. **Not** the radio as access point: it takes one device |
| if the hotspot does not hold both | the phone's own hotspot, with the radio and the Zero 2 W in it |
| radio | WLAN SET: remote settings, network control ON, a user and password, its address noted (fbnews.jp 2020-09); DATA MOD = WLAN; nothing else connected to its remote (it serves one client) |

```
read -r ICOM_USER; read -rs ICOM_PASS; export ICOM_USER ICOM_PASS
./mfsk-portable --radio ic705 --icom-addr ADDRESS --me "CALL GRID" --http 0.0.0.0:8080 --account USER:PASS --log-dir ~/logs --timing
```

1. The phone and the radio stay on the hotspot together for ten minutes; `ping` both. **Stop if** one of them falls off: the second arrangement, or USB.
2. As A 1 to A 3. DT and decodes also while the phone has the page open.
3. Switch the hotspot (or the radio's WLAN) off for 10 s and for 2 minutes, then in the middle of a frame: NO LINK, back within a minute, unkeyed. Does the radio stay keyed while the link is gone?
4. HALT during a frame.

**C. Then**: half an hour of either link with `--timing` kept (`2> run.txt`): RSS level, "emit out" steady, the ADIF downloaded on the phone and read by a log program. Write down for each step: run or not run, the
figure, the date.

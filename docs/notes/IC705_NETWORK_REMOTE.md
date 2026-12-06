# The IC-705's network remote: RX audio, CI-V and TX from a client of our own (2026-12-06)

What was built and measured on one day: a client of Icom's network remote (LAN / WLAN; the protocol as wfview implements it) on the host
(`embedded-poc/rp2350-wifi/icom_rx.py`) and in the Pico 2 W's firmware (`embedded-poc/rp2350-wifi/src/icom.rs`), an IC-705 at 192.168.1.53 on the home
Wi-Fi, a SpyServer (192.168.1.26) as the monitor receiver. Nothing here has been used for a contact; the transmissions went into a dummy load at the
radio's 10 % power setting.

## The protocol (read from wfview, not copied)

wfview, gitlab.com/eliggett/wfview commit e2235b27 (GPL-3.0): `include/packettypes.h` (layouts), `src/radio/icomudpbase.cpp` (ids, sequence, ping,
idle, retransmit), `src/radio/icomudphandler.cpp` (login, token, stream request, shutdown), `src/radio/icomudpaudio.cpp` (audio),
`src/radio/icomudpcivdata.cpp` (CI-V), `include/icomudpbase.h` 188-213 (`passcode()`, the username / password encoding). Three UDP streams: control
(radio 50001), CI-V and audio (their ports in the radio's status packet, 50002 / 50003 here). Every packet starts with a 16-byte little-endian header
(length, type, sequence, sender id, receiver id); some body fields are big-endian (rates, ports, the audio and CI-V `sendseq`).

**Measured against the IC-705** (host client, then the Pico):
- Login, the radio's capabilities (`IC-705`, CI-V 0xA4, rates bitmask 0x8b01 = every rate), the stream request, the status: as read. One radio, one
  client: a second client gets `busy` / status error 0xFDFFFFFF.
- RX audio as 16-bit mono PCM at 8 kHz: 320-byte packets every 20 ms (p99 27 ms, max 37 ms on the home Wi-Fi); the first 1.4 s come in a burst (the
  radio's buffer), then 8 000.0 samples a second (within a few ppm of the host's NTP clock). `jt9` decodes it; DT about 0.
- **Our own pings are required**: answering the radio's pings and sending idles is not enough; without pings of our own (500 ms, control and audio, as
  wfview) the radio stopped the audio after 90 s, twice; with them 130 s on the host and 4 min on the Pico unbroken.
- CI-V over the CI-V stream: open (magic 0x04) repeated every 100 ms until CI-V data comes back; **the radio sends nothing of its own after the open**, so
  the first command must go right after the open (gated on the radio's answer, nothing was ever sent). Read 0x03 / 0x04 / 0x1A 06 / 0x14 0A, set 0x05
  (frequency), 0x06 + 0x1A 06 (mode, data mode), 0x1C 00 (PTT), meters 0x15 11 (Po) / 0x15 13 (ALC): all answered FB.
- On the CI-V stream the radio's sequence starts past what reaches the client (2-9 "missing" at every start): retransmit requests are made on the
  control stream only.

## The Pico 2 W on the IC-705's audio (`source icom`)

- 14 slots in 4 min (7074 kHz, evening): 193 decodes, 92 % at the emit; emit done -356 ms median, -234 ms at worst (the SpyServer's IQ: -188 / -60);
  tail +351 ms median, +435 at worst (IQ: +570 / +748); heap peak 346 KB of 380 (IQ: 365): the IQ front end is not needed. 15 packets of about 12 000
  lost in 4 min, each filled with silence (up to 25 in a row; more drops the slot).
- The level is fixed for this source (gain 1, the FFT's headroom for full scale): the radio's AGC sets it. A SpyServer's IQ keeps the level learned
  per parity.
- Settings at run time over the USB serial (`config.rs`; `pico.sh live --source icom --icom A.B.C.D --dial HZ --mode usb-d`); the account is a build-time
  secret (`.icom.env`, not committed). The frequency and mode are changed only when asked; the radio's own are read and shown.

## Transmitting (host client; the monitor the Pico on the SpyServer at 7041 kHz)

`CQ JL1NIE PM95` at 1 500 Hz audio, synthesised by the library (`pi3_sweep synth8k ... RATE`), one frame, PTT over CI-V. The copies of the signal 100 Hz
either side (Hz offsets from the carrier, relative level in the SpyServer's audio, one transmission each):

| TX audio | drive (amplitude) | supply | ALC / Po (0-255) | +-100 Hz | +-200 Hz |
|---|---|---|---|---|---|
| 8 kHz, sent from PTT on, in real time | 8 000 | mains supply | 56 / 48 | -21 dB | -24 / -38 dB |
| same | 4 000 | mains supply | 19 / 45 | -25 dB | -40 dB |
| same | 2 000 | mains supply | 0 / 22 | -28 dB | -42 dB |
| same | 4 000 | PD battery | ~19 / 45 | **-10 dB** | -25 dB |
| **8 kHz, streamed all the time (wfview's way), 150 ms ahead** | 4 000 | PD battery | 19 / 45 | **-30 dB** | -42 dB |
| streamed, 300 ms ahead (`txbuffer` 300) | 4 000 | PD battery | 20 / 45 | -29 dB | -35 dB |
| streamed, 48 kHz both ways, 150 ms | 4 000 | PD battery | 20 / 45 | -28 dB | -32 dB |

- **The copies' spacing is 100.00 Hz** (99.92, 99.91, 100.08: one bin of 0.08 either side), and another strong station in the same slots has none
  (-37 dB at -100 Hz): the transmitter's, not the receiver's, and not the mains (the battery made it worse).
- **The large copies were our sending**: the TX audio sent only while keyed, in real time, left the radio's buffer near empty; wfview streams the TX
  audio all the time (silence between transmissions), so its buffer holds its latency. Streamed: -30 dB, at the same output.
- **Overdrive added to it** (an operator's question): amplitude 8 000 drove the ALC to 56 and the +-200 Hz products up; amplitude 4 000 gives ALC about 20
  and the set power.
- **What remains, -28..-30 dB at +-100 Hz,** does not move with the rate or the buffer: the level of a typical SSB transmitter's IMD figure. Not
  checked: the same radio through its USB audio (WSJT-X), which would say whether it belongs to the network path.
- 48 kHz TX gave no output twice, then worked: in between even the earlier, working 8 kHz way gave none (ALC 0, Po 4 with PTT acknowledged), and after
  the operator checked the radio it worked again. A radio state, not the rate; not identified.
- Two logins of four failed right after a transmission (the capabilities packet never came); not reproduced in six later tries (with and without a
  transmission). The client now asks for missing control packets again, as wfview (every 100 ms, four times); whether that was the cause is not known.

## What the decoder showed on the way

- **A strong signal with copies was reported at a copy's place** by every cells-flow preset (+9 dB at 1 375 Hz for `jt9`'s +29 dB at 1 474 Hz): the cells
  search ranks by a baseline-normalised score, which the signal's own sidebands lower, and the first decode of a message was kept. Fixed in the library:
  the stronger decode of a message is kept within a round, if it has no more hard errors (energy alone took a wrong place on `websdr_test11`);
  `tests/cells_strong_duplicate.rs`; the boards keep the strongest by the same rule. CHANGELOG.
- The Pico's UF2 left out `.data`: statics started with whatever an older image had left in flash (two `RefCell` "already borrowed" panics). Fixed in
  both RP2350 crates' `elf2uf2.py`.

## The Pico transmits: the QSO machines (same day, later)

The CQ side (`mfsk-app-shared/src/activator.rs`) and the caller's side (`hunter.rs`, new; WSJT-X v3.2.0-rc1 `DecodedMessageReaction.cpp` 480-600), with
`tx_plan.rs` (the slot arithmetic), host-tested in `hosttest/mfsk-app-shared`; on the board `rp2350-wifi/src/qso.rs` (decisions at the emit's end, the
emit's messages to this station with the store's SNR) and `tx.rs` (`icom_rx.py`'s way: the stream all the time, the frame 150 ms ahead, PTT over CI-V).
Commands over the USB serial (`pico.sh send "call JA1ABC"`, `"cq"`, `"arm"`); unarmed nothing is keyed.

- **Dry, 22 slots, a contact each side with `sim` decodes**: every message as the tables give it, decided 382-517 ms before the boundary; both logged once
  (ADIF to `logs/qso.adi`, the frequency read from the radio); the decoder's AP context followed the partner's stage; the receive side unchanged (emit
  -451 ms median, no slot past the boundary).
- **Armed, into the dummy load, 7 frames**: each decoded by the host on the SpyServer in its slot, DT +0.01..+0.04 s; PTT on 182-199 ms before the
  boundary, off 13.31-13.33 s after it, each answered; the audio sent +350 ms (plays +500 ms), none cut; ALC 19-21, Po 45-46; our slots not decoded; the
  arming used up, the board went dry by itself.
- **The board's memory, both found by running it**: core 0's stack (an emit's share needs 29.6 KB on the radio's audio) was overrun once the machines' state
  was a static (3.7 KB of `.data`): moved to the heap at boot, the TX packet built in place; core 0 now 30.5 KB of 33.5. The heap: the library's TX stream took
  36 KB and, live with the previous slot's tail, the peak was 374 KB of 380; the stream now keeps the pulse only (16 KB, bit for bit the same samples), the
  peak 354 KB.
- **A board reset mid-session leaves the radio holding that session**: the next one logged in and waited for audio for ever. A session with no audio 45 s
  after its start now leaves and tries again (after a flash: about a minute to stream again).
- The host's monitor (`live_cells`, `mfsk-serve`'s `slot_sic`) reported 5 of the 7 frames at a copy's place (1 376 / 1 576 Hz, -5..+14 dB). Found on a
  recorded IQ (`live_cells --record-iq`, replayed): not the monitor, its clipping (75 % of the slot's samples clipped, and the same place without clipping) or
  the SDR (the IQ peak 0.013); the transmission decodes in the cells flow at twenty places 100 Hz apart (its copies to +-1 kHz), its own with 1 hard error,
  its copies with 0, and the library's stronger-of-two rule wanted no more errors. A clean decode (at most 5) now needs only the energy margin; the boards
  the same. The recording is a test (`tests/cells_strong_duplicate.rs`). Measured and not usable to tell places apart: the tones' contrast with the other
  seven, the Costas symbols' energy and contrast, the DT (all fail on this case or on `websdr_test11`'s).
- **A session whose CI-V never answered still logged `PTT on`** (after a reconnect the radio gave the audio and kept the CI-V for an earlier session: two
  frames never keyed). Now nothing is keyed without a CI-V that has answered, a frame whose PTT on gets no answer in 1 s is dropped (PTT off sent), and a
  session with audio and no CI-V for 15 s starts again. Seen once since: a frame dropped for no answer to PTT on (cause not known; the radio's TOT, the
  operator's guess, not checked).

## Not done

The USB-audio comparison of the remaining copies; a long run on the IC-705's audio; a contact with a real station (the operator's decision).

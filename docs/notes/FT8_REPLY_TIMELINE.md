# FT8 timeline from the protocol, and the reply budget

Written 2026-12-04 after the same sum was got wrong several times in one session (Zero 2 W, `PROFILES.md` class P2). **Read this before
writing any figure of the form "the decode finishes N ms after the slot's end" or "the reply deadline is X".** It derives the budget from the
protocol's constants alone; every implementation (WSJT-X's GUI, the CoreS3's pipeline, the cells flow's emit point) is a separate fact that
sits on top of it and is listed in section 5 so that it is not mixed in.

## 1. The mistakes this note exists to stop

1. **Adding a batch time to the slot boundary.** `pi3_sweep` decodes the whole slot at once. Its milliseconds are an upper bound on the work, not
   "the time after the end": a streaming decoder builds its store during reception, starts its search at an emit point before the end, and has only a
   tail left after it (CoreS3, `FT8_WINDOW_AND_COARSE_DESIGN.md` section on the timeline: about a third of the work lies after the end).
2. **Starting the clock at 15.0 s.** The partner's last symbol arrives at 13.14 s + DT, not at the boundary. The last 1.86 s of the period hold no
   symbol of a DT = 0 partner.
3. **Taking an implementation's deadline for the protocol's.** WSJT-X's GUI commits the next message at the boundary; the protocol only requires the
   audio to start 0.5 s after it. Which one binds a given design is a separate question (section 5).
4. **Quoting one emit position.** `FT8_WINDOW_AND_COARSE_DESIGN.md` gives the cells flow's emit as 0.65 s, 0.81 s and about 0.9 s before the end in
   three places (measured at different stages). It is an implementation parameter: look up the build you mean.

## 2. The protocol's constants (as the crate has them)

| quantity | value | where |
|---|---|---|
| T/R period | 15.0 s | `ft8/mod.rs:116` (`T_SLOT_S`) |
| audio start after the period boundary, DT = 0 | 0.5 s | `ft8/mod.rs:117` (`TX_START_OFFSET_S`) |
| symbols | 79 | `ft8/params.rs:10` (`NN`) |
| symbol | 0.16 s (1920 samples at 12 kHz) | `ft8/params.rs:64` (`SYMBOL_DT`) |
| signal | 12.64 s (79 x 0.16; `NZ` = 151 680 samples) | `ft8/params.rs:14` |
| DT accepted for a given candidate | -2.5 .. +3.0 s | `decoder/frame.rs:259` (an implementation range, not the protocol's) |

## 3. The timeline (t = 0 is the start of the period in which the partner transmits)

| t | what |
|---|---|
| 0.5 + DT | the partner's first symbol |
| **13.14 + DT** | the partner's **last symbol** has arrived (0.5 + 12.64) |
| 15.0 | the next period begins (the period in which we reply) |
| **15.5** | our reply's audio begins (nominal, DT = 0) |

## 4. The reply budget

From the partner's last symbol to our audio start:

```text
available  =  15.5 - (13.14 + DT)  =  2.36 s - DT
slack      =  2.36 s - DT - D - E - L          must be >= 0
```

- **D** the decode, from the moment the partner's last symbol is in the store. Use the batch time as a **worst case** (everything after the last
  symbol); a streaming decoder does part of it earlier.
- **E** the encode of the reply (pack, LDPC, GFSK synthesis).
- **L** the output chain: audio buffer, the USB audio class, the rig's PTT / VOX turnaround. **Rig-specific, measured per rig.**
- **DT** the partner's: its clock error. A partner 1 s late has 1.36 s, not 2.36 s.

The 15.5 s is the nominal start. A receiver tolerates a late start (the crate accepts DT up to +3.0 s), so it is a soft bound; but a start `d` seconds
late ends at 13.14 + d + DT and leaves the period at `d` = 1.86 s - DT, so the tolerance is not unlimited. *The softness is my reading of the
decoder's range, not something the protocol states.*

## 5. What is not the protocol (implementation facts, kept apart)

- **WSJT-X's GUI** takes the message from the auto-sequencer **at the boundary** (`mainwindow.cpp:4657-4663`; `EMBEDDED.md`, "The transmit period,
  as WSJT-X defines it"). A decode after 15.0 s cannot change what that GUI sends in this period.
- **A VOX-keyed sender** (the CoreS3 with the IC-705) has no PTT step; the message is needed when the audio starts. The owner's 2026-09-21 reading:
  *the reply deadline is the audio start*. `FT8_WINDOW_AND_COARSE_DESIGN.md` (the consequence for `PROFILES.md`) says the same.
- **The cells flow's late path** needs the whole slot because of how the board builds its store; that is why it starts at the boundary there. A
  decoder that can decode from the signal's end has no such constraint.
- **Where the docs disagree** (not edited here, for the owner): `PROFILES.md` section 0 and `CORES3_FT8_SLOT_BUDGET.md` section 1 say the reply
  deadline is the boundary; this note and the design note above use the audio start. Which one a given product takes depends on how it keys the rig.

## 6. Worked example: Raspberry Pi Zero 2 W, the cells flow alone (measured 2026-12-04)

Board: Zero 2 W Rev 1.0, Raspberry Pi OS Lite arm64 (trixie, image 2026-12-03), 4 x A53 at 1 GHz, governor `performance`, one core (`taskset -c 0`,
`RAYON_NUM_THREADS=1`), no throttling (49.4 C at most). Binary: `pi3_sweep` for `aarch64-unknown-linux-gnu`, `--features full,cells-flow,internal-testing`
(commit `b89a92a9`). Corpus: 60 slots, the 22 recordings and the 38 of `20m_busy` of ft8_lib (`kgoba/ft8_lib` `9fec6ca3`, 12 kHz). Slot 1 left out of the
statistics (59 slots).

| config | median | p90 | max | decodes of the 60 | same message set as x86 |
|---|---|---|---|---|---|
| `cells:p0_late` | 488 ms | 516 ms | 524 ms | 1 198 | all 60 slots |
| `cells:sic2osd` | 711 ms | 783 ms | 835 ms | 1 225 | all 60 slots |
| `cells:sic3osd` | 1 069 ms | 1 187 ms | 1 249 ms | 1 239 | all 60 slots |

The same, against the budget (D = the maximum above, the worst case; E and L still to be taken off the slack):

| config | slack, DT = 0 (2.36 s - D) | slack, DT = +1 s |
|---|---|---|
| `p0_late` | 1.84 s | 0.84 s |
| `sic2osd` | 1.52 s | 0.52 s |
| `sic3osd` | 1.11 s | 0.11 s |

Faithful `Decoder<Ft8>` on `qso3_busy`, one core: Normal 9.55 s, Deep 14.7 s. Against 2.36 s it is not a reply decoder (it is a logger's); four threads
give 1.17x / 1.13x (`PI3_JT9_GAP.md` section 13 had already corrected the 60-80 % the earlier notes assumed). The cells flow's recall on the 60 slots is
in `PI3_JT9_GAP.md` section 1 (87.4 % / 88.2 % / 88.9 % for these three; it plateaus at 89.8 %); the window path's preset (`p0_window`, 30 candidates, no SIC) is lower: 73.2 % (`PI3_JT9_GAP.md` section 15, a batch run).

### The window path in time (`pi3_stream`, 2026-12-04, the same board and corpus, one core)

The table above is the batch worst case. `mfsk-core/examples/pi3_stream.rs` runs the cells flow's **window path as it streams**: the audio arrives in 100 ms chunks, the
producer builds the store, the search starts at the emit (row 174, 14.101 s, about 0.9 s before the end), only the tail is left after the end. It is a virtual-time,
one-core model driven by measured costs (a piece of work starts when its input has arrived and the core is free; nothing sleeps), so a slot takes its compute time.

| piece of work (60 slots) | median | p90 | max |
|---|---|---|---|
| producer, the slowest 100 ms chunk of a slot | 0.6 ms | 0.7 ms | 1.0 ms (no backlog: 0 ms in every slot) |
| the emit (search + ready candidates), starts at 14.101 s | 38 ms | 52 ms | 65 ms |
| **the tail, after the slot's end = the window path's `post_slotend`** | **58 ms** | 71 ms | **85 ms** |

- The window path's result is complete **15.06 s into the period (median), 15.09 s at worst**: 0.41 s before the 15.5 s audio start is left for E and L (section 4).
  Against a *boundary* deadline (15.0 s, section 5) the tail's decodes miss it by 58 to 85 ms.
- Where the 986 decodes of the 60 slots come from: the emit 380 (39 %, done about 0.86 s before the end), the tail 572 (58 %), the OSD pass 34 (3 %).
- Pi and x86 give the **same message set on every slot**; the streaming flow and the batch `cells:p0_window` differ by **one decode** (986 against 985).
- For the same `qso3_busy` the Pi costs 11 x (emit), 16 x (tail) the x86 host's: about 13 x in all. The batch `p0_window` (0.24 s) is the production (about 0.1 s over
  the 150 chunks, spread over the reception) plus these two; reading it as the time after the end overstates it four- to five-fold.
- **Not modelled**: the board's `Finalize` (SNR baseline, QSO hand-off, UI: 100-130 ms on the CoreS3), the late path, the resampler (the 8 kHz audio is
  made before the clock), a second core; the gain shift is the slot's own peak. `Finalize` adds to the tail: measure it before quoting the margin. The AP pass is below.

#### The QSO-context AP pass in the stream (`pi3_stream` with `cells-ap`, same board, corpus and day)

`CellsWorker::decode_partner` (`PI3_JT9_GAP.md` sections 22-24) runs on the same core as soon as every row it reads is written. Two measurements; the stations of the 60 slots
play the partner (`TO FROM x` with standard calls: `TO` the operator, `FROM` the partner, at the place it was decoded at; 516 stations, stage `Replying` for 384 and `Rogers` for 132).

| | median | p90 | max |
|---|---|---|---|
| the pass's cost, one partner, complete store, nothing known (`Q`) | 0.7 ms | 22 ms | 80 ms (`Replying` max 44 ms, `Rogers` 80 ms) |
| recovers the station's own message by itself (`Q`) | 516 of 516 | | |

- **That recovery is an easy test**: these are stations the regular flow already decoded, aimed at at their own place. It says the pass costs little and loses nothing it should
  find; it does not say how much it adds below the regular flow's threshold (`PI3_JT9_GAP.md` sections 22-23 have that on the host, and the false accepts of the locks).
- The distribution is heavy-tailed: most passes end at once (the BP succeeds early on a strong signal), a few cost tens of ms. The CoreS3's 245-248 ms for one partner (section 35 of
  `FT8_WINDOW_AND_COARSE_DESIGN.md`: 9 BP calls, 252 passes) is such a case; it was not reconciled with these figures.
- **In the stream** (`P`): the partner is the decoded station with the **latest DT** of each slot (59 slots; DT median 1.65 s, up to 2.45 s), the hardest case: its rows are not
  written until about the slot's end. The pass was ready 205 ms (median; 725 ms at most) after that station's last symbol, **done 275 ms (median; 749 ms at most) after it, which is
  60 ms (median; 117 ms at most) after the slot's end**; 42 of the 59 finished after the end. The window path **and** the pass are complete **15.06 s (median), 15.12 s (worst)**
  into the period: 0.38 s of the 15.5 s audio start is left for E and L. For 13 of the 59 the pass added a decode that was not yet in hand when it ran.
- A partner with an ordinary DT (a few tenths of a second) is ready at the emit (about 14.1 s), the pass costs the above, and it is done about 0.9 s before the end
  (`qso3_busy` on the x86 host: the partner at DT 0.38 s is done 892 ms before the end). That case was not run on the Pi.

How to repeat it:

- Cross-build in a container with `gcc-aarch64-linux-gnu`, glibc target (not musl: the malloc differs). The host's `~/.cargo/config.toml` may force
  `clang` and `mold` for x86_64; override the host linker and rustflags with the `CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_*` variables, use a separate
  `CARGO_TARGET_DIR`.
- **`pi3_sweep` skips a fixed 44-byte WAV header** (`pi3_sweep.rs`, `load`). Nine of the 22 ft8_lib recordings have a 202-byte header: rewrite them
  with a 44-byte header (audio unchanged) in a copy, or the first 79 samples are header bytes.
- One configuration, one run (the decodes are bit-defined: a second run only repeats the time).

## 7. Not measured

- **E**, the encode time on the Pi. **L**, the output chain: the Pi's USB audio to the IC-705 and its VOX turnaround (no IC-705 was on the Pi).
- On the Pi: `Finalize`'s equivalent (the SNR baseline and the hand-off), the late path on a second core, and the resampler; section 6's streaming run models none of them.
- The AP pass's **gain** on the Pi's real band (a weak partner below the regular threshold) and its false accepts: only the cost and the easy recovery are measured (section 6).
- The partner DT distribution on a real band.
- Memory: resident set 5.4 MB for the three configurations (`/usr/bin/time -v`, `qso3_busy`, 2026-12-04); not measured over the 60 slots.

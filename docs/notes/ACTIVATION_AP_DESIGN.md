# Activation AP: a `/P` (or `/digit`) activator's QSO-context AP on the boards

Mode: design. Issue #792 (the cells flow's QSO AP is off for a non-standard MyCall), on top of PR #793 (`ApHint` `/P`, `/R`, hashed
calls, `with_message`). Use: a SOTA / POTA activator calling CQ with `/P` (or, in JA, `/digit` outside the home call area) completes as many
QSOs as possible. The application owns the QSO state (#463); the library takes it as an `ApContext` argument.

## 0. Scope after the rework (2026-12-20)

PR #793 first carried two things: the host's `ApHint` (`/P`, `/R`, hashed calls, `with_message` as FT8 pass 13, the QSO-context rule of
`decoder/frame.rs`) and the cells flow's `ApContext` with the QSO machines and boards of #792. This branch is the second only, **embedded
only**: `Decoder<P>`, `ApHint`, `DecodeRequest` and every FT4 / FST4 / Q65 path are unchanged (a `/P` or `/1` MyCall still gets WSJT-X's
rule on the host: `ft8b.f90:333` skips AP for it). What it adds to the library is `ApCall` / `ApSuffix` (`msg::ap`, additive) and
`ihashcall_bytes`; `ApContext` takes the calls, and each lock is pinned against `pack77_message`, not against `ApHint`.
The host half stays on `feat/ap-messages`, with its open findings: FT4 / FST4 / Q65 reach through a user `ApHint`, and a precision guard
that is synthetic noise only (section 6 has the measurement that was made for it).

## 1. What limits an activation QSO, by side

**Our side (the activator's receiver)**: the cells flow's AP rung needs an `ApContext`; until this change `ApContext::new` returned `None`
for `JL1NIE/P`, so the rung never ran on a summit (`apps/portable`, commit `7e394837`).

**The hunter's side (WSJT-X's standard decoder), read 2026-12-09 from `WSJTX/wsjtx` `release/3.3`**: with HisCall `JA1ABC/P`,
`ft8apset.f90:44-57` packs `MyCall HisCall RRR`, gets `i3 = 2`, and returns before writing `apsym`, so `apsym(1)` stays 99 and
`ft8b.f90:333` skips **every** AP type from 2 on, `MyCall ??? ???` included. With HisCall `JA1ABC/2` the dummy packs as type 4 and the
result is the same. Even if it ran, `iaptype 2` locks `i3 = 001` (`ft8b.f90:358-360`), which a type 2 message (`K1ABC JA1ABC/P -10`)
contradicts. **So a hunter running WSJT-X gets no QSO AP on any message from a `/P` or `/digit` activator; only the blind CQ (type 1).**
Nothing on our side changes that; the operator's lever is the call (a standard one where the licence allows). The simulation below does
not model it: its far station does not decode.

## 2. Measured (host, `apps/portable`, cells flow f32, 2026-12-09)

`activation_qso_sweep` (`apps/portable/tests/qso.rs`, `--ignored`): QSOs completed of 48 seeds, our CQ answered by a calling station,
20 slots, AWGN at 2500 Hz. Our receive side only.

| SNR | standard, AP | standard, no AP | `/P`, AP (this change) | `/P`, no AP (the board before it) |
|---|---|---|---|---|
| -20 dB | 42 | 29 | 38 | 28 |
| -20.5 dB | 27 | 18 | 23 | 11 |
| -21 dB | 7 | 0 | 4 | 2 |

The `/P` AP doubles the completed QSOs at -20.5 dB (11 -> 23 of 48); a gap to the standard call remains (27 vs 23, 42 vs 38), not
separated (48 seeds; the type 2 codeword meets different noise).

Guards (library, `mfsk-core/tests/cells_ap.rs`): a `/P` reply at -20 dB decodes with the context in >= 15 of 20 seeds and <= 3 without;
300 x 2 noise-only slots with a `/P` context give no message with the locked calls (bound 1, as for the standard call); a `/P` context
placed at every decode of four real recordings decodes nothing with its calls. The tests build `Cmplx<f32>` cells, so running them under
`fixed-point` is still f32: **the fixed-point path and a board are not measured** (section 5).

## 3. Design, in steps

### Step 1 (this branch): `/P` and `/R` in `ApContext`
`ApContext` keeps `pack28` of the base call and a suffix per call (none / `/R` / `/P`); `lock()` sets the flag bit after each locked call
and i3 = 010 when a locked call is `/P`, 001 otherwise. Still `Copy`, no heap, 20 bytes; the same 32 / 61 / 77 locked bits.
`ApContext::new` is `None` for `/R` beside `/P` (no type 1 or 2 message holds both). Bit for bit against `ApHint::build_bits`
(`the_locks_are_the_faithful_hypotheses`, five more pairs) and against `pack77_message` (`a_suffixed_call_locks_what_pack77_sends`).
A divergence from WSJT-X's standard decoder (section 1), noted in `ApContext::new`. No board code changes: the boards pass the
operator's call as before, and a `/P` call now gets a context.

### Step 2: say when the rung is off
`ApContext::new` returning `None` must reach the operator. In `session.rs` terms: `QsoStatus` gets an `ap` field (`on` / `off: call`),
filled where the firmware builds the context (`rp2350-wifi/src/qso.rs`, `m5stack-cores3-app/src/qso_activator.rs`, `apps/portable/src/engine.rs`),
and one log line per QSO when it is off. Small, independent, host-testable (`hosttest/mfsk-app-shared`).

### Step 3: a hashed MyCall (`/digit`, compound)
Two parts, and the first is not AP:
1. **The QSO machines refuse it today**: `me JL1NIE/1 PM95` -> `a call or grid that does not pack` (`activator.rs` sends type 1 / 2 only).
   A `/digit` activator needs type 4 `CQ JL1NIE/1` (no grid), type 1 `K1ABC <JL1NIE/1> -10` and type 4 `<K1ABC> JL1NIE/1 RR73`, as
   WSJT-X sends them. That is a QSO-machine change in `mfsk-app-shared`, with its own host tests, before any AP.
2. **`ApContext` for it**, fixed-size: the passes of `ApHint::hashed_passes` (5 `<M> ??? ???`, 8 `<M> H ???` type 1; 9..=11
   `M <H> RRR | RR73 | 73` type 4) need only integers: `ihashcall(M, 22)` (type 1 c28 = `NTOKENS + h22`), the 58-bit base-38 of `M`, and
   `ihashcall(H, 12)`. Store those three (about 16 bytes more) and build the bits in `lock()`; derive by test, bit for bit, from
   `ApHint::hashed_passes`. `ihashcall` allocates (`to_ascii_uppercase`) and `pack77_type4` formats a `String`: both run once per
   `ApContext::new`, not per candidate, but a byte-wise `ihashcall` costs nothing and keeps `new` heap-free.
   Showing `<...>` as the call needs no hash table on the board: the two calls of the QSO are known, so a two-entry resolver (MyCall,
   DxCall) is enough for the rows the rung produces.

### Step 4: the first reply to a CQ (`ApStage::Calling`)
Today `Calling` has no pass: `MyCall ??? ???` on every candidate cost 2-3x the round for +0.3 dB (`PI3_JT9_GAP.md` section 22).
For an activation the first reply matters (a missed reply costs a cycle; a hunter gives up after a few). Two bounded forms, **both to
be measured before one is chosen**:
- (a) pass 5 within `WINDOW_HZ` of **our own TX frequency** (`ft8b.f90`'s `nftx` rule for types 3+, applied here to type 2), for callers
  who answer on the CQ's frequency. How many do is not known: count it in real `ALL.TXT` replies to CQs before relying on it.
- (b) pass 5 on the candidates BP failed, strongest sync first, in the time left before the reply deadline (`FT8_REPLY_TIMELINE.md`),
  so its cost is bounded by time, not count. Needs the board's per-candidate time on `fixed-point`.
Either needs its own noise-only guard (a 32-bit lock band-wide: the blind-CQ rung's guard, `cells_blind_cq.rs`, is the model).

### Not in scope
FEC-less list matching (`ft8svar`), callsign databases, Fox / Hound (#463). FT4 has no QSO AP on the boards (`apps/portable` `slot_open`).

## 4. Plan (2026-12-09)

Status: step 1 done on `feat/ap-messages` (#793, `15e12e4`); the `ApHint` narrowing that #793's review asked for is its first step
(`ab6115c`: `ApCall` shared by `ApHint` and `ApContext`, `try_with_call1` / `try_with_call2` / `try_with_report`, `has_info()` false
for a hint that locks nothing, `with_message` crate-internal). Both passed the merge gate (tiers A+B) in the pre-push hook.

### A. Close #793 (library, host) — not in this branch (section 0); kept for `feat/ap-messages`
1. **FT4 / FST4 reach** (review finding 1): `qso_hint` is shared with `ApTable::Ft4Fst4`, so a `/P` or `/1` MyCall reaches FT4 / FST4
   too, with no guard there. Decide: keep the old rule for `Ft4Fst4`, or add their noise-only guard. Default if nobody decides: the old
   rule (the evidence is FT8's only).
2. **Precision at size**: `ft8_ap_noise_slots_measure` (3 000 slots) with the QSO context's `/P` and `/1` MyCall; the CI guard has 24
   slots a label, which cannot see a small rate.
3. The PR description: the two commits above, and what is not done.
4. Acceptance: tiers A+B green, the 3 000-slot figure in the CHANGELOG, `scripts/semver-check.sh` (the new items are additive).

### B. Boards (#792)
1. **Step 2, the rung off is said** (section 3): `QsoStatus.ap` and one log line per QSO; `hosttest/mfsk-app-shared`.
2. **Step 1 on a board**: CoreS3 and Pico, a `/P` MyCall, flashed and a log captured (`embedded-poc/scripts/flash-monitor.sh`):
   the partner's reply decoded below the blind passes, 0 phantoms in N noise-only slots, on the shipped `fixed-point` path. This is
   #792's acceptance. Before it: `scripts/verify.sh` (the embedded crates compile `ap_context.rs`; host CI does not build them).
3. **Step 3.1, `/digit` in the QSO machines** (`activator.rs`, `hunter.rs`, `session.rs`): type 4 `CQ JA1ABC/2`, type 1
   `K1ABC <JA1ABC/2> -10`, type 4 `<K1ABC> JA1ABC/2 RR73`, as WSJT-X sends them; `me JA1ABC/2` accepted. Host tests and a closed
   loop in `apps/portable` first.
4. **Step 3.2, `ApCall::Hashed`**: the `h22` / `c58` / `h12` integers in `ApContext`, the passes of `ApHint::hashed_passes`, bit for
   bit; a byte-wise `ihashcall` so `new` does not allocate; a two-entry resolver (MyCall, DxCall) for `<...>` in the rows. Guards as
   for `/P` (`cells_ap.rs`), then a board run.
5. **Step 4, the first reply to a CQ**: measure first, choose after. (a) the share of replies within 50 Hz of the CQ's frequency, from
   real `ALL.TXT`; (b) the per-candidate time of pass 5 on `fixed-point` on the CoreS3, against `FT8_REPLY_TIMELINE.md`'s margin.
   Then the bounded form, with a band-wide 32-bit noise-only guard (`cells_blind_cq.rs` the model).

### C. Next minor (API)
1. `ApHint`'s `pub` fields private, getters; `mfsk-ffi` (`ap_call1` .. `ap_report`), Kotlin and Swift with it.
2. A non-standard **second** call locks: `CQ <call>` (type 4) and `??? DxCall RR73` (the skimmer hunting `JA1ABC/1`), which is what
   `with_message` was the only way to; then `with_message` stays internal for good.

### D. The hunter's side (operator, not code)
A hunter's WSJT-X has no QSO AP on a `/P` or `/digit` activator's messages (section 1). The page / display says so where the call is
set (`me`), and recommends a standard call where the licence allows. A simulated far station that decodes as WSJT-X does would
measure it; not planned until a QSO-completion figure needs it.

### Order
A1-A4 -> B1 -> B2 (board) -> B3 -> B4 -> B5; C at the next minor's window; D with B1.

### Test design (2026-12-09)
What is asserted where: bit identity (`ApContext::lock` = `ApHint::build_bits` = `pack77_message`) on the host, tier A; recall and the noise-only ceiling on the host, f32 (`cells_ap.rs`) and in the board's build (`fixed-point`, `hosttest/embedded-host/tests/embedded_ap.rs`, standard and `/P`);
the QSO machines and the operator's status on the host (`hosttest/mfsk-app-shared`, `apps/portable/tests/qso.rs`). A board run only for what the host cannot measure: time, stack, heap, the radio path.
`/P` changes none of those (the same 32 / 61 / 77 locked bits and passes): Pico `flash.sh tsic`, `PICO_QSO` `JA1ABC/P` against `K1JT`, the injected reply decodes in both, 12 decodes, times within 1 %; the CoreS3 runs are in section 6.
A board measurement is due for step 3.2 (the hashed call's integers in `ApContext`) and step 4 (pass 5's time per candidate on `fixed-point`).
**`/R` has no recall test, by design**: `ft8b.f90`'s post-CRC filter (`wsjtx_quirky`, `process_candidates.rs`) drops every message with a `/R` piece outside the contests, so a `/R` reply is not decoded with or without the context (measured: 0 of 20 at -5 dB without it). The lock is bit-identical (`a_suffixed_call_locks_what_pack77_sends`); it only matters in a contest.

### Step 3.1 as built (2026-12-09)
Scope decided with the user: Japan uses `/digit`, so both directions are needed (our call hashed; theirs hashed); **both** hashed cannot carry a report (`packjt77_grammar.f90:877-912`, matched by our codec), out of scope.
Done on the host: forms in `TxMsg::fields` (`hosttest/mfsk-app-shared/tests/hashed_calls.rs`, pinned against WSJT-X's `genStdMsgs` and the codec's types), `me` / `cq`, the stream worker's hash table (`apps/serve`), closed loops both ways (`apps/portable/tests/qso.rs`).
**Open**: the Pico's `ft8.rs` decoder table must be told the operator's call (a cross-core hand-off from `qso::command`), then a board run; the CoreS3's activator (`qso_activator.rs`, a build-time `MY_CALL`, decide-only) resolves a hashed-addressed reply since 2026-12-10 (`cells_sic::render`'s table holds the call), compiled but not run on the board; its `ApContext` takes a hashed call or partner through `ApContext::new`.

### Step 3.2 as built (2026-12-09)
`ApContext` carries `MyCall::{Std, Hashed{h22,c58}}` and the partner's `h12`. Locks equal `ApHint::hashed_passes` bit for bit and the bits `pack77_message` sends (unit tests); a suffixed partner (`K1ABC/P`) has no pass 8 (no type 1 holds a hash beside it), as on the host. Board build 11/12 at -20 dB, 0/100 noise slots. Still open: the partner as a hashed call (B3b's AP side), a board run only if heap or time is in question.

### Step 3.2, partner hashed (B3b, 2026-12-10)
Forms a `/digit` partner sends a standard MyCall (`pack77_message`): `M <H> -10 | R-10` (type 1), `<M> H RR73 | RRR | 73` (type 4, iflip 0); its first reply to our CQ, `<M> H`, is the `Calling` stage's (no pass: B5). `ApContext` locks them, 61 / 77 bits, tested bit for bit against `pack77_message`; board build 12/12 at -20 dB, 0/100 noise slots. Open: the host faithful `ApHint` has no hashed-partner pass, and no board run (the passes cost the same per candidate, see the Pico measurement above).

## 5. Not done (as of this note)
- A board: the Pico 2 W was flashed for step 1 and for the hashed MyCall / partner (section 6, logs under `embedded-poc/rp2350-pico/logs`); **the CoreS3 ran the cells flow with a standard, a `/P` and a `/digit` MyCall (section 6), in the sim only**, and no QSO has been run on the air.
- The fixed-point numeric path (section 2): the cells tests above run f32.
- Tier C; the hunter's side in simulation (section 1 is from reading the Fortran, not a run).

## 6. Measured 2026-12-20 (the boards' numeric path on the host, a Pico 2 W and a CoreS3)

**Effect** (`hosttest/embedded-host`, `fixed-point`, cells flow `p0_window` + `decode_partner`, 40 seeds a cell, AWGN, the reply at 1 500 Hz):
decoded of 40, with the context / without it (without = what `main` did for `/P` and `/digit`, where `ApContext::new` is `None`).

| reply `... RR73`, SNR | standard | `/P` | `/2` (hashed MyCall) |
|---|---|---|---|
| -18 dB | 40 / 25 | 40 / 29 | 40 / 35 |
| -20 dB | 39 / 1 | 40 / 1 | 39 / 0 |
| -22 dB | 19 / 0 | 17 / 0 | 14 / 0 |

The report reply (`Replying`) behaves alike (`/2` at -20 dB: 32 / 0). On `qso3_busy` with the reply injected at 20 placements: at amplitude 12
the context decodes 20 of 20 against 1, 3 and 5 of 20 without it; a strong reply (amplitude 18) decodes without it too. **Precision**: 400
noise-only slots a stage and form (6 forms): 1 decode with the context and 1 without (the same one), none naming a locked call (rate bound
3 / 400 a slot). Not measured: real recordings with a `/P` or `/digit` operator, and the QSO on the air.

**Cost on a Pico 2 W** (`rp2350-pico`, `qso3_busy`, the reply injected at amplitude 50, one core, `PICO_QSO_ROUNDS=0`; logs `logs/clear_*`,
`logs/pl*`): the partner pass takes 8.4-8.9 ms when the reply is decoded by the first attempt, ~220 ms when that attempt fails and the
rung and the retry run (10 BP calls), ~437 ms with two candidates (19 calls). Which one happens depends on where the reply sits on the grid,
**not on the call**: with the host's counts as the prediction, 8 of 8 placements agree on the board (standard 217 ms where `/2` had 8.7 ms,
and the other way round). On the host, 20 placements: an extra attempt in 6 (standard), 9 (`/P`), 6 (`/2`). whole 1.73-2.16 s; peak heap
245 KB in every case; stacks 33 / 17 KB (standard, `/P`) and 37 / 17 KB (`/2`). An earlier reading of one placement (8.9 against 226.7 ms) as
a cost of the hashed passes was wrong.

**Pico 2 W, `main` (07db5f56)**, the same placement and build as above (`logs/main_{std,P,hash}_hot_*`): the reply decodes in all three, the
partner pass 8.9 / 9.0 / 227.0 ms (8.8 / 8.9 / 226.7 before the merges), whole 1.73 / 1.74 / 1.97 s, peak heap 245 KB, stacks 33 / 33 / 37 KB.

**CoreS3, the cells flow in the whole app** (`MFSK_CORES3_SIM=1`, `uac` mode, `ft8-cells-flow`, the station `K1JT`, WiFi on, no radio and no USB host,
10 slots of `qso3_busy`; logs `cores3_ap_sim_{base,main,main_run2}_2026-12-20.log` in `m5stack-cores3-app/logs`, kept locally: that directory is
git-ignored, and their SSID, MACs and LAN addresses are replaced). **A standard call only**: `qso3_busy` has no message to a `/P` or `/digit` call (the `/P` run below mixes one in). `base` is 87524446 (before #809 / #810), `main` is 07db5f56 (two runs).

| | base | main | main, run 2 |
|---|---|---|---|
| panic / restart | none | none | none |
| partner place | 1650 Hz, +0.13 s | 1648 Hz, +0.10 s | 1650 Hz, +0.13 s |
| AP job on core 1 | 264 ms, then 17 ms x 3 | 242-249 ms x 4 (9 BP calls) | 16-17 ms x 3 |
| decodes a slot, steady | 12 | 11 | 12 |
| internal DRAM free, largest block | 88.9-94.3 KB, 31 744 B | 89.1-92.8 KB, 31 744 B | 88.9-94.1 KB, 31 744 B |
| late task stack, lowest free | 20 204 B | 19 960 B | 21 368 B |
| decode stack | 9 536 B | 9 536 B | 9 536 B |

The AP job's time and the decode count follow where the partner lands, not the code: the first `main` run settled at +0.10 s and the other two at
+0.13 s, as the Pico's reply did at two placements (each run of the sim finds its own grid). Memory is the same to within 250 B, and the late
task's stack differs more between two runs of `main` (19 960 and 21 368 B) than between `base` and `main`. 

**CoreS3 with a `/P` MyCall** (2026-12-20). `qso3_busy` has no message to a `/P` call, so one is mixed in on the host
(`hosttest/embedded-host` `embedded-inject`: `K1JT/P W9ABC -10`, 1100 Hz, DT 0.0, amplitude 120) and baked with `MFSK_CORES3_SIM_WAV=<that wav>`
(`.cargo/config.toml` has the default, `qso3_busy.wav`); `MFSK_CORES3_TEST_CALL=K1JT/P`. The control is the same slot with `JA1ABC W9ABC -10` and the
station `JA1ABC`. 10 slots each, logs `cores3_ap_sim_{P,std_inject}_2026-12-20.log` (local, redacted).

| | standard (`JA1ABC`) | `/P` (`K1JT/P`) |
|---|---|---|
| panic / restart | none | none |
| the reply decoded, the QSO answers `W9ABC ... R+04` | every period | every period |
| AP job on core 1 | 14 ms x 4 (1 BP call, 0 passes) | 265 ms (10 BP calls), then 1 217-1 223 ms x 3 (37 BP calls, 1 087 passes) |
| decode finished, ms after the slot's end (the log's field) | 208-224 | 201-239 in the slots without the AP job, 660-676 in the three with the long one (445 in the first) |
| decodes a slot | 12-13 | 12-13 |
| internal DRAM free, largest block | the same as above | 88.5-93.3 KB, 31 744 B |
| late task stack, lowest free | | 19 904 B (19 960-21 368 B in the runs above) |

The host reproduces the difference without the board (`embedded_ap.rs`'s window and `decode_partner`, `fixed-point`, the same slot, the reply
`MyCall W9ABC -NN` for NN = 01..18 at 1100 Hz; one run, one slot, not a distribution): the partner pass's BP calls for a standard call 1 (13 of 18), 19 (3), 37 (2); for
`/P` 1 (8 of 18), 10 (2), 19 (5), 28, 37, 46 (one each). The first candidate (the reply itself, already decoded by the window) costs 1 call in both; the rest are
the other candidates inside the partner's +-band and +-DT window (3-4 of them), each costing 9 or 18 BP calls on a failure (one slot, `/P` at -10: 18, 18 and 9). So a `/P` call is not
dearer by a different pass: the cost is the number of failing neighbours the slot has near the partner, and for these 18 slots the `/P` messages had
more of them (mean 13 calls against 8). Whether that is a property of the `/P` tones or of this slot and these 18 reports is not separated by this run.

**Against the reply budget** (`FT8_REPLY_TIMELINE.md` section 4, 2026-12-20; the sum is the one of section 4, not rebuilt from the log's words). The log's
"after the end" is measured from the slot's last audio (`cells_pipeline.rs`: "how long after the slot's last audio its decodes were all out"), so it is the
time after the period boundary, 15.0 s. The reply's audio starts at 15.5 s (the owner's reading for a VOX-keyed sender, section 5 there), so
`slack = 500 ms - after the end - E - L`, with E = 0.65 ms (the streamed waveform, section 8.5 there) and L (the USB audio and the rig's turnaround) **not measured**, so
the slack below is before L:

| slot | after the end | slack before L |
|---|---|---|
| standard call, 10 slots | 208-224 ms | 276-292 ms |
| `/P`, slots without the AP job | 201-239 ms | 261-299 ms |
| `/P`, the first AP slot (partner at -0.34 s, 265 ms of AP) | 445 ms | 55 ms |
| `/P`, the three long AP slots (partner at -0.03 s, 1.22 s of AP) | 660-676 ms | **-160 to -176 ms** |

The AP job's own time is not what is added: its log line comes before the slot's end-of-slot lines, so it is out before the end. What it takes is core 1: the
window path's emit (13.9 s into the slot, 0.89 s before the end) shares its search with core 1 only when core 1 is free (`share`, `cells_pipeline.rs`), and a
1.2 s AP job that starts when the partner's rows are in (about 13.2 s) is still running at the emit. The tail then runs on core 0 alone (the 676 ms slot: late
decodes 292 ms, OSD 156 ms, other 82 ms, after the end). *The start time of the AP job and its overlap with the emit are read from the code and the log order, not
stamped.* **Stamped later the same day** (a temporary log line where the job is sent, one run, 10 slots, not kept): the AP job is sent **13.60-13.65 s** after the slot's
first audio (not 13.2 s: `rows_needed` is the partner's end plus `WINDOW_DT_S` = 0.4 s), the emit is at 13.91-13.94 s, and the slot ends at 14.80-14.84 s; a 1.2 s job therefore
overlaps the emit and ends at the slot's end, and the 0.26 s one (10 BP calls) ends at the emit.

So with a `/P` call and a failing neighbour near the partner, the window path ends 0.16-0.18 s **after** the 15.5 s audio start with L = 0. A start that late is
inside the receiver's tolerance (section 4 there: the crate accepts DT up to +3.0 s, "soft"), but it is a DT of +0.2 s plus L that the partner's decoder sees
on our reply, and it is not the nominal start. Against a boundary deadline (section 5 there) every slot in the table misses, the standard call's too (this
CoreS3 has no transmit yet: `qso_activator.rs` decides at the window path's end and shows it).

**The cut, measured** (2026-12-20). The partner pass keeps `PARTNER_CANDIDATES` = 4 candidates inside the partner's +-25 Hz and +-0.4 s; the first is the reply's own place
(1 BP call when the window path has decoded it), the others are tried with the AP rung and cost 9-18 BP calls each when they fail. Host, `fixed-point`, `decode_partner` only:

| `PARTNER_CANDIDATES` | the CoreS3's `/P` slot, partner pass BP calls (3 DTs) | weak replies in `qso3_busy`, 36 cases (amplitude 5-12, 3 DT, 3 places), `/P` and standard: with the context | weak replies, partner place off by 0, +-6, +-12 Hz | -20 / -18 / -16 dB AWGN, 24 seeds, `/P` and standard |
|---|---|---|---|---|
| 4 (now) | 46, 46, 37 | 18 (without: 9); mean 7.0 calls, max 19 | 18 of 36 in all five | 23-24, 24, 24 of 24 |
| 2 | 19 | 18; 7.0, max 19 | 18 of 36 in all five | the same |
| 1 | 1 | 18; 5.5, max 18 | 18 of 36 in all five | the same |

(The recall cells do not move with the candidate count in any of these. A **strong neighbour** inside the +-25 Hz / +-0.4 s window, which with 1 candidate could take the only place, is the
next table.)

**A neighbour in the partner's window** (host, `fixed-point`, `K1JT/P`, the reply amplitude 9 / 12 / 16 at 3 DTs and 3 places in `qso3_busy`, a second message `CQ DX1AAA JN00` at +-15 and +-23 Hz,
0.1 s later, 108 cases a row; the neighbour is decoded in every case). A neighbour 20 dB louder than the reply (amplitude 25-60, +-10 and +-20 Hz) takes the reply out of every
case, with or without the context and with 4 candidates (0 of 144): a first run with it said nothing about the candidate count and is not in the table.

| neighbour | candidates | reply decoded, with the context | without | partner-pass BP calls, mean |
|---|---|---|---|---|
| amplitude 20 | 4 | 46 | 16 | 10.9 |
| | 2 | 46 | 16 | 9.2 |
| | 1 | **45** | 16 | 1.2 |
| amplitude 30 | 4 / 2 / 1 | 10 | 0 | 9.1 / 7.6 / 1.0 |

One reply of 108 is lost with 1 candidate, 0 with 2 (the neighbour took the place); the probe did not look at which. A single run of one slot with one message, so the one case is a count, not a rate.

Board, the same `/P` slot and station, one 10-slot run each, no panic: the window path's "after the end" in the slots with an AP job

| `PARTNER_CANDIDATES` | AP job on core 1 | after the end | slack before L |
|---|---|---|---|
| 4 | 1.2 s (37 BP calls) | 660-676 ms | -160 to -176 ms |
| 2 | 0.55-0.57 s (19 BP calls) | 406-465 ms | 35-94 ms |
| 1 | 12-20 ms (1 BP call) | 173-332 ms (7 of 10 slots under 260 ms) | 168-327 ms |

With 2 the job (13.6 s + 0.56 s = 14.2 s) still runs through the emit at 13.9 s and costs the tail 0.2 s; with 1 it is out of the way. Decodes a slot are 12-14 in all three. Not
settled: what 1 candidate does for a real partner whose remembered place is off by more than the candidate search's spread, and other neighbours than this one message. Not changed in the code:
the constant is a trade of recall in a case this table does not hold against the reply's time, and the choice is the maintainer's.

**CoreS3 with a `/digit` MyCall** (`K1JT/2`, 2026-12-20; the same build and sim, `MFSK_CORES3_TEST_CALL=K1JT/2`, 10 slots a run, logs `cores3_ap_sim_digit_*` and `_digit_rep_*`, local, redacted). Two slots from `embedded-inject`:
`<K1JT/2> W9ABC RR73` (the partner's last message: the QSO is logged in period 1 and no partner is left, so **no AP job runs**: 10 x "no AP job") and `<K1JT/2> W9ABC -10` (the report: the QSO
stays open, we send `W9ABC <K1JT/2> R+04` and the AP rung is aimed at the partner's RR73).

| | `<K1JT/2> W9ABC RR73` | `<K1JT/2> W9ABC -10` |
|---|---|---|
| panic / restart | none | none |
| the reply read as `<K1JT/2> W9ABC ...` (the board's hash table resolves the call) | every slot | every slot |
| the QSO | `TX <W9ABC> K1JT/2 73`, `LOGGED W9ABC` in period 1 | `TX W9ABC <K1JT/2> R+04` every period |
| AP job on core 1 | none | 17, 12, 12 ms (1 BP call, 0 passes), slots 4, 6, 8 |
| after the end, slots with an ordinary 15 s | 199-226 ms | 181-217 ms |
| decodes a slot | 12-13 | 12-13 |
| internal DRAM free, largest block | 91.8-101.0 KB, 31 744 B | 91.4-102.4 KB, 31 744 B |
| late task stack, lowest free | 21 404 B | 21 432 B |

Two slots end later (819 ms in the first run, 444 ms in the second): they are slots the sim fed short (172 248 and 176 136 samples of 180 000, "the source took 14 190 / 14 576 ms"), so
the slot's "end" came early; the same happens in the earlier runs (179 121 samples, a `/P` run's slot 5). Not the AP job (it was 17 ms, or absent). **What this does not show**: the AP rung deciding a reply the window path
could not (here the window path decodes it, so the pass costs one BP call), the pass's cost with failing neighbours (the `/P` slot has them, this one has the same neighbours but the partner's own message decodes at once: 1 BP call
with one candidate), a `/digit` *partner* (`ApContext`'s hashed partner) on the CoreS3, the radio's USB host, and more than 10 slots.

**CoreS3, the AP rung against noise on the board** (2026-12-20; the acceptance's "same noise-only guard on a board"). Ten synthetic slots, baked as one WAV (`MFSK_CORES3_SIM_WAV`, 3.6 MB, looped in whole slots): Gaussian noise (sigma 3000, so the
reply at amplitude 274 is at -20 dB in 2 500 Hz), and in every other slot the partner's report at -10 dB (`K1JT/P W9ABC -10`, or `<K1JT/2> W9ABC -10`: the QSO stays in the `Rogers` stage and the AP job is aimed at 1100 Hz); in the
slots between them either the partner's `RR73` at -20 dB (`weak`) or noise alone (`noise`). Four runs of 215 s (about 11 slots, the first slots and the sim's short ones among them), one a configuration, `K1JT/P` and `K1JT/2`.
The files were built on the host (`embedded-inject` over a numpy noise slot; the script is not kept), the logs are `cores3_guard_{P,D}_{weak,noise}_2026-12-20.log` (local, redacted). No panic in any.

| run | decodes in the log | AP jobs on core 1 |
|---|---|---|
| `K1JT/P`, weak | 4 reports (-9.1 to -9.9 dB) and 3 `K1JT/P W9ABC RR73` (-19.2, -19.6, -19.6 dB), nothing else | 1: 97 ms (4 BP calls) |
| `K1JT/P`, noise | 4 reports, nothing else; slots 5, 7, 9: 0 decodes | 2: 12 ms (1 BP call) |
| `K1JT/2`, weak | 4 reports and 2 `<K1JT/2> W9ABC RR73` (-18.8, -18.9 dB), nothing else | 2: 225 and 275 ms (9 and 8 BP calls) |
| `K1JT/2`, noise | 4 reports, nothing else; slots 5, 7, 9: 0 decodes | 2: 12 ms (1 BP call) |

So on the board no message that is not the partner's own came out of any of the slots: **0 phantoms in the 6 noise-only slots with the AP job armed (3 and 3), none among the weak slots either**. This is a smoke test of the board's real path
(fixed-point, the AP job on core 1, the QSO machine), not a statistic: 6 slots against the host's 100 a stage (0 of 100 for standard, `/P` and `/2`, section 6 above), and the host's count stands as the guard. The weak RR73 was read 5 times in all (3 and 2), in the
weak runs; **whether the AP rung or the blind passes read it was not told by the log then** (it printed the text, not the pass; the next paragraph does), and the host's figure for -20 dB is 0 / 1 of 12 without the context against 12 of 12 with it.
The sim's phase also moved between runs (the report at +0.62, +0.29, -0.26 or -0.03 s; short slots of 172-176 k samples), which is why the run's AP slots are not the same ones in each.

**Who read the weak reply** (CoreS3 log change, 2026-12-20: a decode that assumed bits is now logged with ` [ap] pass N` / ` [a7]` / ` [a8]`, the blind rows' lines unchanged; `PASS_IDS.md` for N). Two more runs, `K1JT/P`:
- `K1JT/2` weak, rerun with the tag: the RR73 at -18.8 dB has **no tag**: the blind passes read it. So "-20 dB" in the runs above is within the blind passes' reach on this board (and the host's "without the context 0 of 12" at -20 dB was with noise clipped at 16 bits), and those runs do not show the AP rung working.
- Levels -20, -21.5, -23, -24.5 and -26 dB in five slots (amplitude 274 / 230 / 194 / 163 / 137 over the same noise, the report at -10 dB in the slots between; one 235 s run, so each level once, in the slot order the sim's phase gave): the reply at the first level was read untagged
  (-19.5 dB, blind); at the third (-22.4 dB as the decode reports it) **`K1JT/P W9ABC RR73 [ap] pass 10`** (iaptype 6, `... RR73`), the AP job 115 ms (4 BP calls); the other three levels gave no decode. One decode a level: it is a demonstration that the AP rung on the board reads a reply
  the blind passes did not, **not a threshold**: the host's sweeps (section 6 above, and `mfsk-core/tests/cells_ap.rs`) are the figures.
- The same five levels with `K1JT/2` (the hashed MyCall; `<K1JT/2> W9ABC RR73`, the report `<K1JT/2> W9ABC -10`; 14 slots in one run; a first run is not counted: the grid slid by 266 ms in its second slot and the slots no longer matched the file). The replies sit in the even slots,
  the level in slot 2 / 4 / 6 / 8 / 10 being -20 / -21.5 / -23 / -24.5 / -26 dB and slots 12, 14 repeating the first two:

  | slot | level | result |
  |---|---|---|
  | 2 | -20 dB | no decode (no AP job yet: the partner was first heard in slot 1) |
  | 4 | -21.5 dB | **`<K1JT/2> W9ABC RR73 [ap] pass 8`** (-20.2 dB as reported), AP job 503 ms, 17 BP calls |
  | 6 | -23 dB | no decode, no AP job logged |
  | 8 | -24.5 dB | AP job 255 ms (9 BP calls), nothing decoded |
  | 10 | -26 dB | AP job 9 ms (0 BP calls), nothing decoded |
  | 12 | -20 dB | **`[ap] pass 8`** again (-20.2 dB), AP job 213 ms (8 BP calls) |
  | 14 | -21.5 dB | no decode (the capture ends before its AP line) |

  So the hashed MyCall's AP rung reads a reply on the board too (pass 8, `MyCall DxCall ...`, iaptype 3), twice in two tries at -20 / -21.5 dB; at -20 dB in slot 2, with no AP job yet, nothing was read. The AP jobs of 213-503 ms are the cost of the candidates of a failing busy-free noise slot
  (the `/P` run's 115 ms at one failing candidate); the window path's end was not read from this run.

# `ApHint::with_message` against signals WSJT-X itself made (2026-12-09)

`with_message` is crate-internal since the #793 review (`__internal::ap::with_message`); `call1` / `call2` are the public way to name a `/P`, `/R` or hashed call.

Why: the tests of pass 13 (`ft8::ap_message_tests`, `tests/ft8_ap_message.rs`) pack the transmitted message with this
crate's `pack77_message` and also lock it with the same function, so they cannot show that the **hash bits** (22 and 12
bits of a non-standard call) are the ones WSJT-X sends. `tests/fixtures/pack77_rc1.tsv` checks `pack77_message` against
WSJT-X's own `pack77` bit for bit (608 rows with `<...>`, both `<X> Y -nn` and `X <Y> RR73` shapes), at rc1; this note is
the end-to-end check at **v3.3.0-beta13**, with a waveform from WSJT-X's encoder and the crate's decoder.

## Result (not a gate: nothing here runs in CI)

`ft8sim` of v3.3.0-beta13, 8 files per message, 1500 Hz, DT 0.5 s, -22 dB (its own SNR in 2500 Hz), decoded with
`rx_freq` 1500 Hz and `freq_hint` 1500 Hz:

| sent by `ft8sim` | hint | no hint | with the hint (by pass 13) |
|---|---|---|---|
| `<JA1ABC/1> K1ABC -10` | `<JA1ABC/1> K1ABC ???` | 1 / 8 | 7 / 8 (6) |
| `JA1ABC/1 <K1ABC> RR73` | `JA1ABC/1 <K1ABC> RR73` | 1 / 8 | 7 / 8 (6) |
| `JA1ABC/P K1ABC -10` | `JA1ABC/P K1ABC ???` | 1 / 8 | 8 / 8 (7) |

A decode counted only when its 77 bits equal `pack77_message`'s for the sent text: so the hash bits of WSJT-X's
signal are the ones the hint locked, and the lock is what lifted the recall (same recall, -22 dB, as the self-made signals
of `ap_message_tests`). Standard-call baseline of the CQ stage, for scale (same harness, 16 seeds, self-made signal):
`MyCall ??? ???` gives 10 -> 14 / 16 at -21 dB, 4 -> 6 at -22, 0 -> 3 at -23 with `call1` and with `with_message`
alike; `JA1ABC/P` and `<JA1ABC/1>` give the same or more (9 -> 14, 3 -> 7, 0 -> 2; 11 -> 13, 1 -> 8, 0 -> 4). The CQ
stage locks 32 bits, about 1 dB; once the partner is known 61-77 bits are locked (0-1 -> 6-8 of 8 at -22 / -23 dB).

## How to reproduce

`build-jt9` of the WSJT-X checkout is `master`'s and not writable by CMake from here, so `ft8sim` is built from an export
of the tag, outside both trees:

```sh
B=/tmp/ft8sim; mkdir -p $B/src $B/build
git -C ../WSJT-X archive v3.3.0-beta13 lib | tar -x -C $B/src
cd $B/build; LIB=$B/src/lib
F="-O2 -w -fallow-argument-mismatch -fmax-array-constructor=1000000 -I$LIB -I$LIB/ft8 -I$LIB/77bit -I."
# modules first, then the rest (the order matters for the .mod files)
for f in chkcall.f90 77bit/packjt77_grammar.f90 77bit/packjt77_schema.f90 77bit/packjt77.f90 wavhdr.f90 fftw3mod.f90 \
         crc.f90 fftw_tsan.f90 first_call_tsan.f90 waveform_kernels.f90 77bit/decoder_codec_context.f90 gfsk_pulse.f90 \
         ft8/encode174_91.f90 ft8/gen_ft8wave.f90 ft8/genft8.f90 four2a.f90 db.f90 ft8/watterson.f90 ft8/ft8sim.f90; do
  gfortran $F -c $LIB/$f; done
gcc -O2 -w -c $LIB/gran.c $LIB/sgran.c $LIB/init_random_seed.c $LIB/fftw_plan_inplace.c
# the TSAN hooks and print_version are not needed here: empty stubs
printf 'void wsjt_tsan_acquire_fftw(void){} void wsjt_tsan_release_fftw(void){}\nvoid wsjt_tsan_acquire_four2a_setup(void){} void wsjt_tsan_release_four2a_setup(void){}\nvoid wsjt_tsan_acquire_first_call(void){} void wsjt_tsan_release_first_call(void){}\nvoid print_version(void){} void print_version_(void){}\n' > stubs.c; gcc -c stubs.c
gfortran *.o -lfftw3f -lfftw3f_threads -lfftw3 -lm -o ft8sim
mkdir wav_a && (cd wav_a && ../ft8sim "<JA1ABC/1> K1ABC -10" 1500.0 0.5 0 0 8 -22)
```

Each file is a 15 s, 12 kHz, 16-bit mono WAV with a 44-byte header; decode `samples[44..]` as `i16` after padding to
`15 * 12_000`. The decoding side was a throwaway `#[ignore]` test in `ft8/ap_message_tests.rs` (not committed): for each
file, `DecodeRequest::<Ft8>::new(audio, 200.0, 2800.0, 1.0, 50).freq_hint(1500.0)` with and without
`.ap_hint(&ApHint::new().with_message(..))`, counting rows whose `message77()` equals `pack77_message(sent)`.

If a vendored fixture is wanted later (tier B: "missing = failure"), one slot of one form is about 360 KB; the commands
above regenerate it.

## Not covered

- Only the hash of a `<...>` call in type 1 / type 4 and the type 2 `/P` form; no real band recording with such a station.
- The cells flow and the boards (`ApContext`): they do not read `with_message` (issue #792).

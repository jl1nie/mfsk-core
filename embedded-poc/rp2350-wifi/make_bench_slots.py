#!/usr/bin/env python3
"""Consecutive slots of a `dump.sh` capture's 8 kHz audio (`analyze_dump.py`'s `<dir>/<hhmmss>_8k.wav`) packed into one file for the board's bench build
(`BENCH=<file>`): the decoder fed the same recorded audio every build, with no Wi-Fi or IQ in the way.

    make_bench_slots.py DUMP_TXT FIRST_HHMMSS N OUT [--inject "MSG" F0 DT AMP]

`DUMP_TXT` is the capture (its directory of slots beside it, `<capture without .txt>/`); the slot's UTC is taken from its `A` lines. Layout: `b"BNCH"`, u32 slots, i64 UTC
of the first slot (s), then each slot's 120 000 samples (i16, little endian). The slots must follow each other (15 s apart).

`--inject`: a partner's message added to every slot here, off the board (`pi3_sweep synth8k`: `synthesize_i16` at 8 kHz, the lead and tail included), its first sample
at `(DT + 0.5) s`, with saturation: a known signal among the recorded ones. It was synthesised on the board until 2026-12-06, where the synthesiser's tables (about
35 KB, rebuilt every slot without `std`'s cache) ran the heap out at the emit.
"""
import os, re, struct, subprocess, sys, wave

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def main():
    cap, first, n, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
    inj = None
    if "--inject" in sys.argv:
        i = sys.argv.index("--inject")
        msg, f0, dt, amp = sys.argv[i + 1], sys.argv[i + 2], float(sys.argv[i + 3]), sys.argv[i + 4]
        raw = os.path.abspath(out + ".inject.raw")
        subprocess.run(["cargo", "run", "-q", "--release", "-p", "mfsk-core", "--features", "full,internal-testing", "--example", "pi3_sweep", "--", "synth8k", msg,
                        f0, amp, raw], cwd=ROOT, check=True)
        inj = (int((dt + 0.5) * 8000), np.fromfile(raw, dtype="<i2").astype(np.int32))
    d = os.path.splitext(cap)[0]
    tags = sorted(f[:6] for f in os.listdir(d) if f.endswith("_8k.wav"))
    i = tags.index(first)
    chosen = tags[i : i + n]
    # the UTC seconds of the first slot, from the capture's audio lines (`A <slot UTC s> ...`)
    utc = None
    for line in open(cap, errors="ignore"):
        m = re.match(r"A (\d+) 0 ", line)
        if m:
            s = int(m.group(1))
            if "%02d%02d%02d" % ((s // 3600) % 24, (s // 60) % 60, s % 60) == first:
                utc = s
                break
    assert utc is not None, f"no audio line for slot {first}"
    secs = lambda t: int(t[:2]) * 3600 + int(t[2:4]) * 60 + int(t[4:])
    for a, b in zip(chosen, chosen[1:]):
        assert (secs(b) - secs(a)) % 86400 == 15, f"slots {a} and {b} do not follow each other"
    with open(out, "wb") as f:
        f.write(b"BNCH" + struct.pack("<Iq", len(chosen), utc))
        for t in chosen:
            w = wave.open(os.path.join(d, t + "_8k.wav"))
            assert w.getframerate() == 8000 and w.getnframes() == 120_000, t
            x = np.frombuffer(w.readframes(120_000), dtype="<i2").astype(np.int32)
            if inj:
                start, wave_ = inj
                k = min(len(wave_), 120_000 - start)
                x[start : start + k] += wave_[:k]
            f.write(np.clip(x, -32768, 32767).astype("<i2").tobytes())
    print(("injected " + sys.argv[sys.argv.index("--inject") + 1] + "; " if inj else "") + f"{len(chosen)} slots {chosen[0]}..{chosen[-1]} (UTC {utc}) -> {out}, {os.path.getsize(out)} bytes")


if __name__ == "__main__":
    main()

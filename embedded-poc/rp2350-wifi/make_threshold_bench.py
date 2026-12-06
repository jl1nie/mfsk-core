#!/usr/bin/env python3
"""Bench slots with a partner at chosen SNRs, the SNRs set by `jt9` itself: the recorded slots are scaled up first (the `v2heap` capture is the receiver's audio
before the level stage, its noise 1-2 counts: a weak signal added in counts would be quantised away), the partner is calibrated per slot at a strong level, read
again near -10 dB (`jt9`'s SNR is not proportional far above that), then added at the amplitude that puts it at the slot's target from there (amplitude by 10^(dB/20)).

    make_threshold_bench.py DUMP_TXT FIRST N OUT "MSG" F0 DT SNR,SNR,...

The targets are taken in turn slot by slot. Writes OUT (the `make_bench_slots.py` layout) and OUT.truth (slot, target dB, amplitude, the SNR `jt9` prints for the
partner in the final audio or `-` when it does not decode it).
"""
import os, re, struct, subprocess, sys, tempfile, wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
JT9 = os.path.join(ROOT, "target/upstream/build-v3.3.0-beta6/jt9")
sys.path.insert(0, HERE)
from analyze_dump import up_8k_to_12k, write_wav  # noqa: E402


def jt9_snr(x8, msg, wd):
    """`jt9`'s SNR of `msg` in 8 kHz audio `x8` (taken to 12 kHz as `analyze_dump.py` does), or None."""
    p = os.path.join(wd, "s.wav")
    write_wav(p, 12000, up_8k_to_12k(x8))
    r = subprocess.run([JT9, "-8", "-d", "3", "-L", "200", "-H", "3000", p], cwd=wd, capture_output=True, text=True)
    for l in r.stdout.splitlines():
        m = re.match(r"\d{6}\s+(-?\d+)\s+-?[\d.]+\s+\d+\s+~\s+(.*)", l)
        if m and " ".join(m.group(2).split()).startswith(msg):
            return int(m.group(1))
    return None


def main():
    cap, first, n, out, msg, f0, dt, snrs = sys.argv[1:9]
    n, dt = int(n), float(dt)
    targets = [float(v) for v in snrs.split(",")]
    d = os.path.splitext(cap)[0]
    tags = sorted(f[:6] for f in os.listdir(d) if f.endswith("_8k.wav"))
    chosen = tags[tags.index(first) : tags.index(first) + n]
    utc = None
    for line in open(cap, errors="ignore"):
        m = re.match(r"A (\d+) 0 ", line)
        if m and "%02d%02d%02d" % ((int(m.group(1)) // 3600) % 24, (int(m.group(1)) // 60) % 60, int(m.group(1)) % 60) == first:
            utc = int(m.group(1))
            break
    assert utc is not None
    raw = os.path.abspath(out + ".unit.raw")
    subprocess.run(["cargo", "run", "-q", "--release", "-p", "mfsk-core", "--features", "full,internal-testing", "--example", "pi3_sweep", "--", "synth8k", msg, f0,
                    "10000", raw], cwd=ROOT, check=True)
    unit = np.fromfile(raw, dtype="<i2").astype(np.float64) / 10000.0
    start = int((dt + 0.5) * 8000)
    slots = []
    for t in chosen:
        w = wave.open(os.path.join(d, t + "_8k.wav"))
        slots.append(np.frombuffer(w.readframes(120_000), dtype="<i2").astype(np.float64))
    # one gain for all: the loudest slot's peak to 12 000 (room for the partner)
    g = 12_000.0 / max(np.abs(s).max() for s in slots)
    rows = []
    with tempfile.TemporaryDirectory() as wd, open(out, "wb") as f:
        f.write(b"BNCH" + struct.pack("<Iq", len(chosen), utc))
        for i, (t, s) in enumerate(zip(chosen, slots)):
            base = s * g
            target = targets[i % len(targets)]
            add = lambda a: np.concatenate([np.zeros(start), unit * a, np.zeros(max(0, 120_000 - start - len(unit)))])[:120_000]
            # calibration: the partner well above the band's noise, its SNR read; then the amplitude for the target
            a_cal = 2_000.0
            snr_cal = jt9_snr(base + add(a_cal), msg, wd)
            assert snr_cal is not None, f"{t}: jt9 does not decode the partner at the calibration level"
            # jt9's SNR is not proportional that high: a second reading at about -10 dB, where it is, and the target from there
            a10 = a_cal * 10 ** ((-10 - snr_cal) / 20)
            snr10 = jt9_snr(base + add(a10), msg, wd)
            assert snr10 is not None, f"{t}: jt9 does not decode the partner at about -10 dB"
            a = a10 * 10 ** ((target - snr10) / 20)
            x = np.clip(np.round(base + add(a)), -32768, 32767)
            got = jt9_snr(x, msg, wd)
            rows.append((t, target, a, got, snr_cal))
            f.write(x.astype("<i2").tobytes())
    with open(out + ".truth", "w") as f:
        f.write(f"# gain {g:.2f}; slot target_db amplitude jt9_snr calibration_snr(at amplitude 2000)\n")
        for t, target, a, got, sc in rows:
            f.write(f"{t} {target:+.0f} {a:.2f} {got if got is not None else '-'} {sc}\n")
    print(f"gain {g:.2f}; " + "; ".join(f"{t} {target:+.0f} dB: amp {a:.1f}, jt9 {got if got is not None else '-'}" for t, target, a, got, _ in rows))


if __name__ == "__main__":
    main()

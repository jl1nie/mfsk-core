#!/usr/bin/env python3
"""Phase-0 gate of the per-use corpora (corpuslib.py): is the injected SNR the SNR `jt9` / `wsprd` report?

For each simulator: 20 files at 3 SNRs, signal from the simulator (SNR 99) + numpy noise, and the same message through the
simulator's OWN noise; the mean of (reported - injected) SNR must be within 1 dB and the two must agree.
    scripts/calibrate_sim_snr.py [fst4 ft4 jt65 jt9 wspr]
"""
import os, re, subprocess, sys, tempfile, shutil
import numpy as np
import corpuslib as L

JT9 = os.path.join(L.ROOT, "target/upstream/build-v3.3.0-beta13/jt9")
WSPRD = os.path.join(L.ROOT, "target/upstream/build-v3.3.0-beta13/wsprd")
MSG = {"fst4": "CQ JL1NIE PM95", "ft4": "CQ JL1NIE PM95", "jt65": "CQ JL1NIE PM95", "jt9": "CQ JL1NIE PM95", "wspr": "JL1NIE PM95 37"}
P = {"fst4": dict(nsec=60, f0=1500, dt=0.0), "ft4": dict(f0=1500, dt=0.0), "jt65": dict(f0=1500, dt=0.0), "jt9": {}, "wspr": dict(f0=1500, dt=1.0)}
SNRS = {"fst4": (-12, -16, -19), "ft4": (-8, -12, -15), "jt65": (-12, -16, -19), "jt9": (-12, -16, -19), "wspr": (-20, -24, -27)}
ARGS = {"fst4": ["-7", "-p", "60", "-d", "3", "-f", "1500", "-F", "20"], "ft4": ["-5", "-d", "3", "-L", "200", "-H", "3000"],
        "jt65": ["-6", "-p", "60", "-b", "A", "-d", "3", "-L", "200", "-H", "3000"], "jt9": ["-9", "-p", "60", "-d", "3", "-L", "200", "-H", "3000"]}


def reported(kind, wav):
    d = tempfile.mkdtemp()
    try:
        w = os.path.join(d, "x_0000.wav") if kind != "wspr" else os.path.join(d, "x_0000.wav")
        shutil.copy(wav, w)
        if kind == "wspr":
            out = subprocess.run([WSPRD, w], cwd=d, capture_output=True, text=True).stdout
            m = re.search(r"^\S+\s+(-?\d+)\s+(-?[\d.]+)\s+[\d.]+\s+-?\d+\s+(.*)$", out, re.M)
            return int(m[1]) if m else None
        out = subprocess.run([JT9, *ARGS[kind], w], cwd=d, capture_output=True, text=True).stdout
        m = re.search(r"^\d+\s+(-?\d+)\s+(-?[\d.]+)\s+(\d+)\s+\S\s+(.*?)\s*$", out, re.M)
        return int(m[1]) if m else None
    finally:
        shutil.rmtree(d)


def main():
    kinds = sys.argv[1:] or ["fst4", "ft4", "jt65", "jt9", "wspr"]
    for kind in kinds:
        sig = L.sim_signal(kind, MSG[kind], P[kind])
        n = len(sig)
        for snr in SNRS[kind]:
            res, own = [], []
            for i in range(20):
                x = 100.0 * (L.gain(kind, snr) * sig + L.noise((kind, snr, i), n))
                with tempfile.TemporaryDirectory() as d:
                    w = os.path.join(d, "a.wav"); L.write_wav(w, x); r = reported(kind, w)
                if r is not None: res.append(r - snr)
            # the simulator's own noise
            for i in range(1, 21):
                y, _ = L._call(kind, MSG[kind], P[kind], float(snr), i)
                with tempfile.TemporaryDirectory() as d:
                    w = os.path.join(d, "a.wav"); L.write_wav(w, y); r = reported(kind, w)
                if r is not None: own.append(r - snr)
            f = lambda v: f"{np.mean(v):+.2f} dB (n={len(v)}/20)" if v else "no decodes"
            print(f"{kind:5s} {snr:+4d} dB  numpy noise: {f(res)}   sim noise: {f(own)}")


if __name__ == "__main__":
    main()

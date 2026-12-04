#!/usr/bin/env python3
"""Generate a FT4 crowded-band corpus in which every station fades on its own (ITU-R CCIR / Watterson).

`ft4_mult` (scripts/gen_ft4_mult_wavs.sh) is the crowded AWGN case; `ft4_sweep` has the CCIR channels with one station a
slot. This is both: the scenes' stations (message, SNR, carrier) are taken from `ft4_mult`'s manifest, each gets its own DT and
its own CCIR class (good 0.1 Hz / 0.5 ms, moderate 0.5 / 1.0, poor 1.0 / 2.0: `ft4_sweep`'s), and WSJT-X's own `ft4sim` makes the
faded signal (its `watterson.f90`, noise-free: SNR > 90), one call a station, so every station has an independent channel.

Scaling follows ft4sim / ft4sim_mult: `watterson` normalises the faded signal's rms over the frame to the unfaded one's, so a
station of SNR s is `sig = sqrt(2 * 2500/6000) * 10^(s/20)` times that signal, the noise is unit Gaussian, the sum times the
gain 30 (ft4sim_mult's). The SNR is therefore the frame's mean, as `ft4sim`'s is; a deep fade makes a symbol weaker than it.

    gen_ft4_faded_mult_wavs.py OUT_DIR [--occ 20] [--files 50] [--seed 1] [--mix good,moderate,poor] [--unfaded]

`--strong F` gives that fraction of the stations an SNR of 0..+25 dB (the mult corpus' are all below -5: a residual 26 dB down is under the noise there, and a real band has loud stations). `--solo SNR` makes one-station slots (the subtraction's depth is measured on those, noise 20 dB down at +20). `--pairs P` puts P weak stations each 5..50 Hz from a loud one (the
overlap a deep subtraction is for). `--unfaded` makes the same scenes with every station's class `awgn` (the same layout, DTs and noise), the pair to compare with.
Output: `ft4_faded_n<occ>_<file>.wav` (7.5 s, 12 kHz, mono PCM-16) and `manifest.tsv`
(`wav snr_db dt_s freq_hz class message`).
"""
import argparse
import concurrent.futures
import os
import struct
import subprocess
import tempfile

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FT4SIM = os.path.join(REPO, "target", "ft4sim", "ft4sim")
MULT_MANIFEST = os.path.join(REPO, "embedded-poc", "assets", "ft4_mult", "manifest.tsv")
CLASSES = {"awgn": (0.0, 0.0), "good": (0.1, 0.5), "moderate": (0.5, 1.0), "poor": (1.0, 2.0)}
NMAX = 72576
GAIN = 30.0
BW_RATIO = 2500.0 / 6000.0


def read_wav(path):
    with open(path, "rb") as f:
        b = f.read()
    return np.frombuffer(b[44:], dtype="<i2").astype(np.float64)


def write_wav(path, samples):
    pcm = np.clip(np.rint(samples), -32768, 32767).astype("<i2")
    n = pcm.size * 2
    hdr = (b"RIFF" + struct.pack("<I", 36 + n) + b"WAVEfmt " + struct.pack("<IHHIIHH", 16, 1, 1, 12000, 24000, 2, 16)
           + b"data" + struct.pack("<I", n))
    with open(path, "wb") as f:
        f.write(hdr + pcm.tobytes())


def station(msg, f0, dt, cls):
    """The faded, noise-free signal of unit-rms (frame mean) amplitude, the frame placed by `dt`."""
    fdop, delay = CLASSES[cls]
    with tempfile.TemporaryDirectory() as d:
        subprocess.run([FT4SIM, msg, f"{f0}", f"{dt:.3f}", f"{fdop}", f"{delay}", "1", "99"], cwd=d, check=True,
                       stdout=subprocess.DEVNULL)
        w = read_wav(os.path.join(d, "000000_000001.wav"))
    nz = np.nonzero(w)[0]
    # ft4sim scales a noise-free file to a peak of 32766.9; the unfaded signal has amplitude 1, so its rms over the frame is
    # 1/sqrt 2 after `watterson`'s normalisation: bring the frame's mean power to that
    rms = np.sqrt(np.mean(w[nz[0]: nz[-1] + 1] ** 2))
    return w * (np.sqrt(0.5) / rms)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir")
    ap.add_argument("--occ", type=int, default=20)
    ap.add_argument("--files", type=int, default=50)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--mix", default="good,moderate,poor")
    ap.add_argument("--unfaded", action="store_true")
    ap.add_argument("--strong", type=float, default=0.0, metavar="FRACTION",
                    help="this fraction of the stations get an SNR drawn from 0..+25 dB (a real band's few loud ones)")
    ap.add_argument("--solo", type=int, default=None, metavar="SNR",
                    help="one station a slot (the scene's first), at this SNR: the subtraction's depth, not a crowd")
    ap.add_argument("--pairs", type=int, default=0, metavar="P",
                    help="the scene's first 2P stations as P pairs: a loud one (+10..+25 dB) and a weak one (-18..-8 dB) 5..50 Hz "
                         "from it, inside its band (what only a deep subtraction can find)")
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    mix = a.mix.split(",")

    scenes = {}
    with open(MULT_MANIFEST) as f:
        next(f)
        for line in f:
            wav, snr, _dt, freq, msg = line.rstrip("\n").split("\t")
            if wav.startswith(f"ft4_mult_n{a.occ}_"):
                scenes.setdefault(wav, []).append((int(snr), int(freq), msg))
    names = sorted(scenes)[: a.files]
    rows = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count()) as pool:
        for i, wav in enumerate(names):
            rng = np.random.default_rng([a.seed, a.occ, i])
            plan = []
            for snr, freq, msg in scenes[wav][: 1 if a.solo is not None else None]:
                if a.solo is not None:
                    snr = a.solo
                dt = float(np.round(rng.uniform(-0.5, 0.5), 2))
                cls = mix[int(rng.integers(len(mix)))]
                loud = rng.random() < a.strong
                loud_snr = int(rng.integers(0, 26))
                if loud:
                    snr = loud_snr
                if a.unfaded:
                    cls = "awgn"
                plan.append((snr, freq, msg, dt, cls))
            prng = np.random.default_rng([a.seed, a.occ, i, 77])
            for k in range(min(a.pairs, len(plan) // 2)):
                ls, lf, lm, ldt, lc = plan[2 * k]
                ws, wf, wm, wdt, wc = plan[2 * k + 1]
                lf = int(np.clip(lf, 300, 2700))
                off = int(prng.integers(5, 51)) * (1 if prng.random() < 0.5 else -1)
                plan[2 * k] = (int(prng.integers(10, 26)), lf, lm, ldt, lc)
                plan[2 * k + 1] = (int(prng.integers(-18, -7)), lf + off, wm, wdt, wc)
            sigs = list(pool.map(lambda p: station(p[2], p[1], p[3], p[4]), plan))
            noise = rng.standard_normal(NMAX)
            wave = noise.copy()
            for (snr, _f, _m, _dt, _c), s in zip(plan, sigs):
                wave += np.sqrt(2 * BW_RATIO) * 10.0 ** (0.05 * snr) * s[:NMAX]
            out = f"ft4_faded_n{a.occ}_{i + 1:03d}.wav"
            write_wav(os.path.join(a.out_dir, out), GAIN * wave)
            rows += [f"{out}\t{snr}\t{dt:.2f}\t{freq}\t{cls}\t{msg}" for snr, freq, msg, dt, cls in plan]
    with open(os.path.join(a.out_dir, "manifest.tsv"), "w") as f:
        f.write("wav\tsnr_db\tdt_s\tfreq_hz\tclass\tmessage\n" + "\n".join(rows) + "\n")
    print(f"{len(names)} slots of {a.occ} stations -> {a.out_dir}")


if __name__ == "__main__":
    main()

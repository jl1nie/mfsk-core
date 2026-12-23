#!/usr/bin/env python3
"""Q65 tier-C corpora by use case (#796): every file its own pattern, not one pattern repeated.

    scripts/gen_q65_usecase_wavs.py <u1|u2|u3|u4|u5> [--q65sim PATH] [--out DIR] [--files N] [--jobs N]

WHY NOT 15 TRIALS OF ONE SIGNAL. The first use-case corpora (scripts/gen_q65_sweep_wavs.sh, then its use-case successor) repeated one
message at three offsets 15 times per SNR: 165 files of the same few patterns per group. A decoder that handles that pattern passes
a hundred times, one that does not fails a hundred times, and the count says little about the next message. Here a file is:

  * its own message -- CQ (with and without DX), a QSO message to others, the QSO's own grid / report / R-report / RRR / RR73 / 73 --
    between callsigns drawn from a pool (the grid and callsign hash paths differ);
  * its own frequency -- 80 % within the Rx window (+-16 Hz of 1500), 20 % elsewhere in the band ("far": found by the candidate loop,
    not by `nfqso`'s own stage), top tone kept under 2.9 kHz (jt9 b13 does not decode above ~3.1 kHz away from the Rx frequency);
  * its own DT, its own Doppler spread (a share of the tone spacing), and in u5 its own set of stations with their own levels;
  * its own noise: q65sim writes the signal only (SNR >= 90) and the noise is added here, drawn per file, scaled as q65sim does
    (`sig = sqrt(2 * 2500/6000) * 10^(snr/20)`, rms 100: checked 2026-12-11, residual std 100.07 against q65sim's own -20 dB file).

`truth.tsv` in the corpus dir says what each file holds (message, frequency, DT, spread, the QSO's calls and grid, the other stations):
the baseline script (`scripts/upstream-baseline.py`) and the crate's sweep tests read it, so jt9 is told the QSO of THIS file
(`-c -x -g`) and the crate gets the same AP list. File name: `q65_<task>_<submode>_<near|far>_<snr tag>_<NN>.wav` (u5: no near/far,
u4: `..._s<NN>_p<period 1..5>.wav`).

TASKS  u1 Rx 1500 +-20 known, CQ or others' messages, AWGN, DT -0.3..0.9 s | u2 EME: QSO messages to the Rx station, DT 1.5..3.2 s
(0..0.8 s at 120 s: jt9 cuts a 120 s slot short), spread 0.1-1.2 x the tone spacing | u3 ionoscatter / rainscatter: A30, C60, D60, spread
0.2-1.2 x | u4 averaging: 5-period sequences of one QSO message, own noise and spread each period, 2-12 dB under the single-period
threshold | u5 a crowded band, no Rx frequency: the target (the weakest) among 1-4 stronger stations (+0..12 dB) at other frequencies |
u6 drift (microwave EME): a linear drift of -8..+8 Hz/min, near the Rx frequency only (upstream's Max Drift searches nfqso +- ntol).
"""
import argparse
import datetime
import glob
import hashlib
import multiprocessing
import os
import random
import re
import socket
import subprocess
import sys
import tempfile
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RX_HZ = 1500.0
NTOL_HZ = 20.0

# submode -> (period s, letter, AWGN threshold dB of the period)
SUB = {
    "a15": (15, "A", -21), "a30": (30, "A", -24), "a60": (60, "A", -27), "b60": (60, "B", -27), "c60": (60, "C", -27),
    "d60": (60, "D", -27), "e60": (60, "E", -27), "d120": (120, "D", -30), "e120": (120, "E", -30), "a300": (300, "A", -35),
}
# task -> (submodes, SNR offsets re the threshold (dB))
TASK = {
    "u1": (list(SUB), [6, 4, 2, 0, -2, -4, -6, -8]),
    "u2": (["a60", "b60", "d60", "e60", "d120", "e120"], [12, 10, 8, 6, 4, 2, 0, -2, -4]),  # -8 and below decoded nothing
    "u3": (["a30", "c60", "d60"], [12, 10, 8, 7, 6, 5, 4]),  # spread needs 4-10 dB over the AWGN threshold (#817)
    "u4": (["a30", "a60", "d60"], [4, 2, 0, -2, -4, -6]),  # 9 of 810 rows decoded at -2..-12
    "u5": (["a60", "b60", "d60"], [6, 4, 2, 0, -2, -4, -6]),
    "u6": (["a30", "a60", "d60"], [10, 8, 6, 4, 2, 0, -2]),
}
PERIODS = 5          # u4: periods per sequence

CALLS = ["JL1NIE", "JA1ABC", "K1ABC", "W9XYZ", "G4ABC", "VK3NV", "DL1ABC", "PA3XYZ", "OH2ABC", "ZS6ABC", "F6ABC", "EA8ABC",
         "9A1ABC", "LU1ABC", "JH1XYZ", "N1ABC", "SM5ABC", "OZ1ABC", "VE3ABC", "HB9ABC", "I2ABC", "UA3ABC", "BG7ABC", "YB1ABC"]
GRIDS = ["PM95", "FN42", "JO22", "QF22", "IO91", "KP20", "EM73", "GF05", "PM74", "JN58", "CM87", "RF80", "FM18", "IN79", "OK03"]


def rnd_report(rng):
    return f"{rng.randint(-30, 10):+03d}"


def rnd_msg(rng, kind, my=None, his=None, grid=None):
    """A message in one of Q65's usual shapes. kind: 'cq' (a CQ, with or without DX), 'other' (a QSO between two others),
    'qso' (to `my` from `his`, in one of its steps)."""
    if kind == "cq":
        c, g = rng.choice(CALLS), rng.choice(GRIDS)
        return rng.choice([f"CQ {c} {g}", f"CQ {c} {g}", f"CQ DX {c} {g}"])
    if kind == "other":
        a, b = rng.sample(CALLS, 2)
        return f"{a} {b} " + rng.choice([rng.choice(GRIDS), rnd_report(rng), "R" + rnd_report(rng), "RRR", "RR73", "73"])
    return f"{my} {his} " + rng.choice([grid, rnd_report(rng), "R" + rnd_report(rng), "RRR", "RR73", "73"])


def seed_of(*key):
    return int(hashlib.sha256("/".join(map(str, key)).encode()).hexdigest()[:12], 16)


def tone_bw(sub):
    period, letter, _ = SUB[sub]
    nsps = {15: 1800, 30: 3600, 60: 7200, 120: 16000, 300: 41472}[period]
    return 65 * (12000.0 / nsps) * 2 ** (ord(letter) - 65)


def snr_tag(s):
    return f"m{-s:02d}" if s < 0 else f"p{s:02d}"


def q65sim(sim, msg, sub, f0, spread, dt, nfiles, f1=0.0):
    """Noise-free signal files (SNR 99 makes q65sim write the signal alone): ([float arrays /32767], the message as sent)."""
    period, letter, _ = SUB[sub]
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run([sim, msg, letter, f"{f0:.1f}", f"{spread:.2f}", f"{dt:.2f}", f"{f1:.2f}", "0", str(period), "1",
                            str(nfiles), "99"], cwd=d, capture_output=True, text=True)
        files = sorted(glob.glob(os.path.join(d, "*.wav")))
        if len(files) != nfiles:
            return None, None
        sent = None
        for line in r.stdout.splitlines():
            m = re.match(r"\s*\d+\s+\d+\s+[\d.]+\s+[A-F]\s+[-\d.]+\s+[-\d.]+\s+[-\d.]+\s+[-\d.]+\s+\d+\s+(.*?)\s*$", line)
            if m:
                sent = m[1]
        out = []
        for f in files:
            with wave.open(f) as w:
                out.append(np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float64) / 32767.0)
        return out, sent


def write_wav(path, x):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(12000)
        w.writeframes(np.clip(np.rint(x), -32768, 32767).astype("<i2").tobytes())


def gain(snr_db):
    return np.sqrt(2 * 2500.0 / 6000.0) * 10 ** (snr_db / 20.0)


def pattern(task, sub, snr, i, per_cell):
    """The file's own parameters, drawn from a generator seeded by its name."""
    rng = random.Random(seed_of(task, sub, snr, i))
    period, letter, _ = SUB[sub]
    bw = tone_bw(sub)
    spacing = (12000.0 / {15: 1800, 30: 3600, 60: 7200, 120: 16000, 300: 41472}[period]) * 2 ** (ord(letter) - 65)
    far = (i % 6 == 5) and task not in ("u5", "u6")  # u6: `max_drift` narrows upstream's window to nfqso +- ntol, so near only
    if far:  # elsewhere in the band, top tone under 2.9 kHz, not within 60 Hz of the Rx frequency
        while True:
            f0 = rng.uniform(300.0, max(400.0, 2900.0 - bw))
            if abs(f0 - RX_HZ) > 60.0:
                break
    elif task == "u5":  # no Rx frequency: the target is anywhere in the band
        f0 = rng.uniform(300.0, max(400.0, 2900.0 - bw))
    else:
        f0 = RX_HZ + rng.uniform(-16.0, 16.0)
    p = dict(rng=rng, far=far, f0=round(f0, 1), spread=0.0, my="", his="", grid="", f1=0.0)
    if task == "u1":
        p["dt"] = rng.uniform(-0.3, 0.9)
        p["msg"] = rnd_msg(rng, rng.choice(["cq", "cq", "other"]))
    elif task in ("u2", "u4"):
        p["my"], p["his"] = rng.sample(CALLS, 2)
        p["grid"] = rng.choice(GRIDS)
        if task == "u2":
            p["dt"] = rng.uniform(1.5, 3.2) if period == 60 else rng.uniform(0.0, 0.8)
            p["spread"] = round(rng.uniform(0.1, 1.2) * spacing, 1)
        else:
            p["dt"] = rng.uniform(0.0, 2.8) if period == 60 else rng.uniform(-0.3, 0.9)
            p["spread"] = round(rng.uniform(0.0, 1.0) * spacing, 1)
        p["msg"] = rnd_msg(rng, "qso", p["my"], p["his"], p["grid"])
    elif task == "u6":  # a linear drift of up to 8 Hz/min (4-5 bins over a 60 s frame), CQ or others' messages as u1
        p["dt"] = rng.uniform(-0.3, 0.9)
        p["f1"] = round(rng.uniform(-8.0, 8.0), 1)
        p["msg"] = rnd_msg(rng, rng.choice(["cq", "cq", "other"]))
    elif task == "u3":
        p["dt"] = rng.uniform(-0.3, 0.9)
        p["spread"] = round(rng.uniform(0.2, 1.2) * spacing, 1)
        p["msg"] = rnd_msg(rng, rng.choice(["cq", "cq", "other"]))
    else:  # u5: placed below
        p["dt"] = rng.uniform(-0.3, 0.9)
        p["msg"] = rnd_msg(rng, rng.choice(["cq", "other"]))
    return p


def row(base, sent, p, others):
    """A truth.tsv row. tol_hz: how far a decode's frequency may be from f0 and still be this signal -- the drift moves the
    tones by f1 * t / 60 over the frame, and a decoder reports where it found them."""
    tol = round(4.0 + 0.6 * abs(p["f1"]), 1)
    return (base, sent, p["f0"], round(p["dt"], 2), p["spread"], p["f1"], tol, p["my"], p["his"], p["grid"], others)


def job(a):
    sim, out, task, sub, snr, i, per_cell = a
    p = pattern(task, sub, snr, i, per_cell)
    tag = snr_tag(snr)
    where = "far" if p["far"] else "near"
    if task == "u6":
        where = "hi" if abs(p["f1"]) >= 4.0 else "lo"
    rng_n = np.random.default_rng(seed_of("noise", task, sub, snr, i))
    period = SUB[sub][0]
    n = 12000 * period
    rows = []
    if task == "u4":  # a sequence: one signal, PERIODS spread / noise realisations
        sig, sent = q65sim(sim, p["msg"], sub, p["f0"], p["spread"], p["dt"], PERIODS)
        if sig is None:
            return None
        base = f"q65_u4_{sub}_{where}_{tag}_s{i:02d}"
        for k, s in enumerate(sig, 1):
            write_wav(os.path.join(out, f"{base}_p{k}.wav"), 100.0 * (gain(snr) * s + rng_n.standard_normal(len(s))))
        return [row(base, sent, p, "")]
    sig, sent = q65sim(sim, p["msg"], sub, p["f0"], p["spread"], p["dt"], 1, p["f1"])
    if sig is None:
        return None
    x = gain(snr) * sig[0]
    others = []
    if task == "u5":  # the target is the weakest; 1-4 stronger stations elsewhere, each its own message, DT, level
        rng, bw = p["rng"], tone_bw(sub)
        taken = [(p["f0"], bw)]
        for _ in range(rng.randint(1, 4)):
            for _try in range(40):
                f = rng.uniform(300.0, max(400.0, 2900.0 - bw))
                if all(abs(f - g) > (bw + b) / 2 + 40.0 + max(bw, b) / 2 for g, b in taken):
                    break
            else:
                continue
            lvl = snr + rng.uniform(0.0, 12.0)
            msg = rnd_msg(rng, rng.choice(["cq", "other"]))
            s2, sent2 = q65sim(sim, msg, sub, f, 0.0, rng.uniform(-0.3, 0.9), 1)
            if s2 is None:
                continue
            x = x + gain(lvl) * s2[0]
            taken.append((f, bw))
            others.append(f"{sent2}@{f:.1f}@{lvl - snr:.1f}")
    x = 100.0 * (x + rng_n.standard_normal(n))
    base = f"q65_{task}_{sub}_{tag}_{i:02d}" if task == "u5" else f"q65_{task}_{sub}_{where}_{tag}_{i:02d}"
    write_wav(os.path.join(out, base + ".wav"), x)
    return [row(base, sent, p, ";".join(others))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task", choices=sorted(TASK))
    ap.add_argument("--q65sim", default=os.path.join(ROOT, "target/upstream/build-v3.3.0-beta13/q65sim"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--files", type=int, default=None, help="files per SNR cell, default 12 (u3: 24; half at 120 s and longer; u4: sequences, default 9)")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--submodes", default="", help="only these, space separated")
    a = ap.parse_args()
    if not os.access(a.q65sim, os.X_OK):
        sys.exit(f"q65sim not found at {a.q65sim} (scripts/build_jt9_upstream.sh)")
    out = a.out or os.path.join(ROOT, "embedded-poc", "assets", f"q65_{a.task}_sweep")
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(out, f"q65_{a.task}_*.wav")):
        os.remove(f)  # the pattern of a file is its name's, so an old corpus is not this one
    subs, offs = TASK[a.task]
    if a.submodes:
        subs = [s for s in subs if s in a.submodes.split()]
    per = {"u3": 24, "u4": 9}.get(a.task, 12) if a.files is None else a.files
    jobs = []
    for sub in subs:
        n = per if (SUB[sub][0] < 120 or a.task == "u4") else max(1, per // 2)
        for o in offs:
            for i in range(1, n + 1):
                jobs.append((a.q65sim, out, a.task, sub, SUB[sub][2] + o, i, n))
    with multiprocessing.Pool(a.jobs) as pool:
        res = [r for r in pool.map(job, jobs, chunksize=2) if r]
    rows = sorted(r for rr in res for r in rr)
    with open(os.path.join(out, "truth.tsv"), "w") as fh:
        fh.write("file\tmsg\tfreq_hz\tdt_s\tspread_hz\tdrift_hz_min\ttol_hz\tmycall\thiscall\tgrid\tothers\n")
        for r in rows:
            fh.write("\t".join(map(str, r)) + "\n")
    with open(os.path.join(out, ".gitignore"), "w") as fh:
        fh.write(f"# q65sim-generated use-case sweep WAVs -- regenerate with scripts/gen_q65_usecase_wavs.py {a.task}\n*.wav\ntruth.tsv\n")
    sha = hashlib.sha256(open(a.q65sim, "rb").read()).hexdigest()
    git = lambda *c: subprocess.run(["git", "-C", ROOT, *c], capture_output=True, text=True).stdout.strip()
    with open(os.path.join(out, ".corpus-stamp"), "w") as fh:
        fh.write("# Written by gen_q65_usecase_wavs.py; read by scripts/run-sensitivity-sweeps.sh.\n"
                 "# See scripts/lib/corpus-stamp.sh. Do not hand-edit. The noise is numpy's, seeded per file name.\n"
                 f"generator=gen_q65_usecase_wavs.py\nrng=deterministic\nseed=-\nsimulator={a.q65sim}\nsimulator_sha256={sha}\n"
                 f"commit={git('rev-parse', 'HEAD') or 'unknown'}\n"
                 f"scripts_dirty={0 if not git('status', '--porcelain', '--', 'scripts') else 1}\n"
                 f"date={datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')}\nhost={socket.gethostname()}\n")
    print(f"wrote {len(jobs)} cells, {len(rows)} entries in {out}")


if __name__ == "__main__":
    main()

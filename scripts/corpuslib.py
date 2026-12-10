"""Shared helpers of the per-use tier-C corpus generators (scripts/gen_usecase_wavs.py), 2026-12.

A file is its own pattern (message, frequency, DT, spread, drift, station set, noise) drawn from a seed made of the file's name,
and `truth.tsv` says what it holds. The simulators of the v3.3.0-beta13 tree (scripts/build_sims_b13.sh) write the SIGNAL only
(SNR 99: constant envelope, peak-normalised to 32767, so `x / 32767` is a unit-amplitude signal); the noise is numpy's, one
independent draw per file, scaled as the simulator scales its own (`SIM_SIG`). A faded signal has no constant envelope and the
peak normalisation would lose its scale, so it is recovered from two noisy runs of the (deterministic) simulator:
`(x_S1 - x_S2) / (100 * (sig(S1) - sig(S2)))`, the noise cancels (checked 2026-12-11: fst4sim, fdop 1 Hz, delay 2 ms: the noise
left over has rms 99.96, the faded signal rms 0.68 against 0.707 unfaded).

Frequency and time shifts, and a linear drift, are done on the analytic signal (`shift_freq`, `shift_time`, `add_drift`):
fst4sim, ft4sim, wsprsim and jt9sim have no drift, jt9sim no f0 and no DT.
"""
import glob
import hashlib
import os
import random
import re
import subprocess
import tempfile
import wave

import numpy as np

FS = 12000
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIMS = os.path.join(ROOT, "target", "upstream", "build-v3.3.0-beta13", "sims")

# sim signal level at SNR `snr` (dB in 2500 Hz): the sim writes 100 * (sig * s + unit noise)
_G = lambda snr: np.sqrt(2 * 2500.0 / 6000.0) * 10 ** (snr / 20.0)
SIM_SIG = {"fst4": _G, "ft4": _G, "jt65": _G, "wspr": _G,
           "jt9": lambda snr: 10 ** (snr / 20.0)}   # jt9sim.f90:117: no bandwidth factor (about +0.8 dB against the others)

CALLS = ["JL1NIE", "JA1ABC", "K1ABC", "W9XYZ", "G4ABC", "VK3NV", "DL1ABC", "PA3XYZ", "OH2ABC", "ZS6ABC", "F6ABC", "EA8ABC",
         "9A1ABC", "LU1ABC", "JH1XYZ", "N1ABC", "SM5ABC", "OZ1ABC", "VE3ABC", "HB9ABC", "I2ABC", "UA3ABC", "BG7ABC", "YB1ABC",
         "JA2XYZ", "W1AW", "K9ZZ", "G3ABC", "DK2ABC", "LA5XYZ"]
GRIDS = ["PM95", "FN42", "JO22", "QF22", "IO91", "KP20", "EM73", "GF05", "PM74", "JN58", "CM87", "RF80", "FM18", "IN79", "OK03"]
WSPR_DBM = [0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60]


def seed_of(*key):
    return int(hashlib.sha256("/".join(map(str, key)).encode()).hexdigest()[:12], 16)


def snr_tag(s):
    return f"m{-s:02d}" if s < 0 else f"p{s:02d}"


def rnd_report(rng):
    return f"{rng.randint(-30, 10):+03d}"


def rnd_msg(rng, kind, my=None, his=None, grid=None):
    """cq: a CQ (with or without DX); other: a QSO between two others; qso: to `my` from `his`, in one of its steps."""
    if kind == "cq":
        c, g = rng.choice(CALLS), rng.choice(GRIDS)
        return rng.choice([f"CQ {c} {g}", f"CQ {c} {g}", f"CQ DX {c} {g}"])
    if kind == "other":
        a, b = rng.sample(CALLS, 2)
        return f"{a} {b} " + rng.choice([rng.choice(GRIDS), rnd_report(rng), "R" + rnd_report(rng), "RRR", "RR73", "73"])
    return f"{my} {his} " + rng.choice([grid, rnd_report(rng), "R" + rnd_report(rng), "RRR", "RR73", "73"])


def rnd_wspr_msg(rng):
    """A WSPR / FST4W beacon, `CALL GRID DBM` (type 1: 6-character call with the digit second or third)."""
    calls = [c for c in CALLS if len(c) <= 6 and re.match(r"^([A-Z]\d|[A-Z0-9]\d)[A-Z]{1,3}$", c)]
    return f"{rng.choice(calls)} {rng.choice(GRIDS)} {rng.choice(WSPR_DBM)}"


# ---------------------------------------------------------------- simulators
def _run(cmd, cwd):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    files = sorted(glob.glob(os.path.join(cwd, "*.wav")))
    return r.stdout, files


def _read(path):
    with wave.open(path) as w:
        return np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float64)


def _call(kind, msg, p, snr, nfiles):
    """One simulator process, `nfiles` files; the LAST file is returned (a file of a k-file call has the noise / fading of draw k)."""
    s = os.path.join(SIMS, kind + "sim" if kind != "jt9" else "jt9sim")
    if kind in ("fst4", "wspr", "jt65", "ft4"):
        s = os.path.join(SIMS, kind + "sim", kind + "sim")
    with tempfile.TemporaryDirectory() as d:
        if kind == "fst4":
            cmd = [s, msg, str(p["nsec"]), f"{p['f0']:.2f}", f"{p['dt']:.2f}", f"{p.get('fdop', 0):.2f}", f"{p.get('delay', 0):.2f}",
                   str(nfiles), f"{snr:.2f}", "T" if p.get("w") else "F"]
        elif kind == "ft4":
            cmd = [s, msg, f"{p['f0']:.2f}", f"{p['dt']:.2f}", f"{p.get('fdop', 0):.2f}", f"{p.get('delay', 0):.2f}", str(nfiles), f"{snr:.2f}"]
        elif kind == "wspr":
            cmd = [s, msg, f"{p['f0'] - 1500:.2f}", f"{p['dt']:.2f}", "0.0", "0.0", "1", str(nfiles), f"{snr:.2f}"]
        elif kind == "jt65":
            neg = lambda v: f"\\{v:.2f}" if v < 0 else f"{v:.2f}"   # jt65sim's option parser needs a backslash before a negative value
            cmd = [s, "-M", msg, "-n", "1", "-s", neg(snr), "-f", str(nfiles), "-F", f"{p['f0']:.2f}", "-t", neg(p['dt']),
                   "-m", p.get("sub", "A").upper(), "-p"]
        elif kind == "jt9":
            cmd = [s, msg, "200", "1", "1", f"{snr:.2f}", str(nfiles)]
        out, files = _run(cmd, d)
        if len(files) != nfiles:
            raise RuntimeError(f"{kind}sim made {len(files)} files for {cmd}: {out[-300:]}")
        return _read(files[-1]), out


def jt65_spread(x, fspread, key):
    """jt65sim's Doppler spread (jt65sim.f90:233-288, Lorentzian, b=6) in numpy: the simulator draws it from gfortran's
    random_number, which is seeded from the OS even with `-p` (checked 2026-12-11: two runs differ), so it is not reproducible.
    The simulator wrote `aimag(cdat)`; the faded file is `aimag(c * cdat)` = `Re(analytic(x) * c)`."""
    n, nfft = len(x), 10 * 65536
    nh, df = nfft // 2, FS / nfft
    rng = np.random.default_rng(seed_of("jt65spread", *key))
    i = np.arange(1, nh + 1)
    xx = 6.0 * (i * df) / fspread
    a = np.where(xx < 3.0, np.sqrt(np.maximum(1.111 / (1.0 + xx * xx) - 0.1, 0.0)), 0.0)
    cs = np.zeros(nfft, dtype=complex)
    cs[0] = 1.0
    cs[1:nh + 1] = a * np.exp(2j * np.pi * rng.random(nh))
    a2 = np.where(xx < 50.0, np.where(xx < 3.0, a, 0.0), 0.0)   # the simulator reuses `a`, zero beyond the Lorentzian cutoff
    cs[nfft - nh:nfft][::-1] = a2 * np.exp(2j * np.pi * rng.random(nh))
    c = np.fft.fft(cs)
    c *= np.sqrt(1.0 / np.mean(np.abs(c) ** 2))
    return np.real(_analytic(x) * c[:n])


def sim_signal(kind, msg, p, k=1):
    """The unit-amplitude signal of one station (float, `/32767` scale, constant envelope unfaded), at the sim's own timing.
    `p["key"]` seeds what the simulator cannot reproduce (jt65 spread); a k-file call gives draw k of the sim's own fading."""
    faded = p.get("fdop", 0) or p.get("delay", 0)
    if not faded:
        x, _ = _call(kind, msg, p, 99.0, 1)
        x = x / 32767.0
    else:
        s1, s2 = 10.0, 5.0     # never 0: jt65sim reads SNR 0 as 'default'
        a, _ = _call(kind, msg, p, s1, k)
        b, _ = _call(kind, msg, p, s2, k)
        g = SIM_SIG[kind]
        x = (a - b) / (100.0 * (g(s1) - g(s2)))
    if kind == "jt65" and p.get("drift"):    # jt65sim's own -D cannot take a negative value; zero at the file's middle, as its formula
        x = add_drift(x, p["drift"], 27.0)
    if kind == "jt65" and p.get("spread"):
        x = jt65_spread(x, p["spread"], p.get("key", ("x",)))
    return x


def gain(kind, snr):
    return SIM_SIG[kind](snr)


# ------------------------------------------------------- analytic-signal tools
def _analytic(x):
    n = len(x)
    X = np.fft.fft(x)
    h = np.zeros(n)
    h[0] = 1
    if n % 2 == 0:
        h[n // 2] = 1
        h[1:n // 2] = 2
    else:
        h[1:(n + 1) // 2] = 2
    return np.fft.ifft(X * h)


def shift_freq(x, df):
    """Move a narrowband real signal by `df` Hz."""
    z = _analytic(x)
    return np.real(z * np.exp(2j * np.pi * df * np.arange(len(x)) / FS))


def add_drift(x, f1_hz_per_min, t_center_s):
    """A linear drift of `f1` Hz/min, zero at `t_center_s` (as q65sim's f1: f = f0 + f1*(t-15)/60, centre = the middle of the frame)."""
    t = np.arange(len(x)) / FS - t_center_s
    z = _analytic(x)
    return np.real(z * np.exp(2j * np.pi * 0.5 * (f1_hz_per_min / 60.0) * t * t))


def shift_time(x, dt_s, n=None):
    """Delay by `dt_s` (negative: advance), zero-padded, trimmed / padded to `n` samples."""
    k = int(round(dt_s * FS))
    y = np.concatenate([np.zeros(k), x]) if k >= 0 else x[-k:]
    n = n or len(x)
    return y[:n] if len(y) >= n else np.concatenate([y, np.zeros(n - len(y))])


def write_wav(path, x):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes(np.clip(np.rint(x), -32768, 32767).astype("<i2").tobytes())


def noise(key, n):
    return np.random.default_rng(seed_of("noise", *key)).standard_normal(n)


# ---------------------------------------------------------------------- truth
TRUTH_HEADER = "file\tstation\tmsg\tfreq_hz\tdt_s\tsnr_db\tspread_hz\tdrift_hz_min\ttol_hz\tmycall\thiscall\tgrid"


def truth_row(file, station, msg, freq, dt, snr, spread=0.0, drift=0.0, tol=5.0, my="", his="", grid=""):
    return "\t".join(map(str, (file, station, msg, round(freq, 1), round(dt, 2), round(snr, 1), round(spread, 1), round(drift, 1),
                               round(tol, 1), my, his, grid)))


def write_corpus_meta(out, task, rows, sim_name, gen_name):
    with open(os.path.join(out, "truth.tsv"), "w") as fh:
        fh.write(TRUTH_HEADER + "\n" + "\n".join(sorted(rows)) + "\n")
    with open(os.path.join(out, ".gitignore"), "w") as fh:
        fh.write(f"# simulator-generated use-case corpus -- regenerate with scripts/gen_usecase_wavs.py {task}\n*.wav\ntruth.tsv\n")
    sim = os.path.join(SIMS, sim_name)
    sha = hashlib.sha256(open(sim, "rb").read()).hexdigest() if os.path.isfile(sim) else "-"
    git = lambda *c: subprocess.run(["git", "-C", ROOT, *c], capture_output=True, text=True).stdout.strip()
    import datetime
    import socket
    with open(os.path.join(out, ".corpus-stamp"), "w") as fh:
        fh.write("# Written by gen_usecase_wavs.py; read by scripts/run-sensitivity-sweeps.sh.\n"
                 "# See scripts/lib/corpus-stamp.sh. Do not hand-edit. The noise is numpy's, seeded per file name.\n"
                 f"generator={gen_name}\nrng=deterministic\nseed=-\nsimulator={sim}\nsimulator_sha256={sha}\n"
                 f"commit={git('rev-parse', 'HEAD') or 'unknown'}\n"
                 f"scripts_dirty={0 if not git('status', '--porcelain', '--', 'scripts') else 1}\n"
                 f"date={datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')}\nhost={os.uname().nodename}\n")

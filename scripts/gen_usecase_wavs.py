#!/usr/bin/env python3
"""Tier-C corpora by use for FST4, FST4W, JT65, JT9, WSPR and FT4, signal from the v3.3.0-beta13 simulators (2026-12).

    scripts/gen_usecase_wavs.py <task> [--out DIR] [--files N] [--jobs N]        e.g. fst4/u1  wspr/u2  ft4/u2
    scripts/gen_usecase_wavs.py --list

Every file is its own pattern (scripts/corpuslib.py: message, frequency, DT, Doppler spread / fading, drift, station set, noise,
all drawn from a seed made of the file's name) and `truth.tsv` says what it holds, one row per (file, station).  Two families:

  single (`u1`, and `u2` of JT65): cells = period/sub-mode x channel x SNR offset around the mode's AWGN threshold, 12 files
      (6 from 120 s) per cell; one station, `near` the Rx window (80 %, +-16 Hz of 1500) or `far` (20 %), its own message
      (a CQ, a QSO between others, a message to the file's own QSO context) and DT.
  crowd (`u2`): N stations in a file, each its own message, frequency (spacing as the decoder sees it), DT and SNR (drawn
      per station, across the mode's range), faded or not; scored per station.

Message pools are checked once per protocol: each message is run through the simulator and the b13 `jt9` / `wsprd` at +15 dB over
the threshold and must come back as itself (a message the packer rewrites would make a false miss); a failing one is dropped.
"""
import argparse
import glob
import json
import multiprocessing
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import corpuslib as L  # noqa: E402

JT9 = os.path.join(L.ROOT, "target/upstream/build-v3.3.0-beta13/jt9")
WSPRD = os.path.join(L.ROOT, "target/upstream/build-v3.3.0-beta13/wsprd")
RX_HZ = 1500.0
OFFS = [8, 6, 4, 2, 0, -2, -4, -6]          # SNR offsets re the AWGN threshold: faded channels cross at the top of the grid
CCIR = {"awgn": (0.0, 0.0), "ccir_good": (0.1, 0.5), "ccir_moderate": (0.5, 1.0), "ccir_poor": (1.0, 2.0)}   # fdop Hz, delay ms

# per protocol: sim kind, periods -> AWGN threshold dB (FST4_BENCHMARK.md / the earlier corpora's crossings), the DT range of
# a file, the `jt9` / `wsprd` command line of the message check, and the tone-bandwidth margin kept under the top of the band
PROTO = {
    "fst4": dict(kind="fst4", thr={15: -21, 30: -24, 60: -28, 120: -31, 300: -35}, dt=(-0.3, 0.9), top=2850,
                 chk=lambda per: ["-7", "-p", str(per), "-d", "3", "-L", "200", "-H", "3000"]),
    "fst4w": dict(kind="fst4", w=True, thr={120: -31, 300: -35}, dt=(-0.3, 0.9), top=2850, chk=lambda per: ["-W", "-p", str(per), "-d", "3"]),
    "jt65": dict(kind="jt65", thr={"A": -24, "B": -24, "C": -24}, dt=(-0.5, 1.5), top=2800,
                 chk=lambda sub: ["-6", "-p", "60", "-b", sub, "-d", "3", "-L", "200", "-H", "3000"]),
    "jt9": dict(kind="jt9", thr={60: -26}, dt=(-1.5, 1.5), top=2850, chk=lambda per: ["-9", "-p", "60", "-d", "3", "-L", "200", "-H", "3000"]),
    "wspr": dict(kind="wspr", thr={120: -28}, dt=(-1.0, 2.0), top=1620, chk=None),
    "ft4": dict(kind="ft4", thr={7: -17}, dt=(-0.3, 0.8), top=2750, chk=lambda per: ["-5", "-d", "3", "-L", "200", "-H", "3000"]),
}
# per period: sim-start offset of a frame at DT 0 (drift is zero at the start), seconds
START = {"fst4": lambda per: 0.5 if per == 15 else 1.0, "ft4": lambda per: 0.5, "jt9": lambda per: 1.0, "wspr": lambda per: 0.0}


def tasks():
    """task -> dict(proto, family, periods/subs, chans, offs, files per cell, crowd sizes)."""
    return {
        "fst4/u1": dict(proto="fst4", fam="single", pers=[15, 30, 60, 120, 300], chans=list(CCIR), n=12, qso=True,
                        args=["-7", "-p", "{period}", "-d", "3", "-f", "1500", "-F", "20", "-c", "{mycall}", "-x", "{hiscall}", "-g", "{grid}"]),
        "fst4/u2": dict(proto="fst4", fam="crowd", pers=[60, 300], sizes=[2, 4, 8], n=12, snr=(-6, 14), gap=25.0, qso=False,
                        args=["-7", "-p", "{period}", "-d", "3", "-L", "200", "-H", "3000"]),
        "fst4w/u1": dict(proto="fst4w", fam="single", pers=[120, 300], chans=["awgn", "ccir_moderate", "ccir_poor"], n=16, qso=False, far=False,
                         args=["-W", "-p", "{period}", "-d", "3", "-f", "1500", "-F", "100"]),
        "fst4w/u2": dict(proto="fst4w", fam="crowd", pers=[120, 300], sizes=[2, 4, 8], n=12, snr=(-6, 12), gap=10.0, band=(1400.0, 1600.0),
                         args=["-W", "-p", "{period}", "-d", "3", "-f", "1500", "-F", "100"]),
        "jt65/u1": dict(proto="jt65", fam="single", pers=["A"], chans=["awgn"], n=15, qso=True, offs=[8, 6, 4, 2, 0, -2, -4, -6],
                        args=["-6", "-p", "60", "-b", "{period}", "-d", "3", "-f", "1500", "-F", "20", "-c", "{mycall}", "-x", "{hiscall}", "-g", "{grid}"]),
        "jt65/u2": dict(proto="jt65", fam="single", pers=["A"], chans=["spread"], n=15, qso=True, offs=[10, 8, 6, 4, 2, 0, -2, -4, -6],
                        args=["-6", "-p", "60", "-b", "{period}", "-d", "3", "-f", "1500", "-F", "20", "-c", "{mycall}", "-x", "{hiscall}", "-g", "{grid}"]),
        "jt9/u1": dict(proto="jt9", fam="single", pers=[60], chans=["awgn"], n=15, qso=False,
                       args=["-9", "-p", "60", "-d", "3", "-L", "200", "-H", "3000"]),
        "jt9/u2": dict(proto="jt9", fam="crowd", pers=[60], sizes=[3, 6, 12], n=20, snr=(-8, 14), gap=20.0,
                       args=["-9", "-p", "60", "-d", "3", "-L", "200", "-H", "3000"]),
        "wspr/u1": dict(proto="wspr", fam="single", pers=[120], chans=["drift"], n=24, qso=False, far=False, args=[]),
        "wspr/u2": dict(proto="wspr", fam="crowd", pers=[120], sizes=[10, 20, 40], n=20, snr=(-5, 18), gap=3.0, band=(1400.0, 1600.0), args=[]),
        "ft4/u1": dict(proto="ft4", fam="single", pers=[7], chans=list(CCIR), n=12, qso=False, far=True,
                       args=["-5", "-d", "3", "-L", "200", "-H", "3000"]),
        "ft4/u2": dict(proto="ft4", fam="crowd", pers=[7], sizes=[5, 10, 20, 30], n=24, snr=(-4, 25), gap=20.0, fade=0.5,
                       args=["-5", "-d", "3", "-L", "200", "-H", "3000"]),
    }


# ----------------------------------------------------------------- messages
def _qso_contexts(rng, n=24):
    out = []
    for _ in range(n):
        my, his = rng.sample([c for c in L.CALLS if len(c) <= 6], 2)
        out.append((my, his, rng.choice(L.GRIDS)))
    return out


def message_pool(proto):
    """[(msg, my, his, grid)]: CQs, QSOs between others, and a QSO context's steps. Deterministic; checked by `check_pool`."""
    rng = random.Random(L.seed_of("pool", proto))
    pool = []
    if proto in ("wspr", "fst4w"):
        for _ in range(60):
            pool.append((L.rnd_wspr_msg(rng), "", "", ""))
        return pool
    steps_ok = ["grid", "report", "rreport", "RRR", "73"] + (["RR73"] if proto in ("fst4", "ft4") else [])
    for my, his, grid in _qso_contexts(rng):
        pool.append((f"CQ {his} {rng.choice(L.GRIDS)}", my, his, grid))
        if proto in ("fst4", "ft4"):
            pool.append((f"CQ DX {his} {rng.choice(L.GRIDS)}", my, his, grid))
        for st in rng.sample(steps_ok, 3):
            tail = {"grid": grid, "report": L.rnd_report(rng), "rreport": "R" + L.rnd_report(rng)}.get(st, st)
            pool.append((f"{my} {his} {tail}", my, his, grid))
        a, b = rng.sample([c for c in L.CALLS if len(c) <= 6], 2)
        pool.append((f"{a} {b} {rng.choice([rng.choice(L.GRIDS), L.rnd_report(rng), 'RRR', '73'])}", my, his, grid))
    return pool


def _decode_msgs(proto, per, wav):
    d = tempfile.mkdtemp()
    try:
        w = os.path.join(d, "x_0000.wav")
        shutil.copy(wav, w)
        if proto == "wspr":
            out = subprocess.run([WSPRD, w], cwd=d, capture_output=True, text=True).stdout
            return [m[3].strip() for m in re.finditer(r"\s*\S+\s+-?\d+\s+(-?[\d.]+)\s+([\d.]+)\s+-?\d+\s+(.*?)\s*$", out, re.M)]
        out = subprocess.run([JT9, *PROTO[proto]["chk"](per), w], cwd=d, capture_output=True, text=True).stdout
        return [re.sub(r"(\s+\?)?(\s+a\d+)?(\s+q\d+)?\s*$", "", m[1]).strip()
                for m in re.finditer(r"^\d+\s+-?\d+\s+-?[\d.]+\s+\d+\s+\S\s+(.*?)\s*$", out, re.M)]
    finally:
        shutil.rmtree(d)


def _check_one(a):
    proto, per, msg = a
    c = PROTO[proto]
    try:
        p = _station_sim_params(proto, per, 1500.0, 0.0, "awgn", {})
        sig = L.sim_signal(c["kind"], msg, p)
    except RuntimeError:
        return msg, False
    snr = c["thr"][per] + 15
    x = 100.0 * (L.gain(c["kind"], snr) * sig + L.noise(("check", proto, msg), len(sig)))
    with tempfile.TemporaryDirectory() as d:
        w = os.path.join(d, "a.wav")
        L.write_wav(w, x)
        return msg, msg in _decode_msgs(proto, per, w)


def check_pool(proto, pool, per):
    """The messages of the pool that come back as themselves (cached next to the generator's output)."""
    cache = os.path.join(L.ROOT, "target", "usecase-msgcheck.json")
    c = json.load(open(cache)) if os.path.exists(cache) else {}
    key = f"{proto}/{per}"
    todo = [m for m, *_ in pool if m not in c.get(key, {})]
    if todo:
        with multiprocessing.Pool() as p:
            res = p.map(_check_one, [(proto, per, m) for m in todo])
        c.setdefault(key, {}).update({m: ok for m, ok in res})
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        json.dump(c, open(cache, "w"), indent=0)
    good = [t for t in pool if c[key].get(t[0])]
    print(f"message pool {key}: {len(good)} of {len(pool)} come back as themselves", file=sys.stderr)
    return good


# ----------------------------------------------------------- station / signal
def _station_sim_params(proto, per, f0, dt, chan, extra):
    c = PROTO[proto]
    p = dict(f0=f0, dt=dt)
    if proto in ("fst4", "fst4w"):
        p.update(nsec=per, w=bool(c.get("w")), fdop=extra.get("fdop", 0.0), delay=extra.get("delay", 0.0))
    elif proto == "ft4":
        p.update(fdop=extra.get("fdop", 0.0), delay=extra.get("delay", 0.0))
    elif proto == "jt65":
        p.update(sub=per, drift=extra.get("drift", 0.0), spread=extra.get("spread", 0.0), key=extra.get("key", ("x",)))
    elif proto == "wspr":
        p.update(dt=1.0 + dt)
    return p


def station_signal(proto, per, st):
    """The unit-amplitude signal of a station dict {msg, f0, dt, fdop, delay, spread, drift, key}, placed in a file."""
    c = PROTO[proto]
    extra = {k: st.get(k, 0.0) for k in ("fdop", "delay", "spread", "drift")}
    extra["key"] = st["key"]
    if proto == "jt9":    # jt9sim has no f0 and no DT: 1400 Hz, the frame at 1.0 s
        x = L.sim_signal("jt9", st["msg"], {})
        x = L.shift_freq(x, st["f0"] - 1400.0)
        return L.shift_time(x, st["dt"], len(x))
    p = _station_sim_params(proto, per, st["f0"], st["dt"], "", extra)
    x = L.sim_signal(c["kind"], st["msg"], p, k=st.get("k", 1))
    if proto == "wspr" and st.get("drift"):    # wsprsim has no drift; zero at the frame's start
        x = L.add_drift(x, st["drift"], p["dt"])
    return x


def tol_of(proto, st):
    return 5.0 + 2.0 * st.get("fdop", 0.0) + 0.6 * abs(st.get("drift", 0.0)) + (st.get("spread", 0.0) if proto == "jt65" else 0.0)


def _channel_draw(rng, chan):
    """(fdop, delay) of a file in class `chan`: the class's value x U(0.7, 1.4), as the old corpus' fixed pairs."""
    f, d = CCIR[chan]
    return round(f * rng.uniform(0.7, 1.4), 2), round(d * rng.uniform(0.7, 1.4), 2)


# --------------------------------------------------------------------- jobs
def single_job(a):
    out, task, per, chan, off, i, n = a
    T = tasks()[task]
    proto = T["proto"]
    c = PROTO[proto]
    snr = round(c["thr"][per]) + off
    rng = random.Random(L.seed_of(task, per, chan, snr, i))
    far = T.get("far", True) and i % 6 == 0
    lo_hi = (300.0, c["top"] - 80.0) if proto != "wspr" else (1400.0, 1600.0)
    if proto in ("wspr", "fst4w"):
        f0 = rng.uniform(1400.0, 1600.0)
    elif far:
        while True:
            f0 = rng.uniform(*lo_hi)
            if abs(f0 - RX_HZ) > 60.0:
                break
    elif proto == "ft4":
        f0 = rng.uniform(300.0, 2700.0)
    else:
        f0 = RX_HZ + rng.uniform(-16.0, 16.0)
    pool = POOLS[task]
    msg, my, his, grid = rng.choice(pool)
    st = dict(msg=msg, f0=f0, dt=rng.uniform(*c["dt"]), key=(task, per, chan, snr, i))
    if chan in CCIR and chan != "awgn":
        st["fdop"], st["delay"] = _channel_draw(rng, chan)
        st["k"] = 1
    if chan == "spread":     # JT65A on a disturbed path (auroral / ionospheric flutter): Doppler spread up to about a tone spacing, a drift
        st["spread"] = round(rng.uniform(0.2, 3.0), 1)
        st["drift"] = round(rng.uniform(-2.0, 2.0), 1)
    if chan == "drift":      # WSPR: the transmitter's drift
        st["drift"] = round(rng.uniform(-2.0, 2.0), 1)
    sig = station_signal(proto, per, st)
    x = 100.0 * (L.gain(c["kind"], snr) * sig + L.noise((task, per, chan, snr, i), len(sig)))
    where = "far" if far else "near"
    tag = L.snr_tag(snr)
    name = f"{proto}_u{task[-1]}_{per}_{chan}_{where}_{tag}_{i:02d}" if T.get("far", True) else f"{proto}_u{task[-1]}_{per}_{chan}_{tag}_{i:02d}"
    L.write_wav(os.path.join(out, name + ".wav"), x)
    return [L.truth_row(name, 1, msg, st["f0"], st["dt"], snr, spread=max(st.get("fdop", 0.0), st.get("spread", 0.0)),
                        drift=st.get("drift", 0.0), tol=tol_of(proto, st), my=my, his=his, grid=grid)]


def place(rng, n, lo, hi, gap):
    fs = []
    for _ in range(n):
        for _try in range(200):
            f = rng.uniform(lo, hi)
            if all(abs(f - g) >= gap for g in fs):
                fs.append(f)
                break
    return fs


def crowd_job(a):
    out, task, per, size, i = a
    T = tasks()[task]
    proto = T["proto"]
    c = PROTO[proto]
    rng = random.Random(L.seed_of(task, per, size, i))
    lo, hi = T.get("band", (300.0, c["top"] - 80.0))
    fs = place(rng, size, lo, hi, T["gap"])
    pool = POOLS[task]
    msgs = rng.sample(pool, min(len(fs), len(pool)))
    sts = []
    n = 0
    for k, (f0, (msg, my, his, grid)) in enumerate(zip(fs, msgs)):
        sts.append(dict(msg=msg, f0=f0, dt=rng.uniform(*c["dt"]), key=(task, per, size, i, k)))
    rows, x, nlen = [], None, None
    name = f"{proto}_u{task[-1]}_{per}_n{size}_{i:02d}"
    for k, st in enumerate(sts):
        lo_s, hi_s = T["snr"]
        st["snr"] = round(rng.uniform(c["thr"][per] + lo_s, c["thr"][per] + hi_s), 1)
        if proto == "wspr":
            st["drift"] = round(rng.uniform(-2.0, 2.0), 1)
        if T.get("fade") and rng.random() < T["fade"]:
            cls = rng.choice(["ccir_good", "ccir_moderate", "ccir_poor"])
            st["fdop"], st["delay"] = _channel_draw(rng, cls)
        sig = station_signal(proto, per, st)
        nlen = nlen or len(sig)
        x = (x if x is not None else np.zeros(nlen)) + L.gain(c["kind"], st["snr"]) * sig[:nlen]
        rows.append(L.truth_row(name, k + 1, st["msg"], st["f0"], st["dt"], st["snr"], spread=st.get("fdop", 0.0),
                                drift=st.get("drift", 0.0), tol=tol_of(proto, st)))
    x = 100.0 * (x + L.noise((task, per, size, i), nlen))
    L.write_wav(os.path.join(out, name + ".wav"), x)
    return rows


POOLS = {}


def _init(pools):
    global POOLS
    POOLS = pools


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task", nargs="?")
    ap.add_argument("--out", default=None)
    ap.add_argument("--files", type=int, default=None, help="files per cell (halved from 120 s) / crowd configuration")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    T_all = tasks()
    if a.list or not a.task:
        for k, v in T_all.items():
            print(k, v["fam"], v.get("pers"))
        return
    T = T_all[a.task]
    proto = T["proto"]
    out = a.out or os.path.join(L.ROOT, "embedded-poc", "assets", f"{a.task.replace('/', '_')}_sweep")
    os.makedirs(out, exist_ok=True)
    for f in glob.glob(os.path.join(out, f"{proto}_u*.wav")):
        os.remove(f)
    per0 = T["pers"][0]
    pools = {a.task: check_pool(proto, message_pool(proto), per0)}
    jobs = []
    if T["fam"] == "single":
        for per in T["pers"]:
            n0 = a.files or T["n"]
            n = n0 if (isinstance(per, str) or per < 120) else max(1, n0 // 2)
            for chan in T["chans"]:
                for off in T.get("offs", OFFS):
                    for i in range(1, n + 1):
                        jobs.append((out, a.task, per, chan, off, i, n))
        fn = single_job
    else:
        for per in T["pers"]:
            for size in T["sizes"]:
                for i in range(1, (a.files or T["n"]) + 1):
                    jobs.append((out, a.task, per, size, i))
        fn = crowd_job
    with multiprocessing.Pool(a.jobs, initializer=_init, initargs=(pools,)) as pool:
        res = [r for r in pool.map(fn, jobs, chunksize=2) if r]
    rows = [r for rr in res for r in rr]
    sim = {"fst4": "fst4sim/fst4sim", "fst4w": "fst4sim/fst4sim", "ft4": "ft4sim/ft4sim", "jt65": "jt65sim/jt65sim",
           "wspr": "wsprsim/wsprsim", "jt9": "jt9sim"}[proto]
    L.write_corpus_meta(out, a.task, rows, sim, "gen_usecase_wavs.py")
    print(f"wrote {len(jobs)} files, {len(rows)} truth rows in {out}")


if __name__ == "__main__":
    main()

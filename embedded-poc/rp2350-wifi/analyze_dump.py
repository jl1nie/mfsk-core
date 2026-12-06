#!/usr/bin/env python3
"""Cut a `dump.sh` capture into slots and compare the decoders on the same audio.

    analyze_dump.py dumps/<capture>.txt [outdir]

The capture holds the Pico's own decodes (`D <hhmmss> <dt> <freq> <ms> <where> <message>`) and the 8 kHz audio it decoded them from (`A <slot> <offset>
<base64 i16>`). For each slot whose 120 000 samples all arrived: `<slot>_8k.wav`, and `<slot>.wav` at 12 kHz (up 3, down 2, a windowed-sinc low-pass at
3.6 kHz: the 8 kHz audio holds nothing above 4 kHz) for `jt9` and the host's decoders. Then `jt9` (beta6, `-8 -d 3 -L 200 -H 3000`) on the 12 kHz slots
makes the reference (`<slot>.ref`), `pi3_sweep` runs the faithful Deep (with the CQ AP, as jt9 runs by default, and without) and the cells flow on them, and the Pico's decodes are scored against the same
reference. Messages are compared as text with the whitespace collapsed.
"""
import base64, collections, os, re, subprocess, sys, wave

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
JT9 = os.path.join(ROOT, "target/upstream/build-v3.3.0-beta6/jt9")


def norm(m):
    # a hashed callsign as `<...>`: the board learns hashes across slots (`unpack77_learn`), `jt9` on one slot's WAV cannot, so the same decode renders as
    # `<JA2RL/18>` on the board and `<...>` in the reference
    return re.sub(r"<[^>]*>", "<...>", " ".join(m.split()))


def up_8k_to_12k(x):
    """3/2 polyphase: zero-stuff by 3, low-pass at 3.6 kHz (24 kHz rate), keep every 2nd. 241 Kaiser taps (beta 8)."""
    n = 241
    k = np.arange(n) - (n - 1) / 2
    fc = 3600.0 / 24000.0
    h = 2 * fc * np.sinc(2 * fc * k) * np.kaiser(n, 8.0) * 3.0
    up = np.zeros(len(x) * 3)
    up[::3] = x
    y = np.convolve(up, h)[(n - 1) // 2:][: len(up)]
    return y[::2]


def write_wav(path, rate, samples):
    s = np.clip(np.round(samples), -32768, 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(s.tobytes())


def main():
    cap = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(cap)[0]
    os.makedirs(out, exist_ok=True)
    audio = collections.defaultdict(dict)  # slot -> offset -> samples
    pico = collections.defaultdict(set)  # hhmmss -> messages
    pico_emit = collections.defaultdict(set)
    for line in open(cap, errors="ignore"):
        line = line.strip()
        if line.startswith("A "):
            p = line.split(" ", 3)
            if len(p) < 4:
                continue
            try:
                raw = base64.b64decode(p[3], validate=True)
            except Exception:
                continue
            audio[int(p[1])][int(p[2])] = np.frombuffer(raw, dtype="<i2")
        elif line.startswith("D "):
            # `D <hhmmss> <snr> <dt> <freq> <ms> <place> <message>` (before 2026-12-06 without the SNR)
            m = re.match(r"D (\d{6})(?: +\S+){3,4} ([a-z]\w*) (.*)", line)
            if m:
                pico[m.group(1)].add(norm(m.group(3)))
                if m.group(2).startswith("emit"):
                    pico_emit[m.group(1)].add(norm(m.group(3)))
    slots = []
    for s, parts in sorted(audio.items()):
        x = np.zeros(120_000)
        got = 0
        for off, v in parts.items():
            x[off : off + len(v)] = v
            got += len(v)
        tag = "%02d%02d%02d" % ((s // 3600) % 24, (s // 60) % 60, s % 60)
        if got < 120_000:
            print(f"slot {tag}: {got} of 120000 samples, left out")
            continue
        write_wav(os.path.join(out, f"{tag}_8k.wav"), 8000, x)
        write_wav(os.path.join(out, f"{tag}.wav"), 12000, up_8k_to_12k(x))
        slots.append(tag)
    # the Pico's own count of decodes a slot (`slot <hhmmss>: N decodes`, duplicates included) against its D lines that arrived: a check that none was lost
    summ = {}
    for line in open(cap, errors="ignore"):
        m = re.match(r"slot (\d{6}): (\d+) decodes", line.strip())
        if m:
            summ[m.group(1)] = int(m.group(2))
    print(f"the Pico counted {sum(summ.values())} decodes (duplicates included); its D lines: {sum(len(pico[t]) for t in summ)} distinct")
    if not slots:
        print("no complete slot")
        return
    # jt9's reference, one slot at a time, in a scratch directory (it writes its own files there)
    refs = {}
    for tag in slots:
        wd = os.path.join(out, "jt9_" + tag)
        os.makedirs(wd, exist_ok=True)
        r = subprocess.run([JT9, "-8", "-d", "3", "-L", "200", "-H", "3000", os.path.abspath(os.path.join(out, tag + ".wav"))],
                           cwd=wd, capture_output=True, text=True)
        msgs = set()
        for l in r.stdout.splitlines():
            m = re.match(r"\d{6}\s+-?\d+\s+-?[\d.]+\s+\d+\s+~\s+(.*)", l)
            if m:
                # jt9's marks after the message: an AP tag (`a1` ...) and ` ?` (a decode it doubts) are not part of the text
                msgs.add(norm(re.sub(r"(\s+(\?|a\d+))+\s*$", "", m.group(1))))
        refs[tag] = msgs
        with open(os.path.join(out, tag + ".ref"), "w") as f:
            f.write("".join(m + "\n" for m in sorted(msgs)))
    # the host's decoders on the same 12 kHz slots
    host = {}
    for cfg in ["deep:cq", "deep:off", "cells:p0_window"]:
        r = subprocess.run(["cargo", "run", "-q", "--release", "-p", "mfsk-core", "--features", "full,cells-flow,internal-testing",
                            "--example", "pi3_sweep", "--", cfg] + [os.path.abspath(os.path.join(out, t + ".wav")) for t in slots],
                           cwd=ROOT, capture_output=True, text=True)
        d = collections.defaultdict(set)
        for l in r.stdout.splitlines():
            if l.startswith("D "):
                _, path, msg = l.split(" ", 2)
                d[os.path.basename(path).split(".")[0]].add(norm(msg))
        host[cfg] = d
    total = sum(len(refs[t]) for t in slots)
    def score(sets):
        hit = sum(len(sets.get(t, set()) & refs[t]) for t in slots)
        extra = sum(len(sets.get(t, set()) - refs[t]) for t in slots)
        return hit, extra
    print(f"{len(slots)} slots, jt9 (beta6) {total} messages")
    for name, sets in [("faithful Deep + CQ AP (host)", host["deep:cq"]), ("faithful Deep, AP off (host)", host["deep:off"]), ("cells p0_window (host, 12k -> 8k)", host["cells:p0_window"]),
                       ("cells on the Pico, all", pico), ("cells on the Pico, at the emit", pico_emit)]:
        h, e = score(sets)
        print(f"  {name:<36} {h:>4} ({100.0 * h / max(total, 1):5.1f} %), not in jt9's list {e}")


if __name__ == "__main__":
    main()

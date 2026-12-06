#!/usr/bin/env python3
"""Score a bench capture (`BENCH=<file>` build, `dump.sh`) against the slots it played: `jt9`'s list (`<slot>.ref` of the capture the slots came from), the host's
cells flow on the same audio (`pi3_sweep cells:p0_window` on `<slot>.wav`), and, when given, the board's decodes of the same slots on air (that capture's `D` lines).

    score_bench.py BENCH_CAPTURE SLOTS_FILE SOURCE_CAPTURE

The bench replays the slots in a loop with their UTC moved a pass at a time (n x 15 s): a decode's slot is taken back to the recorded one by its index mod n. Prints a
line per pass and slot (the bench's decodes against `jt9`'s and against the host's) and the totals.
"""
import collections, os, re, struct, subprocess, sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def norm(m):
    return " ".join(m.split())


def tag(s):
    return "%02d%02d%02d" % ((s // 3600) % 24, (s // 60) % 60, s % 60)


def main():
    cap, slots_file, src = sys.argv[1], sys.argv[2], sys.argv[3]
    with open(slots_file, "rb") as f:
        _, n, first = struct.unpack("<4sIq", f.read(16))
    d = os.path.abspath(os.path.splitext(src)[0])
    tags = [tag(first + 15 * i) for i in range(n)]
    refs = {t: set(norm(l) for l in open(os.path.join(d, t + ".ref"))) for t in tags}
    # the host's cells flow on the same audio
    r = subprocess.run(["cargo", "run", "-q", "--release", "-p", "mfsk-core", "--features", "full,cells-flow,internal-testing", "--example", "pi3_sweep", "--",
                        "cells:p0_window"] + [os.path.join(d, t + ".wav") for t in tags], cwd=ROOT, capture_output=True, text=True)
    host = collections.defaultdict(set)
    for l in r.stdout.splitlines():
        if l.startswith("D "):
            _, p, m = l.split(" ", 2)
            host[os.path.basename(p)[:6]].add(norm(m))
    # the board on air, the same slots (the capture they were cut from)
    air = collections.defaultdict(set)
    for l in open(src, errors="ignore"):
        m = re.match(r"D (\d{6})(?: +\S+){3,4} ([a-z]\w*) (.*)", l.strip())
        if m and m.group(1) in refs:
            air[m.group(1)].add(norm(m.group(3)))
    # the bench: per pass and slot
    bench = collections.defaultdict(lambda: collections.defaultdict(set))
    for l in open(cap, errors="ignore"):
        m = re.match(r"D (\d{6})(?: +\S+){3,4} ([a-z]\w*) (.*)", l.strip())
        if not m:
            continue
        t = m.group(1)
        s = int(t[:2]) * 3600 + int(t[2:4]) * 60 + int(t[4:])
        i = ((s - first) % 86400) // 15
        bench[i // n][tags[i % n]].add(norm(m.group(3)))
    tot = sum(len(refs[t]) for t in tags)
    score = lambda sets: sum(len(sets.get(t, set()) & refs[t]) for t in tags)
    print(f"{n} slots {tags[0]}..{tags[-1]}, jt9 {tot}: host cells {score(host)}, the board on air {score(air)}")
    for p in sorted(bench):
        b = bench[p]
        diff = sum(len(b.get(t, set()) ^ host[t]) for t in tags)
        print(f"  bench pass {p}: {score(b)} of jt9's, {sum(len(b.get(t, set()) - refs[t]) for t in tags)} not in jt9's list; against the host: {diff} differ")
        for t in tags:
            only_b, only_h = b.get(t, set()) - host[t], host[t] - b.get(t, set())
            if only_b or only_h:
                print(f"    {t}: bench only {sorted(only_b)}, host only {sorted(only_h)}")


if __name__ == "__main__":
    main()

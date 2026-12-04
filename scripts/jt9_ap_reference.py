#!/usr/bin/env python3
"""jt9's FT8 decodes of a recording under a MyCall / DxCall / QSO-progress condition: what the AP types 2-6 give.

    scripts/jt9_ap_reference.py <jt9> <blind.tsv> <wav_dir> <out.tsv> "<provenance>" [conds_per_slot] [jobs]

`<blind.tsv>` is a blind reference (`scripts/jt9_reference_tsv.py`, no MyCall). For each recording it picks up to `conds_per_slot` (default 2) of the weakest
addressed messages (`CALL1 CALL2 report`, both plain calls, no `<...>`): the condition is MyCall = CALL1, DxCall = CALL2, the receive (and transmit)
frequency = the message's own, with QSO progress 1 (replying: AP types 2, 3) and 3 (report received: types 3-6). `jt9 -8 -d 3 -L 200 -H 3000 -c CALL1
-x CALL2 -f FREQ -Q Q file` (its CLI fills `nfqso = nftx = FREQ`, `napwid = 75`, `lft8apon`; `-g` is left at its `EN37`).
Output: `file<TAB>cond<TAB>mycall<TAB>dxcall<TAB>freq<TAB>q<TAB>freq_hz<TAB>dt_s<TAB>snr_db<TAB>message<TAB>tag`, every line jt9 printed, one block per condition.
"""
import concurrent.futures as cf
import os
import re
import subprocess
import sys
import tempfile

LINE = re.compile(r"^\s*\d{6}\s+(-?\d+)\s+(-?\d+\.\d)\s+(\d+)\s+\S+\s+(.*)$")
CALL = re.compile(r"^[A-Z0-9]{1,3}[0-9][A-Z0-9]{0,3}[A-Z]$")


def run(jt9, wav, call, dx, freq, q):
    with tempfile.TemporaryDirectory() as cwd:
        out = subprocess.run(
            [os.path.abspath(jt9), "-8", "-d", "3", "-L", "200", "-H", "3000", "-c", call, "-x", dx, "-f", str(freq), "-Q", str(q), os.path.abspath(wav)],
            cwd=cwd, capture_output=True, text=True, check=True,
        ).stdout
    rows = []
    for line in out.splitlines():
        m = LINE.match(line)
        if not m:
            continue
        snr, dt, f, rest = m.groups()
        parts = re.split(r"\s{2,}", rest.strip(), maxsplit=1)
        rows.append((f, dt, snr, " ".join(parts[0].split()), " ".join(parts[1].split()) if len(parts) > 1 else ""))
    return rows


def main():
    if len(sys.argv) < 6:
        sys.exit(__doc__)
    jt9, blind, wav_dir, out_path, prov = sys.argv[1:6]
    per = int(sys.argv[6]) if len(sys.argv) > 6 else 2
    jobs = int(sys.argv[7]) if len(sys.argv) > 7 else 4
    by_file = {}
    for l in open(blind):
        if l.startswith("#") or not l.strip():
            continue
        f = l.rstrip("\n").split("\t")
        by_file.setdefault(f[0], []).append((float(f[1]), int(f[3]), f[4]))
    tasks = []
    for name, rows in by_file.items():
        picked, seen = 0, set()
        for freq, snr, msg in sorted(rows, key=lambda r: r[1]):
            t = msg.split()
            if len(t) != 3 or "<" in msg or t[0] == "CQ" or not CALL.match(t[0]) or not CALL.match(t[1]) or t[0] in seen:
                continue
            seen.add(t[0])
            for q in (1, 3):
                tasks.append((name, f"{name}:{t[0]}:{q}", t[0], t[1], int(round(freq)), q))
            picked += 1
            if picked >= per:
                break
    def one(t):
        name, cond, call, dx, freq, q = t
        return t, run(jt9, os.path.join(wav_dir, name + ".wav"), call, dx, freq, q)
    with open(out_path, "w") as out, cf.ThreadPoolExecutor(jobs) as ex:
        out.write(f"# jt9 -8 -d 3 -L 200 -H 3000 -c CALL1 -x CALL2 -f FREQ -Q Q <file>, {prov}\n")
        out.write("# file\tcond\tmycall\tdxcall\tfreq\tq\tfreq_hz\tdt_s\tsnr_db\tmessage\ttag\n")
        for t, rows in ex.map(one, tasks):
            name, cond, call, dx, freq, q = t
            for f, dt, snr, msg, tag in rows:
                out.write(f"{name}\t{cond}\t{call}\t{dx}\t{freq}\t{q}\t{f}\t{dt}\t{snr}\t{msg}\t{tag}\n")
    print(f"{out_path}: {len(tasks)} conditions", file=sys.stderr)


if __name__ == "__main__":
    main()

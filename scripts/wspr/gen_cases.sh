#!/usr/bin/env bash
# Golden cases for msg::wspr::pack_message: a deterministic list of messages, each run through
# WSJT-X's own wqencode + wqdecode (scripts/wspr/wspr_pack_oracle.f90, built from the v3.2.0-rc1 tag
# by scripts/wspr/build_oracle.sh).
#
#   scripts/wspr/gen_cases.sh [oracle-dir] [out-file]
#
#   oracle-dir  target/wspr-oracle
#   out-file    mfsk-core/tests/fixtures/wspr_pack_rc1.tsv
#
# Columns: message (as given; \t and \\ escaped), status, ntype, 50 bits, what wqdecode prints.
# status: ok      wqencode packed it (both oracle builds agree)
#         reject  wqencode returned without writing anything
#         abort   a Fortran runtime error (unreadable power, bounds violation)
#         undefined  the two builds disagree: wqencode reads memory it never wrote
# Seeded, so the file is reproducible byte for byte from the same oracle.
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
ORDIR="${1:-$REPO_ROOT/target/wspr-oracle}"
OUT="${2:-$REPO_ROOT/mfsk-core/tests/fixtures/wspr_pack_rc1.tsv}"
[ -x "$ORDIR/wspr_pack_oracle" ] || { echo "no oracle in $ORDIR - run scripts/wspr/build_oracle.sh first" >&2; exit 1; }
COMMIT="$(cat "$ORDIR/exported-commit")"
python3 -I - "$ORDIR" "$OUT" "$COMMIT" "$REPO_ROOT" <<'PY'
import itertools, os, random, subprocess, sys, tempfile

ordir, out, commit, here = sys.argv[1:5]
sys.path.insert(0, os.path.join(here, "scripts/wspr"))
import corpus
cases = corpus.messages()

def run(exe, msg):
    with tempfile.NamedTemporaryFile("wb", suffix=".txt", delete=False) as f:
        f.write(msg.encode("latin-1") + b"\n")
        name = f.name
    try:
        r = subprocess.run([exe, name], capture_output=True, timeout=20)
    finally:
        os.unlink(name)
    if r.returncode != 0:
        return "abort"
    return r.stdout.decode("latin-1").rstrip("\n")

def esc(m):
    return m.replace("\\", "\\\\").replace("\t", "\\t")

rows = []
counts = {}
for m in cases:
    a = run(os.path.join(ordir, "wspr_pack_oracle"), m)
    b = run(os.path.join(ordir, "wspr_pack_oracle_b"), m)
    if a == "abort" and b == "abort":
        row = (m, "abort", "0", "0" * 50, "")
    elif a != b:
        row = (m, "undefined", "0", "0" * 50, "")
    else:
        f = a.split("\t")
        assert len(f) == 4, (m, a)
        row = (m, f[0], f[1], f[2], f[3])
    counts[row[1]] = counts.get(row[1], 0) + 1
    rows.append(row)

with open(out, "w") as o:
    o.write(f"# pack_message against WSJT-X's own wqencode + wqdecode (lib/wqencode.f90, lib/wqdecode.f90) of v3.2.0-rc1 ({commit}).\n")
    o.write("# Made by scripts/wspr/gen_cases.sh from scripts/wspr/wspr_pack_oracle.f90, built with scripts/wspr/build_oracle.sh;\n")
    o.write(f"# regenerating it with the same oracle reproduces it byte for byte. {len(rows)} cases: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())) + ".\n")
    o.write("# Columns: message (\\t and \\\\ escaped), status (ok | reject | abort | undefined), ntype, 50 bits, what wqdecode prints (type 3 call unresolved: <...>).\n")
    o.write("# abort = Fortran runtime error; undefined = two builds with different uninitialised-memory fill disagree (upstream reads memory it never wrote).\n")
    for r in rows:
        o.write("\t".join((esc(r[0]),) + r[1:]) + "\n")
print(len(rows), counts)
PY

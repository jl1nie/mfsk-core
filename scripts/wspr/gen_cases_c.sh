#!/usr/bin/env bash
# Golden cases for msg::wspr::pack_message from WSJT-X v3.3.0-beta13's own `wspr_pack_message` (scripts/wspr/wspr_pack_c_oracle.c, built by scripts/wspr/build_pack_c_oracle.sh):
# the message corpus of scripts/wspr/corpus.py (the one gen_cases.sh asks rc1's wqencode), one row each.
#
#   scripts/wspr/gen_cases_c.sh [oracle-dir] [out-file]
#
#   oracle-dir  target/wspr-pack-c-oracle
#   out-file    mfsk-core/tests/fixtures/wspr_pack_beta13.tsv
#
# Columns: message (\t and \\ escaped), status (ok | reject), ntype, 50 bits. Deterministic: regenerating with the same oracle reproduces the file byte for byte.
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
ORDIR="${1:-$REPO_ROOT/target/wspr-pack-c-oracle}"
OUT="${2:-$REPO_ROOT/mfsk-core/tests/fixtures/wspr_pack_beta13.tsv}"
[ -x "$ORDIR/wspr_pack_c_oracle" ] || { echo "no oracle in $ORDIR - run scripts/wspr/build_pack_c_oracle.sh first" >&2; exit 1; }
COMMIT="$(cat "$ORDIR/exported-commit")"
python3 -I - "$ORDIR" "$OUT" "$COMMIT" "$REPO_ROOT" <<'PY'
import os, struct, subprocess, sys, tempfile

ordir, out, commit, here = sys.argv[1:5]
sys.path.insert(0, os.path.join(here, "scripts/wspr"))
import corpus

cases = corpus.messages_beta13()
with tempfile.NamedTemporaryFile("wb", suffix=".bin", delete=False) as f:
    for m in cases:
        b = m.encode("latin-1")
        f.write(struct.pack("<I", len(b)) + b)
    name = f.name
try:
    r = subprocess.run([os.path.join(ordir, "wspr_pack_c_oracle"), name], capture_output=True, timeout=60, check=True)
finally:
    os.unlink(name)
lines = r.stdout.decode("latin-1").splitlines()
assert len(lines) == len(cases), (len(lines), len(cases))

def esc(m):
    return m.replace("\\", "\\\\").replace("\t", "\\t")

counts = {}
with open(out, "w") as o:
    for m, line in zip(cases, lines):
        status = line.split("\t")[0]
        counts[status] = counts.get(status, 0) + 1
    o.write(f"# pack_message against WSJT-X's own wspr_pack_message (lib/wsprd/wspr_pack.c) of v3.3.0-beta13 ({commit}).\n")
    o.write("# (the 2 226 messages of scripts/wspr/corpus.py `messages()` and the lower-case spellings of `messages_beta13()`; beta13 upper-cases the call field first, 76207a835).\n")
    o.write("# Made by scripts/wspr/gen_cases_c.sh from scripts/wspr/wspr_pack_c_oracle.c, built with scripts/wspr/build_pack_c_oracle.sh;\n")
    o.write(f"# regenerating it with the same oracle reproduces it byte for byte. {len(cases)} cases: " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())) + ".\n")
    o.write("# Columns: message (\\t and \\\\ escaped), status (ok | reject), ntype, 50 bits. beta11 refuses a malformed message: there is no abort and no undefined row any more.\n")
    for m, line in zip(cases, lines):
        o.write(esc(m) + "\t" + line + "\n")
print(len(cases), counts)
PY

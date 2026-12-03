#!/usr/bin/env python3
"""Make a jt9 reference file (TSV) for FT8 recordings: what WSJT-X's own decoder finds in them.

    scripts/jt9_reference_tsv.py <jt9> <out.tsv> "<provenance line>" recording.wav...

`<jt9>` is the binary `scripts/build_jt9_upstream.sh` makes (`target/upstream/build-<tag>/jt9`). Each recording is decoded with the command of
`mfsk-core/tests/fixtures/ft8_lib_jt9_beta6.tsv` (`jt9 -8 -d 3 -L 200 -H 3000 <file>`), in a scratch directory (jt9 writes `decoded.txt`, `timer.out` and a
wisdom file into its working directory). Every line jt9 prints is one row: `file<TAB>freq_hz<TAB>dt_s<TAB>snr_db<TAB>message<TAB>tag`, `file` the recording's
stem, `tag` jt9's trailing markers (`?`, `a1` ... the AP passes), whitespace collapsed. The header lines (`#`) carry the provenance line you give.

Reproducibility check: running it on the 22 ft8_lib recordings with the beta6 binary gives the rows of `ft8_lib_jt9_beta6.tsv`
(`diff <(grep -v '^#' new.tsv) <(grep -v '^#' mfsk-core/tests/fixtures/ft8_lib_jt9_beta6.tsv)`).
"""
import os
import re
import subprocess
import sys
import tempfile

LINE = re.compile(r"^\s*\d{6}\s+(-?\d+)\s+(-?\d+\.\d)\s+(\d+)\s+\S+\s+(.*)$")


def decode(jt9: str, wav: str) -> list[tuple[str, str, str, str, str]]:
    with tempfile.TemporaryDirectory() as cwd:
        out = subprocess.run(
            [os.path.abspath(jt9), "-8", "-d", "3", "-L", "200", "-H", "3000", os.path.abspath(wav)],
            cwd=cwd,
            capture_output=True,
            text=True,
            check=True,
        ).stdout
    rows = []
    for line in out.splitlines():
        m = LINE.match(line)
        if not m:
            continue  # `<DecodeFinished>` and the like
        snr, dt, freq, rest = m.groups()
        parts = re.split(r"\s{2,}", rest.strip(), maxsplit=1)
        message = " ".join(parts[0].split())
        tag = " ".join(parts[1].split()) if len(parts) > 1 else ""
        rows.append((freq, dt, snr, message, tag))
    return rows


def main() -> None:
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    jt9, out_path, provenance, *wavs = sys.argv[1:]
    n = 0
    with open(out_path, "w") as out:
        out.write(f"# jt9 -8 -d 3 -L 200 -H 3000 <file>, {provenance}\n")
        out.write("# Every line jt9 printed. tag = jt9's trailing AP markers. Made by scripts/jt9_reference_tsv.py.\n")
        out.write("# file\tfreq_hz\tdt_s\tsnr_db\tmessage\ttag\n")
        for wav in wavs:
            stem = os.path.splitext(os.path.basename(wav))[0]
            for freq, dt, snr, message, tag in decode(jt9, wav):
                out.write(f"{stem}\t{freq}\t{dt}\t{snr}\t{message}\t{tag}\n")
                n += 1
    print(f"{out_path}: {len(wavs)} recordings, {n} decodes", file=sys.stderr)


if __name__ == "__main__":
    main()

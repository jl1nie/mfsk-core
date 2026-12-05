#!/usr/bin/env python3
"""Run every `*.wav` of a directory through `mfsk-serve`'s FT8 slot steps in real time, one slot after the other (15 s each), and summarise.

    slot_corpus.py <mfsk-serve> <dir> [--limit N] [--staged]

The steps as `slot_driver.py` runs them: the SIC at 13.4 s with no emit, or with `--staged` the emit at 14.1 s and the SIC at 14.2 s from its decodes.

A `<name>.ref` next to a wav (one message a line) gives the recall against the messages the corpus's reference decoder found. One process serves all the slots (the callsign hash table and the
decoder's scratch stay), as a receiver's would. stdout: a line a slot, then the totals: the recall, and for the steps how long they took and when the last decode was in hand against the slot's end.
"""
import base64
import glob
import os
import statistics as st
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slot_driver import CHUNK, SIC_AT, SLOT_S, STAGED_EMIT_AT, STAGED_SIC_AT, Serve  # noqa: E402


def norm(m):
    return " ".join(m.split())


def main():
    a = sys.argv[1:]
    if len(a) < 2:
        sys.exit(__doc__)
    exe, d = a[0], a[1]
    limit = int(a[a.index("--limit") + 1]) if "--limit" in a else 10**9
    staged = "--staged" in a
    emit_at, sic_at = (STAGED_EMIT_AT, STAGED_SIC_AT) if staged else (None, SIC_AT)
    wavs = sorted(glob.glob(os.path.join(d, "*.wav")))[:limit]
    srv = Serve(exe)
    raw = os.path.join(tempfile.gettempdir(), "corpus8k.raw")
    tot = dict(ref=0, hit=0, extra=0)
    emit_ms, sic_ms, fin_ms, last_in_hand, done_at, behind, feed_max = [], [], [], [], [], [], []
    for w in wavs:
        r = srv.call(op="resample", wav=w, out=raw)[-1]
        data = open(raw, "rb").read()
        chunks = [data[i * CHUNK * 2:(i + 1) * CHUNK * 2] for i in range(150)]
        srv.call(op="slot_open", peak=r["peak"])
        t0 = time.monotonic()
        got, step = {}, {}
        emitted = sicced = False
        late = fmax = 0.0

        def run(op, **kw):
            t = time.monotonic()
            lines = srv.call(op=op, **kw)
            now = time.monotonic() - t0
            for l in lines[:-1]:
                if l["type"] == "row":
                    got.setdefault(norm(l["text"]), now)
            step[op] = lines[-1].get("elapsed_ms", 0.0)
            return (time.monotonic() - t) * 1e3

        for i, c in enumerate(chunks):
            due = (i + 1) * 0.1
            wait = due - (time.monotonic() - t0)
            if wait > 0:
                time.sleep(wait)
            late = max(late, (time.monotonic() - t0) - due)
            fmax = max(fmax, run("slot_feed", samples=base64.b64encode(c).decode()))
            if emit_at is not None and not emitted and due >= emit_at:
                emitted = True
                run("slot_emit")
            if (emitted or emit_at is None) and not sicced and due >= sic_at:
                sicced = True
                run("slot_sic", staged=staged)
        run("slot_finish")
        end = time.monotonic() - t0
        ref = set()
        p = os.path.splitext(w)[0] + ".ref"
        if os.path.exists(p):
            ref = {norm(l) for l in open(p) if l.strip()}
        hit = len(ref & set(got))
        tot["ref"] += len(ref)
        tot["hit"] += hit
        tot["extra"] += len(set(got) - ref) if ref else 0
        emit_ms.append(step.get("slot_emit", 0))
        sic_ms.append(step.get("slot_sic", 0))
        fin_ms.append(step.get("slot_finish", 0))
        last_in_hand.append((max(got.values()) - SLOT_S) * 1e3 if got else float("nan"))
        done_at.append((end - SLOT_S) * 1e3)
        behind.append(late * 1e3)
        feed_max.append(fmax)
        print(f"{os.path.basename(w)}: {len(got):3d} decodes, {hit}/{len(ref)} of the reference; emit {emit_ms[-1]:5.0f} sic {sic_ms[-1]:5.0f} finish {fin_ms[-1]:4.0f} ms; last decode {last_in_hand[-1]:+6.0f} ms, work done {done_at[-1]:+5.0f} ms against the slot's end; latest chunk {behind[-1]:4.0f} ms behind", flush=True)
    srv.close()

    def pct(v, p):
        v = sorted(x for x in v if x == x)
        return v[min(len(v) - 1, int(round(p * (len(v) - 1))))]

    print(f"\n{len(wavs)} slots, staged={staged}: reference hits {tot['hit']}/{tot['ref']} = {100 * tot['hit'] / max(1, tot['ref']):.1f}%, messages beyond the reference {tot['extra']}")
    for name, v in (("emit ms", emit_ms), ("sic ms", sic_ms), ("finish ms", fin_ms), ("slot_feed worst round trip ms", feed_max), ("latest chunk behind, ms", behind), ("last decode against the slot's end, ms", last_in_hand), ("work done against the slot's end, ms", done_at)):
        print(f"  {name:40s} median {st.median([x for x in v if x == x]):8.1f}  p90 {pct(v, .9):8.1f}  max {max(x for x in v if x == x):8.1f}")
    print(f"  slots with a decode after the slot's end: {sum(1 for x in last_in_hand if x == x and x > 0)}; slots whose work ended after it: {sum(1 for x in done_at if x > 0)}")


if __name__ == "__main__":
    main()

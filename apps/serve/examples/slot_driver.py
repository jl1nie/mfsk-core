#!/usr/bin/env python3
"""Drive `mfsk-serve`'s slot steps from a file as a receiver would drive them from a sound card: the audio in 100 ms chunks at the slot's clock, the early emit at 14.1 s, the SIC at 14.2 s, the tail at
the slot's end, then the reply's waveform as a stream. Standard library only.

    slot_driver.py <mfsk-serve> <slot.wav|.raw (12 kHz mono)> [--mode FT8|FT4] [--realtime] [--unstaged] [--no-sic] [--tx "CALL1 CALL2 R-10"]

Without `--realtime` the slot runs as fast as the process answers (the clock is virtual: a step's wall time still shows what it cost). With it the chunks arrive at their time (15 s a slot), a step that
takes longer than the next chunk's time makes the chunks wait, as on one core. stdout: one line a step, the decodes with the time they were in hand (seconds from the slot's start, wall clock),
and the end of the slot against the slot's boundary.
"""
import json
import subprocess
import sys
import time
import base64
import os
import tempfile

CHUNK = 800  # 100 ms of 8 kHz
SLOT_S = 15.0
EMIT_AT = 14.1
SIC_AT = 14.2
# FT4: a 7.5 s slot, its frame ends at 0.5 + 5.04 s plus the partner's DT; the SIC step 0.1 s after the emit (the decodes so far
# subtracted, the residual searched again; `slot_finish` does one more pass after it)
FT4 = dict(slot=7.5, emit=5.9, sic=6.0)


class Serve:
    def __init__(self, exe):
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.n = 0

    def call(self, **req):
        self.n += 1
        req["id"] = self.n
        self.p.stdin.write(json.dumps(req) + "\n")
        self.p.stdin.flush()
        lines = []
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise RuntimeError("mfsk-serve closed")
            obj = json.loads(line)
            lines.append(obj)
            if obj["type"] in ("done", "error", "tx", "audio", "resampled"):
                return lines

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=10)


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        sys.exit(__doc__)
    exe, wav = args[0], args[1]
    mode = args[args.index("--mode") + 1] if "--mode" in args else "FT8"
    slot_s = FT4["slot"] if mode == "FT4" else SLOT_S
    emit_at = FT4["emit"] if mode == "FT4" else EMIT_AT
    sic_at = FT4["sic"] if mode == "FT4" else SIC_AT
    no_sic = "--no-sic" in args
    realtime = "--realtime" in args
    staged = "--unstaged" not in args
    tx_text = args[args.index("--tx") + 1] if "--tx" in args else "JA1ABC JL1NIE R-10"
    srv = Serve(exe)
    raw = os.path.join(tempfile.gettempdir(), "slot8k.raw")
    r = srv.call(op="resample", wav=wav, out=raw)[-1]
    if r["type"] == "error":
        sys.exit(r["message"])
    data = open(raw, "rb").read()
    samples = len(data) // 2
    chunks = [data[i * CHUNK * 2:(i + 1) * CHUNK * 2] for i in range(min(samples // CHUNK, int(slot_s * 10)))]
    print(f"slot: {len(chunks)} chunks of 100 ms, peak {r['peak']}, staged={staged}, realtime={realtime}")
    srv.call(op="slot_open", peak=r["peak"], mode=mode)
    t0 = time.monotonic()
    told = {}
    steps = []

    def run(op, **kw):
        t = time.monotonic()
        lines = srv.call(op=op, **kw)
        done = lines[-1]
        if done["type"] == "error":
            print(f"  {op}: ERROR {done['message']}")
            return done
        now = time.monotonic() - t0
        for l in lines[:-1]:
            if l["type"] == "row" and l["text"] not in told:
                told[l["text"]] = (now, l["where"], l["freq_hz"], l["dt_sec"], l["snr_db"])
        steps.append((op, now, (time.monotonic() - t) * 1e3, done["elapsed_ms"], len(lines) - 1))
        return done

    emitted = sicced = False
    behind_max = 0.0
    for i, c in enumerate(chunks):
        due = (i + 1) * 0.1
        if realtime:
            wait = due - (time.monotonic() - t0)
            if wait > 0:
                time.sleep(wait)
        behind_max = max(behind_max, (time.monotonic() - t0) - due)
        run("slot_feed", samples=base64.b64encode(c).decode())
        audio_t = (i + 1) * 0.1
        if not emitted and audio_t >= emit_at:
            emitted = True
            run("slot_emit")
        if not no_sic and emitted and not sicced and audio_t >= sic_at:
            sicced = True
            run("slot_sic", staged=staged)
    run("slot_finish")
    end = time.monotonic() - t0
    print("steps (wall seconds from the slot's start / round trip ms / the library's ms / decodes):")
    for op, now, rt, lib, n in steps:
        if op != "slot_feed":
            print(f"  {op:12s} done {now:7.3f} s   round trip {rt:7.1f} ms   library {lib:7.1f} ms   {n} decodes")
    feeds = [s for s in steps if s[0] == "slot_feed"]
    print(f"  slot_feed x{len(feeds)}: round trip median {sorted(f[2] for f in feeds)[len(feeds)//2]:.2f} ms, max {max(f[2] for f in feeds):.2f} ms; the latest chunk was {behind_max*1e3:.0f} ms behind its time")
    late = sorted(v[0] for v in told.values())
    print(f"decodes: {len(told)}; the last in hand at {late[-1]:.3f} s ({(late[-1]-slot_s)*1e3:+.0f} ms against the slot's end); the slot's work done at {end:.3f} s ({(end-slot_s)*1e3:+.0f} ms)")
    for m, (t, w, f, dt, snr) in sorted(told.items(), key=lambda kv: kv[1][0]):
        print(f"  {t:7.3f} s  {w:5s} {f:7.1f} Hz dt {dt:5.2f} snr {snr:5.1f}  {m}")
    # the reply: the encode and the first 20 ms chunk (960 samples at 48 kHz), then the rest at the audio's pace
    t = time.monotonic()
    opened = srv.call(op="tx_open", text=tx_text, mode=mode)[-1]
    first = srv.call(op="tx_read", n=960)[-1]
    first_ms = (time.monotonic() - t) * 1e3
    total = first["samples"]
    worst = 0.0
    while first["remaining"] > 0:
        t = time.monotonic()
        first = srv.call(op="tx_read", n=960)[-1]
        worst = max(worst, (time.monotonic() - t) * 1e3)
        total += first["samples"]
    print(f"reply {mode} {tx_text!r}: tx_open (the stream's start) {opened['open_ms']:.1f} ms; tx_open + the first 960 samples in {first_ms:.1f} ms round trip; {total} samples in all; the slowest later chunk {worst:.1f} ms (a chunk is 20 ms of audio)")
    srv.close()


if __name__ == "__main__":
    main()

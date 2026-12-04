#!/usr/bin/env python3
"""The reply's stream read at the audio's pace (a 960-sample chunk every 20 ms for the 12.64 s of a frame) while the receiver runs a slot at its clock: does the refill keep up?

    tx_stream_test.py <mfsk-serve> <slot.wav> single|split|alone [--nice N]

`single`: one `mfsk-serve` process takes the slot steps and the transmit reads (its lanes run at once; before they did, a `tx_read` waited behind a `slot_sic`: 549 ms late on a Pi Zero 2 W). `split`: two processes, the receiver's and the
transmitter's, which the operating system schedules (pin both to one core with `taskset -c 0` to see the contention; `--nice N` runs the receiver's at a lower priority). `alone`: the transmit
stream with no receiver. The receiver's slot starts 8 s before the transmit, so its emit (14.1 s) and SIC (14.2 s) fall at 6.1 s and 6.2 s of the 12.64 s of the frame.

stdout: for the `tx_read`s, how late each answer was against the chunk's tick (the audio device's buffer must cover the worst: a 100 ms buffer is an underrun at +100 ms), by the percentile.
"""
import base64
import json
import os
import subprocess
import sys
import tempfile
import threading
import time

CHUNK_RX = 800
TICK = 0.02


class Serve:
    """A client that lets requests overlap: answers are matched to requests by `id`, so a slow request does not hold the caller of a fast one (the server runs its lanes at once)."""

    def __init__(self, exe, nice=0):
        cmd = [exe]
        if nice:
            cmd = ["nice", "-n", str(nice)] + cmd
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.n = 0
        self.wlock = threading.Lock()
        self.waiting = {}
        self.partial = {}
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        import queue  # noqa: F401
        for line in self.p.stdout:
            obj = json.loads(line)
            i = obj.get("id")
            self.partial.setdefault(i, []).append(obj)
            if obj["type"] in ("done", "error", "tx", "audio", "resampled"):
                self.waiting.pop(i).put(self.partial.pop(i))

    def call(self, **req):
        import queue
        q = queue.Queue()
        with self.wlock:
            self.n += 1
            req["id"] = self.n
            self.waiting[self.n] = q
            self.p.stdin.write(json.dumps(req) + "\n")
            self.p.stdin.flush()
        return q.get()

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=10)


def rx_slot(srv, raw, peak, t0, log):
    data = open(raw, "rb").read()
    chunks = [data[i * CHUNK_RX * 2:(i + 1) * CHUNK_RX * 2] for i in range(150)]
    srv.call(op="slot_open", peak=peak)
    emitted = sicced = False
    for i, c in enumerate(chunks):
        due = t0 + (i + 1) * 0.1
        wait = due - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        srv.call(op="slot_feed", samples=base64.b64encode(c).decode())
        t = (i + 1) * 0.1
        if not emitted and t >= 14.1:
            emitted = True
            s = time.monotonic()
            srv.call(op="slot_emit")
            log.append(("emit", s - t0, time.monotonic() - s))
        if emitted and not sicced and t >= 14.2:
            sicced = True
            s = time.monotonic()
            srv.call(op="slot_sic", staged=True)
            log.append(("sic", s - t0, time.monotonic() - s))
    s = time.monotonic()
    srv.call(op="slot_finish")
    log.append(("finish", s - t0, time.monotonic() - s))


def main():
    a = sys.argv[1:]
    if len(a) < 3:
        sys.exit(__doc__)
    exe, wav, mode = a[0], a[1], a[2]
    nice = int(a[a.index("--nice") + 1]) if "--nice" in a else 0
    # `split` with `--nice N`: the receiver's process runs at a lower priority than the transmitter's
    rx = Serve(exe, nice if mode == "split" else 0)
    tx = rx if mode == "single" else Serve(exe)
    raw = os.path.join(tempfile.gettempdir(), "slot8k_tx.raw")
    r = rx.call(op="resample", wav=wav, out=raw)[-1]
    peak = r["peak"]
    now = time.monotonic()
    log = []
    th = None
    if mode != "alone":
        # the receiver's slot began 8 s ago on its clock: its emit and SIC land inside the frame
        rx_t0 = now + 0.5 - 8.0
        th = threading.Thread(target=rx_slot, args=(rx, raw, peak, rx_t0, log), daemon=True)
        th.start()
    tx.call(op="tx_open", text="JA1ABC JL1NIE R-10")
    start = time.monotonic() + 0.2
    late = []
    i = 0
    while True:
        tick = start + i * TICK
        wait = tick - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        sent = time.monotonic()
        ans = tx.call(op="tx_read", n=960)[-1]
        got = time.monotonic()
        late.append(((got - tick) * 1e3, (got - sent) * 1e3, sent - tick))
        i += 1
        if ans["remaining"] == 0:
            break
    if th:
        th.join(timeout=30)
    ls = sorted(x[0] for x in late)

    def pct(p):
        return ls[min(len(ls) - 1, int(round(p * (len(ls) - 1))))]

    print(f"mode {mode}: {len(late)} tx_reads of 960 samples (20 ms each)")
    print(f"  answer against the chunk's tick (ms): median {pct(.5):.1f}  p90 {pct(.9):.1f}  p99 {pct(.99):.1f}  max {ls[-1]:.1f}")
    for lim in (20, 50, 100, 200):
        print(f"  later than {lim:3d} ms: {sum(1 for x in ls if x > lim)}")
    for name, s, d in log:
        print(f"  receiver {name:6s} at {s:6.2f} s of its slot, {d*1e3:6.0f} ms")
    worst = max(late, key=lambda x: x[0])
    print(f"  the worst answer: {worst[0]:.1f} ms after its tick ({worst[1]:.1f} ms the request itself; it was sent {worst[2]*1e3:.1f} ms after the tick)")
    rx.close()
    if tx is not rx:
        tx.close()


if __name__ == "__main__":
    main()

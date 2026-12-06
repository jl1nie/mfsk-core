#!/usr/bin/env python3
"""A SpyServer that replays a recording to this board: the same IQ on every run, so builds are compared on identical input and a run takes the recording's
length, not 20 minutes of air.

    spy_replay.py BASE [port]        (BASE.iq + BASE.iqhdr from iq_to_pico.py; port 5555)

The board's handshake is answered as `sdr-io`'s client and the board expect it (DEVICE_INFO: an Airspy HF+ whose rate at decimation 6 is the recording's;
CLIENT_SYNC with the recording's centre; PONG), the settings it sends are taken and not checked, and once it enables streaming the messages go out at their
recorded arrival times moved by a whole number of 15 s slots, so every slot boundary falls where it fell on air (the board's clock is SNTP's UTC). One client a run;
the server exits when the recording ends.
"""
import socket, struct, sys, time

MSG_DEVICE_INFO, MSG_CLIENT_SYNC, MSG_PONG, MSG_INT16_IQ = 0, 1, 2, 101
CMD_HELLO, CMD_SET_SETTING, CMD_PING = 0, 2, 3
SET_STREAMING_ENABLED = 1
PROTOCOL_VERSION = (2 << 24) | 1700
SLOT_NS = 15_000_000_000


def records(base):
    with open(base + ".iq", "rb") as f:
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            seq, arr, n = struct.unpack("<IqI", h)
            yield seq, arr, f.read(n)


def msg(kind, seq, body):
    return struct.pack("<IIIII", PROTOCOL_VERSION, kind, 0, seq, len(body)) + body


def read_cmd(c):
    h = b""
    while len(h) < 8:
        b = c.recv(8 - len(h))
        if not b:
            raise EOFError
        h += b
    cmd, n = struct.unpack("<II", h)
    body = b""
    while len(body) < n:
        b = c.recv(n - len(body))
        if not b:
            raise EOFError
        body += b
    return cmd, body


def main():
    base = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 5555
    rate, centre, dial = (float(v) for v in open(base + ".iqhdr").read().split())
    recs = list(records(base))
    max_rate = int(round(rate * 64))
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", port))
    srv.listen(1)
    print(f"replay {base}: {len(recs)} messages, {(recs[-1][1] - recs[0][1]) / 1e9:.1f} s, {rate} S/s centre {centre:.0f} (dial {dial:.0f}); listening on {port}", flush=True)
    c, addr = srv.accept()
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print(f"client {addr}", flush=True)
    seq = 0
    # device type 2 (Airspy HF+), serial, max rate, bandwidth, max decimation stages, gain stages, max gain index, min / max frequency, resolution, min decimation
    dev = struct.pack("<11I", 2, 0, max_rate, int(rate * 0.8 * 64), 8, 0, 0, 9_000, 31_000_000, 16, 0)
    while True:
        cmd, body = read_cmd(c)
        if cmd == CMD_HELLO:
            c.sendall(msg(MSG_DEVICE_INFO, seq, dev))
            seq += 1
            # can control, gain, device centre, IQ centre, then the frequency limits
            c.sendall(msg(MSG_CLIENT_SYNC, seq, struct.pack("<9I", 1, 0, int(centre), int(centre), 0, 0, 9_000, 31_000_000, 0)))
            seq += 1
        elif cmd == CMD_PING:
            c.sendall(msg(MSG_PONG, seq, b""))
            seq += 1
        elif cmd == CMD_SET_SETTING:
            setting, value = struct.unpack("<II", body[:8])
            if setting == SET_STREAMING_ENABLED and value == 1:
                break
    # the recording's slot phase kept: its times moved by whole slots to start a second or more from now
    t0 = recs[0][1]
    now = time.time_ns()
    k = -(-(now + 1_000_000_000 - t0) // SLOT_NS)
    off = k * SLOT_NS
    print(f"streaming from {(t0 + off - now) / 1e9:.2f} s from now, the recording moved {k} slots", flush=True)
    late_max = 0
    for s, arr, body in recs:
        due = arr + off
        wait = due - time.time_ns()
        if wait > 0:
            time.sleep(wait / 1e9)
        else:
            late_max = max(late_max, -wait)
        try:
            c.sendall(msg(MSG_INT16_IQ, s, body))
        except OSError as e:
            print(f"client gone: {e}", flush=True)
            return
    print(f"done; latest send {late_max / 1e6:.1f} ms behind its time", flush=True)
    c.close()


if __name__ == "__main__":
    main()

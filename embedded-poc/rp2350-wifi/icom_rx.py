#!/usr/bin/env python3
"""A minimal client of the Icom network remote (LAN / WLAN): log in to the radio, ask for its RX audio as 16-bit mono PCM at 8 kHz, keep it as a WAV and
note every audio packet (sequence, size, arrival time) as CSV; then leave the way wfview does. RX only: no TX audio, no CI-V commands. For trying the protocol
on the host before the board (`rp2350-wifi`) speaks it.

    icom_rx.py SECONDS OUT_PREFIX         (the radio and the account from .icom.env: ICOM_ADDR, ICOM_USER, ICOM_PASS; never printed)

The protocol as wfview implements it (gitlab.com/eliggett/wfview, commit e2235b27, GPL-3.0; read, not copied): the packet layouts `include/packettypes.h`,
the shared mechanics (ids, sequence numbers, ping, idle) `src/radio/icomudpbase.cpp`, the login / token / stream request `src/radio/icomudphandler.cpp`, the audio
stream `src/radio/icomudpaudio.cpp`; the username / password encoding `passcode()`, `include/icomudpbase.h` 188-213.
"""
import os, random, select, socket, struct, sys, time, wave

HERE = os.path.dirname(os.path.abspath(__file__))
# `ICOM_PINGS=0`: no pings of our own (the radio stopped the audio after 90 s so, 2026-12-06)
PINGS = os.environ.get("ICOM_PINGS", "1") != "0"
SETS = []
TX = None
METERS = {}

# `passcode()`'s table (include/icomudpbase.h 190-199): 32 zeros, 95 entries, zeros
SEQ = [0] * 32 + [
    0x47, 0x5d, 0x4c, 0x42, 0x66, 0x20, 0x23, 0x46, 0x4e, 0x57, 0x45, 0x3d, 0x67, 0x76, 0x60, 0x41, 0x62, 0x39, 0x59, 0x2d, 0x68, 0x7e,
    0x7c, 0x65, 0x7d, 0x49, 0x29, 0x72, 0x73, 0x78, 0x21, 0x6e, 0x5a, 0x5e, 0x4a, 0x3e, 0x71, 0x2c, 0x2a, 0x54, 0x3c, 0x3a, 0x63, 0x4f,
    0x43, 0x75, 0x27, 0x79, 0x5b, 0x35, 0x70, 0x48, 0x6b, 0x56, 0x6f, 0x34, 0x32, 0x6c, 0x30, 0x61, 0x6d, 0x7b, 0x2f, 0x4b, 0x64, 0x38,
    0x2b, 0x2e, 0x50, 0x40, 0x3f, 0x55, 0x33, 0x37, 0x25, 0x77, 0x24, 0x26, 0x74, 0x6a, 0x28, 0x53, 0x4d, 0x69, 0x22, 0x5c, 0x44, 0x31,
    0x36, 0x58, 0x3b, 0x7a, 0x51, 0x5f, 0x52] + [0] * 33
assert len(SEQ) == 160


def passcode(s):
    out = bytearray()
    for i, ch in enumerate(s.encode("ascii")[:16]):
        p = ch + i
        if p > 126:
            p = 32 + p % 127
        out.append(SEQ[p])
    return bytes(out)


MODES = {0x00: "LSB", 0x01: "USB", 0x02: "AM", 0x03: "CW", 0x04: "RTTY", 0x05: "FM", 0x07: "CW-R", 0x08: "RTTY-R", 0x17: "DV"}


def bcd_freq(hz):
    """CI-V's frequency: 10 BCD digits, two a byte, the least significant byte first."""
    d = f"{hz:010d}"[::-1]
    return bytes((int(d[2 * i + 1]) << 4) | int(d[2 * i]) for i in range(5))


def freq_of(b):
    return sum(((x & 0xF) + 10 * (x >> 4)) * 100 ** i for i, x in enumerate(b[:5]))


def civ_frames(data):
    """The CI-V frames in a byte stream: FE FE to addr, from addr, command ..., FD."""
    out, i = [], 0
    while True:
        a = data.find(b"\xfe\xfe", i)
        if a < 0:
            return out
        e = data.find(b"\xfd", a)
        if e < 0:
            return out
        out.append(data[a + 2:e])
        i = e + 1


def env():
    v = {}
    for line in open(os.path.join(HERE, ".icom.env")):
        if "=" in line:
            k, x = line.strip().split("=", 1)
            v[k] = x
    return v["ICOM_ADDR"], v["ICOM_USER"], v["ICOM_PASS"]


def hdr(length, typ, seq, sent, rcvd):
    return struct.pack("<IHHII", length, typ, seq, sent, rcvd)


class Stream:
    """One UDP stream (control, CI-V or audio): its socket, its id (`myId`, icomudpbase.cpp 17-18), the radio's id, the tracked sequence (`sendSeq` from 1)."""

    def __init__(self, local_ip, radio, port):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("", 0))
        self.radio = (radio, port)
        o = [int(x) for x in local_ip.split(".")]
        self.my = (o[2] << 24) | (o[3] << 16) | self.s.getsockname()[1]
        self.remote = 0
        self.seq = 1
        self.here = self.ready = False
        self.ping_seq = 0
        self.t_ping = 0.0
        # the radio's tracked packets received (their sequence), and the ones missing with how many times they were asked for again (icomudpbase.cpp 231-349)
        self.rx_hi = None
        self.missing = {}
        self.t_retx = 0.0

    def track(self, data):
        """A tracked packet from the radio (type 0, not a ping, seq not 0): note a gap as missing (at most 50: more is a new window, as wfview)."""
        n, typ, seq = struct.unpack("<IHH", data[:8])
        if typ != 0 or n == 0x15 or seq == 0:
            return
        self.missing.pop(seq, None)
        if self.rx_hi is None or seq < self.rx_hi - 1000 or seq - self.rx_hi > 50:
            self.rx_hi = seq
            return
        for m in range(self.rx_hi + 1, seq):
            self.missing.setdefault(m & 0xFFFF, 0)
            print(f"  missing packet {m} on port {self.radio[1]}: asked for again")
        self.rx_hi = max(self.rx_hi, seq)

    def ask_again(self, now):
        """Every 100 ms the missing packets asked for again, each at most 4 times (icomudpbase.cpp 310-385): one in a control's seq, several as LE pairs."""
        if not self.missing or now - self.t_retx < 0.1:
            return
        self.t_retx = now
        seqs = []
        for m in list(self.missing):
            self.missing[m] += 1
            if self.missing[m] > 4:
                del self.missing[m]
            else:
                seqs.append(m)
        if len(seqs) == 1:
            self.send(hdr(0x10, 0x01, seqs[0], self.my, self.remote))
        elif seqs:
            body = b"".join(struct.pack("<HH", m, m) for m in seqs)
            self.send(hdr(0x10 + len(body), 0x01, 0, self.my, self.remote) + body)

    def ping(self):
        """Our own ping, every 500 ms on each stream (icomudpbase.cpp 416-432): seq `pingSendSeq`, which moves on when the radio answers it; time = ms since midnight."""
        t = time.localtime()
        ms = ((t.tm_hour * 60 + t.tm_min) * 60 + t.tm_sec) * 1000 + int(time.time() * 1000) % 1000
        self.send(hdr(0x15, 0x07, self.ping_seq, self.my, self.remote) + bytes([0]) + struct.pack("<I", ms))

    def send(self, b):
        self.s.sendto(b, self.radio)

    def control(self, typ, seq=0):
        self.send(hdr(0x10, typ, seq, self.my, self.remote))

    def tracked(self, body_after_header, length):
        """A tracked packet: the shared sequence number in its header (icomudpbase.cpp 435-467)."""
        b = hdr(length, 0, self.seq, self.my, self.remote) + body_after_header
        self.seq = (self.seq + 1) & 0xFFFF
        self.send(b)

    def common(self, data):
        """The radio's control packets every stream answers (icomudpbase.cpp 40-178): I-am-here, I-am-ready, its pings."""
        n, typ, seq, sent, rcvd = struct.unpack("<IHHII", data[:16])
        if n == 0x10 and typ == 0x04:
            self.remote = sent
            self.here = True
            self.control(0x06, 1)  # are-you-ready, seq 1 (icomudpbase.cpp 85)
            return True
        if n == 0x10 and typ == 0x06:
            self.ready = True
            return True
        if n == 0x15 and typ == 0x07:
            if data[0x10] == 0:  # the radio's ping: echoed with reply 1 (icomudpbase.cpp 96-110)
                self.send(hdr(0x15, 0x07, seq, self.my, self.remote) + bytes([1]) + data[0x11:0x15])
            elif data[0x10] == 1 and seq == self.ping_seq:  # the answer to ours (icomudpbase.cpp 172-177)
                self.ping_seq = (self.ping_seq + 1) & 0xFFFF
            return True
        return False


def main():
    secs, prefix = float(sys.argv[1]), sys.argv[2]
    # `--dial HZ` (command 0x05), `--mode NAME[,data]` (0x06 mode + FIL1, then 0x1A 06 data mode on / off + FIL1); each sent after the radio's values are read
    global SETS
    a = sys.argv[3:]
    if "--dial" in a:
        SETS.append(b"\x05" + bcd_freq(int(a[a.index("--dial") + 1])))
    global TX
    if "--tx" in a:
        # `--tx RAW --power N`: one transmission of RAW (16-bit LE PCM at 8 kHz, e.g. `pi3_sweep synth8k`), from the next slot boundary + 0.5 s, the RF power set
        # to N of 255 for it and put back after; PTT over CI-V (0x1C 00); the TX audio in the audio stream (icomudpaudio.cpp 129-150)
        # `--tx-rate HZ`: the TX audio's rate, and the RX audio's with it as wfview asks (its TX copies the RX setting; 8 kHz RX with 48 kHz TX gave no output on an
        # IC-705, 2026-12-06), 48 000 by default, wfview's: 20 ms blocks of 1 920 bytes sent as packets of at most 1 364, icomudpaudio.cpp 129-150;
        # 8 000 left 100 Hz-spaced copies at -10..-25 dB on the IC-705's output, 2026-12-06)
        rate = int(a[a.index("--tx-rate") + 1]) if "--tx-rate" in a else 48_000
        # `--tx-buffer-ms N`: the radio's TX buffer asked for in the stream request (`txbuffer`, wfview's latency, 150 ms by default) and how early the frame goes
        buf_ms = int(a[a.index("--tx-buffer-ms") + 1]) if "--tx-buffer-ms" in a else 150
        TX = {"raw": open(a[a.index("--tx") + 1], "rb").read(), "power": int(a[a.index("--power") + 1]) if "--power" in a else None, "rate": rate, "buf_ms": buf_ms}
        # the power is changed only when asked (`--power N`, put back after); otherwise the radio's own, read and shown
        if TX["power"] is not None:
            SETS.append(b"\x14\x0a" + bytes([int(f"{TX['power']:04d}"[:2], 16), int(f"{TX['power']:04d}"[2:], 16)]))
    if "--mode" in a:
        name, _, data = a[a.index("--mode") + 1].upper().partition(",")
        code = {v: k for k, v in MODES.items()}[name]
        SETS += [bytes([0x06, code, 0x01]), bytes([0x1A, 0x06, 1 if data == "DATA" else 0, 0x01 if data == "DATA" else 0x00])]
    radio, user, pw = env()
    t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t.connect((radio, 50001))
    local_ip = t.getsockname()[0]
    t.close()
    ctl = Stream(local_ip, radio, 50001)
    aud = Stream(local_ip, radio, 0)  # the radio's audio port from its status packet
    civ = Stream(local_ip, radio, 0)  # the CI-V stream: opened once the radio names its port (status), to read and set the frequency and mode
    civ_seq_b = 0  # `sendSeqB` (icomudpcivdata.cpp 70-105): the CI-V data and open packets' own sequence, big endian at 0x13
    civ_open = civ_data = False
    t_open = 0.0
    radio_civ = 0xA4
    civ_queue = []
    auth = 0x30  # `authSeq` (icomudpbase.h 103)
    tokreq = random.randrange(1, 0xFFFF)
    token = 0
    caps = None
    stream_asked = False
    audio_started = False
    pcm = bytearray()
    log = []
    t0 = time.time()
    last_ayt = last_idle = last_ping_audio = 0.0
    tok_renew = None
    state = "are-you-there"

    def token_pkt(kind):
        nonlocal auth
        # token packet 0x40 (packettypes.h 164-195; icomudphandler.cpp 705-731): payload size BE, request 0x01, kind, innerseq BE, tokrequest, token, resetcap BE 0x0798
        b = struct.pack(">I", 0x30) + bytes([0x01, kind]) + struct.pack(">H", auth) + b"\0\0" + struct.pack("<HI", tokreq, token)
        b += b"\0" * 4 + struct.pack(">H", 0x0798) + b"\0" * 10 + b"\0" * 16
        auth = (auth + 1) & 0xFFFF
        assert len(b) == 0x30
        ctl.tracked(b, 0x40)

    def conninfo():
        nonlocal auth
        name, guid, mac, commoncap = caps
        b = struct.pack(">I", 0x80) + bytes([0x01, 0x03]) + struct.pack(">H", auth) + b"\0\0" + struct.pack("<HI", tokreq, token)
        if commoncap == 0x8010:
            g = b"\0" * 7 + struct.pack("<H", 0x8010) + b"\0" + mac
        else:
            g = guid
        b += g.ljust(16, b"\0") + b"\0" * 16
        b += name[:32].ljust(32, b"\0")
        b += passcode(user).ljust(16, b"\0")
        # rxenable, txenable, rxcodec 0x04 (PCM 1ch 16-bit), txcodec 0; rx / tx rate 8000 (BE); the client's CI-V and audio ports (BE); TX buffer 150 ms; convert 1
        b += bytes([1, 1 if TX else 0, 0x04, 0x04 if TX else 0x00]) + struct.pack(">IIIII", TX["rate"] if TX else 8000, TX["rate"] if TX else 8000, civ.s.getsockname()[1], aud.s.getsockname()[1], TX["buf_ms"] if TX else 150) + bytes([1]) + b"\0" * 7
        assert len(b) == 0x80, len(b)
        auth = (auth + 1) & 0xFFFF
        ctl.tracked(b, 0x90)

    print(f"client {local_ip}, radio {radio}")
    try:
        # up to 30 s to log in and get the audio going, then SECONDS of audio
        while (time.time() - audio_started < secs) if audio_started else (time.time() - t0 < 30):
            now = time.time()
            if not ctl.here and now - last_ayt > 0.5:
                ctl.control(0x03)
                last_ayt = now
            if aud.radio[1] and not aud.here and now - last_ayt > 0.5:
                aud.control(0x03)
                last_ayt = now
            if ctl.here and now - last_idle > 0.1:
                ctl.tracked(b"", 0x10)  # idle (type 0, tracked), every 100 ms (packettypes.h 9)
                last_idle = now
            # our own pings, every 500 ms on the control and the audio stream (wfview: PING_PERIOD, both; packettypes.h 8)
            if PINGS:
                for st in (ctl, aud):
                    if st.here and now - st.t_ping > 0.5:
                        st.ping()
                        st.t_ping = now
            if tok_renew and now - tok_renew > 60:
                token_pkt(0x05)
                tok_renew = now
            if civ.radio[1] and not civ.here and now - last_ayt > 0.5:
                civ.control(0x03)
            if civ.ready and not civ_data and now - t_open > 0.1:
                # open (magic 0x04): 0x16 bytes, C0 01 at 0x10, sendSeqB BE at 0x13; again every 100 ms until CI-V data comes (icomudpcivdata.cpp 85-105, 131-140)
                civ.tracked(bytes([0xC0, 0x01, 0]) + struct.pack(">H", civ_seq_b) + bytes([0x04]), 0x16)
                civ_seq_b = (civ_seq_b + 1) & 0xFFFF
                t_open = now
                if not civ_open:
                    civ_open = True
                    # the radio's frequency and mode read first; a setting asked for on the command line after them
                    civ_queue += [b"\x03", b"\x04", b"\x1a\x06", b"\x14\x0a"] + SETS
            if civ.ready and civ_queue and (civ_data or now - t_open < 0.05):
                cmd = civ_queue.pop(0)
                frame = bytes([0xFE, 0xFE, radio_civ, 0xE0]) + cmd + bytes([0xFD])
                civ.tracked(bytes([0xC1]) + struct.pack("<H", len(frame)) + struct.pack(">H", civ_seq_b) + frame, 0x15 + len(frame))
                civ_seq_b = (civ_seq_b + 1) & 0xFFFF
            if PINGS and civ.here and now - civ.t_ping > 0.5:
                civ.ping()
                civ.t_ping = now
            if civ.ready and now - getattr(civ, "t_idle", 0) > 0.1:
                civ.tracked(b"", 0x10)
                civ.t_idle = now
            if TX is not None and audio_started and civ_data and not civ_queue and aud.here:
                if "t_b" not in TX:
                    TX["t_b"] = (int(time.time() + 1.5) // 15 + 1) * 15
                    TX["i"] = 0
                    TX["aseq"] = 0
                    print(f"transmitting at {time.strftime('%H:%M:%S', time.gmtime(TX['t_b']))} UTC + 0.5 s, power {TX['power'] if TX['power'] is not None else 'as set on the radio'}")
                tb = TX["t_b"]
                if not TX.get("keyed") and now >= tb - 0.2:
                    civ_queue.append(b"\x1c\x00\x01")
                    TX["keyed"] = True
                    print("PTT on")
                # the ALC (0x15 13) and power (0x15 11) meters every 0.3 s while keyed (CI-V; 0-255 each), to see the drive
                if TX.get("keyed") and not TX.get("unkeyed") and now - TX.get("t_meter", 0) > 0.3:
                    civ_queue += [b"\x15\x13", b"\x15\x11"]
                    TX["t_meter"] = now
                raw = TX["raw"]
                block = TX["rate"] * 2 // 50  # 20 ms of 16-bit samples
                # the TX audio is a stream, as wfview's (its audio input runs all the time: silence between transmissions, icomudpaudio.cpp 120-150), so the radio's
                # buffer holds its latency (150 ms) when the frame comes; the frame's samples replace the silence from 0.5 s - 150 ms after the boundary (the radio
                # plays them 150 ms later). Sent only when keyed, the stream left the buffer near empty and the output had 100 Hz-spaced copies (2026-12-06)
                if "t_stream" not in TX:
                    TX["t_stream"] = now
                    TX["si"] = 0
                # `--tx-burst`: the earlier way (nothing until the frame, which starts at 0.5 s), for the comparison
                burst = "--tx-burst" in sys.argv
                lead = 0.0 if burst else TX["buf_ms"] / 1000.0
                while now >= TX["t_stream"] + TX["si"] * 0.02:
                    t_blk = TX["t_stream"] + TX["si"] * 0.02
                    k = round((t_blk - (tb + 0.5 - lead)) / 0.02)
                    if burst and (k < 0 or not TX.get("keyed") or TX.get("sent")):
                        if k * block >= len(raw) and not TX.get("sent") and TX.get("keyed"):
                            TX["sent"] = time.time()
                        TX["si"] += 1
                        continue
                    blk = raw[k * block:(k + 1) * block] if k >= 0 and TX.get("keyed") else b""
                    blk = blk.ljust(block, b"\0")
                    if k >= 0 and k * block >= len(raw) and not TX.get("sent"):
                        TX["sent"] = time.time()
                    for o in range(0, len(blk), 1364):
                        chunk = blk[o:o + 1364]
                        ident = 0x9781 if len(chunk) == 0xA0 else 0x0080
                        aud.tracked(struct.pack("<H", ident) + struct.pack(">H", TX["aseq"]) + b"\0\0" + struct.pack(">H", len(chunk)) + chunk, 0x18 + len(chunk))
                        TX["aseq"] = (TX["aseq"] + 1) & 0xFFFF
                    TX["si"] += 1
                if TX.get("sent") and not TX.get("unkeyed") and time.time() > TX["sent"] + 0.3:
                    civ_queue.append(b"\x1c\x00\x00")
                    if "old_power" in TX and TX["power"] is not None:
                        civ_queue.append(b"\x14\x0a" + TX["old_power"])
                    TX["unkeyed"] = time.time()
                    print("PTT off" + ("; the power put back" if TX["power"] is not None else ""))
                if TX.get("unkeyed") and time.time() > TX["unkeyed"] + 2:
                    break
            ctl.ask_again(now)
            r, _, _ = select.select([ctl.s, aud.s, civ.s], [], [], 0.005 if TX and TX.get("keyed") else 0.05)
            for so in r:
                data, src = so.recvfrom(4096)
                at = time.time()
                st = ctl if so is ctl.s else aud if so is aud.s else civ
                if st is civ and len(data) == 0x10 and struct.unpack("<H", data[4:6])[0] == 0x06:
                    civ.remote = struct.unpack("<I", data[8:12])[0]  # the CI-V stream's id from its I-am-ready (icomudpcivdata.cpp 131-134)
                if st is civ and len(data) > 0x15 and struct.unpack("<H", data[4:6])[0] != 0x01:
                    dl = struct.unpack("<H", data[0x11:0x13])[0]
                    if dl + 0x15 == len(data):
                        civ_data = True
                        for f in civ_frames(data[0x15:]):
                            if len(f) < 3 or f[0] != 0xE0:
                                continue
                            c = f[2]
                            if c in (0x03, 0x00) and len(f) >= 8:
                                print(f"CI-V: frequency {freq_of(f[3:8])} Hz")
                            elif c in (0x04, 0x01) and len(f) >= 4:
                                print(f"CI-V: mode {MODES.get(f[3], hex(f[3]))}, filter {f[4] if len(f) > 4 else '-'}")
                            elif c == 0x1A and len(f) >= 5 and f[3] == 0x06:
                                print(f"CI-V: data mode {f[4]}, filter {f[5] if len(f) > 5 else '-'}")
                            elif c == 0x14 and len(f) >= 6 and f[3] == 0x0A:
                                pw = int(f"{f[4]:02x}{f[5]:02x}")
                                print(f"CI-V: RF power {pw} of 255")
                                if TX is not None and "old_power" not in TX:
                                    TX["old_power"] = f[4:6]
                            elif c == 0x15 and len(f) >= 6 and f[3] in (0x11, 0x13):
                                v = int(f"{f[4]:02x}{f[5]:02x}")
                                name = "ALC" if f[3] == 0x13 else "Po"
                                print(f"{time.time() - t0:6.2f} s meter {name} {v:3d}")
                                METERS.setdefault(name, []).append(v)
                            elif c == 0xFB:
                                print("CI-V: OK (FB)")
                            elif c == 0xFA:
                                print("CI-V: refused (FA)")
                            else:
                                print("CI-V:", f.hex(" "))
                    continue
                # the control stream only: on the CI-V stream the radio's sequence starts past what reaches this client (2-9 "missing" at every start, 2026-12-06)
                if len(data) >= 16 and st is ctl:
                    st.track(data)
                if len(data) < 16 or st.common(data):
                    if st is ctl and ctl.ready and state == "are-you-there":
                        # login 0x80 (packettypes.h 262-284; icomudphandler.cpp 680-704)
                        b = struct.pack(">I", 0x70) + bytes([0x01, 0x00]) + struct.pack(">H", auth) + b"\0\0" + struct.pack("<HI", tokreq, 0)
                        b += b"\0" * 32 + passcode(user).ljust(16, b"\0") + passcode(pw).ljust(16, b"\0") + b"mfsk-core".ljust(16, b"\0") + b"\0" * 16
                        auth = (auth + 1) & 0xFFFF
                        ctl.tracked(b, 0x80)
                        state = "login"
                        print("logging in")
                    continue
                n, typ, seq = struct.unpack("<IHH", data[:8])
                if st is ctl and os.environ.get("ICOM_TRACE") == "1":
                    print(f"  ctl in: len {n:#x} type {typ:#x} seq {seq}")
                if st is ctl:
                    if n == 0x60:  # login response
                        err = struct.unpack("<I", data[0x30:0x34])[0]
                        if err == 0xFEFFFFFF:
                            print("login refused: the user name or password")
                            return
                        if struct.unpack("<H", data[0x1A:0x1C])[0] == tokreq:
                            token = struct.unpack("<I", data[0x1C:0x20])[0]
                            token_pkt(0x02)
                            tok_renew = time.time()
                            print(f"logged in (connection {data[0x40:0x50].rstrip(bytes(1)).decode(errors='replace')})")
                    elif n >= 0x42 + 0x66 and (n - 0x42) % 0x66 == 0 and caps is None:
                        r0 = data[0x42:0x42 + 0x66]
                        name = r0[0x10:0x30].rstrip(b"\0")
                        commoncap = struct.unpack("<H", r0[0x07:0x09])[0]
                        caps = (name, r0[0x00:0x10], r0[0x0A:0x10], commoncap)
                        rxs, txs = struct.unpack("<HH", r0[0x53:0x57])
                        print(f"radio {name.decode(errors='replace')}, CI-V {r0[0x52]:#04x}, commoncap {commoncap:#06x}, rx rates {rxs:#06x}, tx rates {txs:#06x}, "
                              f"audio {r0[0x30:0x50].rstrip(bytes(1)).decode(errors='replace')}")
                        if not stream_asked:
                            conninfo()
                            stream_asked = True
                    elif n == 0x90:
                        busy = struct.unpack("<I", data[0x60:0x64])[0]
                        print(f"conninfo from the radio: busy {busy}")
                    elif n == 0x50:
                        err = struct.unpack("<I", data[0x30:0x34])[0]
                        disc = data[0x40]
                        civp, audp = struct.unpack(">H", data[0x42:0x44])[0], struct.unpack(">H", data[0x46:0x48])[0]
                        print(f"status: error {err:#x}, disc {disc}, radio CI-V port {civp}, audio port {audp}")
                        if err == 0xFFFFFFFF:
                            print("the stream was refused")
                            return
                        if audp and not aud.radio[1]:
                            aud.radio = (radio, audp)
                        if civp and not civ.radio[1]:
                            civ.radio = (radio, civp)
                    elif n == 0x40:
                        resp = struct.unpack("<I", data[0x30:0x34])[0]
                        print(f"{time.time() - t0:6.1f} s token packet: requestreply {data[0x14]:#x} requesttype {data[0x15]:#x} response {resp:#x}")
                        if data[0x15] == 0x05 and data[0x14] == 0x02 and resp == 0xFFFFFFFF:
                            print("token renewal refused")
                    elif typ == 0x01:
                        print(f"{time.time() - t0:6.1f} s retransmit request from the radio: len {n:#x} seq {seq}")
                else:
                    if n >= 0x20 and typ != 0x01:
                        if not audio_started:
                            audio_started = time.time()
                            print("audio arriving")
                        ident, sseq, _, dlen = struct.unpack("<H", data[0x10:0x12])[0], struct.unpack(">H", data[0x12:0x14])[0], 0, struct.unpack(">H", data[0x16:0x18])[0]
                        pcm += data[0x18:]
                        log.append((at - t0, seq, sseq, ident, dlen, n - 0x18))
    finally:
        # leaving (icomudphandler.cpp 88-126): the audio stream's disconnect, the token removed, the control's disconnect
        if TX is not None and TX.get("keyed") and not TX.get("unkeyed") and civ.here:
            frame = bytes([0xFE, 0xFE, radio_civ, 0xE0, 0x1C, 0x00, 0x00, 0xFD])
            for _ in range(3):
                civ.tracked(bytes([0xC1]) + struct.pack("<H", len(frame)) + struct.pack(">H", civ_seq_b) + frame, 0x15 + len(frame))
                civ_seq_b = (civ_seq_b + 1) & 0xFFFF
                time.sleep(0.05)
            print("PTT off (on the way out)")
        if civ.here:
            civ.tracked(bytes([0xC0, 0x01, 0]) + struct.pack(">H", civ_seq_b) + bytes([0x00]), 0x16)  # close (magic 0x00)
            civ.control(0x05)
        if aud.here:
            aud.control(0x05)
        if token:
            token_pkt(0x01)
        if ctl.here:
            ctl.control(0x05)
        print("disconnected")
    with wave.open(prefix + ".wav", "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(8000)
        w.writeframes(bytes(pcm))
    with open(prefix + ".csv", "w") as f:
        f.write("t_s,outer_seq,audio_seq,ident,datalen,payload\n")
        for row in log:
            f.write("%.4f,%d,%d,%#06x,%d,%d\n" % row)
    if log:
        gaps = [b[0] - a[0] for a, b in zip(log, log[1:])]
        sizes = sorted(set(r[5] for r in log))
        span = log[-1][0] - log[0][0]
        print(f"{len(log)} audio packets in {span:.1f} s, payload sizes {sizes}, {len(pcm) // 2} samples ({len(pcm) / 2 / 8000:.1f} s of audio; "
              f"{len(pcm) / 2 / max(span, 1e-9):.0f} samples/s), packet interval median {sorted(gaps)[len(gaps) // 2] * 1000:.1f} ms, max {max(gaps) * 1000:.1f} ms")
    for k, v in METERS.items():
        print(f"meter {k}: {len(v)} readings, min {min(v)} median {sorted(v)[len(v) // 2]} max {max(v)} (0-255)")
    print(f"wrote {prefix}.wav and {prefix}.csv")


if __name__ == "__main__":
    main()

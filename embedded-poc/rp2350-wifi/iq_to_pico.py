#!/usr/bin/env python3
"""A `live_cells --record-iq` recording (SpyServer float IQ, `FILE.iq` + `FILE.iqhdr`: rate, centre, dial) turned into the stream this board asks a SpyServer for:
int16 IQ at a rate 8 times lower, centred 5 kHz below the dial (`main.rs`: `centre = dial - 5_000`), each message with the arrival time of the recorded message it
came from. 184 375 S/s / 8 = 23 046.875 S/s, the board's own rate (an Airspy HF+ at decimation 6). `spy_replay.py` serves the result.

    iq_to_pico.py IN_BASE OUT_BASE

The shift is a complex mixer; the decimation a Kaiser low-pass (pass 9 kHz, stop 14 kHz, 80 dB) evaluated at every 8th sample, its delay taken out (the IQ's time is
kept). Written: `OUT_BASE.iq` (the same record layout: seq u32, arrival_ns i64, len u32, body) and `OUT_BASE.iqhdr` (`rate centre dial`).
"""
import struct, sys

import numpy as np

DEC = 8


def records(base):
    with open(base + ".iq", "rb") as f:
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            seq, arr, n = struct.unpack("<IqI", h)
            yield seq, arr, f.read(n)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    rate, centre, dial = (float(v) for v in open(src + ".iqhdr").read().split())
    recs = list(records(src))
    lens = [len(b) // 8 for _, _, b in recs]
    x = np.frombuffer(b"".join(b for _, _, b in recs), dtype="<c8").astype(np.complex64)
    new_centre = dial - 5_000.0
    # a signal at absolute f sits at f - centre; wanted at f - new_centre: times e^{+j 2 pi (centre - new_centre) t}
    shift = centre - new_centre
    n = np.arange(len(x), dtype=np.float64)
    x = x * np.exp(2j * np.pi * ((shift / rate * n) % 1.0)).astype(np.complex64)
    del n
    # Kaiser low-pass at the input rate
    pas, stop, atten = 9_000.0, 14_000.0, 80.0
    beta = 0.1102 * (atten - 8.7)
    taps = int(np.ceil((atten - 7.95) / (2.285 * 2 * np.pi * (stop - pas) / rate))) | 1
    k = np.arange(taps) - (taps - 1) / 2
    fc = (pas + stop) / 2 / rate
    h = (2 * fc * np.sinc(2 * fc * k) * np.kaiser(taps, beta)).astype(np.float32)
    half = (taps - 1) // 2
    # output m is input sample DEC*m, the filter centred on it
    xp = np.concatenate([np.zeros(half, np.complex64), x, np.zeros(half, np.complex64)])
    m_total = len(x) // DEC
    y = np.empty(m_total, np.complex64)
    win = np.lib.stride_tricks.sliding_window_view(xp, taps)
    step = 1 << 18
    hr = h[::-1]
    for a in range(0, m_total, step):
        b = min(m_total, a + step)
        y[a:b] = win[DEC * a : DEC * b : DEC] @ hr
    peak = float(np.max(np.abs(np.concatenate([y.real, y.imag]))))
    scale = 16_000.0 / max(peak, 1e-12)
    q = np.empty(2 * len(y), np.int16)
    q[0::2] = np.clip(np.round(y.real * scale), -32768, 32767)
    q[1::2] = np.clip(np.round(y.imag * scale), -32768, 32767)
    # each output sample to the message its input sample came in
    with open(dst + ".iq", "wb") as f:
        s0, m0 = 0, 0
        for (seq, arr, _), ln in zip(recs, lens):
            s1 = s0 + ln
            m1 = min(m_total, -(-s1 // DEC))
            body = q[2 * m0 : 2 * m1].tobytes()
            f.write(struct.pack("<IqI", seq, arr, len(body)) + body)
            s0, m0 = s1, m1
    with open(dst + ".iqhdr", "w") as f:
        f.write(f"{rate / DEC} {new_centre:.0f} {dial:.0f}\n")
    print(f"{len(x)} samples at {rate:.0f} S/s -> {m_total} at {rate / DEC} S/s, centre {centre:.0f} -> {new_centre:.0f} (dial {dial:.0f}), {taps} taps, "
          f"peak {peak:.4g} -> 16000, {len(recs)} messages, {(recs[-1][1] - recs[0][1]) / 1e9:.1f} s")


if __name__ == "__main__":
    main()

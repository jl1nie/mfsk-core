#!/usr/bin/env python3
"""Slots of USB audio (12 kHz WAVs: FT4's 7.5 s or FT8's 15 s) turned into the IQ this board asks a SpyServer for, as `iq_to_pico.py` writes it, so that
`spy_replay.py` serves them over Wi-Fi on the UTC grid: the board's whole receive path (the SpyServer client, the front end, the clock) on a known input of
many stations, where the air has none (FT4 outside contests).

    synth_iq.py OUT_BASE SLOT_SECONDS DIAL_HZ slot.wav...

Each WAV is one slot, cut or padded to SLOT_SECONDS; they follow each other from a UTC that is a whole number of 15 s (so a replay moved by whole 15 s keeps
every slot on its boundary). Audio at `f` Hz is the RF `DIAL + f`, so in the IQ (centred 5 kHz below the dial, as `main.rs` asks) at `f + 5 000` Hz: the
analytic signal of the audio (its negative frequencies removed by an FFT), taken to 23 046.875 S/s by zero-padding the spectrum, mixed up by 5 kHz, as int16.
Written: `OUT_BASE.iq` (seq u32, arrival_ns i64, len u32, body of 225 complex int16: about the board's 900 B messages) and `OUT_BASE.iqhdr` (`rate centre dial`).
The arrival of a message is when its last sample would have been at the radio, and the clock of the replay is that; no network delay is added.
"""
import struct, sys, wave

import numpy as np

RATE = 23_046.875
MSG = 225
# 2026-12-07 12:00:00 UTC
T0_S = 1_796_644_800


def wav_12k(path, n):
    w = wave.open(path)
    assert w.getframerate() == 12_000 and w.getnchannels() == 1 and w.getsampwidth() == 2, path
    x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(np.float64)
    out = np.zeros(n)
    out[: min(n, len(x))] = x[:n]
    return out


def main():
    out, slot_s, dial = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    files = sys.argv[4:]
    n12 = int(round(slot_s * 12_000))
    a = np.concatenate([wav_12k(f, n12) for f in files])
    # the analytic signal at 12 kHz, then the spectrum zero-padded to the IQ rate (the total must be a whole number of IQ samples)
    total_s = len(a) / 12_000
    m = int(round(total_s * RATE))
    A = np.fft.fft(a)
    A[len(a) // 2 + 1 :] = 0
    A[1 : len(a) // 2] *= 2
    Z = np.zeros(m, dtype=np.complex128)
    h = len(a) // 2
    Z[:h] = A[:h]
    z = np.fft.ifft(Z) * (m / len(a))
    t = np.arange(m) / RATE
    z *= np.exp(2j * np.pi * 5_000.0 * t)
    z /= np.abs(z).max()
    iq = np.empty(2 * m, dtype="<i2")
    iq[0::2] = np.round(z.real * 16_000)
    iq[1::2] = np.round(z.imag * 16_000)
    with open(out + ".iq", "wb") as f:
        seq = 0
        for k in range(0, m, MSG):
            body = iq[2 * k : 2 * min(m, k + MSG)].tobytes()
            arrival = T0_S * 1_000_000_000 + int(round(min(m, k + MSG) / RATE * 1e9))
            f.write(struct.pack("<IqI", seq, arrival, len(body)) + body)
            seq += 1
    open(out + ".iqhdr", "w").write(f"{RATE} {dial - 5_000.0} {dial}\n")
    print(f"{out}: {len(files)} slots of {slot_s} s, {m} IQ samples at {RATE} S/s, {seq} messages, from UTC {T0_S}")


if __name__ == "__main__":
    main()

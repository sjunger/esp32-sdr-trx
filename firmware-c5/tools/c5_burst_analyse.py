#!/usr/bin/env python3
"""Spectrum of a C5 burst saved by c5_check.py --save (interleaved int16 I/Q, 10-bit values).

    python firmware-c5/tools/c5_burst_analyse.py burst-0.cs16 --rate 4 [--expect-khz 100]

Prints the noise floor, the strongest lines (offset from the LO, level above the noise) and, with --expect-khz, the
line nearest to that offset and its image. Needs numpy.
"""
import argparse

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path")
    ap.add_argument("--rate", type=float, required=True, help="sample rate of the burst, MS/s")
    ap.add_argument("--expect-khz", type=float, help="expected tone offset from the LO, kHz")
    ap.add_argument("--lines", type=int, default=5, help="how many strongest lines to list")
    args = ap.parse_args()

    v = np.fromfile(args.path, dtype="<i2").astype(float)
    x = v[0::2] + 1j * v[1::2]
    n = len(x)
    x -= x.mean()
    win = np.hanning(n)
    spec = np.fft.fftshift(np.abs(np.fft.fft(x * win)) ** 2)
    freq = np.fft.fftshift(np.fft.fftfreq(n, 1.0 / (args.rate * 1e6)))
    db = 10 * np.log10(spec + 1e-12)
    floor = np.median(db)
    bin_hz = args.rate * 1e6 / n
    print(f"{n} samples at {args.rate} MS/s, bin {bin_hz:.0f} Hz, noise floor (median) {floor:.1f} dB")

    order = np.argsort(db)[::-1]
    shown = []
    for k in order:
        if all(abs(k - s) > 3 for s in shown):
            shown.append(k)
            print(f"  line {freq[k] / 1e3:+9.2f} kHz: {db[k] - floor:5.1f} dB above the floor")
        if len(shown) >= args.lines:
            break
    if args.expect_khz is not None:
        for sign, what in ((1, "tone"), (-1, "image")):
            k = int(np.argmin(np.abs(freq - sign * args.expect_khz * 1e3)))
            lo, hi = max(0, k - 5), min(n, k + 6)
            j = lo + int(np.argmax(db[lo:hi]))
            print(f"  {what} near {sign * args.expect_khz:+.1f} kHz: {freq[j] / 1e3:+.2f} kHz, {db[j] - floor:.1f} dB above the floor")


if __name__ == "__main__":
    main()

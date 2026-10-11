#!/usr/bin/env python3
"""
Simulate sampling a square wave and plot the FFT magnitude spectrum of one window.

  1. Picks a random continuous start time t0 within one period of the wave.
  2. Samples a 50%-duty (on/off) square wave at FS for N samples.
  3. Takes an FFT and plots the magnitude of every frequency bin as a bar chart.
"""

import argparse

import numpy as np
import matplotlib.pyplot as plt


def square_wave(t, freq):
    """50% duty square wave: 1.0 for the first half of each period, 0.0 for the second."""
    return ((t * freq) % 1.0 < 0.5).astype(float)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--freq", type=float, default=250.0, help="square wave frequency (Hz)")
    parser.add_argument("--fs", type=float, default=16000.0, help="sample rate (Hz)")
    parser.add_argument("--n", type=int, default=2048, help="samples in the window (FFT size)")
    parser.add_argument("--show", type=int, default=10, help="strongest bins to print")
    parser.add_argument("--seed", type=int, default=None, help="RNG seed")
    parser.add_argument("--out", default="spectrum.png", help="plot PNG path")
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    t0 = rng.uniform(0.0, 1.0 / args.freq)
    x = square_wave(t0 + np.arange(args.n) / args.fs, args.freq)

    mags = np.abs(np.fft.rfft(x))
    freqs = np.fft.rfftfreq(args.n, d=1.0 / args.fs)
    bin_hz = args.fs / args.n

    print(f"Square wave {args.freq:g} Hz, fs = {args.fs:g} Hz, N = {args.n}, "
          f"bin spacing = {bin_hz:.4f} Hz, t0 = {t0 * 1e6:.2f} us")
    print()
    print(f"{'freq (Hz)':>10}  {'magnitude':>10}")
    for k in np.argsort(mags)[::-1][:args.show]:
        print(f"{freqs[k]:>10.4f}  {mags[k]:>10.2f}")

    # One bar per bin. Bars are ~1 px wide at this size, so an edge line keeps any from being dropped.
    fig, ax = plt.subplots(figsize=(14, 5))
    ax.bar(freqs, mags, width=bin_hz, color="#4a78c2", edgecolor="#4a78c2", linewidth=0.5)
    ax.set_xlim(-bin_hz, freqs[-1] + bin_hz)
    ax.set_ylim(bottom=0)
    ax.set_title(f"FFT magnitude, {args.freq:g} Hz square wave, "
                 f"fs={args.fs:g} Hz, N={args.n}, t0={t0 * 1e6:.1f} us")
    ax.set_xlabel("Frequency (Hz)")
    ax.set_ylabel("Magnitude")
    fig.tight_layout()
    fig.savefig(args.out, dpi=120)
    print(f"\nPlot saved to {args.out}")

    if plt.get_backend().lower() != "agg":
        plt.show()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Read the capture buffers ArduinoTuner.ino prints over serial and plot each one live.

The sketch prints one sample per line, followed by a blank line, every REPORT_PERIOD ms.
Each complete buffer of FFT_N samples replaces the previous one on the waveform plot as
soon as it arrives. Non-numeric lines (startup messages, "Top frequency: ...") are ignored.

Left plot: the samples, with the sine wave rebuilt from the best frequency's Fourier
coefficient drawn over them (computed the same way as analyzeWindow() in the sketch).

Each buffer's magnitude is the magnitude of the best frequency's Fourier coefficient,
normalized to the amplitude of the rebuilt sine wave. The best frequency and magnitude of
every buffer are kept in a database (a list in memory) for the whole run.

Right plot: a vertical bar showing the average magnitude of the last AVERAGE_COUNT
buffers. The bar's y-axis grows to the largest average seen so far.

Second window: a bar graph built from the database. The frequencies are grouped into
BIN_WIDTH Hz bins from BIN_START to BIN_STOP (each bin holds [low, low + BIN_WIDTH)), and
each bar's height is the average magnitude of the buffers whose frequency fell in that
bin. Buffers outside that range stay in the database but are not shown. Empty bins have
height 0.
"""

import argparse
from collections import deque

import numpy as np
import matplotlib.pyplot as plt
import serial

# Constants hardcoded in ArduinoTuner.ino.
SAMPLE_RATE = 6400      # Hz
FFT_N = 256             # FFT size
MIN_FREQUENCY = 40.0    # Hz
MAX_FREQUENCY = 2000.0  # Hz

AVERAGE_COUNT = 10  # number of recent buffer magnitudes averaged for the bar

BIN_START = 100.0   # Hz, low edge of the first frequency bin
BIN_STOP = 500.0    # Hz, high edge of the last frequency bin
BIN_WIDTH = 25.0    # Hz


def analyze(samples):
    """Mirror analyzeWindow(): FFT, strongest bin in [minBin, maxBin].

    Returns (frequency in Hz, sine wave rebuilt from that bin's Fourier coefficient,
    magnitude of that coefficient).
    """
    x = np.asarray(samples, dtype=float)
    n = len(x)
    i = np.arange(n)
    spectrum = np.fft.fft(x)
    mag_sq = spectrum.real ** 2 + spectrum.imag ** 2

    min_bin = int(np.ceil(MIN_FREQUENCY * n / SAMPLE_RATE))
    max_bin = int(np.ceil(MAX_FREQUENCY * n / SAMPLE_RATE))
    min_bin = max(min_bin, 1)
    max_bin = min(max_bin, n // 2)

    # argmax returns the first maximum, matching the sketch's strict '>' search.
    peak_bin = min_bin + int(np.argmax(mag_sq[min_bin:max_bin + 1]))

    # Rebuild the wave from the peak coefficient. Dividing by n normalizes the FFT;
    # the factor 2 folds in the matching negative-frequency bin.
    # The buffer's mean is added back so the wave sits on top of the raw samples.
    coeff = spectrum[peak_bin]
    amplitude = 2.0 * np.abs(coeff) / n
    wave = x.mean() + amplitude * np.cos(2.0 * np.pi * peak_bin * i / n + np.angle(coeff))

    # The magnitude is the peak coefficient's magnitude, normalized like the amplitude.
    return peak_bin * SAMPLE_RATE / n, wave, amplitude


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/ttyACM0", help="serial port (e.g. COM3 on Windows)")
    parser.add_argument("--baud", type=int, default=9600, help="baud rate, matches Serial.begin()")
    parser.add_argument("--n", type=int, default=FFT_N, help="samples per buffer (FFT_N)")
    args = parser.parse_args()

    plt.ion()
    fig, (ax, mag_ax) = plt.subplots(1, 2, figsize=(14, 5),
                                     gridspec_kw={"width_ratios": [2, 1]})

    # Waveform plot.
    (line,) = ax.plot(np.arange(args.n), np.zeros(args.n), color="#4a78c2", label="Samples")
    (wave_line,) = ax.plot(np.arange(args.n), np.zeros(args.n), color="#d9822b",
                           linestyle="--", label="Peak-bin sine wave")
    ax.legend(loc="upper right")
    ax.set_xlim(0, args.n - 1)
    ax.set_title("Waiting for data...")
    ax.set_xlabel("Sample index")
    ax.set_ylabel("Value")

    # Magnitude bar.
    (mag_bar,) = mag_ax.bar([0], [0.0], width=0.6, color="#4a78c2")
    mag_ax.set_xlim(-1, 1)
    mag_ax.set_xticks([])
    mag_ax.set_ylim(0, 1)
    mag_ax.set_title(f"Magnitude\n(average of last {AVERAGE_COUNT} buffers)")
    mag_ax.set_ylabel("Average magnitude")

    freq_text = fig.text(0.5, 0.02, "Best frequency: --", ha="center", va="bottom", fontsize=12)
    fig.tight_layout(rect=(0, 0.07, 1, 1))  # leave room for the frequency text

    # Second window: average magnitude per frequency bin.
    bin_edges = np.arange(BIN_START, BIN_STOP + BIN_WIDTH / 2, BIN_WIDTH)
    num_bins = len(bin_edges) - 1
    bin_fig, bin_ax = plt.subplots(figsize=(10, 5))
    bin_bars = bin_ax.bar(bin_edges[:-1], np.zeros(num_bins), width=BIN_WIDTH,
                          align="edge", color="#4a78c2", edgecolor="white")
    bin_ax.set_xlim(BIN_START, BIN_STOP)
    bin_ax.set_xticks(bin_edges)
    bin_ax.tick_params(axis="x", labelrotation=45)
    bin_ax.set_ylim(0, 1)
    bin_ax.set_title(f"Average magnitude per {BIN_WIDTH:g} Hz frequency bin")
    bin_ax.set_xlabel("Best frequency (Hz)")
    bin_ax.set_ylabel("Average magnitude")
    bin_fig.tight_layout()

    database = []  # (best frequency, magnitude) of every buffer received
    recent = deque(maxlen=AVERAGE_COUNT)  # magnitudes of the most recent buffers
    peak = {"magnitude": 0.0}  # largest average seen so far, sets the bar's y-axis

    def show(number, samples, wave, freq, magnitude):
        line.set_ydata(samples)
        wave_line.set_ydata(wave)
        ax.relim()
        ax.autoscale_view(scalex=False)
        ax.set_title(f"Buffer #{number}")
        freq_text.set_text(f"Best frequency: {freq:.1f} Hz      Magnitude: {magnitude:.2f}")

        recent.append(magnitude)
        average = sum(recent) / len(recent)
        mag_bar.set_height(average)
        if average > peak["magnitude"]:
            peak["magnitude"] = average
            mag_ax.set_ylim(0, 1.1 * average)
        fig.canvas.draw_idle()

        # Rebuild the bin averages from the whole database.
        freqs = np.array([f for f, _ in database])
        mags = np.array([m for _, m in database])
        index = np.floor((freqs - BIN_START) / BIN_WIDTH).astype(int)
        inside = (index >= 0) & (index < num_bins)
        sums = np.bincount(index[inside], weights=mags[inside], minlength=num_bins)
        counts = np.bincount(index[inside], minlength=num_bins)
        heights = np.divide(sums, counts, out=np.zeros(num_bins), where=counts > 0)
        for bar, height in zip(bin_bars, heights):
            bar.set_height(height)
        if heights.max() > 0:
            bin_ax.set_ylim(0, 1.1 * heights.max())
        bin_fig.canvas.draw_idle()

    plt.show(block=False)

    buf = []
    count = 0
    with serial.Serial(args.port, args.baud, timeout=0.05) as ser:
        ser.reset_input_buffer()  # drop anything queued before we started
        while plt.fignum_exists(fig.number):
            raw = ser.readline()
            if raw:
                text = raw.decode(errors="ignore").strip()
                if text == "":
                    # Blank line ends a buffer. Partial buffers (we joined mid-stream) are dropped.
                    if len(buf) == args.n:
                        count += 1
                        freq, wave, magnitude = analyze(buf)
                        database.append((freq, magnitude))
                        show(count, buf, wave, freq, magnitude)
                    buf = []
                else:
                    try:
                        buf.append(float(text))
                    except ValueError:
                        buf = []  # status line, so a new buffer starts after it
                    continue  # keep draining the port before redrawing
            plt.pause(0.01)  # let the GUI redraw and handle events


if __name__ == "__main__":
    main()

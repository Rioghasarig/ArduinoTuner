#!/usr/bin/env python3
"""
Read the capture buffers ArduinoTuner.ino prints over serial and plot each one live.

The sketch prints one sample per line, followed by a blank line, every REPORT_PERIOD ms.
Each complete buffer of FFT_N samples replaces the previous one on the plot.
Non-numeric lines (startup messages, "Top frequency: ...") are ignored.
The best frequency of each buffer, computed the same way as analyzeWindow() in the
sketch, is shown at the bottom of the plot, and the sine wave rebuilt from that peak bin's
Fourier coefficient is drawn over the samples.
"""

import argparse

import numpy as np
import matplotlib.pyplot as plt
import serial

# Constants hardcoded in ArduinoTuner.ino.
SAMPLE_RATE = 6400      # Hz
FFT_N = 256             # FFT size
MIN_FREQUENCY = 40.0    # Hz
MAX_FREQUENCY = 2000.0  # Hz


def best_frequency(samples):
    """Mirror analyzeWindow(): Hann window, FFT, strongest bin in [minBin, maxBin].

    Returns (frequency in Hz, sine wave rebuilt from that bin's Fourier coefficient).
    """
    x = np.asarray(samples, dtype=float)
    n = len(x)
    i = np.arange(n)
    w = 0.5 * (1.0 - np.cos(2.0 * np.pi * i / (n - 1)))
    spectrum = np.fft.fft(x * w)
    mag_sq = spectrum.real ** 2 + spectrum.imag ** 2

    min_bin = int(np.ceil(MIN_FREQUENCY * n / SAMPLE_RATE))
    max_bin = int(np.ceil(MAX_FREQUENCY * n / SAMPLE_RATE))
    min_bin = max(min_bin, 1)
    max_bin = min(max_bin, n // 2)

    # argmax returns the first maximum, matching the sketch's strict '>' search.
    peak_bin = min_bin + int(np.argmax(mag_sq[min_bin:max_bin + 1]))

    # Rebuild the wave from the peak coefficient. Dividing by sum(w) undoes the Hann
    # window's gain; the factor 2 folds in the matching negative-frequency bin.
    # The buffer's mean is added back so the wave sits on top of the raw samples.
    coeff = spectrum[peak_bin]
    amplitude = 2.0 * np.abs(coeff) / w.sum()
    wave = x.mean() + amplitude * np.cos(2.0 * np.pi * peak_bin * i / n + np.angle(coeff))
    return peak_bin * SAMPLE_RATE / n, wave


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="/dev/ttyACM0", help="serial port (e.g. COM3 on Windows)")
    parser.add_argument("--baud", type=int, default=9600, help="baud rate, matches Serial.begin()")
    parser.add_argument("--n", type=int, default=FFT_N, help="samples per buffer (FFT_N)")
    args = parser.parse_args()

    plt.ion()
    fig, ax = plt.subplots(figsize=(12, 5))
    (line,) = ax.plot(np.arange(args.n), np.zeros(args.n), color="#4a78c2", label="Samples")
    (wave_line,) = ax.plot(np.arange(args.n), np.zeros(args.n), color="#d9822b",
                           linestyle="--", label="Peak-bin sine wave")
    ax.legend(loc="upper right")
    ax.set_xlim(0, args.n - 1)
    ax.set_title("Waiting for data...")
    ax.set_xlabel("Sample index")
    ax.set_ylabel("Value")
    freq_text = fig.text(0.5, 0.015, "Best frequency: --", ha="center", va="bottom", fontsize=12)
    fig.tight_layout(rect=(0, 0.06, 1, 1))  # leave room for the frequency text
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
                        freq, wave = best_frequency(buf)
                        line.set_ydata(buf)
                        wave_line.set_ydata(wave)
                        ax.relim()
                        ax.autoscale_view(scalex=False)
                        ax.set_title(f"Buffer #{count}")
                        freq_text.set_text(f"Best frequency: {freq:.1f} Hz")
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

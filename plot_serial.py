#!/usr/bin/env python3
"""
Read the capture buffers ArduinoTuner.ino prints over serial and plot each one live.

The sketch prints one sample per line, followed by a blank line, every REPORT_PERIOD ms.
Each complete buffer of FFT_N samples replaces the previous one on the plot.
Non-numeric lines (startup messages, "Top frequency: ...") are ignored.
The best frequency of each buffer, computed the same way as analyzeWindow() in the
sketch, is shown at the bottom of the plot, and the sine wave rebuilt from that peak bin's
Fourier coefficient is drawn over the samples.

The "Trigger" button arms the trigger. While armed, recording starts when a buffer's
best frequency rises above TRIGGER_FREQUENCY. The saved graphs are cleared and buffers
are then saved (the last HISTORY_SIZE are kept) for RECORD_MS, after which recording pauses and the trigger turns
off. The graphs are only redrawn while paused with the trigger off; at that point the
newest saved graph is drawn and "< Prev" / "Next >" step through the saved graphs.
"""

import argparse
import time
from collections import deque

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Button
import serial

# Constants hardcoded in ArduinoTuner.ino.
SAMPLE_RATE = 6400      # Hz
FFT_N = 256             # FFT size
MIN_FREQUENCY = 40.0    # Hz
MAX_FREQUENCY = 2000.0  # Hz

HISTORY_SIZE = 100      # number of past graphs kept for browsing
TRIGGER_FREQUENCY = 125.0  # Hz, an armed trigger starts recording above this
RECORD_MS = 2000           # how long a triggered recording lasts


def best_frequency(samples):
    """Mirror analyzeWindow(): FFT, strongest bin in [minBin, maxBin].

    Returns (frequency in Hz, sine wave rebuilt from that bin's Fourier coefficient).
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
    freq_text = fig.text(0.5, 0.10, "Best frequency: --", ha="center", va="bottom", fontsize=12)
    fig.tight_layout(rect=(0, 0.15, 1, 1))  # leave room for the frequency text and buttons

    # Buttons along the bottom edge (added after tight_layout so it leaves them alone).
    prev_button = Button(fig.add_axes((0.28, 0.02, 0.12, 0.06)), "< Prev")
    next_button = Button(fig.add_axes((0.44, 0.02, 0.12, 0.06)), "Next >")
    trigger_button = Button(fig.add_axes((0.60, 0.02, 0.12, 0.06)), "Trigger: OFF")

    # Each entry: (buffer number, samples, rebuilt wave, best frequency).
    history = deque(maxlen=HISTORY_SIZE)
    # view = index into history, -1 = nothing yet.
    # record_start = time.monotonic() when recording began, None while paused.
    state = {"view": -1, "trigger": False, "record_start": None}

    def idle():
        """Paused with the trigger off: the only time the graphs are redrawn."""
        return not state["trigger"] and state["record_start"] is None

    def set_trigger(on):
        state["trigger"] = on
        trigger_button.label.set_text("Trigger: ON" if on else "Trigger: OFF")
        fig.canvas.draw_idle()

    def stop_recording():
        state["record_start"] = None
        state["view"] = len(history) - 1
        set_trigger(False)
        show()

    def show():
        if not history:
            ax.set_title("Waiting for data...  [PAUSED]")
            fig.canvas.draw_idle()
            return
        number, samples, wave, freq = history[state["view"]]
        line.set_ydata(samples)
        wave_line.set_ydata(wave)
        ax.relim()
        ax.autoscale_view(scalex=False)
        title = f"Buffer #{number}   ({state['view'] + 1} of {len(history)} saved)"
        title += "  [PAUSED]"
        ax.set_title(title)
        freq_text.set_text(f"Best frequency: {freq:.1f} Hz")
        fig.canvas.draw_idle()

    def on_prev(_event):
        if idle() and state["view"] > 0:
            state["view"] -= 1
            show()

    def on_next(_event):
        if idle() and state["view"] < len(history) - 1:
            state["view"] += 1
            show()

    def on_trigger(_event):
        if not state["trigger"]:
            set_trigger(True)
        elif state["record_start"] is not None:
            stop_recording()  # turning the trigger off mid-recording ends it early
        else:
            set_trigger(False)

    prev_button.on_clicked(on_prev)
    next_button.on_clicked(on_next)
    trigger_button.on_clicked(on_trigger)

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
                        if (state["trigger"] and state["record_start"] is None
                                and freq > TRIGGER_FREQUENCY):
                            history.clear()  # each recording replaces the previous one
                            state["record_start"] = time.monotonic()
                        if state["record_start"] is not None:
                            history.append((count, buf, wave, freq))
                    buf = []
                else:
                    try:
                        buf.append(float(text))
                    except ValueError:
                        buf = []  # status line, so a new buffer starts after it
                    continue  # keep draining the port before redrawing
            if (state["record_start"] is not None
                    and time.monotonic() - state["record_start"] >= RECORD_MS / 1000.0):
                stop_recording()
            plt.pause(0.01)  # let the GUI redraw and handle events


if __name__ == "__main__":
    main()

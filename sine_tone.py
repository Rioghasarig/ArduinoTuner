"""Play a pure sine wave through the speakers, with a slider to set 0-500 Hz."""

import threading
import tkinter as tk

import numpy as np
import sounddevice as sd

SAMPLE_RATE = 48000
AMPLITUDE = 0.3

freq = 0.0
phase = 0.0
lock = threading.Lock()


def audio_callback(outdata, frames, time, status):
    global phase
    with lock:
        f = freq
    # Phase accumulator keeps the waveform continuous when the frequency changes
    step = 2 * np.pi * f / SAMPLE_RATE
    phases = phase + step * np.arange(frames)
    outdata[:, 0] = AMPLITUDE * np.sin(phases)
    phase = (phase + step * frames) % (2 * np.pi)


def on_slider(value):
    global freq
    with lock:
        freq = float(value)


def main():
    root = tk.Tk()
    root.title("Sine Tone")

    slider = tk.Scale(root, from_=0, to=1000, resolution=1, orient=tk.HORIZONTAL,
                      length=500, label="Frequency (Hz)", command=on_slider)
    slider.pack(padx=20, pady=20)

    stream = sd.OutputStream(samplerate=SAMPLE_RATE, channels=1, dtype="float32",
                             callback=audio_callback)
    stream.start()
    try:
        root.mainloop()
    finally:
        stream.stop()
        stream.close()


if __name__ == "__main__":
    main()

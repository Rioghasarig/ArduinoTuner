# Arduino Tuner

Reads audio from the GIGA Display Shield's on-board **PDM microphone**, runs an
FFT over a ~0.1 second window, and prints the **dominant frequency (Hz)** to the
Serial Monitor once per second.

## Hardware

- Arduino GIGA R1 WiFi
- GIGA Display Shield (provides the PDM microphone)

> The GIGA R1 + Display Shield has no line-in audio jack, so the on-board PDM
> microphone is the audio source. To use a line-level signal instead, wire it to
> an analog pin and replace the PDM capture in `onPDMdata()` with timed
> `analogRead()` sampling at `SAMPLE_RATE`; the FFT and reporting code is unchanged.

## How it works

1. The PDM ISR fills a `FFT_N`-sample capture buffer.
2. When a full window is captured, the main loop applies a **Hann window**,
   runs an in-place **radix-2 FFT**, and finds the strongest spectral bin above
   `MIN_FREQUENCY`.
3. **Parabolic interpolation** across the peak and its neighbors gives a
   sub-bin frequency estimate.
4. The loudest peak seen during each 1-second interval is printed.

## DSP configuration

| Parameter | Value | Notes |
|-----------|-------|-------|
| Sample rate | 16 kHz | PDM native; Nyquist = 8 kHz |
| FFT size (N) | 2048 | Must be a power of two |
| Window length | 2048 / 16000 = **0.128 s** | "about a tenth of a second" |
| Fundamental (bin spacing) | 16000 / 2048 = **7.8125 Hz** | = 1 / window |

### About the "1000 Hz fundamental"

An FFT's *fundamental frequency* is its bin spacing, which equals `1 / window`.
The two requested parameters are therefore in tension:

- A **0.1 s window** fixes the fundamental at ~10 Hz (here, 7.8125 Hz).
- A **1000 Hz fundamental** would require a **1 ms window** — far too short to
  resolve musical pitches (only ~16 samples at 16 kHz).

This sketch honors the **0.1 s window**, which is what a pitch tuner needs. To
change the fundamental, edit `FFT_N` and/or `SAMPLE_RATE` at the top of the
sketch (e.g. a larger `FFT_N` gives finer resolution and a longer window).

## Usage

1. Open `ArduinoTuner.ino` in the Arduino IDE.
2. Select the **Arduino GIGA R1 WiFi** board and upload.
3. Open the Serial Monitor at **9600 baud**.
4. Play or whistle a tone near the microphone; the top frequency prints each second:

```
Arduino Tuner ready.
Window: 0.128 s   Bin size: 7.813 Hz
Top frequency: 440.2 Hz
Top frequency: 441.0 Hz
Top frequency: -- (silence)
```

## Tuning knobs (top of the sketch)

- `SAMPLE_RATE` / `FFT_N` — window length and frequency resolution.
- `MIN_FREQUENCY` — ignore rumble / DC below this frequency.
- `SILENCE_LEVEL` — magnitude threshold below which input is reported as silence.
- `PDM.setGain(...)` — raise microphone gain if the input is too quiet.

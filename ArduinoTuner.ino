/*
  Arduino Tuner

  Periodically reads audio samples from the GIGA Display Shield's on-board PDM
  microphone, runs a Fast Fourier Transform over a ~0.1 s window, and prints the
  dominant (top) frequency in Hz once per second to the Serial Monitor.

  The GIGA R1 + Display Shield exposes its audio input through the on-board PDM
  microphone (there is no line-in jack). If you instead feed line-level audio
  into an analog pin, replace the PDM capture in onPDMdata() with timed
  analogRead() sampling at SAMPLE_RATE and keep the rest of the sketch as-is.

  DSP configuration
  -----------------
  - Sample rate   : 16 kHz  (PDM native; Nyquist = 8 kHz)
  - FFT size (N)  : 2048    (power of two required by the radix-2 FFT)
  - Window length : N / SAMPLE_RATE = 2048 / 16000 = 0.128 s  (~a tenth of a second)
  - Fundamental   : SAMPLE_RATE / N = 16000 / 2048 = 7.8125 Hz  (the FFT bin spacing)

  Note on the "1000 Hz fundamental": an FFT's fundamental frequency is the bin
  spacing, which equals 1 / window. A 0.1 s window therefore has a fundamental
  near ~10 Hz, not 1000 Hz (a 1000 Hz fundamental would require a 1 ms window,
  too short to resolve pitch). The window length is honored here; tune the
  fundamental by changing FFT_N or SAMPLE_RATE below.

  Circuit:
  - GIGA R1 WiFi
  - GIGA Display Shield

  This example code is in the public domain.
*/

#include <Arduino_AdvancedAnalog.h>

// ---- Configuration ---------------------------------------------------------

static const int   SAMPLE_RATE   = 6400;   // PDM sample rate (Hz)
static const int   FFT_N         = 256;    // FFT size, must be a power of two
static const float REPORT_PERIOD = 500.0f; // print interval (ms)

// Ignore everything below this frequency so DC bias / rumble doesn't win the
// peak search. Raise it if you only care about higher notes.
static const float MIN_FREQUENCY = 40.0f;   // Hz
static const float MAX_FREQUENCY = 2000.0f; 
// Peaks weaker than this (summed magnitude) are treated as silence.
static const float SILENCE_LEVEL = 0.0f;

// ---- Audio capture (filled from the PDM ISR) -------------------------------

// Capture buffer being filled by the PDM callback.
volatile short captureBuf[FFT_N];
volatile int   captureIndex = 0;            // write cursor within captureBuf
volatile bool  bufferReady  = false;        // set true once FFT_N samples are in

// ---- FFT working buffers ---------------------------------------------------

float fftReal[FFT_N];
float fftImag[FFT_N];

// ---- Per-second reporting state --------------------------------------------

float        bestFreq      = 0.0f;          // loudest peak seen this second
float        bestMagnitude = 0.0f;          // its magnitude
unsigned long lastReport   = 0;

AdvancedADC adc(A0);
void setup() {
  Serial.begin(9600);
  if(!adc.begin(AN_RESOLUTION_16, SAMPLE_RATE, FFT_N,10)) {
    Serial.println("Failed to start analog acquisition");
    while(1);
  }




  Serial.println("Arduino Tuner ready.");
  Serial.print("Window: ");
  Serial.print((float)FFT_N / SAMPLE_RATE, 3);
  Serial.print(" s   Bin size: ");
  Serial.print((float)SAMPLE_RATE / FFT_N, 3);
  Serial.println(" Hz");

  lastReport = millis();
}

void loop() {
  // When a full window has been captured, analyze it.
  if (adc.available()) {

    SampleBuffer buf = adc.read();
    for(int i = 0; i < FFT_N ; i++) {
      captureBuf[i] = (short) buf[i];
    }
    buf.release();
    analyzeWindow();
  }
  // Report the strongest frequency once per second.
  if (millis() - lastReport >= REPORT_PERIOD) {
    lastReport += REPORT_PERIOD;


    Serial.print("Top frequency: ");
    Serial.print(bestFreq, 1);

    Serial.println(" Hz");


    // for(int i = 0; i < FFT_N; i++) {
    //   Serial.println(captureBuf[i]); 
    // }
    // Serial.print("\n");
    // Reset for the next reporting interval.
    bestFreq      = 0.0f;
    bestMagnitude = 0.0f;
  }
}

// Copy the captured window, window it, transform it, and track the loudest peak.
void analyzeWindow() {
  // Copy the (windowed) samples into the FFT input buffers.
  for (int i = 0; i < FFT_N; i++) {
    // Hann window reduces spectral leakage so the peak is sharp and accurate.
    float w = 0.5f * (1.0f - cosf(2.0f * PI * i / (FFT_N - 1)));
    fftReal[i] = (float)captureBuf[i] * w;
    fftImag[i] = 0.0f;
  }

  fft(fftReal, fftImag, FFT_N);

  // Find the strongest bin above MIN_FREQUENCY, up to Nyquist (N/2).
  int   minBin = (int)ceilf(MIN_FREQUENCY * FFT_N / SAMPLE_RATE);
  int   maxBin = (int)ceilf(MAX_FREQUENCY * FFT_N / SAMPLE_RATE);

  if (minBin < 1) minBin = 1;
  if (maxBin > FFT_N / 2) maxBin = FFT_N/2; 
  int   peakBin = minBin;
  float peakMagSq = 0.0f;
  for (int k = minBin; k <= maxBin; k++) {
    float magSq = fftReal[k] * fftReal[k] + fftImag[k] * fftImag[k];
    if (magSq > peakMagSq) {
      peakMagSq = magSq;
      peakBin   = k;
    }
  }

  // Parabolic interpolation across the peak and its neighbors for sub-bin
  // accuracy (turns ~7.8 Hz bins into a much finer frequency estimate).
  float freq;
  if (peakBin > minBin && peakBin < FFT_N / 2) {
    // float m0 = magnitudeAt(peakBin - 1);
    // float m1 = magnitudeAt(peakBin);
    // float m2 = magnitudeAt(peakBin + 1);
    // float denom = m0 - 2.0f * m1 + m2;
    // float delta = (denom != 0.0f) ? 0.5f * (m0 - m2) / denom : 0.0f;
    freq =  peakBin*(float)SAMPLE_RATE / FFT_N;
  } else {
    freq = peakBin * (float)SAMPLE_RATE / FFT_N;
  }

  float peakMag = sqrtf(peakMagSq);
  if (peakMag > bestMagnitude) {
    bestMagnitude = peakMag;
    bestFreq      = freq;
  }
}

// Magnitude of a single FFT bin (post-transform).
float magnitudeAt(int k) {
  return sqrtf(fftReal[k] * fftReal[k] + fftImag[k] * fftImag[k]);
}

/*
 * In-place iterative radix-2 Cooley-Tukey FFT.
 * re[]/im[] hold the real/imaginary parts; n must be a power of two.
 */
void fft(float* re, float* im, int n) {
  // Bit-reversal permutation.
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) {
      j ^= bit;
    }
    j ^= bit;
    if (i < j) {
      float tr = re[i]; re[i] = re[j]; re[j] = tr;
      float ti = im[i]; im[i] = im[j]; im[j] = ti;
    }
  }

  // Butterfly stages.
  for (int len = 2; len <= n; len <<= 1) {
    float ang     = -2.0f * PI / len;
    float wlenRe  = cosf(ang);
    float wlenIm  = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float wRe = 1.0f, wIm = 0.0f;
      for (int k = 0; k < len / 2; k++) {
        int a = i + k;
        int b = i + k + len / 2;
        float vRe = re[b] * wRe - im[b] * wIm;
        float vIm = re[b] * wIm + im[b] * wRe;
        re[b] = re[a] - vRe;
        im[b] = im[a] - vIm;
        re[a] = re[a] + vRe;
        im[a] = im[a] + vIm;
        float nwRe = wRe * wlenRe - wIm * wlenIm;
        float nwIm = wRe * wlenIm + wIm * wlenRe;
        wRe = nwRe;
        wIm = nwIm;
      }
    }
  }
}


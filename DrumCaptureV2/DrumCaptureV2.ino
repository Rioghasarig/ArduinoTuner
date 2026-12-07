/*
 * DrumCaptureV2 -- Arduino GIGA R1 WiFi (STM32H747, Cortex-M7 core)
 *
 * Burst capture of up to three analog inputs, sampled at the same instant by a
 * hardware timer, sent over USB serial in the same binary format (protocol v3)
 * that drum_capture.py already reads. No Python changes needed.
 *
 *   ADC1 <- A0  (PC4,   channel INP4)
 *   ADC2 <- A10 (PA1_C, channel INP1)
 *   ADC3 <- A8  (PC2_C, channel INP0)
 *
 * How it works
 *  - TIM1 overflows at SAMPLE_RATE. Its TRGO output (update event) starts one
 *    conversion on every enabled ADC at the same moment, so timing is set by
 *    hardware, not by the CPU.
 *  - The CPU waits for each ADC's end-of-conversion flag and copies the result.
 *    No DMA is used, so there are no cache or DMA-reachable-RAM problems.
 *  - Every REPORT_PERIOD_MS, one burst of FFT_N samples per ADC is captured
 *    and sent as one packet.
 *
 * Packet: 20-byte little-endian header (Python struct '<4sBBHIII'):
 *   magic "ADC1", version 3, ADC mask, N, sample rate (Hz), sequence, report period (ms)
 * followed by N rows of uint16 samples, one per enabled ADC in ADC1, ADC2, ADC3 order.
 * Sequence numbers advance on every capture attempt, including failed ones.
 * Nothing else (no text) is written to the serial port. If setup fails, or a
 * capture fails, nothing is sent.
 *
 * Inputs must stay within 0..3.3 V. Never connect a piezo directly to an ADC pin.
 */
#include <Arduino.h>
#include "stm32h7xx.h"

// ---------------- User configuration ----------------
constexpr uint32_t SAMPLE_RATE      = 12800;  // Hz per ADC, 1000..100000
constexpr uint32_t FFT_N            = 256;    // samples per ADC per packet
constexpr uint32_t REPORT_PERIOD_MS = 50;     // one capture + packet per period
constexpr bool ENABLE_ADC1 = true, ENABLE_ADC2 = true, ENABLE_ADC3 = true;
// TEMPORARY DEBUG: true = print readable text once a second instead of sending
// binary packets (use the Serial Monitor). false = normal binary packets.
constexpr bool DEBUG_PRINT = true;
// ----------------------------------------------------

constexpr uint8_t  ADC_MASK = ENABLE_ADC1 | (ENABLE_ADC2 << 1) | (ENABLE_ADC3 << 2);
constexpr uint32_t NUM_ADCS = ENABLE_ADC1 + ENABLE_ADC2 + ENABLE_ADC3;
static_assert(NUM_ADCS > 0, "Enable at least one ADC");
static_assert(SAMPLE_RATE >= 1000 && SAMPLE_RATE <= 100000, "SAMPLE_RATE must be 1 kHz..100 kHz");
static_assert(FFT_N >= 1 && FFT_N <= 65535, "FFT_N must be 1..65535");
static_assert(uint64_t(FFT_N) * 1000 < uint64_t(REPORT_PERIOD_MS) * SAMPLE_RATE,
              "REPORT_PERIOD_MS must be longer than one capture (1000 * FFT_N / SAMPLE_RATE ms)");

struct __attribute__((packed)) PacketHeader {
  char     magic[4];
  uint8_t  version, adcMask;
  uint16_t sampleCount;
  uint32_t sampleRate, sequence, reportPeriodMs;
};
static_assert(sizeof(PacketHeader) == 20, "Header must be 20 bytes");

struct AdcInput { ADC_TypeDef* adc; uint32_t channel; };

static AdcInput inputs[NUM_ADCS];
static uint32_t numInputs = 0;
static uint16_t samples[FFT_N * NUM_ADCS];  // interleaved: one row per sample instant
static uint32_t actualRate = 0;             // Hz, after timer rounding
static uint32_t sequence = 0;
static uint32_t lastReport = 0;
static bool     ready = false;

// ---------------- Debug ----------------

static char     setupError[220] = "";      // why setup failed
static char     captureError[120] = "";    // why the most recent capture failed
static uint32_t capturesOk = 0, capturesFailed = 0;

static const char* adcName(ADC_TypeDef* adc) {
  return adc == ADC1 ? "ADC1 (A0)" : adc == ADC2 ? "ADC2 (A10)" : "ADC3 (A8)";
}

// Record a setup failure with the relevant clock and ADC register values.
static bool setupFailed(const char* step, ADC_TypeDef* adc = nullptr) {
  if (adc)
    snprintf(setupError, sizeof setupError,
             "%s failed on %s: ADC_CR=0x%08lX ADC_ISR=0x%08lX RCC_CR=0x%08lX D1CCIPR=0x%08lX D3CCIPR=0x%08lX",
             step, adcName(adc), (unsigned long)adc->CR, (unsigned long)adc->ISR,
             (unsigned long)RCC->CR, (unsigned long)RCC->D1CCIPR, (unsigned long)RCC->D3CCIPR);
  else
    snprintf(setupError, sizeof setupError, "%s failed: RCC_CR=0x%08lX D1CCIPR=0x%08lX D3CCIPR=0x%08lX",
             step, (unsigned long)RCC->CR, (unsigned long)RCC->D1CCIPR, (unsigned long)RCC->D3CCIPR);
  return false;
}

// ---------------- Helpers ----------------

// Wait until (reg & mask) is set/clear, giving up after timeoutUs.
static bool waitFor(volatile uint32_t& reg, uint32_t mask, bool set, uint32_t timeoutUs = 10000) {
  uint32_t start = micros();
  while (((reg & mask) != 0) != set)
    if (uint32_t(micros() - start) > timeoutUs) return false;
  return true;
}

// ADC_CR has "set-only" bits; a plain |= would write 1 back to any that read
// as 1. Clear them from the written value and set only the bit we want.
constexpr uint32_t ADC_CR_SET_ONLY = ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP |
                                     ADC_CR_JADSTART | ADC_CR_ADSTART | ADC_CR_ADDIS | ADC_CR_ADEN;
static void adcCommand(ADC_TypeDef* adc, uint32_t bit) {
  adc->CR = (adc->CR & ~ADC_CR_SET_ONLY) | bit;
}

static void stopAdc(ADC_TypeDef* adc) {
  if (adc->CR & ADC_CR_ADSTART) {
    adcCommand(adc, ADC_CR_ADSTP);
    waitFor(adc->CR, ADC_CR_ADSTP, false);
  }
}

// ---------------- Setup ----------------

static void setupPins() {
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN | RCC_AHB4ENR_GPIOCEN;
  RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
  __DSB();
  if (ENABLE_ADC1) {                       // PC4: analog mode, no pull
    GPIOC->MODER |= 3UL << (4 * 2);
    GPIOC->PUPDR &= ~(3UL << (4 * 2));
  }
  // PA1_C and PC2_C are analog-only pads. Open their switches to PA1/PC2 so
  // the ADC sees only the _C pad (the header pins A10 and A8).
  if (ENABLE_ADC2) SYSCFG->PMCR |= SYSCFG_PMCR_PA1SO;
  if (ENABLE_ADC3) SYSCFG->PMCR |= SYSCFG_PMCR_PC2SO;
}

// TIM1 runs from the APB2 timer clock.
static uint32_t timerClock() {
  SystemCoreClockUpdate();
  uint32_t hclk = SystemD2Clock;
  uint32_t ppre = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
  uint32_t div = ppre < 4 ? 1 : 1UL << (ppre - 3);
  if (RCC->CFGR & RCC_CFGR_TIMPRE) return div <= 4 ? hclk : 4 * (hclk / div);
  return div == 1 ? hclk : 2 * (hclk / div);
}

static bool setupTimer() {
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  __DSB();
  uint32_t clk = timerClock();
  // Smallest prescaler that lets the period fit in 16 bits (finest rate resolution).
  uint32_t psc = (clk / SAMPLE_RATE + 65535) / 65536;
  if (psc < 1) psc = 1;
  uint32_t arr = (clk / psc + SAMPLE_RATE / 2) / SAMPLE_RATE;
  if (psc > 65536 || arr < 2 || arr > 65536) {
    snprintf(setupError, sizeof setupError, "Timer setup failed: timer clock=%lu Hz psc=%lu arr=%lu",
             (unsigned long)clk, (unsigned long)psc, (unsigned long)arr);
    return false;
  }

  TIM1->CR1  = 0;                           // stopped, up-counting
  TIM1->CR2  = 2UL << TIM_CR2_MMS_Pos;      // TRGO = update event (each overflow)
  TIM1->SMCR = 0;
  TIM1->DIER = 0;
  TIM1->CCER = 0;
  TIM1->RCR  = 0;                           // update on every overflow
  TIM1->PSC  = psc - 1;
  TIM1->ARR  = arr - 1;
  TIM1->EGR  = TIM_EGR_UG;                  // load PSC/ARR now (ADCs not armed yet)
  TIM1->SR   = 0;
  actualRate = (clk + psc * arr / 2) / (psc * arr);
  return true;
}

static bool setupAdcClock() {
  RCC->CR |= RCC_CR_HSION | RCC_CR_HSIKERON;
  if (!waitFor(RCC->CR, RCC_CR_HSIRDY, true)) return setupFailed("HSI oscillator start");
  RCC->D1CCIPR &= ~RCC_D1CCIPR_CKPERSEL;    // per_ck = HSI, 64 MHz
  RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | (2UL << RCC_D3CCIPR_ADCSEL_Pos);  // ADC kernel clock = per_ck
  RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
  RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN;
  __DSB();
  // Asynchronous clock, divided by 4 -> 16 MHz. (Some H7 revisions halve it
  // again internally; pickSampleTime() allows for that.)
  ADC12_COMMON->CCR = 2UL << ADC_CCR_PRESC_Pos;
  ADC3_COMMON->CCR  = 2UL << ADC_CCR_PRESC_Pos;
  return true;
}

// Longest ADC sample time whose conversion still fits in 70% of one sample
// period, assuming the slowest possible ADC clock (8 MHz).
// Sample times in half cycles: 1.5, 2.5, 8.5, 16.5, 32.5, 64.5, 387.5, 810.5.
// A 16-bit conversion adds 8.5 cycles (17 half cycles).
static uint32_t pickSampleTime() {
  const uint16_t halfCycles[] = {3, 5, 17, 33, 65, 129, 775, 1621};
  for (uint32_t code = 7; code > 0; code--)
    if (uint64_t(halfCycles[code] + 17) * SAMPLE_RATE * 10 <= uint64_t(2) * 8000000 * 7) return code;
  return 0;
}

static bool setupAdc(const AdcInput& in, uint32_t sampleTime) {
  ADC_TypeDef* adc = in.adc;
  uint32_t ch = in.channel;

  adc->CR = 0;                              // leave deep power-down (ADC is disabled after reset)
  adc->CR = ADC_CR_ADVREGEN;                // start the ADC's voltage regulator
  delayMicroseconds(100);
  adc->CR |= 2UL << ADC_CR_BOOST_Pos;       // bias for a 12.5..25 MHz ADC clock

  adc->CR |= ADC_CR_ADCALLIN;               // single-ended + linearity calibration
  adcCommand(adc, ADC_CR_ADCAL);
  // Offset + linearity calibration takes ~165,000 ADC clock cycles: about 10 ms at
  // 16 MHz, 20 ms at 8 MHz. Allow 100 ms.
  if (!waitFor(adc->CR, ADC_CR_ADCAL, false, 100000)) return setupFailed("Calibration (ADCAL never cleared)", adc);
  delayMicroseconds(10);

  adc->DIFSEL = 0;                          // single-ended
  adc->PCSEL  = 1UL << ch;                  // pre-select the input channel
  adc->SQR1   = ch << ADC_SQR1_SQ1_Pos;     // sequence of one conversion
  adc->SQR2 = adc->SQR3 = adc->SQR4 = 0;
  adc->SMPR1 = ch < 10 ? sampleTime << (3 * ch) : 0;
  adc->SMPR2 = ch >= 10 ? sampleTime << (3 * (ch - 10)) : 0;
  // External trigger 9 = TIM1_TRGO, rising edge. 16-bit, one conversion per
  // trigger, result stays in DR (no DMA). On overrun DR keeps the old value
  // and OVR is set, which captureBurst() treats as a failure.
  adc->CFGR  = (9UL << ADC_CFGR_EXTSEL_Pos) | ADC_CFGR_EXTEN_0;
  adc->CFGR2 = 0;

  adc->ISR = ADC_ISR_ADRDY;
  adcCommand(adc, ADC_CR_ADEN);
  if (!waitFor(adc->ISR, ADC_ISR_ADRDY, true)) return setupFailed("Enable (ADRDY never set)", adc);
  adc->ISR = ADC_ISR_ADRDY;
  return true;
}

static bool runSetup() {
  if (!setupTimer()) return false;
  if (!setupAdcClock()) return false;
  if (ENABLE_ADC1) inputs[numInputs++] = {ADC1, 4};
  if (ENABLE_ADC2) inputs[numInputs++] = {ADC2, 1};
  if (ENABLE_ADC3) inputs[numInputs++] = {ADC3, 0};
  uint32_t sampleTime = pickSampleTime();
  for (uint32_t k = 0; k < numInputs; k++)
    if (!setupAdc(inputs[k], sampleTime)) return false;
  return true;
}

// ---------------- Capture and send ----------------

static bool captureBurst() {
  for (uint32_t k = 0; k < numInputs; k++) {
    ADC_TypeDef* adc = inputs[k].adc;
    adc->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    adcCommand(adc, ADC_CR_ADSTART);        // armed: converts on each TIM1 trigger
  }
  TIM1->CNT = 0;
  TIM1->SR  = 0;
  TIM1->CR1 |= TIM_CR1_CEN;                 // first trigger arrives one period from now

  const uint32_t timeoutUs = 2 * 1000000 / SAMPLE_RATE + 100;
  bool ok = true;
  uint16_t* out = samples;
  for (uint32_t i = 0; i < FFT_N && ok; i++) {
    for (uint32_t k = 0; k < numInputs; k++) {
      ADC_TypeDef* adc = inputs[k].adc;
      if (!waitFor(adc->ISR, ADC_ISR_EOC, true, timeoutUs)) {
        snprintf(captureError, sizeof captureError,
                 "no conversion on %s at sample %lu (timer not triggering?) ADC_CR=0x%08lX ADC_ISR=0x%08lX",
                 adcName(adc), (unsigned long)i, (unsigned long)adc->CR, (unsigned long)adc->ISR);
        ok = false;
        break;
      }
      if (adc->ISR & ADC_ISR_OVR) {
        snprintf(captureError, sizeof captureError,
                 "overrun on %s at sample %lu (CPU read too late)", adcName(adc), (unsigned long)i);
        ok = false;
        break;
      }
      *out++ = uint16_t(adc->DR);           // reading DR clears EOC
    }
  }

  TIM1->CR1 &= ~TIM_CR1_CEN;
  for (uint32_t k = 0; k < numInputs; k++) stopAdc(inputs[k].adc);
  return ok;
}

static void sendPacket(uint32_t seq) {
  PacketHeader h = {{'A', 'D', 'C', '1'}, 3, ADC_MASK, uint16_t(FFT_N),
                    actualRate, seq, REPORT_PERIOD_MS};
  Serial.write(reinterpret_cast<const uint8_t*>(&h), sizeof h);
  Serial.write(reinterpret_cast<const uint8_t*>(samples), sizeof samples);
}

void setup() {
  Serial.begin(115200);                     // USB CDC; the baud value is ignored
  setupPins();
  ready = runSetup();
  lastReport = millis();
}

void loop() {
  if (DEBUG_PRINT) {
    static uint32_t lastPrint = 0;
    bool printNow = uint32_t(millis() - lastPrint) >= 1000;
    if (printNow) lastPrint = millis();

    if (!ready) {
      if (printNow) { Serial.print("SETUP FAILED: "); Serial.println(setupError); }
      return;
    }
    uint32_t now = millis();
    if (uint32_t(now - lastReport) >= REPORT_PERIOD_MS) {
      lastReport = now;
      sequence++;
      if (captureBurst()) capturesOk++; else capturesFailed++;
    }
    if (printNow) {
      Serial.print("Setup OK, rate="); Serial.print(actualRate);
      Serial.print(" Hz | captures ok="); Serial.print(capturesOk);
      Serial.print(" failed="); Serial.print(capturesFailed);
      Serial.print(" | first sample:");
      for (uint32_t k = 0; k < numInputs; k++) {
        Serial.print(' '); Serial.print(adcName(inputs[k].adc)); Serial.print('=');
        Serial.print(samples[k]);
      }
      Serial.println();
      if (captureError[0]) { Serial.print("  last capture error: "); Serial.println(captureError); }
    }
    return;
  }

  if (!ready) return;
  uint32_t now = millis();
  if (uint32_t(now - lastReport) < REPORT_PERIOD_MS) return;
  lastReport = now;

  uint32_t seq = sequence++;
  // Only write while a host has the port open; otherwise USB writes can stall.
  if (captureBurst() && Serial) sendPacket(seq);
}

/*
 * DrumCapture -- Arduino GIGA R1 WiFi, Cortex-M7
 * Raw synchronized ADC acquisition; no filtering, FFT or trigger detection.
 * ADC1 A0 (PC4, INP4), ADC2 A10 (PA1_C, INP1), ADC3 A8 (PC2_C, INP0).
 * TIM1 CC1 triggers all enabled ADCs; DMA1 stores unsigned 16-bit samples.
 * Select one sample rate below. Timer divisors and ADC sample time are automatic.
 * Rates up to 1 MHz are design targets, not hardware-tested guarantees.
 * High rates require a low impedance, properly biased/clamped analog source.
 * Never connect an unprotected piezo directly to an ADC: input must stay 0..VREF+.
 * FFT_N: 1..65535, limited further by available DMA-accessible RAM.
 * Window duration (ms) = 1000 * FFT_N / actual sample rate.
 * Report period must exceed window duration plus preparation and USB write time.
 * Sampling is burst-based; signals occurring between bursts can be missed.
 * No dummy conversions. Do not share TIM1, DMA1 streams 0..2, or ADCs with libraries.
 * ADC kernel clock uses HSI through per_ck; this changes shared per_ck selection.
 * TIM1 uses existing APB2 clock configuration; system PLLs are not changed.
 *
 * Protocol v3: 20-byte little-endian header, followed by FFT_N * active ADCs
 * unsigned 16-bit samples, interleaved in ADC1, ADC2, ADC3 order (disabled omitted).
 * Python struct format: <4sBBHIII
 * Fields: magic ADC1, version, mask, N, integer actual sample rate Hz,
 * sequence number, configured report period ms.
 * Nominal sample time relative to an event's first packet:
 *   t_seconds = sequence_delta * reportPeriodMs / 1000.0 + i / sampleRate
 * Sequence numbers advance on every acquisition attempt, including failed ones.
 * No timestamps are transmitted; actual reporting jitter is not represented.
 * No text is printed to the USB serial stream.
 */
#include <Arduino.h>
#include "stm32h7xx.h"

// ---------------- User configuration ----------------
enum SampleRate : uint32_t {
  SR_1_KHZ=1000, SR_5_KHZ=5000, SR_10_KHZ=10000, SR_12_8_KHZ=12800,
  SR_25_KHZ=25000, SR_50_KHZ=50000, SR_100_KHZ=100000,
  SR_250_KHZ=250000, SR_500_KHZ=500000, SR_1_MHZ=1000000
};
constexpr SampleRate SAMPLE_RATE = SR_12_8_KHZ;
constexpr uint32_t FFT_N = 256;
constexpr uint32_t REPORT_PERIOD_MS = 50;
constexpr bool ENABLE_ADC1 = true, ENABLE_ADC2 = true, ENABLE_ADC3 = true;
// ----------------------------------------------------
constexpr uint8_t ADC_MASK = ENABLE_ADC1 | (ENABLE_ADC2<<1) | (ENABLE_ADC3<<2);
constexpr uint32_t NUM_ADCS = ENABLE_ADC1+ENABLE_ADC2+ENABLE_ADC3;
constexpr uint32_t BUFFER_N = (FFT_N+15)&~15U;
static_assert(NUM_ADCS>0, "Enable at least one ADC");
static_assert(FFT_N>=1 && FFT_N<=65535, "DMA count must be 1..65535");
static_assert(uint64_t(FFT_N)*1000 < uint64_t(REPORT_PERIOD_MS)*SAMPLE_RATE,
              "Report period must exceed capture duration");
alignas(32) static uint16_t samples1[ENABLE_ADC1 ? BUFFER_N : 16];
alignas(32) static uint16_t samples2[ENABLE_ADC2 ? BUFFER_N : 16];
alignas(32) static uint16_t samples3[ENABLE_ADC3 ? BUFFER_N : 16];
static uint16_t payload[FFT_N*NUM_ADCS];
struct __attribute__((packed)) PacketHeader {
  uint32_t magic; uint8_t version, adcMask; uint16_t sampleCount;
  uint32_t sampleRate, sequence, reportPeriodMs;
};
static_assert(sizeof(PacketHeader)==20, "Packet layout changed");
struct Channel {
  bool enabled; ADC_TypeDef* adc; DMA_Stream_TypeDef* dma;
  uint16_t* buf; uint32_t input; uint32_t flagMask, errorMask;
};
static Channel channels[] = {
  {ENABLE_ADC1, ADC1, DMA1_Stream0, samples1, 4, 0x3D, 0x0D},
  {ENABLE_ADC2, ADC2, DMA1_Stream1, samples2, 1, 0xF40, 0x340},
  {ENABLE_ADC3, ADC3, DMA1_Stream2, samples3, 0, 0x3D0000, 0xD0000}
};
static uint32_t timerClock, timerDivisor, adcClock, samplingCode, sequenceNumber;
static uint32_t lastReport;
static bool ready = false;

// Bounded register wait, so a peripheral fault cannot trap the CPU forever.
bool waitBits(volatile uint32_t &reg, uint32_t mask, bool set, uint32_t timeoutMs=100) {
  uint32_t start=millis();
  while (((reg&mask)!=0)!=set) if (uint32_t(millis()-start)>=timeoutMs) return false;
  return true;
}
void analogPin(GPIO_TypeDef* gpio, uint32_t pin) {
  gpio->MODER |= 3UL<<(2*pin);
  gpio->PUPDR &= ~(3UL<<(2*pin));
}
void setupGPIO() {
  RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN|RCC_AHB4ENR_GPIOCEN;
  RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN;
  __DSB();
  if (ENABLE_ADC1) analogPin(GPIOC,4);
  if (ENABLE_ADC2) { analogPin(GPIOA,1); SYSCFG->PMCR |= SYSCFG_PMCR_PA1SO; }
  if (ENABLE_ADC3) { analogPin(GPIOC,2); SYSCFG->PMCR |= SYSCFG_PMCR_PC2SO; }
}
uint32_t getTimerClock() {
  SystemCoreClockUpdate();
  uint32_t hclk=SystemD2Clock;
  uint32_t p=(RCC->D2CFGR&RCC_D2CFGR_D2PPRE2)>>RCC_D2CFGR_D2PPRE2_Pos;
  uint32_t div=p<4?1:1UL<<(p-3);
  if (RCC->CFGR&RCC_CFGR_TIMPRE) return div<=4?hclk:4*(hclk/div);
  return div==1?hclk:2*(hclk/div);
}
bool setupTimer() {
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN; __DSB();
  timerClock=getTimerClock();
  uint32_t bestP=0,bestA=0; double bestError=1e100;
  for (uint32_t p=1;p<=65536;p++) {
    uint64_t den=uint64_t(p)*SAMPLE_RATE;
    uint32_t a=(timerClock+den/2)/den;
    if (a<2) break;
    if (a>65536) continue;
    double err=double(timerClock)/(double(p)*a)-SAMPLE_RATE;
    if (err<0) err=-err;
    if (err<bestError) { bestError=err; bestP=p; bestA=a; if (err==0) break; }
  }
  if (!bestP) return false;
  timerDivisor=bestP*bestA;
  TIM1->CR1=0; TIM1->CR2=0; TIM1->SMCR=0; TIM1->DIER=0;
  TIM1->CCER=0; TIM1->CCMR1=0;
  TIM1->PSC=bestP-1; TIM1->ARR=bestA-1; TIM1->CCR1=bestA/2;
  TIM1->RCR=FFT_N-1; TIM1->CR1=TIM_CR1_OPM;
  TIM1->EGR=TIM_EGR_UG; TIM1->SR=0;
  return true;
}
bool setupADCClock() {
  RCC->AHB1ENR |= RCC_AHB1ENR_ADC12EN;
  RCC->AHB4ENR |= RCC_AHB4ENR_ADC3EN;
  RCC->CR |= RCC_CR_HSION;
  if (!waitBits(RCC->CR,RCC_CR_HSIRDY,true)) return false;
  // per_ck = HSI kernel clock, ADCSEL = per_ck; asynchronous prescaler /4.
  RCC->D1CCIPR &= ~RCC_D1CCIPR_CKPERSEL;
  RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | (2UL<<RCC_D3CCIPR_ADCSEL_Pos);
  __DSB();
  adcClock=64000000UL/4; // HSI kernel branch, nominal frequency
  ADC12_COMMON->CCR=2UL<<ADC_CCR_PRESC_Pos;
  ADC3_COMMON->CCR=2UL<<ADC_CCR_PRESC_Pos;
  // Select longest sample time with conversion and timing margin.
  const uint16_t halfCycles[]={3,5,17,33,65,129,775,1621};
  for (int i=7;i>=0;i--) {
    if (uint64_t(halfCycles[i]+23)*timerClock <= uint64_t(2)*adcClock*timerDivisor) {
      samplingCode=i; return true;
    }
  }
  return false;
}
bool setupADC(Channel &c) {
  auto a=c.adc;
  a->CR &= ~ADC_CR_DEEPPWD; a->CR |= ADC_CR_ADVREGEN;
  delayMicroseconds(100);
  a->CR=(a->CR&~ADC_CR_BOOST)|(2UL<<ADC_CR_BOOST_Pos);
  a->CR &= ~ADC_CR_ADCALDIF; a->CR |= ADC_CR_ADCALLIN|ADC_CR_ADCAL;
  if (!waitBits(a->CR,ADC_CR_ADCAL,false)) return false;
  delayMicroseconds(10);
  a->DIFSEL=0; a->PCSEL=1UL<<c.input;
  a->SQR1=c.input<<ADC_SQR1_SQ1_Pos; a->SQR2=0; a->SQR3=0; a->SQR4=0;
  a->SMPR1=samplingCode<<(3*c.input); a->SMPR2=0;
  // EXTSEL=0 TIM1_CC1, rising edge; 16 bits; continuous DMA requests.
  a->CFGR=ADC_CFGR_EXTEN_0|ADC_CFGR_DMNGT_0|ADC_CFGR_DMNGT_1;
  a->CFGR2=0; a->ISR=ADC_ISR_ADRDY; a->CR |= ADC_CR_ADEN;
  return waitBits(a->ISR,ADC_ISR_ADRDY,true);
}
void setupDMA() {
  RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN; __DSB();
  if (ENABLE_ADC1) DMAMUX1_Channel0->CCR=9;
  if (ENABLE_ADC2) DMAMUX1_Channel1->CCR=10;
  if (ENABLE_ADC3) DMAMUX1_Channel2->CCR=115;
}
bool stopADC(Channel &c) {
  if (c.adc->CR&ADC_CR_ADSTART) {
    c.adc->CR |= ADC_CR_ADSTP;
    return waitBits(c.adc->CR,ADC_CR_ADSTP,false);
  }
  return true;
}
bool armDMA(Channel &c) {
  auto s=c.dma;
  s->CR &= ~DMA_SxCR_EN;
  if (!waitBits(s->CR,DMA_SxCR_EN,false)) return false;
  DMA1->LIFCR=c.flagMask;
  SCB_CleanInvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(c.buf),BUFFER_N*2);
  s->PAR=reinterpret_cast<uint32_t>(&c.adc->DR);
  s->M0AR=reinterpret_cast<uint32_t>(c.buf); s->NDTR=FFT_N; s->FCR=0;
  s->CR=DMA_SxCR_MINC|DMA_SxCR_PSIZE_0|DMA_SxCR_MSIZE_0|DMA_SxCR_PL_1;
  s->CR |= DMA_SxCR_EN;
  return true;
}
bool captureSamples() {
  TIM1->CR1 &= ~TIM_CR1_CEN;
  bool ok=true;
  for (auto &c:channels) if (c.enabled) {
    if (!stopADC(c)||!armDMA(c)) { ok=false; break; }
    c.adc->ISR=ADC_ISR_OVR|ADC_ISR_EOC|ADC_ISR_EOS;
    c.adc->CR |= ADC_CR_ADSTART;
  }
  if (ok) {
    TIM1->CNT=0; TIM1->EGR=TIM_EGR_UG; TIM1->SR=0; __DSB();
    TIM1->CR1 |= TIM_CR1_CEN;
    uint32_t start=millis();
    uint32_t timeout=uint64_t(FFT_N)*timerDivisor*1000/timerClock+100;
    while (true) {
      bool complete=true;
      for (auto &c:channels) if (c.enabled) {
        if (c.dma->NDTR) complete=false;
        if ((DMA1->LISR&c.errorMask)||(c.adc->ISR&ADC_ISR_OVR)) ok=false;
      }
      if (!ok||complete) break;
      if (uint32_t(millis()-start)>timeout) {ok=false; break;}
    }
  }
  TIM1->CR1 &= ~TIM_CR1_CEN;
  for (auto &c:channels) if (c.enabled) {
    if (!stopADC(c)) ok=false;
    c.dma->CR &= ~DMA_SxCR_EN;
    if (!waitBits(c.dma->CR,DMA_SxCR_EN,false)) ok=false;
    if (ok) SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(c.buf),BUFFER_N*2);
  }
  return ok;
}
void transmitSamples(uint32_t sequence) {
  uint32_t j=0;
  for (uint32_t i=0;i<FFT_N;i++) for (auto &c:channels) if (c.enabled) payload[j++]=c.buf[i];
  PacketHeader h={0x31434441,3,ADC_MASK,uint16_t(FFT_N),
    timerClock/timerDivisor,sequence,REPORT_PERIOD_MS};
  Serial.write(reinterpret_cast<const uint8_t*>(&h),sizeof(h));
  Serial.write(reinterpret_cast<const uint8_t*>(payload),sizeof(payload));
}
void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN,OUTPUT);
  setupGPIO(); setupDMA();
  ready=setupTimer()&&setupADCClock();
  if (ready) for (auto &c:channels) if (c.enabled && !setupADC(c)) {ready=false;break;}
  // Fault indication only; no diagnostic text in binary stream.
  digitalWrite(LED_BUILTIN,ready?LOW:HIGH);
  lastReport=millis();
}
void loop() {
  if (!ready) {delay(10);return;}
  uint32_t now=millis();
  if (uint32_t(now-lastReport)>=REPORT_PERIOD_MS) {
    lastReport=now;
    uint32_t seq=sequenceNumber++;
    bool ok=captureSamples();
    digitalWrite(LED_BUILTIN,ok?LOW:HIGH);
    if (ok) transmitSamples(seq);
  }
}

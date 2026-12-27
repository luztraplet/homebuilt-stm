// hw_adc.h : LTC2440 read on every BUSY falling edge (from ADC_DAC.ino). OSR 128 or 64 (param adc_osr): the 5 OSR
// bits go out on SDI in the first 5 clocks of each read (datasheet Figure 4, Table 3: X0010 = 128, X0001 = 64).
// The control ISR picks up the newest sample via adcSeq.
#pragma once

static const uint8_t ADC_CFG_OSR128 = 0x10;              // first SDI byte: OSR4..OSR0 in bits 7..3
static const uint8_t ADC_CFG_OSR64  = 0x08;
static volatile uint8_t adcCfg = ADC_CFG_OSR128;         // what the next read programs

static volatile int32_t  adcCode = 0;                    // 29 bit two's complement, volts = code * 2.5 / 2^28
static volatile uint8_t  adcFlags = 0;                   // 1 over/underrange (clipped), 2 invalid frame, 8 old OSR
static volatile uint32_t adcSeq = 0;                     // incremented after every stored sample
static volatile uint64_t adcT = 0;                       // cycle count at the end of the conversion
static volatile uint64_t lastSampleCyc = 0;
static volatile uint32_t nSamples = 0;
static volatile uint8_t  adcInFlight = 0x18;             // power-up default OSR 256: the first sample is discarded

// Read one result. Called from the BUSY ISR, or from loop() by the watchdog.
static void adcReadStore(uint64_t t) {
  SPI.beginTransaction(SPISettings(ADC_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWriteFast(PIN_CS_ADC, LOW);
  const uint8_t cfg = adcCfg;
  uint32_t raw = (uint32_t)SPI.transfer(cfg) << 24;              // OSR bits on SDI
  raw |= (uint32_t)SPI.transfer(0x00) << 16;
  raw |= (uint32_t)SPI.transfer(0x00) << 8;
  raw |= (uint32_t)SPI.transfer(0x00);
  digitalWriteFast(PIN_CS_ADC, HIGH);                            // next conversion starts
  SPI.endTransaction();

  uint8_t flags = 0;
  if (raw & 0xC0000000u) flags |= 2;                             // EOC or DMY set: bad frame
  const bool sig = (raw >> 29) & 1, msb = (raw >> 28) & 1;
  int32_t code = (int32_t)(raw << 3) >> 3;                       // 29 bit two's complement
  if (sig == msb) {                                              // over- or underrange
    flags |= 1;
    code = sig ? (1 << 28) : -(1 << 28);
  }
  if (adcInFlight != cfg) flags |= 8;                            // converted with the previous setting
  adcInFlight = cfg;

  lastSampleCyc = t;
  nSamples++;
  adcCode = code;
  adcFlags = flags;
  adcT = t;
  __asm__ volatile ("" ::: "memory");
  adcSeq = adcSeq + 1;
}

void busyISR() { adcReadStore(cyc64()); }

// If BUSY is already low when the interrupt is attached (or an edge was missed) no falling edge
// will ever come. Read once by hand to restart the cycle.
static void adcWatchdog() {
  if (!pwr) return;
  const uint64_t now = cyc64();
  if (now - lastSampleCyc < (uint64_t)(F_CPU_ACTUAL / 2)) return;   // 0.5 s
  noInterrupts();
  if (digitalReadFast(PIN_BUSY) == LOW) adcReadStore(cyc64());
  interrupts();
}

static float measuredRate = 0;
static uint32_t rateMs = 0, rateN = 0, osrChangeMs = 0;
static float nominalRate() { return (adcCfg == ADC_CFG_OSR64) ? ADC_RATE_OSR64 : ADC_RATE_OSR128; }

// Select the OSR (64 or 128); the rate and ADC_DT follow at once (nominal), and are trimmed to the measurement later.
static void setAdcOsr(float osr) {
  adcCfg = (osr < 96.0f) ? ADC_CFG_OSR64 : ADC_CFG_OSR128;
  const float r = nominalRate();
  uint32_t pm = irqSave();
  ADC_RATE_HZ = r; ADC_DT = 1.0f / r;
  irqRestore(pm);
  osrChangeMs = millis();
}

static void rateUpdate() {
  uint32_t ms = millis();
  if (ms - rateMs >= 1000) {
    uint32_t n = nSamples;
    measuredRate = (n - rateN) * 1000.0f / (ms - rateMs);
    rateN = n; rateMs = ms;
    // trim to the measured rate (more than 2 % off the nominal value, a full second after an OSR change)
    const float nom = nominalRate();
    if (ms - osrChangeMs > 2500 && measuredRate > 0.75f * nom && measuredRate < 1.25f * nom &&
        fabsf(measuredRate - ADC_RATE_HZ) > 0.02f * ADC_RATE_HZ) {
      uint32_t pm = irqSave();
      ADC_RATE_HZ = measuredRate; ADC_DT = 1.0f / measuredRate;
      irqRestore(pm);
    }
  }
}

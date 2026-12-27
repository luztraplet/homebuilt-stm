// hw_dac.h : DAC8814 (SPI1), from ADC_DAC.ino
#pragma once

static inline void dacWrite(uint8_t addr, uint16_t code) {
  // Right-justified 16 bit word in 24 bits: [000000 A1 A0] [D15..D8] [D7..D0]
  SPI1.beginTransaction(SPISettings(DAC_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWriteFast(PIN_CS_DAC, LOW);
  SPI1.transfer(addr & 0x03);
  SPI1.transfer((code >> 8) & 0xFF);
  SPI1.transfer(code & 0xFF);
  digitalWriteFast(PIN_CS_DAC, HIGH);
  SPI1.endTransaction();
}

static inline uint16_t toCode(int c, float v) {
  const float fs = DAC_FS[c];
  if (!(v == v)) v = 0.0f;                               // NaN -> 0 V, never a rail
  if (v > fs)  v = fs;
  if (v < -fs) v = -fs;
  long k = lroundf((v / fs + 1.0f) * 32767.5f);          // midscale 32768 = 0 V
  if (k < 0) k = 0;
  if (k > 65535) k = 65535;
  return (uint16_t)k;
}

static inline float codeToV(int c, uint16_t code) {
  return ((float)code / 32767.5f - 1.0f) * DAC_FS[c];
}

static uint16_t dacLast[NCH] = { 32768, 32768, 32768, 32768 };

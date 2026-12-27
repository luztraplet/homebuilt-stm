// config.h : pins, constants, limits, system state.
// Values come from the characterisation reports in Development/characterisation/.
// All the .h files are included once from stm_controller.ino (single translation unit).
#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <TMCStepper.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>

#define FW_NAME  "stm_controller"
#define FW_PROTO 3

// ============================================================== pins
static const int     PIN_PWR    = 7;    // power enable for the analog boards (optoisolator)
static const int     PIN_CS_DAC = 8;    // DAC8814 /CS (SPI1)
static const int     PIN_BUSY   = 9;    // LTC2440 BUSY (low = conversion done)
static const int     PIN_CS_ADC = 10;   // LTC2440 /CS (SPI)
static const uint8_t EN_PIN     = 18;   // TMC2208 EN (high = off)
static const uint8_t DIR_PIN    = 16;
static const uint8_t STEP_PIN   = 17;
#define DRIVER_SERIAL Serial3           // TMC2208 UART: 14 TX via 1k, 15 RX
static const float   R_SENSE    = 0.11f;

static const uint32_t ADC_SPI_HZ = 4000000;
static const uint32_t DAC_SPI_HZ = 10000000;

// ============================================================== measurement chain
static const double ADC_VLSB     = 2.5 / 268435456.0;  // volts per code29 count
static const double RF_OHM       = 20e6;               // TIA feedback resistor
// LTC2440 speed (param adc_osr): OSR 128 measured 1689 S/s; OSR 64 (the fastest setting of the part, datasheet rev E
// Table 3) about 3270 S/s (Table 6: conversion time fO/5298 against fO/2738). The rate follows the setting and is
// trimmed to the measured rate (rateUpdate). Everything per sample uses ADC_DT.
static const float  ADC_RATE_OSR128 = 1689.0f;
static const float  ADC_RATE_OSR64  = 3270.0f;
static volatile float ADC_RATE_HZ  = 1689.0f;           // LTC2440 at OSR 128 (default)
static volatile float ADC_DT       = 1.0f / 1689.0f;
static const float  NOISE_PA     = 1.9f;               // rms current noise per ADC sample
static const float  ADC_FS_PA    = 125000.0f;          // 2.5 V / 20 MOhm: TIA and ADC saturate here

// ============================================================== control loop
static const float    CTL_HZ = 20000.0f;               // control / DAC timer ISR rate
static const float    CTL_DT = 1.0f / CTL_HZ;
static const uint32_t GRACE_TICKS = (uint32_t)(0.050f * CTL_HZ);   // trip ignored after the approach closes the loop
// sample counts that stand for times: they follow the ADC rate
static inline uint32_t samplesFor(float s) { const uint32_t n = (uint32_t)(s * ADC_RATE_HZ + 0.5f); return n ? n : 1; }
#define PEAK_SAMPLES     samplesFor(0.050f)                         // ~50 ms after a detection: the overshoot peak is tracked (det_peak)
#define FLOOR_SAMPLES    samplesFor(0.050f)                         // ~50 ms of |I| < 2 sigma ends a decay
#define GUARD_OK_SAMPLES samplesFor(0.005f)                         // edge guard: ~5 ms back near the setpoint
#define ZEROI_SAMPLES    samplesFor(0.592f)                         // zeroi averages ~0.6 s (1000 samples at OSR 128)
static const uint32_t BIAS_SETTLE_MS = 3000;                        // bias path low pass is 0.88 Hz

// ============================================================== voltage limits
// The only limits left from the characterisation firmware: the DAC range and the summer headroom.
enum { CH_X = 0, CH_Y, CH_Z, CH_B, NCH };
static const char    CH_NAME[NCH]  = { 'X', 'Y', 'Z', 'B' };
static const uint8_t DAC_ADDR[NCH] = { 0b10, 0b01, 0b00, 0b11 };   // C, B, A, D
static const float   DAC_FS[NCH]   = { 10.0f, 10.0f, 10.0f, 2.5f };
static const float   SUMMER_LIMIT  = 13.0f;   // |Z|+|X| and |Z|+|Y| (the +-15 V summers saturate near 13 V)
static const float   SUMMER_HARD   = 14.5f;   // runtime assert on the real electrode voltages

// ============================================================== system state
enum { ST_OFF = 0, ST_IDLE, ST_APPROACH, ST_TUNNELING, ST_SCANNING, ST_UNLOAD, ST_CALIB, ST_FAULT };
static const char* const STATE_NAME[] = { "OFF", "IDLE", "APPROACH", "TUNNELING", "SCANNING", "UNLOAD", "CALIB", "FAULT" };
static volatile uint8_t sysState = ST_OFF;
static volatile bool    pwr = false;
static volatile bool    powerDownPending = false;

static inline uint32_t irqSave() {
  uint32_t pm;
  __asm__ volatile ("mrs %0, primask" : "=r" (pm) :: "memory");
  __disable_irq();
  return pm;
}
static inline void irqRestore(uint32_t pm) { if (!pm) __enable_irq(); }

// State changes made from loop() must not overwrite a FAULT (or an IDLE after lost tunneling) that the
// control ISR sets at the same moment: do the check and the write with interrupts off.
static inline void casState(uint8_t from, uint8_t to) {
  uint32_t pm = irqSave();
  if (sysState == from) sysState = to;
  irqRestore(pm);
}
static inline void idleUnlessFault() {
  uint32_t pm = irqSave();
  if (sysState != ST_FAULT && sysState != ST_OFF) sysState = ST_IDLE;
  irqRestore(pm);
}

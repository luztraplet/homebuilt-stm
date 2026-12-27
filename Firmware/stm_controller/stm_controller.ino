/*
 * stm_controller : STM firmware for the Teensy 4.0
 * ================================================
 * ADC (LTC2440), DAC (DAC8814), power sequencing and the TMC2208 coarse stepper (open loop):
 * Z feedback, approach, decay test, I-V sweep, raster scan, unload.
 * The serial protocol, parameters and limits are mirrored in Software/stm/protocol.py.
 *
 * All settings are compile-time defaults (params.h) and can be changed with "param <name> <value>".
 * Nothing is stored; a reset restores the defaults.
 *
 * Every header is included once (single translation unit); Firmware/README.md lists what each holds.
 *
 * Interrupt priorities: ADC BUSY edge 32, control timer 64, step timer 128.
 * loop() never blocks, so "retract" is handled within milliseconds in every state.
 *
 * Needs the TMCStepper library (teemuatlut).
 */

#include "config.h"
#include "params.h"
#include "output.h"
#include "hw_adc.h"
#include "hw_dac.h"
#include "safety.h"
#include "motion.h"
#include "stepper.h"
#include "sequences.h"
#include "commands.h"

void setup() {
  pinMode(PIN_PWR, OUTPUT);    digitalWrite(PIN_PWR, LOW);
  pinMode(PIN_CS_DAC, OUTPUT); digitalWrite(PIN_CS_DAC, HIGH);
  pinMode(PIN_CS_ADC, OUTPUT); digitalWrite(PIN_CS_ADC, HIGH);
  pinMode(PIN_BUSY, INPUT);
  pinMode(EN_PIN, OUTPUT);     digitalWriteFast(EN_PIN, HIGH);     // motor off first
  pinMode(DIR_PIN, OUTPUT);    digitalWriteFast(DIR_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT);   digitalWriteFast(STEP_PIN, LOW);

  SPI.begin();
  SPI1.begin();
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { }

  DRIVER_SERIAL.begin(115200);
  delay(50);
  configureDriver();
  applyStepMode();
  Serial.print("# "); Serial.print(FW_NAME); Serial.print(" proto "); Serial.print(FW_PROTO);
  Serial.println(", power OFF (h for help)");
  calibrateStepSign();
  resyncSlot();
  biasT = millis();
  Serial.println("# NOTE: after any power loss the first coil energise can move the rotor by up to half a lattice period.");
}

void loop() {
  (void)cyc64();
  pollSerial();
  adcWatchdog();
  serviceTelemetry();
  stepperTick();
  sequencesTick();
  rateUpdate();
}

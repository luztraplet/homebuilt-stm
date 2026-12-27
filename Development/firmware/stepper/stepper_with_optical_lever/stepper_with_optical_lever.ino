/* ===========================================================================
 * TMC2208 + Teensy 4.0 - detent / park-phase diagnostic, optical lever
 * (laser and mirror readout, no encoder)
 *
 * The direction MSCNT counts for a given DIR pin state is measured at
 * startup: on some boards DIR forward makes MSCNT count DOWN.
 *
 * Two independent direction conventions, deliberately kept apart:
 *   DIR_INVERT  - which PHYSICAL direction "+" means. Set from the laser spot.
 *   g_stepSign  - how MSCNT responds to a forward pulse. Measured, not set.
 *
 * Geometry for the laser/mirror readout:
 *   1 full step  = 0.9 deg shaft = 256 microsteps = 100 nm at the tip
 *   1 microstep  = 0.003516 deg shaft = 61.4 urad = 0.39 nm at the tip
 *   Beam deflects by 2x shaft angle:
 *     spot travel per full step = 31.4 mm per metre of throw
 *     spot travel per microstep = 0.123 mm per metre of throw
 *   microsteps = 8.14 * (mm measured) / D(metres)
 *
 * Requires the "TMCStepper" library by teemuatlut.
 * ===========================================================================
 */

#include <TMCStepper.h>

constexpr uint8_t  EN_PIN    = 18;
constexpr uint8_t  DIR_PIN   = 16;
constexpr uint8_t  STEP_PIN  = 17;
#define            DRIVER_SERIAL Serial3
constexpr float    R_SENSE   = 0.11f;
constexpr uint32_t UART_BAUD = 115200;

TMC2208Stepper driver(&DRIVER_SERIAL, R_SENSE);

constexpr uint16_t USTEPS_PER_FULL = 256;
constexpr uint16_t MSCNT_PERIOD    = 1024;
constexpr bool     DIR_INVERT      = false;   // physical sense of "+"

// ------------------------------------------------------------- settings
uint16_t g_current_mA = 350;
uint16_t g_moveTimeMs = 60;
uint16_t g_holdMs     = 150;
uint16_t g_rampMs     = 200;
bool     g_soft       = false;
uint8_t  g_csTarget   = 0;
bool     g_energized  = false;
int8_t   g_stepSign   = 0;      // MSCNT change per forward pulse: +1 or -1

// ------------------------------------------------------------ motion ISR
constexpr uint32_t TICK_HZ = 40000;
constexpr uint32_t TICK_US = 1000000UL / TICK_HZ;
IntervalTimer stepTimer;
volatile uint32_t mv_totalU = 0, mv_doneU = 0, mv_tick = 0, mv_totalTicks = 1;
volatile bool     mv_running = false;

void stepISR() {
  if (!mv_running) return;
  mv_tick++;
  float u = (float)mv_tick / (float)mv_totalTicks;
  if (u > 1.0f) u = 1.0f;
  float s = u - sinf(TWO_PI * u) * (1.0f / TWO_PI);
  uint32_t target = (uint32_t)(s * (float)mv_totalU + 0.5f);
  if (target > mv_totalU) target = mv_totalU;
  uint8_t burst = 0;
  while (mv_doneU < target && burst < 8) {
    digitalWriteFast(STEP_PIN, HIGH); delayMicroseconds(1);
    digitalWriteFast(STEP_PIN, LOW);  delayMicroseconds(1);
    mv_doneU++; burst++;
  }
  if (mv_tick >= mv_totalTicks && mv_doneU >= mv_totalU) mv_running = false;
}

// ------------------------------------------------------------- helpers
// Signed shortest difference b - a on the 1024-entry microstep ring.
int16_t mscntDelta(uint16_t a, uint16_t b) {
  int32_t d = ((int32_t)b - (int32_t)a) % MSCNT_PERIOD;
  if (d < 0) d += MSCNT_PERIOD;
  if (d > MSCNT_PERIOD / 2) d -= MSCNT_PERIOD;
  return (int16_t)d;
}

uint16_t phaseNow() { return driver.MSCNT() % USTEPS_PER_FULL; }

void setCS(uint8_t cs) { driver.irun(cs); driver.ihold(cs); }

void energize() {
  if (g_energized) return;
  if (g_soft) {
    setCS(0);
    digitalWriteFast(EN_PIN, LOW);
    delay(10);
    uint16_t per = max(1, g_rampMs / max(1, (int)g_csTarget));
    for (uint8_t cs = 1; cs <= g_csTarget; cs++) { setCS(cs); delay(per); }
  } else {
    setCS(g_csTarget);
    digitalWriteFast(EN_PIN, LOW);
    delay(20);
  }
  g_energized = true;
}

void release() {
  if (!g_energized) return;
  if (g_soft) {
    uint16_t per = max(1, g_rampMs / max(1, (int)g_csTarget));
    for (int cs = g_csTarget; cs >= 0; cs--) { setCS((uint8_t)cs); delay(per); }
    digitalWriteFast(EN_PIN, HIGH);
    setCS(g_csTarget);
  } else {
    digitalWriteFast(EN_PIN, HIGH);
  }
  g_energized = false;
}

// Slow, unprofiled pulses. Used only for direction calibration.
void pulseRaw(uint16_t n, bool fwd) {
  digitalWriteFast(DIR_PIN, (fwd != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);
  for (uint16_t i = 0; i < n; i++) {
    digitalWriteFast(STEP_PIN, HIGH); delayMicroseconds(2);
    digitalWriteFast(STEP_PIN, LOW);  delayMicroseconds(500);
  }
}

// ------------------------------------------------- direction calibration
// Issues a few microsteps and watches which way MSCNT moves. Tries with the
// driver released first, so nothing moves mechanically; if the sequencer
// ignores step pulses while disabled, repeats with it energized.
void calibrateStepSign(bool verbose) {
  const uint16_t N = 8;

  uint16_t a = driver.MSCNT();
  pulseRaw(N, true);
  int16_t d = mscntDelta(a, driver.MSCNT());
  bool usedPower = false;

  if (d == 0) {
    energize();
    a = driver.MSCNT();
    pulseRaw(N, true);
    d = mscntDelta(a, driver.MSCNT());
    usedPower = true;
  }

  pulseRaw(N, false);                       // undo
  if (usedPower) { delay(g_holdMs); release(); }

  if (d > 0)      g_stepSign = +1;
  else if (d < 0) g_stepSign = -1;
  else            g_stepSign = 0;

  if (verbose) {
    Serial.print(F("direction calibration: "));
    if (g_stepSign == 0) {
      Serial.println(F("FAILED - MSCNT did not move. Check STEP wiring and UART."));
    } else {
      Serial.print(F("a forward pulse makes MSCNT count "));
      Serial.print(g_stepSign > 0 ? F("UP") : F("DOWN"));
      Serial.print(F("  (measured ")); Serial.print(d);
      Serial.print(F(" over ")); Serial.print(N); Serial.println(F(" pulses)"));
      if (usedPower) Serial.println(F("  note: needed the driver energized to count"));
    }
  }
}

// -------------------------------------------------------------- motion
// usteps > 0 means pulses in the forward PHYSICAL direction.
void moveMicrosteps(int32_t usteps, uint32_t timeMs) {
  if (usteps == 0) return;
  bool fwd = usteps > 0;
  digitalWriteFast(DIR_PIN, (fwd != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);

  bool wasOff = !g_energized;
  energize();

  uint32_t M = (uint32_t)labs(usteps);
  uint32_t T_us = timeMs * 1000UL;
  if (T_us < M * 20UL) T_us = M * 20UL;

  noInterrupts();
  mv_totalU = M; mv_doneU = 0; mv_tick = 0;
  mv_totalTicks = max(1UL, T_us / TICK_US);
  mv_running = true;
  interrupts();

  stepTimer.begin(stepISR, TICK_US);
  while (mv_running) { yield(); }
  stepTimer.end();

  delay(g_holdMs);
  if (wasOff) release();
}

// Move so that MSCNT changes by +count, whichever physical direction that is.
void advanceMscnt(uint16_t count, uint32_t timeMs) {
  if (count == 0) return;
  moveMicrosteps(g_stepSign > 0 ? (int32_t)count : -(int32_t)count, timeMs);
}

// Closed loop: compute, move, verify against MSCNT, correct if needed.
bool setParkPhase(uint16_t p) {
  if (g_stepSign == 0) {
    Serial.println(F("direction unknown - run k first"));
    return false;
  }
  p %= USTEPS_PER_FULL;

  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    uint16_t c = phaseNow();
    uint16_t need = (uint16_t)((p + USTEPS_PER_FULL - c) % USTEPS_PER_FULL);
    if (need == 0) {
      Serial.print(F("park phase = ")); Serial.print(phaseNow());
      Serial.print(F("   MSCNT = "));   Serial.println(driver.MSCNT());
      return true;
    }
    uint16_t before = driver.MSCNT();
    advanceMscnt(need, max(20, (int)((uint32_t)g_moveTimeMs * need / USTEPS_PER_FULL)));
    int16_t got = mscntDelta(before, driver.MSCNT());
    Serial.print(F("  requested +")); Serial.print(need);
    Serial.print(F(" on MSCNT, got ")); Serial.println(got);
  }

  Serial.print(F("park phase = ")); Serial.print(phaseNow());
  Serial.print(F("   MSCNT = "));   Serial.println(driver.MSCNT());
  if (phaseNow() != p) { Serial.println(F("  WARNING: did not reach target phase")); return false; }
  return true;
}

// ---------------------------------------------------------------- tests
void snapTest(uint8_t cycles) {
  Serial.print(F("snap test at phase ")); Serial.print(phaseNow());
  Serial.print(F(", ")); Serial.print(g_soft ? F("SOFT") : F("HARD"));
  Serial.println(F(" transitions"));
  for (uint8_t i = 0; i < cycles; i++) {
    Serial.print(F("  ")); Serial.print(i + 1); Serial.println(F(": energize"));
    energize(); delay(1200);
    Serial.println(F("     release"));
    release();  delay(1200);
  }
  Serial.println(F("done"));
}

bool waitKey() {
  Serial.println(F("   [Enter] next, q to stop"));
  while (true) {
    while (!Serial.available()) { yield(); }
    char c = Serial.read();
    if (c == 'q' || c == 'Q') { while (Serial.available()) Serial.read(); return false; }
    if (c == '\n' || c == '\r') { while (Serial.available()) Serial.read(); return true; }
  }
}

void sweepPhases(uint8_t inc) {
  if (inc == 0) inc = 16;
  Serial.println(F("phase sweep: mark the RELEASED spot at each phase"));
  for (uint16_t p = 0; p < USTEPS_PER_FULL; p += inc) {
    if (!setParkPhase(p)) break;
    Serial.print(F("  phase ")); Serial.println(p);
    energize(); delay(1000);
    release();  delay(1200);
    if (!waitKey()) break;
  }
  Serial.println(F("sweep finished"));
}

void quadTest() {
  Serial.print(F("quad test at phase ")); Serial.println(phaseNow());
  for (uint8_t k = 0; k < 4; k++) {
    Serial.print(F("  position ")); Serial.print(k);
    Serial.print(F("  MSCNT = ")); Serial.println(driver.MSCNT());
    energize(); delay(1000);
    release();  delay(1200);
    if (!waitKey()) return;
    advanceMscnt(USTEPS_PER_FULL, g_moveTimeMs);
  }
  Serial.println(F("quad test finished - back at the starting position"));
}

// ---------------------------------------------------------------- reports
void printStatus() {
  Serial.println(F("-------------------------------------------"));
  Serial.print(F("UART        : ")); Serial.println(driver.test_connection() == 0 ? F("ok") : F("FAIL"));
  Serial.print(F("MSCNT       : ")); Serial.print(driver.MSCNT());
  Serial.print(F("   phase ")); Serial.println(phaseNow());
  Serial.print(F("step sign   : "));
  if (g_stepSign == 0) Serial.println(F("unknown"));
  else { Serial.print(F("forward pulse -> MSCNT ")); Serial.println(g_stepSign > 0 ? F("+1") : F("-1")); }
  Serial.print(F("IRUN/IHOLD  : ")); Serial.print(driver.irun()); Serial.print('/'); Serial.println(driver.ihold());
  Serial.print(F("CS_ACTUAL   : ")); Serial.print(driver.cs_actual());
  Serial.print(F("   vsense ")); Serial.println(driver.vsense());
  Serial.print(F("current     : ")); Serial.print(g_current_mA); Serial.println(F(" mA RMS"));
  Serial.print(F("transitions : ")); Serial.println(g_soft ? F("soft") : F("hard"));
  Serial.print(F("ramp        : ")); Serial.print(g_rampMs); Serial.println(F(" ms"));
  Serial.print(F("move time   : ")); Serial.print(g_moveTimeMs); Serial.println(F(" ms"));
  Serial.print(F("hold        : ")); Serial.print(g_holdMs); Serial.println(F(" ms"));
  Serial.print(F("energized   : ")); Serial.println(g_energized ? F("yes") : F("no"));
  Serial.println(F("-------------------------------------------"));
}

void printHelp() {
  Serial.println(F("commands:"));
  Serial.println(F("  +        one full step forward (256 microsteps)"));
  Serial.println(F("  -        one full step back"));
  Serial.println(F("  j <x>    jog x MICROSTEPS, signed, physical direction"));
  Serial.println(F("  o <p>    set park phase to p (0..255), closed loop"));
  Serial.println(F("  k        re-run direction calibration"));
  Serial.println(F("  q <n>    snap test: n energize/release cycles, no stepping"));
  Serial.println(F("  w <inc>  sweep park phase across one full step"));
  Serial.println(F("  4        quad test: same phase at 4 full-step positions"));
  Serial.println(F("  m <0|1>  transitions: 0 hard, 1 soft current ramp"));
  Serial.println(F("  n <ms>   soft ramp duration"));
  Serial.println(F("  c <mA>   run current"));
  Serial.println(F("  t <ms>   duration of a one-full-step move"));
  Serial.println(F("  h <ms>   energized hold after a move"));
  Serial.println(F("  s        status"));
  Serial.println(F("  x        release now"));
}

// ---------------------------------------------------------------- parsing
char cmdBuf[48]; uint8_t cmdLen = 0;

void reportMove(uint16_t before) {
  Serial.print(F("MSCNT ")); Serial.print(driver.MSCNT());
  Serial.print(F("  phase ")); Serial.print(phaseNow());
  Serial.print(F("  delta ")); Serial.println(mscntDelta(before, driver.MSCNT()));
}

void handleLine(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;
  char c = *line++;
  long v = strtol(line, nullptr, 10);
  uint16_t before = driver.MSCNT();

  switch (c) {
    case '+': moveMicrosteps(+(int32_t)USTEPS_PER_FULL, g_moveTimeMs); reportMove(before); break;
    case '-': moveMicrosteps(-(int32_t)USTEPS_PER_FULL, g_moveTimeMs); reportMove(before); break;
    case 'j': moveMicrosteps((int32_t)v, max(20, (int)((uint32_t)g_moveTimeMs * labs(v) / USTEPS_PER_FULL)));
              reportMove(before); break;
    case 'o': setParkPhase((uint16_t)v); break;
    case 'k': calibrateStepSign(true); break;
    case 'q': snapTest(v > 0 ? (uint8_t)v : 3); break;
    case 'w': sweepPhases((uint8_t)v); break;
    case '4': quadTest(); break;
    case 'm': g_soft = (v != 0);
              Serial.print(F("transitions = ")); Serial.println(g_soft ? F("soft") : F("hard")); break;
    case 'n': if (v > 0) g_rampMs = v;
              Serial.print(F("ramp = ")); Serial.print(g_rampMs); Serial.println(F(" ms")); break;
    case 'c': if (v >= 50 && v <= 550) {
                g_current_mA = v;
                driver.rms_current(g_current_mA, 1.0f);
                g_csTarget = driver.irun();
              }
              Serial.print(F("current = ")); Serial.print(g_current_mA);
              Serial.print(F(" mA, CS = ")); Serial.print(g_csTarget);
              Serial.print(F(", vsense = ")); Serial.println(driver.vsense()); break;
    case 't': if (v > 0) g_moveTimeMs = v;
              Serial.print(F("move time = ")); Serial.print(g_moveTimeMs); Serial.println(F(" ms")); break;
    case 'h': if (v >= 0) g_holdMs = v;
              Serial.print(F("hold = ")); Serial.print(g_holdMs); Serial.println(F(" ms")); break;
    case 's': printStatus(); break;
    case 'x': release(); Serial.println(F("released")); break;
    case '?': printHelp(); break;
    default:  Serial.println(F("unknown, ? for help"));
  }
}

void serviceSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { cmdBuf[cmdLen] = 0; handleLine(cmdBuf); cmdLen = 0; }
    else if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = ch;
  }
}

// ------------------------------------------------------------------ setup
void setup() {
  pinMode(EN_PIN, OUTPUT);   digitalWriteFast(EN_PIN, HIGH);
  pinMode(DIR_PIN, OUTPUT);  digitalWriteFast(DIR_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT); digitalWriteFast(STEP_PIN, LOW);

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { }
  Serial.println(F("\nTMC2208 detent / park-phase diagnostic"));

  DRIVER_SERIAL.begin(UART_BAUD);
  delay(50);

  driver.begin();
  driver.pdn_disable(true);
  driver.mstep_reg_select(true);
  driver.I_scale_analog(false);
  driver.internal_Rsense(false);
  driver.toff(4);
  driver.blank_time(24);
  driver.intpol(false);
  driver.microsteps(256);
  driver.en_spreadCycle(true);
  driver.TPWMTHRS(0);
  driver.rms_current(g_current_mA, 1.0f);
  driver.TPOWERDOWN(255);
  driver.iholddelay(0);
  driver.GSTAT(0b111);

  g_csTarget = driver.irun();

  calibrateStepSign(true);
  printStatus();
  printHelp();
}

void loop() { serviceSerial(); }

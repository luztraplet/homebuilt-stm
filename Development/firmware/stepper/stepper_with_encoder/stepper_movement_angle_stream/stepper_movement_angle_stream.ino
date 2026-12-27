/* ===========================================================================
 * TMC2208 + Teensy 4.0 + AS5047U  -  angle streamer
 *
 * Streams the encoder angle while stepping (D <micros> <counts>, events as
 * E <event>). Live plot: ../angle_streaming.py. Send ? for all commands.
 *
 * A move has five parts:
 *   W <ms>   dwell after EN goes low, before stepping
 *   t <ms>   move duration, per full step
 *   h <ms>   dwell after the last microstep, before EN goes high
 *   n <ms>   current ramp duration, soft mode only
 *   d <ms>   settle before an encoder reading
 *
 * Encoder-based commands:
 *   C        calibrate the commutation reference (encoder angle against
 *            MSCNT, counting direction). Run once after any remounting.
 *   L <0|1>  pre-align: before energizing, move MSCNT to where the rotor
 *            rests, so energizing applies no torque. Needs C first.
 *   O <n>    auto park: n unit moves, each shifting the park base by the
 *            measured release jump.
 *   q <n>    snap test: n energize / release cycles at rest, prints the
 *            on and off jumps (default 3).
 *
 * Requires TMCStepper by teemuatlut.
 * ===========================================================================
 */

#include <TMCStepper.h>
#include <SPI.h>

constexpr uint8_t  EN_PIN    = 18;
constexpr uint8_t  DIR_PIN   = 16;
constexpr uint8_t  STEP_PIN  = 17;
constexpr uint8_t  ENC_CS    = 10;
#define            DRIVER_SERIAL Serial3
constexpr float    R_SENSE   = 0.11f;

TMC2208Stepper driver(&DRIVER_SERIAL, R_SENSE);

constexpr uint16_t USTEPS_PER_FULL = 256;
constexpr uint16_t MSCNT_PERIOD    = 1024;
constexpr uint8_t  MAX_SLOTS       = 4;
constexpr bool     DIR_INVERT      = false;
constexpr int32_t  ENC_COUNTS      = 16384;
constexpr uint16_t ANGLEUNC_CMD    = 0x7FFE;
constexpr uint32_t ENC_SPI_HZ      = 8000000;
constexpr float    USTEP_PER_COUNT = 6.25f;
constexpr float    NM_PER_COUNT    = 2.4414f;
constexpr float    NM_PER_USTEP    = 0.390625f;
constexpr float    PIEZO_RANGE_NM  = 700.0f;

// ---------------------------------------------------------- settings
uint16_t g_current_mA  = 350;
uint16_t g_moveTimeMs  = 60;
uint16_t g_preWaitMs   = 20;
uint16_t g_holdMs      = 150;
uint16_t g_rampMs      = 200;
uint16_t g_settleMs    = 300;
uint16_t g_avgN        = 200;
uint32_t g_samplePerUs = 500;

uint16_t g_unitStep    = 1024;
uint16_t g_parkBase    = 68;
int16_t  g_trim[MAX_SLOTS] = { 0, 0, 0, 0 };
uint16_t g_nPerMove    = 1;
uint8_t  g_slot        = 0;

bool     g_soft        = false;
bool     g_preAlign    = false;
bool     g_stream      = false;
uint8_t  g_csTarget    = 0;
bool     g_energized   = false;
int8_t   g_stepSign    = 0;

// commutation reference: encoder angle <-> MSCNT
bool     g_commCal     = false;
uint16_t g_commMscnt   = 0;
float    g_commAngle   = 0;
int8_t   g_encSign     = 0;      // +1 if counts rise for physical forward

int32_t  g_posUstep    = 0;
int32_t  g_unwrapped   = 0;
int32_t  g_zero        = 0;
int32_t  g_lastRaw     = 0;
elapsedMicros g_sinceSample;

inline uint8_t nSlots() { return (uint8_t)(MSCNT_PERIOD / g_unitStep); }

// ---------------------------------------------------------- step ISR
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

// ------------------------------------------------------------ encoder
SPISettings encSettings(ENC_SPI_HZ, MSBFIRST, SPI_MODE1);

uint16_t encXfer(uint16_t frame) {
  SPI.beginTransaction(encSettings);
  digitalWriteFast(ENC_CS, LOW);
  __asm__ volatile("nop\nnop\nnop\nnop");
  uint16_t r = SPI.transfer16(frame);
  digitalWriteFast(ENC_CS, HIGH);
  SPI.endTransaction();
  return r;
}

inline int32_t encReadFast() { return encXfer(ANGLEUNC_CMD) & 0x3FFF; }

int32_t encWrap(int32_t d) {
  d %= ENC_COUNTS;
  if (d >  ENC_COUNTS / 2) d -= ENC_COUNTS;
  if (d < -ENC_COUNTS / 2) d += ENC_COUNTS;
  return d;
}

void event(const char *name) { Serial.print(F("E ")); Serial.println(name); }

void sampleTick() {
  if (g_sinceSample < g_samplePerUs) return;
  g_sinceSample -= g_samplePerUs;
  int32_t raw = encReadFast();
  g_unwrapped += encWrap(raw - g_lastRaw);
  g_lastRaw = raw;
  if (g_stream && Serial.availableForWrite() > 40) {
    Serial.print('D'); Serial.print(' ');
    Serial.print(micros()); Serial.print(' ');
    Serial.println(g_unwrapped - g_zero);
  }
}

void sampleDelay(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) sampleTick();
}

// Sample for ms while tracking the excursion. Returns peak-to-peak in counts
// through ppOut, and the final value as the return.
float sampleWindow(uint32_t ms, float *ppOut) {
  uint32_t t0 = millis();
  float mn = 1e9f, mx = -1e9f, last = 0;
  while (millis() - t0 < ms) {
    sampleTick();
    last = (float)(g_unwrapped - g_zero);
    if (last < mn) mn = last;
    if (last > mx) mx = last;
  }
  if (ppOut) *ppOut = (mx > mn) ? (mx - mn) : 0.0f;
  return last;
}

float encAverage(uint16_t n) {
  double acc = 0;
  for (uint16_t i = 0; i < n; i++) {
    int32_t raw = encReadFast();
    g_unwrapped += encWrap(raw - g_lastRaw);
    g_lastRaw = raw;
    acc += g_unwrapped;
    delayMicroseconds(40);
    sampleTick();
  }
  return (float)(acc / n) - g_zero;
}

void encDiagnostics() {
  auto rd = [](uint16_t addr) -> uint16_t {
    uint16_t cmd = 0x4000 | (addr & 0x3FFF);
    uint16_t v = cmd; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    if (v & 1) cmd |= 0x8000;
    encXfer(cmd);
    return encXfer(0xFFFF) & 0x3FFF;
  };
  uint16_t diaagc = rd(0x3FFC);
  uint16_t e1 = rd(0x0001);
  uint16_t e2 = rd(0x0001);        // ERRFL is clear on read
  Serial.print(F("# AGC ")); Serial.print(diaagc & 0xFF);
  Serial.print(F("  MAGH ")); Serial.print((diaagc >> 10) & 1);
  Serial.print(F("  MAGL ")); Serial.print((diaagc >> 11) & 1);
  Serial.print(F("  COF "));  Serial.print((diaagc >> 9) & 1);
  Serial.print(F("  LF "));   Serial.print((diaagc >> 8) & 1);
  Serial.print(F("  ERRFL 0x")); Serial.print(e1, HEX);
  Serial.print(F(" then 0x")); Serial.println(e2, HEX);
  if (e2) Serial.println(F("# ERRFL still set on the second read - persistent SPI fault"));
  if ((diaagc & 0xFF) < 30 || (diaagc & 0xFF) > 225)
    Serial.println(F("# AGC railed - air gap is wrong"));
}

// ------------------------------------------------------- driver plumbing
int16_t mscntDelta(uint16_t a, uint16_t b) {
  int32_t d = ((int32_t)b - (int32_t)a) % MSCNT_PERIOD;
  if (d < 0) d += MSCNT_PERIOD;
  if (d > MSCNT_PERIOD / 2) d -= MSCNT_PERIOD;
  return (int16_t)d;
}

void setCS(uint8_t cs) { driver.irun(cs); driver.ihold(cs); }

void energize() {
  if (g_energized) return;
  event("ENERGIZE");
  if (g_soft) {
    setCS(0); digitalWriteFast(EN_PIN, LOW); sampleDelay(5);
    uint16_t per = max(1, g_rampMs / max(1, (int)g_csTarget));
    for (uint8_t cs = 1; cs <= g_csTarget; cs++) { setCS(cs); sampleDelay(per); }
    sampleDelay(g_preWaitMs);
  } else {
    setCS(g_csTarget); digitalWriteFast(EN_PIN, LOW); sampleDelay(g_preWaitMs);
  }
  g_energized = true;
  event("ENERGIZED");
}

void release() {
  if (!g_energized) return;
  event("RELEASE");
  if (g_soft) {
    uint16_t per = max(1, g_rampMs / max(1, (int)g_csTarget));
    for (int cs = g_csTarget; cs >= 0; cs--) { setCS((uint8_t)cs); sampleDelay(per); }
    digitalWriteFast(EN_PIN, HIGH); setCS(g_csTarget);
  } else {
    digitalWriteFast(EN_PIN, HIGH);
  }
  g_energized = false;
  event("RELEASED");
}

void pulseRaw(uint16_t n, bool fwd) {
  digitalWriteFast(DIR_PIN, (fwd != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);
  for (uint16_t i = 0; i < n; i++) {
    digitalWriteFast(STEP_PIN, HIGH); delayMicroseconds(2);
    digitalWriteFast(STEP_PIN, LOW);  delayMicroseconds(500);
  }
}

// Change MSCNT by d without energizing. Only valid if the sequencer counts
// pulses while EN is high, which calibrateStepSign checks.
bool slewMscnt(int16_t d) {
  if (!d) return true;
  uint16_t before = driver.MSCNT();
  pulseRaw(abs(d), ((d > 0) == (g_stepSign > 0)));
  int16_t got = mscntDelta(before, driver.MSCNT());
  return got == d;
}

void calibrateStepSign() {
  const uint16_t N = 8;
  uint16_t a = driver.MSCNT();
  pulseRaw(N, true);
  int16_t d = mscntDelta(a, driver.MSCNT());
  bool usedPower = false;
  if (d == 0) {
    energize(); a = driver.MSCNT(); pulseRaw(N, true);
    d = mscntDelta(a, driver.MSCNT()); usedPower = true;
  }
  pulseRaw(N, false);
  if (usedPower) { sampleDelay(g_holdMs); release(); }
  g_stepSign = (d > 0) ? +1 : (d < 0 ? -1 : 0);
  Serial.print(F("# direction: forward pulse -> MSCNT "));
  Serial.println(g_stepSign == 0 ? F("NO RESPONSE") : (g_stepSign > 0 ? F("UP") : F("DOWN")));
  if (usedPower)
    Serial.println(F("# note: sequencer ignores pulses when released, pre-align unavailable"));
}

void moveMicrosteps(int32_t usteps, uint32_t timeMs) {
  if (usteps == 0) return;
  digitalWriteFast(DIR_PIN, ((usteps > 0) != DIR_INVERT) ? HIGH : LOW);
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

  event("MOVE_START");
  stepTimer.begin(stepISR, TICK_US);
  while (mv_running) sampleTick();
  stepTimer.end();
  event("MOVE_END");

  sampleDelay(g_holdMs);
  if (wasOff) release();
}

void moveMscntBy(int32_t delta, uint32_t timeMs) {
  if (delta == 0) return;
  bool fwd = ((delta > 0) == (g_stepSign > 0));
  moveMicrosteps(fwd ? labs(delta) : -labs(delta), timeMs);
}

// ============================ park slots =================================
uint16_t parkFor(uint8_t k) {
  int32_t v = (int32_t)g_parkBase + (int32_t)k * g_unitStep + g_trim[k];
  v %= MSCNT_PERIOD;
  if (v < 0) v += MSCNT_PERIOD;
  return (uint16_t)v;
}

uint32_t moveTimeFor(int32_t usteps) {
  uint32_t t = (uint32_t)g_moveTimeMs * (uint32_t)labs(usteps) / USTEPS_PER_FULL;
  return max<uint32_t>(20, t);
}

void reportPosition() {
  uint16_t m = driver.MSCNT();
  int16_t err = mscntDelta(parkFor(g_slot), m);
  Serial.print(F("# MSCNT ")); Serial.print(m);
  Serial.print(F("  slot ")); Serial.print(g_slot);
  Serial.print(F("/")); Serial.print(nSlots());
  Serial.print(F("  park ")); Serial.print(parkFor(g_slot));
  Serial.print(F("  offset ")); Serial.print(err);
  Serial.print(F("  pos ")); Serial.print(g_posUstep);
  Serial.print(F(" ustep = ")); Serial.print(g_posUstep * NM_PER_USTEP / 1000.0f, 4);
  Serial.println(F(" um at tip"));
}

int32_t plannedDelta(int8_t dir, uint16_t nUnits, uint8_t *k2out) {
  uint16_t cur = driver.MSCNT();
  int8_t   ds  = (dir > 0) ? g_stepSign : -g_stepSign;
  int32_t nominal = (int32_t)ds * (int32_t)nUnits * (int32_t)g_unitStep;
  int16_t ns = nSlots();
  int32_t k2 = ((int32_t)g_slot + (int32_t)ds * (int32_t)nUnits) % ns;
  if (k2 < 0) k2 += ns;
  int32_t landing = ((int32_t)cur + nominal) % MSCNT_PERIOD;
  if (landing < 0) landing += MSCNT_PERIOD;
  int16_t corr = mscntDelta((uint16_t)landing, parkFor((uint8_t)k2));
  if (k2out) *k2out = (uint8_t)k2;
  return nominal + corr;
}

// ====================== commutation reference ============================
void calibrateCommutation() {
  Serial.println(F("# commutation calibration"));
  energize(); sampleDelay(g_settleMs);
  float a1 = encAverage(g_avgN);
  uint16_t m1 = driver.MSCNT();

  moveMicrosteps(+256, moveTimeFor(256));       // one full step, physical fwd
  sampleDelay(g_settleMs);
  float a2 = encAverage(g_avgN);

  float d = a2 - a1;
  g_encSign = (d > 0) ? +1 : -1;
  Serial.print(F("# 256 microsteps forward moved the encoder "));
  Serial.print(d, 1); Serial.print(F(" counts (expect ~"));
  Serial.print(256.0f / USTEP_PER_COUNT, 1); Serial.println(F(")"));
  Serial.print(F("# encSign ")); Serial.println(g_encSign);
  if (fabsf(fabsf(d) - 256.0f / USTEP_PER_COUNT) > 8.0f)
    Serial.println(F("# WARNING: magnitude is off, check the encoder mounting"));

  moveMicrosteps(-256, moveTimeFor(256));       // back where we started
  sampleDelay(g_settleMs);
  g_commAngle = encAverage(g_avgN);
  g_commMscnt = driver.MSCNT();
  g_commCal = true;
  release();
  Serial.print(F("# reference: MSCNT ")); Serial.print(g_commMscnt);
  Serial.print(F(" at angle ")); Serial.println(g_commAngle, 1);
}

// Slew MSCNT to wherever the rotor is actually resting, driver still off.
bool preAlignMscnt() {
  if (!g_commCal) { Serial.println(F("# run C first")); return false; }
  if (g_energized) return false;
  float a = encAverage(g_avgN);
  int32_t want = (int32_t)g_commMscnt
               + (int32_t)lroundf((float)g_stepSign * (float)g_encSign
                                  * (a - g_commAngle) * USTEP_PER_COUNT);
  want %= MSCNT_PERIOD;
  if (want < 0) want += MSCNT_PERIOD;
  int16_t d = mscntDelta(driver.MSCNT(), (uint16_t)want);
  if (!d) return true;
  bool ok = slewMscnt(d);
  event("PREALIGN");
  if (!ok) Serial.println(F("# pre-align failed, sequencer did not follow"));
  return ok;
}

void unitMove(int8_t dir, uint16_t nUnits) {
  if (g_stepSign == 0) { Serial.println(F("# run k first")); return; }
  if (nUnits == 0) nUnits = 1;
  if (g_preAlign && !g_energized) preAlignMscnt();
  uint8_t k2;
  int32_t d = plannedDelta(dir, nUnits, &k2);
  moveMicrosteps((d > 0) == (g_stepSign > 0) ? labs(d) : -labs(d), moveTimeFor(d));
  g_posUstep += (dir > 0 ? labs(d) : -labs(d));
  g_slot = k2;
  reportPosition();
}

void gotoNearestPark() {
  int16_t d = mscntDelta(driver.MSCNT(), parkFor(g_slot));
  if (d) { moveMscntBy(d, moveTimeFor(d)); g_posUstep += (g_stepSign > 0 ? d : -d); }
  reportPosition();
}

void printParks() {
  Serial.print(F("# unit step ")); Serial.print(g_unitStep);
  Serial.print(F(" microsteps = ")); Serial.print(g_unitStep * NM_PER_USTEP, 0);
  Serial.println(F(" nm at tip"));
  Serial.print(F("# park base ")); Serial.print(g_parkBase);
  Serial.print(F(",  ")); Serial.print(nSlots()); Serial.println(F(" slot(s):"));
  for (uint8_t k = 0; k < nSlots(); k++) {
    Serial.print(F("#   slot ")); Serial.print(k);
    Serial.print(F(" -> MSCNT ")); Serial.print(parkFor(k));
    Serial.print(F("  (trim ")); Serial.print(g_trim[k]); Serial.println(F(")"));
  }
  Serial.print(F("# ")); Serial.print(g_nPerMove);
  Serial.print(F(" unit step(s) per move = "));
  Serial.print((uint32_t)g_nPerMove * g_unitStep); Serial.print(F(" microsteps = "));
  Serial.print(g_nPerMove * g_unitStep * NM_PER_USTEP, 0); Serial.println(F(" nm"));
}

void setUnitStep(uint16_t u) {
  if (u != 1024 && u != 512 && u != 256) {
    Serial.println(F("# unit step must be 1024, 512 or 256"));
    return;
  }
  g_unitStep = u;
  for (uint8_t k = 0; k < MAX_SLOTS; k++) g_trim[k] = 0;
  g_slot = 0;
  Serial.println(F("# trims reset, slot index reset"));
  printParks();
  reportPosition();
}

// ====================== transitions and auto park ========================
// One full cycle with both transitions measured. Returns the release jump
// in MSCNT-equivalent microsteps through jumpOut.
void oneCycleMeasured(int8_t dir, float *onJump, float *onRing,
                      float *offJump, float *offRing, int32_t *jumpMscnt) {
  release(); sampleDelay(g_settleMs);
  float rest = encAverage(g_avgN);

  if (g_preAlign) preAlignMscnt();

  uint8_t k2;
  int32_t d = plannedDelta(dir, g_nPerMove, &k2);

  // energize, watching the transient
  energize();
  float ring1 = 0;
  sampleWindow(g_settleMs, &ring1);
  float powered0 = encAverage(g_avgN);

  // the move itself, staying energized afterwards
  moveMicrosteps((d > 0) == (g_stepSign > 0) ? labs(d) : -labs(d), moveTimeFor(d));
  g_posUstep += (dir > 0 ? labs(d) : -labs(d));
  g_slot = k2;
  sampleDelay(g_settleMs);
  float powered1 = encAverage(g_avgN);

  // release, watching the transient
  release();
  float ring2 = 0;
  sampleWindow(g_settleMs, &ring2);
  float rest1 = encAverage(g_avgN);

  if (onJump)  *onJump  = (powered0 - rest)   * USTEP_PER_COUNT;
  if (onRing)  *onRing  = ring1               * USTEP_PER_COUNT;
  if (offJump) *offJump = (rest1 - powered1)  * USTEP_PER_COUNT;
  if (offRing) *offRing = ring2               * USTEP_PER_COUNT;
  if (jumpMscnt)
    *jumpMscnt = lroundf((float)g_stepSign * (float)g_encSign
                         * (rest1 - powered1) * USTEP_PER_COUNT);
}

void transitionAudit(uint8_t n) {
  if (n == 0) n = 5;
  Serial.println(F("# transition audit, microsteps"));
  Serial.println(F("#  i   on-jump  on-ring   off-jump  off-ring"));
  for (uint8_t i = 0; i < n; i++) {
    float a, b, c, e;
    oneCycleMeasured(+1, &a, &b, &c, &e, nullptr);
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(a, 1);
    Serial.print('\t'); Serial.print(b, 1);
    Serial.print('\t'); Serial.print(c, 1);
    Serial.print('\t'); Serial.println(e, 1);
  }
  Serial.println(F("# on-jump and off-jump should be equal and opposite once"));
  Serial.println(F("# the park is right; ring is peak to peak during settle."));
}

void autoPark(uint8_t iters) {
  if (iters == 0) iters = 5;
  if (g_encSign == 0) { Serial.println(F("# run C first, encSign unknown")); return; }
  Serial.println(F("# auto park - shifting the park base by the release jump"));
  Serial.println(F("#  i   off-jump_ustep   new park base"));
  for (uint8_t i = 0; i < iters; i++) {
    float a, b, c, e; int32_t dm;
    oneCycleMeasured(+1, &a, &b, &c, &e, &dm);
    int32_t nb = ((int32_t)g_parkBase + dm) % MSCNT_PERIOD;
    if (nb < 0) nb += MSCNT_PERIOD;
    g_parkBase = (uint16_t)nb;
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(c, 1);
    Serial.print('\t'); Serial.println(g_parkBase);
    if (fabsf(c) < 5.0f) { Serial.println(F("# converged")); break; }
  }
  printParks();
  Serial.println(F("# this park is valid for the FORWARD direction only"));
}

// ------------------------------------------------------------ measurements
void snapTest(uint8_t cycles) {
  if (cycles == 0) cycles = 3;
  Serial.print(F("# snap test at MSCNT ")); Serial.println(driver.MSCNT());
  Serial.println(F("#  n   on-jump   off-jump   drift    [microsteps]"));
  release(); sampleDelay(g_settleMs);
  float base = encAverage(g_avgN);
  for (uint8_t i = 0; i < cycles; i++) {
    float r0 = encAverage(g_avgN);
    energize(); sampleDelay(g_settleMs);
    float p1 = encAverage(g_avgN);
    release();  sampleDelay(g_settleMs);
    float r1 = encAverage(g_avgN);
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print(F("   ")); Serial.print((p1 - r0) * USTEP_PER_COUNT, 1);
    Serial.print(F("      ")); Serial.print((r1 - p1) * USTEP_PER_COUNT, 1);
    Serial.print(F("      ")); Serial.println((r1 - base) * USTEP_PER_COUNT, 1);
  }
}

void detentMap(uint16_t inc) {
  if (inc < 8) inc = 32;
  if (g_stepSign == 0) { Serial.println(F("# run k first")); return; }
  Serial.println(F("# MSCNT  powered   released   jump_ustep   jump_nm"));
  moveMscntBy(mscntDelta(driver.MSCNT(), 0), moveTimeFor(MSCNT_PERIOD / 2));
  for (uint32_t p = 0; p < MSCNT_PERIOD; p += inc) {
    if (p) moveMscntBy(g_stepSign > 0 ? (int32_t)inc : -(int32_t)inc, moveTimeFor(inc));
    energize(); sampleDelay(g_settleMs);
    float pw = encAverage(g_avgN);
    release();  sampleDelay(g_settleMs);
    float rl = encAverage(g_avgN);
    float jump = rl - pw;
    Serial.print(F("# ")); Serial.print(driver.MSCNT()); Serial.print('\t');
    Serial.print(pw, 1); Serial.print('\t');
    Serial.print(rl, 1); Serial.print('\t');
    Serial.print(jump * USTEP_PER_COUNT, 1); Serial.print('\t');
    Serial.println(jump * NM_PER_COUNT, 1);
  }
}

void stepRun(uint16_t n) {
  if (n == 0) n = 20;
  int32_t nominal = (int32_t)g_nPerMove * g_unitStep;
  Serial.print(F("# step run: ")); Serial.print(n);
  Serial.print(F(" moves of ")); Serial.print(nominal);
  Serial.print(F(" microsteps (")); Serial.print(nominal * NM_PER_USTEP, 0);
  Serial.println(F(" nm nominal)"));
  Serial.println(F("#  i   advance_ustep   advance_nm   error_ustep"));

  release(); sampleDelay(g_settleMs);
  float prev = encAverage(g_avgN);
  float mn = 1e9f, mx = -1e9f;
  double sum = 0, sum2 = 0;

  for (uint16_t i = 0; i < n; i++) {
    if (g_preAlign && !g_energized) preAlignMscnt();
    uint8_t k2;
    int32_t d = plannedDelta(+1, g_nPerMove, &k2);
    moveMicrosteps((d > 0) == (g_stepSign > 0) ? labs(d) : -labs(d), moveTimeFor(d));
    g_posUstep += labs(d); g_slot = k2;
    release(); sampleDelay(g_settleMs);
    float now = encAverage(g_avgN);
    float adv = fabsf((now - prev)) * USTEP_PER_COUNT;
    prev = now;
    sum += adv; sum2 += (double)adv * adv;
    if (adv < mn) mn = adv;
    if (adv > mx) mx = adv;
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(adv, 1);
    Serial.print('\t'); Serial.print(adv * NM_PER_USTEP, 1);
    Serial.print('\t'); Serial.println(adv - (float)nominal, 1);
  }

  float mean = (float)(sum / n);
  float var  = (float)(sum2 / n) - mean * mean;
  float sd   = var > 0 ? sqrtf(var) : 0.0f;
  Serial.println(F("#"));
  Serial.print(F("# mean ")); Serial.print(mean, 1);
  Serial.print(F(" ustep = ")); Serial.print(mean * NM_PER_USTEP, 1); Serial.println(F(" nm"));
  Serial.print(F("# sd   ")); Serial.print(sd, 1);
  Serial.print(F(" ustep = ")); Serial.print(sd * NM_PER_USTEP, 1); Serial.println(F(" nm"));
  Serial.print(F("# min  ")); Serial.print(mn, 1);
  Serial.print(F(" ustep = ")); Serial.print(mn * NM_PER_USTEP, 1); Serial.println(F(" nm"));
  Serial.print(F("# MAX  ")); Serial.print(mx, 1);
  Serial.print(F(" ustep = ")); Serial.print(mx * NM_PER_USTEP, 1); Serial.println(F(" nm"));
  Serial.print(F("# worst case uses ")); Serial.print(100.0f * mx * NM_PER_USTEP / PIEZO_RANGE_NM, 0);
  Serial.print(F("% of ")); Serial.print(PIEZO_RANGE_NM, 0); Serial.println(F(" nm piezo range"));
  if (mn <= 0.0f) Serial.println(F("# WARNING: a move made no forward progress"));
  if (mx > 1.6f * nominal) Serial.println(F("# WARNING: a move overshot toward the next detent"));
}

void outAndBack(uint16_t n) {
  if (n == 0) n = 10;
  float nominal = (float)n * g_nPerMove * g_unitStep;
  release(); sampleDelay(g_settleMs);
  float start = encAverage(g_avgN);
  for (uint16_t i = 0; i < n; i++) unitMove(+1, g_nPerMove);
  release(); sampleDelay(g_settleMs);
  float far = encAverage(g_avgN);
  for (uint16_t i = 0; i < n; i++) unitMove(-1, g_nPerMove);
  release(); sampleDelay(g_settleMs);
  float back = encAverage(g_avgN);
  Serial.print(F("# nominal  ")); Serial.print(nominal, 0); Serial.println(F(" ustep"));
  Serial.print(F("# outward  ")); Serial.print(fabsf(far - start) * USTEP_PER_COUNT, 1); Serial.println(F(" ustep"));
  Serial.print(F("# closure  ")); Serial.print((back - start) * USTEP_PER_COUNT, 1);
  Serial.print(F(" ustep = ")); Serial.print((back - start) * USTEP_PER_COUNT * NM_PER_USTEP, 1);
  Serial.println(F(" nm at the tip"));
}

// ---------------------------------------------------------------- reports
void printStatus() {
  Serial.print(F("# driver UART ")); Serial.print(driver.test_connection() == 0 ? F("ok") : F("FAIL"));
  Serial.print(F("  stepSign ")); Serial.print(g_stepSign);
  Serial.print(F("  encSign ")); Serial.print(g_encSign);
  Serial.print(F("  CS ")); Serial.print(driver.cs_actual());
  Serial.print(F("  current ")); Serial.print(g_current_mA); Serial.println(F(" mA"));
  printParks();
  reportPosition();
  Serial.print(F("# pre-wait ")); Serial.print(g_preWaitMs);
  Serial.print(F("  move ")); Serial.print(g_moveTimeMs);
  Serial.print(F("/fullstep  hold ")); Serial.print(g_holdMs);
  Serial.print(F("  settle ")); Serial.print(g_settleMs);
  Serial.print(F("  ramp ")); Serial.print(g_rampMs);
  Serial.print(F(" ms  ")); Serial.println(g_soft ? F("soft") : F("hard"));
  Serial.print(F("# pre-align ")); Serial.print(g_preAlign ? F("on") : F("off"));
  Serial.print(F("  commutation ")); Serial.println(g_commCal ? F("calibrated") : F("NOT calibrated"));
  Serial.print(F("# sample ")); Serial.print(1000000UL / g_samplePerUs);
  Serial.print(F(" Hz  avg ")); Serial.print(g_avgN);
  Serial.print(F("  stream ")); Serial.print(g_stream ? F("on") : F("off"));
  Serial.print(F("  energized ")); Serial.println(g_energized ? F("yes") : F("no"));
  encDiagnostics();
}

void printHelp() {
  Serial.println(F("# transitions:"));
  Serial.println(F("#   C          calibrate commutation reference (run first)"));
  Serial.println(F("#   L <0|1>    pre-align MSCNT to the rotor before energizing"));
  Serial.println(F("#   O <n>      auto park: n moves, park chases the release jump"));
  Serial.println(F("#   Q <n>      transition audit: jumps and ringing"));
  Serial.println(F("#   W <ms>     dwell after EN low, before stepping"));
  Serial.println(F("#   h <ms>     dwell after the move, before EN high"));
  Serial.println(F("#   m <0|1>    hard / soft current ramp    n <ms> ramp length"));
  Serial.println(F("# unit step and parking:"));
  Serial.println(F("#   U <n> 1024|512|256   P <n> park base   T <k> <d> trim"));
  Serial.println(F("#   N <n> units per move   + -   g park   p pos   r zero"));
  Serial.println(F("# measurements:"));
  Serial.println(F("#   q <n> snap  M <inc> map  X <n> run  Y <n> out+back  a angle"));
  Serial.println(F("# motion and driver:"));
  Serial.println(F("#   j <x> jog  G <n> goto MSCNT  w <0|1> power  k dir cal"));
  Serial.println(F("#   c <mA>  t <ms>/fullstep  d <ms> settle"));
  Serial.println(F("# stream:"));
  Serial.println(F("#   V <0|1>  f <Hz>  A <n> avg  Z zero  e enc  s status"));
}

// ---------------------------------------------------------------- parsing
char cmdBuf[48]; uint8_t cmdLen = 0;

void handleLine(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;
  char c = *line++;
  char *rest = line;
  long v = strtol(rest, &rest, 10);

  switch (c) {
    case 'C': calibrateCommutation(); break;
    case 'L': g_preAlign = (v != 0);
              Serial.print(F("# pre-align ")); Serial.println(g_preAlign ? F("on") : F("off"));
              if (g_preAlign && !g_commCal) Serial.println(F("# run C first")); break;
    case 'O': autoPark((uint8_t)v); break;
    case 'Q': transitionAudit((uint8_t)v); break;
    case 'W': if (v >= 0 && v <= 5000) g_preWaitMs = v;
              Serial.print(F("# pre-wait ")); Serial.println(g_preWaitMs); break;

    case 'U': setUnitStep((uint16_t)v); break;
    case 'P': if (v >= 0 && v < MSCNT_PERIOD) { g_parkBase = (uint16_t)v; printParks(); gotoNearestPark(); }
              else Serial.println(F("# 0..1023")); break;
    case 'T': {
      long d = strtol(rest, nullptr, 10);
      if (v >= 0 && v < nSlots()) {
        g_trim[v] = (int16_t)d;
        Serial.print(F("# slot ")); Serial.print(v);
        Serial.print(F(" -> MSCNT ")); Serial.println(parkFor((uint8_t)v));
        gotoNearestPark();
      } else Serial.println(F("# slot out of range"));
      break;
    }
    case 'N': if (v >= 1 && v <= 500) g_nPerMove = (uint16_t)v; printParks(); break;
    case '+': unitMove(+1, g_nPerMove); break;
    case '-': unitMove(-1, g_nPerMove); break;
    case 'g': gotoNearestPark(); break;
    case 'p': reportPosition(); break;
    case 'r': g_posUstep = 0; Serial.println(F("# zeroed")); break;

    case 'q': snapTest((uint8_t)v); break;
    case 'M': detentMap((uint16_t)v); break;
    case 'X': stepRun((uint16_t)v); break;
    case 'Y': outAndBack((uint16_t)v); break;
    case 'a': {
      float a = encAverage(g_avgN);
      Serial.print(F("# ")); Serial.print(a, 2); Serial.print(F(" counts   "));
      Serial.print(a * 360.0f / ENC_COUNTS, 4); Serial.print(F(" deg   "));
      Serial.print(a * USTEP_PER_COUNT, 1); Serial.println(F(" ustep"));
      break;
    }

    case 'j': moveMicrosteps((int32_t)v, moveTimeFor((int32_t)v));
              g_posUstep += (int32_t)v; reportPosition(); break;
    case 'G': if (v >= 0 && v < MSCNT_PERIOD) {
                int16_t d = mscntDelta(driver.MSCNT(), (uint16_t)v);
                moveMscntBy(d, moveTimeFor(d));
                g_posUstep += (g_stepSign > 0 ? d : -d);
                reportPosition();
              } break;
    case 'w': if (v) energize(); else release(); break;
    case 'k': calibrateStepSign(); break;

    case 'c': if (v >= 50 && v <= 550) { g_current_mA = v; driver.rms_current(v, 1.0f); g_csTarget = driver.irun(); }
              Serial.print(F("# current ")); Serial.print(g_current_mA);
              Serial.print(F(" mA  CS ")); Serial.println(g_csTarget); break;
    case 't': if (v > 0) g_moveTimeMs = v; Serial.print(F("# move ")); Serial.println(g_moveTimeMs); break;
    case 'h': if (v >= 0) g_holdMs = v;    Serial.print(F("# hold ")); Serial.println(g_holdMs); break;
    case 'd': if (v >= 0) g_settleMs = v;  Serial.print(F("# settle ")); Serial.println(g_settleMs); break;
    case 'n': if (v > 0) g_rampMs = v;     Serial.print(F("# ramp ")); Serial.println(g_rampMs); break;
    case 'm': g_soft = (v != 0); Serial.println(g_soft ? F("# soft") : F("# hard")); break;

    case 'V': g_stream = (v != 0);
              Serial.print(F("# stream ")); Serial.println(g_stream ? F("on") : F("off")); break;
    case 'f': if (v >= 50 && v <= 4000) g_samplePerUs = 1000000UL / v;
              Serial.print(F("# sample ")); Serial.println(1000000UL / g_samplePerUs); break;
    case 'A': if (v >= 1 && v <= 2000) g_avgN = (uint16_t)v;
              Serial.print(F("# average ")); Serial.println(g_avgN); break;
    case 'Z': g_zero = g_unwrapped; Serial.println(F("# zeroed")); break;
    case 'e': encDiagnostics(); break;
    case 's': printStatus(); break;
    case '?': printHelp(); break;
    default:  Serial.println(F("# unknown, ? for help"));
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
  pinMode(ENC_CS, OUTPUT);   digitalWriteFast(ENC_CS, HIGH);

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { }

  SPI.begin();
  DRIVER_SERIAL.begin(115200);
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

  for (uint8_t i = 0; i < 4; i++) { encReadFast(); delayMicroseconds(100); }
  g_lastRaw = encReadFast();
  g_unwrapped = g_lastRaw;
  g_zero = g_unwrapped;

  Serial.println(F("# TMC2208 + AS5047U angle streamer"));
  calibrateStepSign();
  printStatus();
  printHelp();
}

void loop() {
  sampleTick();
  serviceSerial();
}

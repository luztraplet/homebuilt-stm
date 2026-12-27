/* ===========================================================================
 * STM Z coarse approach  -  Teensy 4.0 + TMC2208 + AS5047U
 * Open-loop stepping in QUAD or DOUBLE units with fixed park positions,
 * read back by the AS5047U encoder on the motor shaft. encSign is learned
 * from the first move.
 *
 * Hardware
 *   EN 18, DIR 16, STEP 17, driver UART on Serial3 (14 TX via 1k, 15 RX)
 *   Encoder SPI0: CS 10, MOSI 11, MISO 12, SCK 13
 *   Motor 14HR05-0504S, 0.9 deg, 0.5 A/phase, 17 ohm, 6.5 mH
 *   0.2 mm pitch screw, 5:1 reduction -> 100 nm at the tip per full step
 *
 * Step modes
 *   QUAD   1024 microsteps = 4 full steps = 400 nm   1 park slot
 *   DOUBLE  512 microsteps = 2 full steps = 200 nm   2 park slots
 *   Park bases are per mode: QUAD 169, DOUBLE 50. P sets the active one.
 *   Trims are per mode and per slot, and are what O writes.
 *
 * Backlash: reversing costs 5 to 7 unit steps in the coupler before the
 * screw turns. The approach is one direction only; reversals get a warning.
 *
 * Streaming protocol (live plot: Development/firmware/stepper/
 * stepper_with_encoder/angle_streaming.py):
 *   D <micros> <counts>   E <event>   # <text>
 * Streaming is off at boot; the plotter turns it on.
 *
 * Scale: 1 encoder count = 6.25 microsteps = 2.441 nm at the tip
 *        1 full step = 256 microsteps = 40.96 counts = 100 nm
 *
 * Requires TMCStepper by teemuatlut.
 * ===========================================================================
 */

#include <TMCStepper.h>
#include <SPI.h>
#include <EEPROM.h>

// ------------------------------------------------------------- hardware
constexpr uint8_t  EN_PIN    = 18;
constexpr uint8_t  DIR_PIN   = 16;
constexpr uint8_t  STEP_PIN  = 17;
constexpr uint8_t  ENC_CS    = 10;
#define            DRIVER_SERIAL Serial3
constexpr float    R_SENSE   = 0.11f;

TMC2208Stepper driver(&DRIVER_SERIAL, R_SENSE);

// ------------------------------------------------------------ constants
constexpr uint16_t USTEPS_PER_FULL = 256;
constexpr uint16_t MSCNT_PERIOD    = 1024;
constexpr uint8_t  MAX_SLOTS       = 2;
constexpr uint16_t UNIT_QUAD       = 1024;
constexpr uint16_t UNIT_DOUBLE     = 512;
constexpr bool     DIR_INVERT      = false;

constexpr int32_t  ENC_COUNTS      = 16384;
constexpr uint16_t ANGLEUNC_CMD    = 0x7FFE;
constexpr uint32_t ENC_SPI_HZ      = 8000000;
constexpr float    USTEP_PER_COUNT = 6.25f;
constexpr float    NM_PER_USTEP    = 0.390625f;
constexpr float    PIEZO_RANGE_NM  = 700.0f;

// ------------------------------------------------------------- settings
uint16_t g_current_mA  = 350;
uint16_t g_moveTimeMs  = 60;       // per full step
uint16_t g_preWaitMs   = 20;
uint16_t g_holdMs      = 20;
uint16_t g_settleMs    = 20;
uint16_t g_rampMs      = 20;
uint16_t g_avgN        = 200;
uint32_t g_samplePerUs = 500;
bool     g_soft        = true;

uint8_t  g_mode        = 0;                    // 0 = QUAD, 1 = DOUBLE
uint16_t g_parkBase[2] = { 169, 50 };
int16_t  g_trim[2][MAX_SLOTS] = { { 0, 0 }, { 0, 0 } };
uint16_t g_nPerMove    = 1;
uint8_t  g_slot        = 0;

uint8_t  g_csTarget    = 0;
bool     g_energized   = false;
int8_t   g_stepSign    = 0;
int8_t   g_encSign     = 0;        // learned on the first sizeable move
int8_t   g_lastDir     = 0;

int32_t  g_posUstep    = 0;
int32_t  g_unwrapped   = 0;
int32_t  g_zero        = 0;
int32_t  g_lastRaw     = 0;
bool     g_stream      = false;
elapsedMicros g_sinceSample;

inline uint16_t unitStep() { return (g_mode == 0) ? UNIT_QUAD : UNIT_DOUBLE; }
inline uint8_t  nSlots()   { return (uint8_t)(MSCNT_PERIOD / unitStep()); }
inline const __FlashStringHelper *modeName() {
  return (g_mode == 0) ? F("QUAD 1024") : F("DOUBLE 512");
}

// ------------------------------------------------------------- step ISR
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
  float s = u - sinf(TWO_PI * u) * (1.0f / TWO_PI);      // raised cosine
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

// -------------------------------------------------------------- encoder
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

// Reads are pipelined, so repeatedly sending the ANGLEUNC command returns
// the previous frame's result: one transfer per sample, constant latency.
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

// Signed physical advance in microsteps, positive forward.
inline float advanceUstep(float fromCounts, float toCounts) {
  float s = (g_encSign != 0) ? (float)g_encSign : 1.0f;
  return (toCounts - fromCounts) * USTEP_PER_COUNT * s;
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
  uint16_t e2 = rd(0x0001);                    // ERRFL is clear on read
  Serial.print(F("# AGC ")); Serial.print(diaagc & 0xFF);
  Serial.print(F("  MAGH ")); Serial.print((diaagc >> 10) & 1);
  Serial.print(F("  MAGL ")); Serial.print((diaagc >> 11) & 1);
  Serial.print(F("  ERRFL 0x")); Serial.print(e1, HEX);
  Serial.print(F(" then 0x")); Serial.println(e2, HEX);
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

void configureDriver() {
  driver.begin();
  driver.pdn_disable(true);          // PDN is UART
  driver.mstep_reg_select(true);     // MRES from register, not the MS pins
  driver.I_scale_analog(false);      // ignore the VREF pot
  driver.internal_Rsense(false);
  driver.toff(4);
  driver.blank_time(24);
  driver.intpol(false);
  driver.microsteps(256);
  driver.en_spreadCycle(true);
  driver.TPWMTHRS(0);
  driver.rms_current(g_current_mA, 1.0f);   // IHOLD = IRUN
  driver.TPOWERDOWN(255);
  driver.iholddelay(0);
  driver.GSTAT(0b111);
  g_csTarget = driver.irun();
}

// A driver reset silently reverts to 1/8 microstepping and pot-set current,
// so this runs before every move.
void driverHealthy() {
  uint8_t g = driver.GSTAT();
  if (g & 0x01) { Serial.println(F("# GSTAT reset - reconfigured")); configureDriver(); }
  if (g & 0x02) Serial.println(F("# GSTAT DRV_ERR - overtemperature or short"));
  if (g & 0x04) Serial.println(F("# GSTAT undervoltage - check 12 V"));
  driver.GSTAT(0b111);
}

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
  Serial.print(F("# forward pulse -> MSCNT "));
  Serial.println(g_stepSign == 0 ? F("NO RESPONSE") : (g_stepSign > 0 ? F("UP") : F("DOWN")));
}

void moveMicrosteps(int32_t usteps, uint32_t timeMs) {
  if (usteps == 0) return;
  digitalWriteFast(DIR_PIN, ((usteps > 0) != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);

  // Learn which way the encoder counts, from the first move big enough to
  // be unambiguous.
  bool learn = (g_encSign == 0) && (labs(usteps) >= 128);
  float angBefore = learn ? encAverage(16) : 0.0f;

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

  if (learn) {
    float d = encAverage(16) - angBefore;
    if (fabsf(d) > 4.0f) {
      g_encSign = ((d > 0) == (usteps > 0)) ? +1 : -1;
      Serial.print(F("# encSign learned: ")); Serial.println(g_encSign);
    }
  }

  if (wasOff) release();
}

void moveMscntBy(int32_t delta, uint32_t timeMs) {
  if (delta == 0) return;
  bool fwd = ((delta > 0) == (g_stepSign > 0));
  moveMicrosteps(fwd ? labs(delta) : -labs(delta), timeMs);
}

uint32_t moveTimeFor(int32_t usteps) {
  uint32_t t = (uint32_t)g_moveTimeMs * (uint32_t)labs(usteps) / USTEPS_PER_FULL;
  return max<uint32_t>(20, t);
}

// ============================== park slots ===============================
uint16_t parkFor(uint8_t k) {
  int32_t v = (int32_t)g_parkBase[g_mode] + (int32_t)k * unitStep() + g_trim[g_mode][k];
  v %= MSCNT_PERIOD;
  if (v < 0) v += MSCNT_PERIOD;
  return (uint16_t)v;
}

void resyncSlot() {
  uint16_t m = driver.MSCNT();
  uint8_t best = 0; int16_t bestErr = 32767;
  for (uint8_t k = 0; k < nSlots(); k++) {
    int16_t e = abs(mscntDelta(parkFor(k), m));
    if (e < bestErr) { bestErr = e; best = k; }
  }
  g_slot = best;
}

void printParks() {
  Serial.print(F("# mode ")); Serial.print(modeName());
  Serial.print(F(" = ")); Serial.print(unitStep() * NM_PER_USTEP, 0);
  Serial.println(F(" nm at tip"));
  Serial.print(F("# park base ")); Serial.print(g_parkBase[g_mode]);
  Serial.print(F(",  ")); Serial.print(nSlots()); Serial.println(F(" slot(s):"));
  for (uint8_t k = 0; k < nSlots(); k++) {
    Serial.print(F("#   slot ")); Serial.print(k);
    Serial.print(F(" -> MSCNT ")); Serial.print(parkFor(k));
    Serial.print(F("  (trim ")); Serial.print(g_trim[g_mode][k]); Serial.println(F(")"));
  }
  Serial.print(F("# ")); Serial.print(g_nPerMove);
  Serial.print(F(" unit(s) per move = ")); Serial.print((uint32_t)g_nPerMove * unitStep());
  Serial.print(F(" microsteps = ")); Serial.print(g_nPerMove * unitStep() * NM_PER_USTEP, 0);
  Serial.println(F(" nm"));
}

void reportPosition() {
  uint16_t m = driver.MSCNT();
  Serial.print(F("# MSCNT ")); Serial.print(m);
  Serial.print(F("  slot ")); Serial.print(g_slot);
  Serial.print(F("/")); Serial.print(nSlots());
  Serial.print(F("  park ")); Serial.print(parkFor(g_slot));
  Serial.print(F("  offset ")); Serial.print(mscntDelta(parkFor(g_slot), m));
  Serial.print(F("  pos ")); Serial.print(g_posUstep);
  Serial.print(F(" ustep = ")); Serial.print(g_posUstep * NM_PER_USTEP / 1000.0f, 4);
  Serial.println(F(" um at tip"));
}

void setMode(uint8_t m) {
  g_mode = m;
  resyncSlot();
  printParks();
  reportPosition();
}

// ================================= moves =================================
int32_t plannedDelta(int8_t dir, uint16_t nUnits, uint8_t *k2out) {
  uint16_t cur = driver.MSCNT();
  int8_t   ds  = (dir > 0) ? g_stepSign : -g_stepSign;
  int32_t nominal = (int32_t)ds * (int32_t)nUnits * (int32_t)unitStep();
  int16_t ns = nSlots();
  int32_t k2 = ((int32_t)g_slot + (int32_t)ds * (int32_t)nUnits) % ns;
  if (k2 < 0) k2 += ns;
  int32_t landing = ((int32_t)cur + nominal) % MSCNT_PERIOD;
  if (landing < 0) landing += MSCNT_PERIOD;
  int16_t corr = mscntDelta((uint16_t)landing, parkFor((uint8_t)k2));
  if (k2out) *k2out = (uint8_t)k2;
  return nominal + corr;
}

void unitMove(int8_t dir, uint16_t nUnits, bool verbose) {
  if (g_stepSign == 0) { Serial.println(F("# direction unknown, run k")); return; }
  if (nUnits == 0) nUnits = 1;
  if (g_lastDir != 0 && dir != g_lastDir)
    Serial.println(F("# direction reversed - expect 5 to 7 units of coupler backlash"));
  g_lastDir = dir;

  driverHealthy();
  uint8_t k2;
  int32_t d = plannedDelta(dir, nUnits, &k2);
  moveMicrosteps((d > 0) == (g_stepSign > 0) ? labs(d) : -labs(d), moveTimeFor(d));
  g_posUstep += (dir > 0 ? labs(d) : -labs(d));
  g_slot = k2;
  if (verbose) reportPosition();
}

// The measurements below need to know which way the encoder counts.
void ensureEncSign() {
  if (g_encSign != 0) return;
  Serial.println(F("# learning encoder sign with one move"));
  unitMove(+1, 1, false);
}

// ============================ measurements ===============================
void oneCycleMeasured(int8_t dir, float *onJump, float *onRing,
                      float *offJump, float *offRing, int32_t *jumpMscnt) {
  release(); sampleDelay(g_settleMs + 100);
  float rest0 = encAverage(g_avgN);

  uint8_t k2;
  int32_t d = plannedDelta(dir, g_nPerMove, &k2);

  energize();
  float ring1 = 0;
  sampleWindow(g_settleMs + 100, &ring1);
  float powered0 = encAverage(g_avgN);

  moveMicrosteps((d > 0) == (g_stepSign > 0) ? labs(d) : -labs(d), moveTimeFor(d));
  g_posUstep += (dir > 0 ? labs(d) : -labs(d));
  g_slot = k2;
  sampleDelay(g_settleMs + 100);
  float powered1 = encAverage(g_avgN);

  release();
  float ring2 = 0;
  sampleWindow(g_settleMs + 100, &ring2);
  float rest1 = encAverage(g_avgN);

  if (onJump)  *onJump  = advanceUstep(rest0, powered0);
  if (onRing)  *onRing  = ring1 * USTEP_PER_COUNT;
  if (offJump) *offJump = advanceUstep(powered1, rest1);
  if (offRing) *offRing = ring2 * USTEP_PER_COUNT;
  if (jumpMscnt)
    *jumpMscnt = lroundf((float)g_stepSign * (float)g_encSign
                         * (rest1 - powered1) * USTEP_PER_COUNT);
}

void transitionAudit(uint8_t n) {
  if (n == 0) n = 5;
  ensureEncSign();
  Serial.print(F("# transition audit, microsteps, mode ")); Serial.println(modeName());
  Serial.println(F("#  i  slot  on-jump  on-ring  off-jump  off-ring"));
  for (uint8_t i = 0; i < n; i++) {
    float a, b, c, e;
    oneCycleMeasured(+1, &a, &b, &c, &e, nullptr);
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(g_slot);
    Serial.print('\t'); Serial.print(a, 1);
    Serial.print('\t'); Serial.print(b, 1);
    Serial.print('\t'); Serial.print(c, 1);
    Serial.print('\t'); Serial.println(e, 1);
  }
  Serial.println(F("# on-jump and off-jump should be small and opposite"));
}

// Each slot gets its own correction, because the shallow detent in DOUBLE
// mode is not exactly half way between the deep ones.
void autoPark(uint8_t iters) {
  ensureEncSign();
  uint8_t ns = nSlots();
  if (iters == 0) iters = 4 * ns;
  if (iters < 2 * ns) iters = 2 * ns;

  Serial.print(F("# auto park, mode ")); Serial.println(modeName());
  Serial.println(F("#  i  slot  off-jump  trim  park"));

  float recent[MAX_SLOTS];
  for (uint8_t k = 0; k < MAX_SLOTS; k++) recent[k] = 1e9f;

  for (uint8_t i = 0; i < iters; i++) {
    float a, b, c, e; int32_t dm;
    oneCycleMeasured(+1, &a, &b, &c, &e, &dm);
    uint8_t k = g_slot;
    int32_t nt = (int32_t)g_trim[g_mode][k] + dm;
    while (nt >  (int32_t)unitStep() / 2) nt -= unitStep();
    while (nt < -(int32_t)unitStep() / 2) nt += unitStep();
    g_trim[g_mode][k] = (int16_t)nt;
    recent[k] = fabsf(c);

    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(k);
    Serial.print('\t'); Serial.print(c, 1);
    Serial.print('\t'); Serial.print(g_trim[g_mode][k]);
    Serial.print('\t'); Serial.println(parkFor(k));

    bool all = true;
    for (uint8_t s = 0; s < ns; s++) if (recent[s] > 5.0f) all = false;
    if (all) { Serial.println(F("# all slots converged")); break; }
  }
  printParks();
  Serial.println(F("# forward direction only - S to store"));
}

void stepRun(uint16_t n) {
  if (n == 0) n = 10;
  ensureEncSign();
  int32_t nominal = (int32_t)g_nPerMove * unitStep();
  Serial.print(F("# step run, mode ")); Serial.print(modeName());
  Serial.print(F(", ")); Serial.print(n);
  Serial.print(F(" moves of ")); Serial.print(nominal);
  Serial.print(F(" microsteps = ")); Serial.print(nominal * NM_PER_USTEP, 0);
  Serial.println(F(" nm"));
  Serial.println(F("#  i  slot  advance_ustep  advance_nm  error_ustep"));

  release(); sampleDelay(g_settleMs + 100);
  float prev = encAverage(g_avgN);
  float mn = 1e9f, mx = -1e9f;
  double sum = 0, sum2 = 0;

  for (uint16_t i = 0; i < n; i++) {
    unitMove(+1, g_nPerMove, false);
    release(); sampleDelay(g_settleMs + 100);
    float now = encAverage(g_avgN);
    float adv = advanceUstep(prev, now);
    prev = now;
    sum += adv; sum2 += (double)adv * adv;
    if (adv < mn) mn = adv;
    if (adv > mx) mx = adv;
    Serial.print(F("#  ")); Serial.print(i + 1);
    Serial.print('\t'); Serial.print(g_slot);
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
  ensureEncSign();
  float nominal = (float)n * g_nPerMove * unitStep();
  release(); sampleDelay(g_settleMs + 100);
  float start = encAverage(g_avgN);
  for (uint16_t i = 0; i < n; i++) unitMove(+1, g_nPerMove, false);
  release(); sampleDelay(g_settleMs + 100);
  float far = encAverage(g_avgN);
  for (uint16_t i = 0; i < n; i++) unitMove(-1, g_nPerMove, false);
  release(); sampleDelay(g_settleMs + 100);
  float back = encAverage(g_avgN);

  Serial.print(F("# nominal ")); Serial.print(nominal, 0); Serial.println(F(" ustep each way"));
  Serial.print(F("# outward ")); Serial.print(advanceUstep(start, far), 1); Serial.println(F(" ustep"));
  Serial.print(F("# return  ")); Serial.print(advanceUstep(far, back), 1); Serial.println(F(" ustep"));
  Serial.print(F("# closure ")); Serial.print(advanceUstep(start, back), 1);
  Serial.print(F(" ustep = ")); Serial.print(advanceUstep(start, back) * NM_PER_USTEP, 1);
  Serial.println(F(" nm - includes coupler backlash on the reversal"));
}

// ========================= persistent calibration ========================
// MSCNT is an index into the driver's current waveform, so a given MSCNT
// always means the same electrical angle. It resets to 0 when the driver
// loses VIO, but 0 still means what it always meant, so the park values
// stay valid across power cycles and hand rotation. Only measured values
// are stored; stepSign is re-derived at every boot.

constexpr uint32_t CAL_MAGIC = 0x53544D38;   // "STM8"
constexpr int      CAL_ADDR  = 0;

struct Calibration {
  uint32_t magic;
  uint8_t  mode, soft, pad0, pad1;
  int8_t   encSign; uint8_t pad2, pad3, pad4;
  uint16_t parkBase[2];
  int16_t  trim[2][MAX_SLOTS];
  uint16_t current_mA, moveTimeMs, preWaitMs, holdMs, settleMs, rampMs;
  uint16_t avgN, nPerMove;
  uint32_t sum;
};

// Takes a byte pointer rather than the struct itself. The Arduino IDE
// hoists auto-generated prototypes above this point in the file, so a
// signature mentioning Calibration would not compile.
uint32_t calChecksum(const uint8_t *p, size_t n) {
  uint32_t s = 0x9E3779B9;
  for (size_t i = 0; i < n; i++) s += p[i] * (i + 3);
  return s;
}

inline uint32_t calChecksumOf(const struct Calibration &c) {
  return calChecksum((const uint8_t *)&c, sizeof(Calibration) - sizeof(uint32_t));
}

void calSave() {
  Calibration c{};
  c.magic = CAL_MAGIC;
  c.mode = g_mode; c.soft = g_soft; c.encSign = g_encSign;
  for (uint8_t m = 0; m < 2; m++) {
    c.parkBase[m] = g_parkBase[m];
    for (uint8_t k = 0; k < MAX_SLOTS; k++) c.trim[m][k] = g_trim[m][k];
  }
  c.current_mA = g_current_mA; c.moveTimeMs = g_moveTimeMs;
  c.preWaitMs = g_preWaitMs;   c.holdMs = g_holdMs;
  c.settleMs = g_settleMs;     c.rampMs = g_rampMs;
  c.avgN = g_avgN;             c.nPerMove = g_nPerMove;
  c.sum = calChecksumOf(c);
  EEPROM.put(CAL_ADDR, c);
  Serial.println(F("# calibration saved"));
  printParks();
}

bool calLoad(bool verbose) {
  Calibration c;
  EEPROM.get(CAL_ADDR, c);
  if (c.magic != CAL_MAGIC || c.sum != calChecksumOf(c) || c.mode > 1) {
    if (verbose) Serial.println(F("# no stored calibration, using compiled defaults"));
    return false;
  }
  g_mode = c.mode; g_soft = c.soft; g_encSign = c.encSign;
  for (uint8_t m = 0; m < 2; m++) {
    g_parkBase[m] = c.parkBase[m] % MSCNT_PERIOD;
    for (uint8_t k = 0; k < MAX_SLOTS; k++) g_trim[m][k] = c.trim[m][k];
  }
  g_current_mA = constrain(c.current_mA, 50, 550);
  g_moveTimeMs = c.moveTimeMs ? c.moveTimeMs : 60;
  g_preWaitMs = c.preWaitMs; g_holdMs = c.holdMs;
  g_settleMs = c.settleMs;   g_rampMs = c.rampMs ? c.rampMs : 20;
  g_avgN = constrain(c.avgN, 1, 2000);
  g_nPerMove = constrain(c.nPerMove, 1, 500);
  if (verbose) Serial.println(F("# calibration loaded"));
  return true;
}

void calDefaults() {
  g_mode = 0;
  g_parkBase[0] = 169; g_parkBase[1] = 50;
  for (uint8_t m = 0; m < 2; m++) for (uint8_t k = 0; k < MAX_SLOTS; k++) g_trim[m][k] = 0;
  g_current_mA = 350; g_moveTimeMs = 60; g_preWaitMs = 20;
  g_holdMs = 20; g_settleMs = 20; g_rampMs = 20;
  g_soft = true; g_nPerMove = 1; g_avgN = 200;
  driver.rms_current(g_current_mA, 1.0f);
  g_csTarget = driver.irun();
  resyncSlot();
  Serial.println(F("# compiled defaults restored, not yet saved"));
  printParks();
}

// ================================ reports ================================
void printStatus() {
  Serial.print(F("# driver ")); Serial.print(driver.test_connection() == 0 ? F("ok") : F("FAIL"));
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
  Serial.print(F("# sample ")); Serial.print(1000000UL / g_samplePerUs);
  Serial.print(F(" Hz  avg ")); Serial.print(g_avgN);
  Serial.print(F("  stream ")); Serial.print(g_stream ? F("on") : F("off"));
  Serial.print(F("  energized ")); Serial.println(g_energized ? F("yes") : F("no"));
  encDiagnostics();
}

void printHelp() {
  Serial.println(F("# everyday:"));
  Serial.println(F("#   +  -       one move forward / back"));
  Serial.println(F("#   U <n>      mode: 1024 or 4 = quad, 512 or 2 = double"));
  Serial.println(F("#   N <n>      units per move"));
  Serial.println(F("#   P <n>      park base for the active mode, 0..1023"));
  Serial.println(F("#   X <n>      n moves with advance statistics"));
  Serial.println(F("#   Y <n>      out and back, closure"));
  Serial.println(F("#   Q <n>      transition audit"));
  Serial.println(F("#   O <n>      auto park, per slot"));
  Serial.println(F("#   a          averaged angle"));
  Serial.println(F("#   S save     R reload     D defaults"));
  Serial.println(F("# occasional:"));
  Serial.println(F("#   T <k> <d>  slot trim    k  redo direction check"));
  Serial.println(F("#   g go to park   j <x> jog   G <n> goto MSCNT   w <0|1> power"));
  Serial.println(F("#   p position     r zero position counter"));
  Serial.println(F("# timing and driver:"));
  Serial.println(F("#   c <mA>  t <ms>/fullstep  W <ms> pre-wait  h <ms> hold"));
  Serial.println(F("#   d <ms> settle  n <ms> ramp  m <0|1> soft"));
  Serial.println(F("# stream:"));
  Serial.println(F("#   V <0|1>  f <Hz>  A <n> avg  Z zero angle  e encoder  s  ?"));
}

// ================================ parsing ================================
char cmdBuf[48]; uint8_t cmdLen = 0;

void handleLine(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;
  char c = *line++;
  char *rest = line;
  long v = strtol(rest, &rest, 10);

  switch (c) {
    case '+': unitMove(+1, g_nPerMove, true); break;
    case '-': unitMove(-1, g_nPerMove, true); break;
    case 'U': if (v == 1024 || v == 4) setMode(0);
              else if (v == 512 || v == 2) setMode(1);
              else Serial.println(F("# mode: 1024/4 or 512/2")); break;
    case 'N': if (v >= 1 && v <= 500) g_nPerMove = (uint16_t)v; printParks(); break;
    case 'P': if (v >= 0 && v < MSCNT_PERIOD) {
                g_parkBase[g_mode] = (uint16_t)v; printParks();
                moveMscntBy(mscntDelta(driver.MSCNT(), parkFor(g_slot)), moveTimeFor(MSCNT_PERIOD / 4));
                reportPosition();
              } else Serial.println(F("# 0..1023")); break;
    case 'X': stepRun((uint16_t)v); break;
    case 'Y': outAndBack((uint16_t)v); break;
    case 'Q': transitionAudit((uint8_t)v); break;
    case 'O': autoPark((uint8_t)v); break;
    case 'a': {
      float a = encAverage(g_avgN);
      Serial.print(F("# ")); Serial.print(a, 2); Serial.print(F(" counts   "));
      Serial.print(a * 360.0f / ENC_COUNTS, 4); Serial.print(F(" deg   "));
      Serial.print(a * USTEP_PER_COUNT, 1); Serial.println(F(" ustep"));
      break;
    }
    case 'S': calSave(); break;
    case 'R': if (calLoad(true)) { driver.rms_current(g_current_mA, 1.0f);
                g_csTarget = driver.irun(); resyncSlot(); printParks(); } break;
    case 'D': calDefaults(); break;

    case 'T': {
      long d = strtol(rest, nullptr, 10);
      if (v >= 0 && v < nSlots()) { g_trim[g_mode][v] = (int16_t)d; printParks(); }
      else Serial.println(F("# slot out of range for this mode"));
      break;
    }
    case 'k': calibrateStepSign(); break;
    case 'g': moveMscntBy(mscntDelta(driver.MSCNT(), parkFor(g_slot)), moveTimeFor(MSCNT_PERIOD / 4));
              reportPosition(); break;
    case 'j': moveMicrosteps((int32_t)v, moveTimeFor((int32_t)v));
              g_posUstep += (int32_t)v; resyncSlot(); reportPosition(); break;
    case 'G': if (v >= 0 && v < MSCNT_PERIOD) {
                int16_t d = mscntDelta(driver.MSCNT(), (uint16_t)v);
                moveMscntBy(d, moveTimeFor(d));
                g_posUstep += (g_stepSign > 0 ? d : -d);
                resyncSlot(); reportPosition();
              } break;
    case 'w': if (v) energize(); else release(); break;
    case 'p': reportPosition(); break;
    case 'r': g_posUstep = 0; Serial.println(F("# position zeroed")); break;

    case 'c': if (v >= 50 && v <= 550) { g_current_mA = v; driver.rms_current(v, 1.0f); g_csTarget = driver.irun(); }
              Serial.print(F("# current ")); Serial.print(g_current_mA);
              Serial.print(F(" mA  CS ")); Serial.println(g_csTarget); break;
    case 't': if (v > 0) g_moveTimeMs = v; Serial.print(F("# move ")); Serial.println(g_moveTimeMs); break;
    case 'W': if (v >= 0 && v <= 5000) g_preWaitMs = v; Serial.print(F("# pre-wait ")); Serial.println(g_preWaitMs); break;
    case 'h': if (v >= 0) g_holdMs = v; Serial.print(F("# hold ")); Serial.println(g_holdMs); break;
    case 'd': if (v >= 0) g_settleMs = v; Serial.print(F("# settle ")); Serial.println(g_settleMs); break;
    case 'n': if (v > 0) g_rampMs = v; Serial.print(F("# ramp ")); Serial.println(g_rampMs); break;
    case 'm': g_soft = (v != 0); Serial.println(g_soft ? F("# soft") : F("# hard")); break;

    case 'V': g_stream = (v != 0);
              Serial.print(F("# stream ")); Serial.println(g_stream ? F("on") : F("off")); break;
    case 'f': if (v >= 50 && v <= 4000) g_samplePerUs = 1000000UL / v;
              Serial.print(F("# sample ")); Serial.println(1000000UL / g_samplePerUs); break;
    case 'A': if (v >= 1 && v <= 2000) g_avgN = (uint16_t)v;
              Serial.print(F("# average ")); Serial.println(g_avgN); break;
    case 'Z': g_zero = g_unwrapped; Serial.println(F("# angle zeroed")); break;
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

// ================================= setup =================================
void setup() {
  pinMode(EN_PIN, OUTPUT);   digitalWriteFast(EN_PIN, HIGH);   // off first
  pinMode(DIR_PIN, OUTPUT);  digitalWriteFast(DIR_PIN, LOW);
  pinMode(STEP_PIN, OUTPUT); digitalWriteFast(STEP_PIN, LOW);
  pinMode(ENC_CS, OUTPUT);   digitalWriteFast(ENC_CS, HIGH);

  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { }

  SPI.begin();
  DRIVER_SERIAL.begin(115200);
  delay(50);
  configureDriver();

  for (uint8_t i = 0; i < 4; i++) { encReadFast(); delayMicroseconds(100); }
  g_lastRaw = encReadFast();
  g_unwrapped = g_lastRaw;
  g_zero = g_unwrapped;

  Serial.println(F("# STM Z coarse approach"));
  if (calLoad(true)) {
    driver.rms_current(g_current_mA, 1.0f);
    g_csTarget = driver.irun();
  }
  calibrateStepSign();
  resyncSlot();
  printStatus();
  printHelp();
  Serial.println(F("# NOTE: after any power loss the first energize can move"));
  Serial.println(F("# the rotor up to half a lattice period. Retract the piezo"));
  Serial.println(F("# fully before the first move of a session."));
}

void loop() {
  sampleTick();
  serviceSerial();
}

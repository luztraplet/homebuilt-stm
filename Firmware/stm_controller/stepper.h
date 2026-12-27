// stepper.h : Z coarse approach, TMC2208 on Serial3. Based on stepper_movement.ino
// (Development/firmware/stepper/), without the encoder: the motor is open loop, MSCNT and the step count are all we know.
// energize / move / hold / release run as a non-blocking state machine driven from loop().
//   step modes: DOUBLE 512 microsteps = 200 nm per unit (default), QUAD 1024 = 400 nm,
//               FULL 256 = 100 nm, HALF 128 = 50 nm, QUARTER 64 = 25 nm, EIGHTH 32 = 12.5 nm (all four without
//               characterised park slots: the driver is released after the move like in the other modes and the
//               rotor settles in the nearest rest position)
//   scale: 256 microsteps = 1 full step = 100 nm at the tip
#pragma once

static TMC2208Stepper driver(&DRIVER_SERIAL, R_SENSE);

static const uint16_t USTEPS_PER_FULL = 256;
static const uint16_t MSCNT_PERIOD    = 1024;
static const uint8_t  MAX_SLOTS       = 2;
static const uint16_t UNIT_QUAD       = 1024;
static const uint16_t UNIT_DOUBLE     = 512;
static const uint16_t UNIT_FULL       = 256;
static const uint16_t UNIT_HALF       = 128;
static const uint16_t UNIT_QUARTER    = 64;
static const uint16_t UNIT_EIGHTH     = 32;
// Which way the screw turns for a "forward" move is set by the level of the DIR pin. The default
// (param dir_invert = 1) was chosen so that forward moves the tip toward the sample; if the motor
// wiring changes, flip it with "param dir_invert 0|1" (the direction check is repeated).
#define DIR_INVERT (PRM(dir_invert) > 0.5f)
static const float    NM_PER_USTEP    = 0.390625f;

static uint8_t  g_mode        = 1;                       // 0 = QUAD, 1 = DOUBLE, 2 = FULL, 3 = HALF, 4 = QUARTER, 5 = EIGHTH
static uint16_t g_parkBase[2] = { 169, 50 };             // fixed values from the characterisation
static int16_t  g_trim[2][MAX_SLOTS] = { { 0, 0 }, { 0, 0 } };
static uint8_t  g_slot        = 0;
static uint8_t  g_csTarget    = 0;
static int8_t   g_stepSign    = 0;                       // which way MSCNT counts for a forward pulse
static int8_t   g_lastDir     = 0;
static int32_t  g_posUstep    = 0;
static int32_t  homeUnits     = 0;                       // forward units since home
static uint32_t nMoves        = 0;                       // forward moves since home

static inline bool     parkSlots() { return g_mode <= 1; }   // QUAD and DOUBLE land in characterised park slots
static inline uint16_t unitStep() {
  switch (g_mode) {
    case 0: return UNIT_QUAD;    case 1: return UNIT_DOUBLE;  case 2: return UNIT_FULL;
    case 3: return UNIT_HALF;    case 4: return UNIT_QUARTER; default: return UNIT_EIGHTH;
  }
}
static inline uint8_t  nSlots()   { return parkSlots() ? (uint8_t)(MSCNT_PERIOD / unitStep()) : (uint8_t)1; }

// ------------------------------------------------------------- step ISR (raised-cosine profile)
static const uint32_t TICK_HZ = 40000;
static const uint32_t TICK_US = 1000000UL / TICK_HZ;
static IntervalTimer stepTimer;
static volatile uint32_t mv_totalU = 0, mv_doneU = 0, mv_tick = 0, mv_totalTicks = 1;
static volatile bool     mv_running = false;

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

// ------------------------------------------------------------- driver plumbing
static int16_t mscntDelta(uint16_t a, uint16_t b) {
  int32_t d = ((int32_t)b - (int32_t)a) % MSCNT_PERIOD;
  if (d < 0) d += MSCNT_PERIOD;
  if (d > MSCNT_PERIOD / 2) d -= MSCNT_PERIOD;
  return (int16_t)d;
}

static void setCS(uint8_t cs) { driver.irun(cs); driver.ihold(cs); }

static void applyCurrent() {
  driver.rms_current((uint16_t)PRM(current_mA), 1.0f);
  g_csTarget = driver.irun();
}

static void configureDriver() {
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
  applyCurrent();                    // IHOLD = IRUN
  driver.TPOWERDOWN(255);
  driver.iholddelay(0);
  driver.GSTAT(0b111);
}

// A driver reset silently reverts to 1/8 microstepping and pot-set current, so this runs before every move.
static void driverHealthy() {
  uint8_t g = driver.GSTAT();
  if (g & 0x01) { info("GSTAT reset - driver reconfigured"); configureDriver(); }
  if (g & 0x02) info("GSTAT DRV_ERR - overtemperature or short");
  if (g & 0x04) info("GSTAT undervoltage - check 12 V");
  driver.GSTAT(0b111);
}

// ------------------------------------------------------------- park slots
static uint16_t parkFor(uint8_t k) {
  const uint8_t m = (g_mode <= 1) ? g_mode : 1;            // only QUAD and DOUBLE have park slots (callers check parkSlots())
  int32_t v = (int32_t)g_parkBase[m] + (int32_t)k * unitStep() + g_trim[m][k % MAX_SLOTS];
  v %= MSCNT_PERIOD;
  if (v < 0) v += MSCNT_PERIOD;
  return (uint16_t)v;
}

static void resyncSlot() {
  if (!parkSlots()) { g_slot = 0; return; }
  uint16_t m = driver.MSCNT();
  uint8_t best = 0; int16_t bestErr = 32767;
  for (uint8_t k = 0; k < nSlots(); k++) {
    int16_t e = abs(mscntDelta(parkFor(k), m));
    if (e < bestErr) { bestErr = e; best = k; }
  }
  g_slot = best;
}

static void applyStepMode() {
  const float sm = PRM(step_mode);
  g_mode = (sm >= 1000.0f) ? 0 : (sm >= 500.0f) ? 1 : (sm >= 250.0f) ? 2 : (sm >= 120.0f) ? 3 : (sm >= 60.0f) ? 4 : 5;
  resyncSlot();
}

// Signed microstep count for a move of nUnits in direction dir (+1 forward), corrected so that the
// rotor lands in a park slot.
static int32_t plannedDelta(int8_t dir, uint16_t nUnits, uint8_t *k2out) {
  uint16_t cur = driver.MSCNT();
  int8_t   ds  = (dir > 0) ? g_stepSign : -g_stepSign;
  int32_t nominal = (int32_t)ds * (int32_t)nUnits * (int32_t)unitStep();
  int16_t ns = nSlots();
  int32_t k2 = ((int32_t)g_slot + (int32_t)ds * (int32_t)nUnits) % ns;
  if (k2 < 0) k2 += ns;
  int32_t landing = ((int32_t)cur + nominal) % MSCNT_PERIOD;
  if (landing < 0) landing += MSCNT_PERIOD;
  int16_t corr = parkSlots() ? mscntDelta((uint16_t)landing, parkFor((uint8_t)k2)) : 0;   // FULL / HALF: nominal move
  if (k2out) *k2out = (uint8_t)k2;
  return nominal + corr;
}

static uint32_t moveTimeFor(int32_t usteps) {
  uint32_t t = (uint32_t)PRM(move_ms) * (uint32_t)labs(usteps) / USTEPS_PER_FULL;
  return max<uint32_t>(20, t);
}

// ------------------------------------------------------------- boot-time direction check (blocking)
static void pulseRaw(uint16_t n, bool fwd) {
  digitalWriteFast(DIR_PIN, (fwd != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);
  for (uint16_t i = 0; i < n; i++) {
    digitalWriteFast(STEP_PIN, HIGH); delayMicroseconds(2);
    digitalWriteFast(STEP_PIN, LOW);  delayMicroseconds(500);
  }
}

static void calibrateStepSign() {
  const uint16_t N = 8;
  uint16_t a = driver.MSCNT();
  pulseRaw(N, true);
  int16_t d = mscntDelta(a, driver.MSCNT());
  if (d == 0) {                                          // coils off: the sequencer may need power
    setCS(g_csTarget); digitalWriteFast(EN_PIN, LOW); delay(PRM(prewait_ms) + 20);
    a = driver.MSCNT(); pulseRaw(N, true);
    d = mscntDelta(a, driver.MSCNT());
    pulseRaw(N, false);
    delay(20);
    digitalWriteFast(EN_PIN, HIGH);
  } else {
    pulseRaw(N, false);
  }
  g_stepSign = (d > 0) ? +1 : (d < 0 ? -1 : 0);
  Serial.print("# forward pulse -> MSCNT ");
  Serial.println(g_stepSign == 0 ? "NO RESPONSE" : (g_stepSign > 0 ? "UP" : "DOWN"));
}

// ------------------------------------------------------------- non-blocking move
enum { SP_IDLE = 0, SP_RAMPUP, SP_PREWAIT, SP_MOVING, SP_HOLD, SP_RAMPDOWN, SP_SETTLE };
static uint8_t  spPhase = SP_IDLE;
static uint32_t spT0 = 0, spWait = 0;
static int      spCs = 0;
static int32_t  spUsteps = 0, spDeltaPos = 0;
static uint8_t  spK2 = 0;
static int8_t   spDir = 0;
static uint16_t spUnits = 0;
static bool     spRaw = false;                           // jog: no bookkeeping, no park-slot correction

static inline bool stepBusy() { return spPhase != SP_IDLE; }

// The direction check normally runs at boot. If the motor supply came up later, repeat it here.
static bool ensureStepSign() {
  if (g_stepSign == 0 && !stepBusy()) calibrateStepSign();
  return g_stepSign != 0;
}
static inline uint32_t csWaitMs() { return max<uint32_t>(1, (uint32_t)PRM(cur_ramp_ms) / max(1, (int)g_csTarget)); }

static void stepEnergize() {
  if (PRM(soft) > 0.5f) {
    setCS(0); digitalWriteFast(EN_PIN, LOW);
    spCs = 0; spWait = 5; spT0 = millis(); spPhase = SP_RAMPUP;
  } else {
    setCS(g_csTarget); digitalWriteFast(EN_PIN, LOW);
    spT0 = millis(); spPhase = SP_PREWAIT;
  }
}

// What "forward" currently means electrically (for diagnosing a wrong direction).
static void printDirInfo() {
  Serial.print("# forward = DIR pin "); Serial.print(DIR_INVERT ? "LOW" : "HIGH");
  Serial.print(", MSCNT counts "); Serial.print(g_stepSign > 0 ? "UP" : (g_stepSign < 0 ? "DOWN" : "?"));
  Serial.print(" (stepsign "); Serial.print(g_stepSign);
  Serial.print("), dir_invert "); Serial.println(DIR_INVERT ? 1 : 0);
}

// Start one move of nUnits in direction dir (+1 forward, -1 back). Returns false if not possible.
static bool stepStart(int8_t dir, uint16_t units) {
  if (spPhase != SP_IDLE) return false;
  if (g_stepSign == 0) { info("direction unknown (no MSCNT response from the driver)"); return false; }
  if (units == 0) units = 1;
  driverHealthy();
  uint8_t k2;
  int32_t d = plannedDelta(dir, units, &k2);
  spUsteps = ((d > 0) == (g_stepSign > 0)) ? labs(d) : -labs(d);
  spDeltaPos = (dir > 0) ? labs(d) : -labs(d);
  spK2 = k2; spDir = dir; spUnits = units;
  if (g_lastDir != 0 && dir != g_lastDir) info("direction reversed - expect about 8 units of coupler backlash");
  g_lastDir = dir;
  spRaw = false;
  stepEnergize();
  return true;
}

// Diagnostic jog: a raw move of a signed number of microsteps. The sign alone picks the DIR level
// (positive = the level of "forward"), nothing else is used: no step counter, no park slots.
static bool stepStartRaw(int32_t usteps) {
  if (spPhase != SP_IDLE || usteps == 0) return false;
  driverHealthy();
  spUsteps = usteps; spDeltaPos = 0; spK2 = g_slot; spDir = 0; spUnits = 0; spRaw = true;
  stepEnergize();
  return true;
}

static void stepBeginMove() {
  digitalWriteFast(DIR_PIN, ((spUsteps > 0) != DIR_INVERT) ? HIGH : LOW);
  delayMicroseconds(10);
  uint32_t M = (uint32_t)labs(spUsteps);
  uint32_t T_us = moveTimeFor(spUsteps) * 1000UL;
  if (T_us < M * 20UL) T_us = M * 20UL;
  noInterrupts();
  mv_totalU = M; mv_doneU = 0; mv_tick = 0;
  mv_totalTicks = max(1UL, T_us / TICK_US);
  mv_running = true;
  interrupts();
  // All IntervalTimer channels share one PIT interrupt, so the step ISR runs at the control ISR's
  // priority (64). It lasts at most ~20 us per 25 us tick; the ADC BUSY ISR (32) still wins.
  stepTimer.begin(stepISR, TICK_US);
}

static void stepFinished() {
  if (spRaw) {
    spRaw = false;
    resyncSlot();
    Serial.print("# jog done, DIR pin was "); Serial.print(((spUsteps > 0) != DIR_INVERT) ? "HIGH" : "LOW");
    Serial.print(", MSCNT now "); Serial.println(driver.MSCNT());
    return;
  }
  g_slot = spK2;
  g_posUstep += spDeltaPos;
  if (spDir > 0) {
    homeUnits += spUnits;
    nMoves++;
    evBegin("step"); evKI("n", (long)nMoves); evKI("total", (long)homeUnits); evEnd();
  } else if (spDir < 0) {
    homeUnits -= spUnits;                                // every finished reverse move counts, even if its sequence was cancelled
    evBegin("stepback"); evKI("total", (long)homeUnits); evEnd();
  }
}

static void stepperTick() {
  if (spPhase == SP_IDLE) return;
  const uint32_t now = millis();
  switch (spPhase) {
    case SP_RAMPUP:
      if (now - spT0 >= spWait) {
        if (spCs < (int)g_csTarget) { spCs++; setCS((uint8_t)spCs); spT0 = millis(); spWait = csWaitMs(); }
        else { spPhase = SP_PREWAIT; spT0 = now; }
      }
      break;
    case SP_PREWAIT:
      if (now - spT0 >= (uint32_t)PRM(prewait_ms)) { stepBeginMove(); spPhase = SP_MOVING; }
      break;
    case SP_MOVING:
      if (!mv_running) { stepTimer.end(); spPhase = SP_HOLD; spT0 = now; }
      break;
    case SP_HOLD:
      if (now - spT0 >= (uint32_t)PRM(hold_ms)) {
        if (PRM(soft) > 0.5f) { spCs = g_csTarget; spWait = 0; spT0 = now; spPhase = SP_RAMPDOWN; }
        else { digitalWriteFast(EN_PIN, HIGH); spT0 = now; spPhase = SP_SETTLE; }
      }
      break;
    case SP_RAMPDOWN:
      if (now - spT0 >= spWait) {
        if (spCs > 0) { spCs--; setCS((uint8_t)spCs); spT0 = millis(); spWait = csWaitMs(); }
        else { digitalWriteFast(EN_PIN, HIGH); setCS(g_csTarget); spT0 = now; spPhase = SP_SETTLE; }
      }
      break;
    case SP_SETTLE:
      if (now - spT0 >= (uint32_t)PRM(settle_ms)) { spPhase = SP_IDLE; stepFinished(); }
      break;
    default:
      spPhase = SP_IDLE;
  }
}

// A cancel (retract) never interrupts a running move: it finishes, so the step bookkeeping and the
// park slot stay valid. The sequences simply stop queueing further moves.

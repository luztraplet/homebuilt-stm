// sequences.h : the non-blocking state machines run from loop() (approach, decay, unload, manual
// steps, zeroi, scan supervision), the reports of ISR events, and the T / P output.
// Nothing here blocks, so `retract` is handled within milliseconds in every state.
#pragma once

// ============================================================== telemetry and pixel output
static void printT(uint64_t t, float i, float err, float x, float y, float z, uint8_t flags) {
  Serial.print("T "); printU64(cycToUs(t)); Serial.print(' ');
  Serial.print(i, 2); Serial.print(' ');
  Serial.print(err, 2); Serial.print(' ');
  Serial.print(x, 5); Serial.print(' ');
  Serial.print(y, 5); Serial.print(' ');
  Serial.print(z, 5); Serial.print(' ');
  Serial.print(STATE_NAME[sysState]); Serial.print(' ');
  Serial.println(flags);
}

static void serviceTelemetry() {
  static double sI = 0, sA = 0, sX = 0, sY = 0, sZ = 0;
  static uint16_t nacc = 0;
  static uint8_t fl = 0;
  static uint64_t lastT = 0;
  static uint32_t lastMs = 0;

  if (streamAll) {                                     // decay test: every sample goes out
    while (recTail != recHead && Serial.availableForWrite() >= 90) {
      const Rec r = recq[recTail];
      printT(r.t, r.i, fabsf(r.i) - PRM(setpoint_pA), r.x, r.y, r.z, r.flags);
      recTail = (recTail + 1) % RECN;
    }
    Serial.send_now();                                 // do not leave a part-filled USB packet waiting
  } else {
    while (recTail != recHead) {
      const Rec r = recq[recTail];
      sI += r.i; sA += fabsf(r.i); sX += r.x; sY += r.y; sZ += r.z; nacc++; fl |= r.flags; lastT = r.t;
      recTail = (recTail + 1) % RECN;
    }
    const uint32_t period = (uint32_t)(1000.0f / PRM(tel_hz));
    if (nacc > 0 && millis() - lastMs >= period && Serial.availableForWrite() >= 90) {
      printT(lastT, (float)(sI / nacc), (float)(sA / nacc) - PRM(setpoint_pA), (float)(sX / nacc), (float)(sY / nacc),
             (float)(sZ / nacc), fl);
      sI = sA = sX = sY = sZ = 0; nacc = 0; fl = 0; lastMs = millis();
    }
  }
  while (pixTail != pixHead && Serial.availableForWrite() >= 60) {
    const Pix p = pixq[pixTail];
    Serial.print("P "); Serial.print(p.line); Serial.print(' '); Serial.print(p.px); Serial.print(' ');
    Serial.print(p.z, 5); Serial.print(' '); Serial.print(p.i, 2); Serial.print(' '); Serial.println(p.dir);
    pixTail = (pixTail + 1) % PIXN;
  }
}

// ============================================================== shared phase variables
enum { UL_OFF = 0, UL_RETRACT, UL_MOVE };
static uint8_t ulPhase = UL_OFF;           // unload
enum { SJ_OFF = 0, SJ_RETRACT, SJ_MOVE };
static uint8_t sjPhase = SJ_OFF;           // manual step job
enum { DC_OFF = 0, DC_OUT, DC_BACK, DC_DRAIN };
static uint8_t dcPhase = DC_OFF;           // decay test
enum { IV_OFF = 0, IV_GO, IV_SETTLE, IV_UP, IV_DOWN, IV_TAIL, IV_DRAIN, IV_BACK, IV_BACKWAIT };
static uint8_t ivPhase = IV_OFF;           // I-V sweep
enum { SR_OFF = 0, SR_RUN, SR_DRAIN };
static uint8_t srPhase = SR_OFF;           // raw stream (noise spectrum)
enum { SPT_OFF = 0, SPT_UP, SPT_RAMP, SPT_PEAK, SPT_SETTLE };
static uint8_t sptPhase = SPT_OFF;         // approach speed test
static void cancelSequences(const char *reason);

// ============================================================== helpers
static uint32_t biasT = 0;
static bool biasSettled() { return (millis() - biasT) >= BIAS_SETTLE_MS; }
// Effective trip level: trip_factor x setpoint (with the trip off, a generous 20 x setpoint).
static float tripLevel() {
  const float f = PRM(trip_factor);
  return (f > 0.0f ? f : 20.0f) * PRM(setpoint_pA);
}
// fb 1 is accepted whenever the current is clearly in the tunneling range, so it can be done by hand
// while the gap drifts: from the approach detection threshold up to the trip level.
static bool canEnableFb() {
  return iAbsLP >= PRM(detect_frac) * PRM(setpoint_pA) && iAbsLP <= tripLevel();
}

// The overshoot peak after a detection (ISR, PEAK_SAMPLES from the detection on).
static void reportDetPeak(const char *what) {
  if (!pkDone) return;
  pkDone = false;
  evBegin("det_peak"); evKS("what", what); evKV("i", pkI, 2); evKV("z", pkZ, 5); evKI("sat", pkSat ? 1 : 0); evEnd();
}

// ============================================================== zeroi
static void startZeroi() {
  uint32_t pm = irqSave();
  zeroiTotal = ZEROI_SAMPLES;
  zeroiAcc = 0; zeroiN = zeroiTotal; zeroiFinished = false; zeroiDone = false;
  irqRestore(pm);
}
static void zeroiTick() {
  if (zeroiFinished) {
    zeroiFinished = false;
    Serial.print("# zeroi offset="); Serial.print(offsetPA, 2); Serial.println(" pA");
  }
}

// ============================================================== approach
// approach_center 1: the ramps cover only approach_mid_V +- approach_span_V / 2 (retract to the top of that window,
// not to +Zmax). The PC checks that the window still covers one coarse move with margin (coverage planner).
enum { AP_OFF = 0, AP_CHECK, AP_RETRACT, AP_STEP, AP_WAIT, AP_RAMP, AP_SETTLE };
static uint8_t  apPhase = AP_OFF;
static bool     apSkipStep = false;     // the surface is already in reach: ramp again without stepping
static uint32_t apSteps = 0, apT0 = 0;
static float    apZStart = 0;

static bool  apCentered() { return PRM(approach_center) > 0.5f; }
static float apTop()      { return PRM(approach_mid_V) + 0.5f * PRM(approach_span_V); }
static float apBottom()   { return PRM(approach_mid_V) - 0.5f * PRM(approach_span_V); }

static uint32_t settleNeed() { return (uint32_t)(PRM(settle_req_ms) * 1e-3f / ADC_DT + 0.5f); }

// statistics of the raw samples since the loop closed (why a settle took long or failed)
static void reportSettle(const char *what) {
  uint32_t pm = irqSave();
  const uint32_t n = stN, in = stIn, rm = stRunMax;
  const float sum = stSum, sum2 = stSum2, lp = setLP, sl = setSlow;
  irqRestore(pm);
  const float mean = n ? sum / (float)n : 0.0f;
  const float rms = n ? sqrtf(fmaxf(sum2 / (float)n - mean * mean, 0.0f)) : 0.0f;
  evBegin("settle"); evKS("what", what); evKI("n", (long)n); evKV("in_frac", n ? (float)in / (float)n : 0.0f, 3);
  evKV("run_ms", (float)rm * ADC_DT * 1000.0f, 1); evKV("mean_ln", mean, 3); evKV("rms_ln", rms, 3);
  evKV("lp_ln", lp, 3); evKV("slow_ln", sl, 3); evEnd();
}

static void apEnd(const char *reason, bool fail) {
  evBegin(fail ? "approach_fail" : "approach_end"); evKS("reason", reason); evKI("steps", (long)apSteps); evEnd();
  apPhase = AP_OFF;
}

// Retract for the next coarse step: the full range, or the top of the centred window. After a reverse move the
// next (forward) move is a reversal, and a reversal moved the tip about 300 nm the wrong way before the motion
// reversed (measured in the step test): then the full range here too.
static void apRetract() {
  if (!apCentered() || g_lastDir < 0) { ctlRetract(); return; }
  uint32_t pm = irqSave();
  rampActive = false; detectOn = false; floorOn = false;
  zMode = ZM_DC;
  zt = apTop();
  zrate = PRM(retract_slew_Vps);
  irqRestore(pm);
}

static bool startApproach() {
  if (sysState != ST_IDLE) { err("approach needs state IDLE"); return false; }
  if (!zeroiDone)          { err("run zeroi first"); return false; }
  if (bt == 0.0f)          { err("set a bias first"); return false; }
  if (!biasSettled())      { err("bias settling"); return false; }
  if (!ensureStepSign())   { err("stepper direction unknown (no MSCNT response from the driver)"); return false; }
  if (stepBusy() || sjPhase != SJ_OFF || ulPhase != UL_OFF) { err("stepper busy"); return false; }
  if (apCentered()) {
    const float zl = zmaxFor(0.0f, 0.0f);
    if (apTop() > zl + 1e-4f || apBottom() < -zl - 1e-4f) {
      Serial.print("! centred approach window "); Serial.print(apBottom(), 2); Serial.print(" .. ");
      Serial.print(apTop(), 2); Serial.print(" V leaves the Z range +-"); Serial.print(zl, 1);
      Serial.println(" V (approach_mid_V, approach_span_V)");
      return false;
    }
  }
  // Phase 0: X, Y to 0 and Z held where it is. The first thing the approach does is look, by extending Z
  // from its current value all the way (or to the bottom of the centred window), before any coarse step.
  ctlSetTargets(0.0f, 0.0f, zcmd, bt, PRM(slew_Vps));
  apSteps = 0;
  apSkipStep = false;
  apPhase = AP_CHECK;
  sysState = ST_APPROACH;
  evBegin("approach_start"); evKI("units", (long)PRM(units_per_move)); evKV("span", PRM(approach_span_V), 3);
  evKV("speed", PRM(approach_speed_Vps), 3); evKI("center", apCentered() ? 1 : 0); evKV("mid", PRM(approach_mid_V), 3);
  evEnd();
  return true;
}

static void approachTick() {
  if (apPhase == AP_OFF) return;
  if (sysState == ST_FAULT) { apEnd("fault", false); return; }
  if (sysState == ST_IDLE)  { apEnd("lost", true); return; }   // the ISR dropped the loop (tunneling lost)
  switch (apPhase) {
    case AP_CHECK:
      if (atTargets()) {
        const bool contact = iAbsLP >= PRM(detect_frac) * PRM(setpoint_pA);   // already in reach (or touching)
        evBegin("approach_check"); evKV("z0", zcmd, 5); evKS("result", contact ? "contact" : "ramp"); evEnd();
        if (contact) { apRetract(); apSkipStep = true; apPhase = AP_RETRACT; }
        else {
          // centred: look down to the bottom of the window (or not at all if Z is already below it: everything
          // between the window and the present Z is known to be empty)
          const float lim = apCentered() ? fminf(apBottom(), zcmd) : -zmaxFor(xcmd, ycmd);
          ctlStartRamp(-1, PRM(approach_speed_Vps), lim, true, false);
          apPhase = AP_RAMP;
        }
      }
      break;
    case AP_RETRACT:
      if (atTargets()) {
        if (apSkipStep) { apSkipStep = false; apPhase = AP_WAIT; apT0 = millis(); break; }
        if (apSteps >= (uint32_t)PRM(max_steps)) { ctlHoldZ(); sysState = ST_IDLE; apEnd("max_steps", true); break; }
        if (!stepStart(+1, (uint16_t)PRM(units_per_move))) { sysState = ST_IDLE; apEnd("stepper", true); break; }
        apPhase = AP_STEP;
      }
      break;
    case AP_STEP:
      if (!stepBusy()) { apSteps++; apPhase = AP_WAIT; apT0 = millis(); }
      break;
    case AP_WAIT:
      if (millis() - apT0 >= (uint32_t)PRM(approach_wait_ms)) {
        apZStart = zcmd;
        // centred: always down to the bottom of the window (also when the last retract went to the full range)
        float limit = apCentered() ? apBottom() : apZStart - PRM(approach_span_V);
        const float zl = zmaxFor(xcmd, ycmd);
        if (limit < -zl) limit = -zl;
        ctlStartRamp(-1, PRM(approach_speed_Vps), limit, true, false);
        apPhase = AP_RAMP;
      }
      break;
    case AP_RAMP:
      if (detHit) {
        detHit = false;
        evBegin("detected"); evKV("z", detZ, 5); evKV("i", detI, 2); evKI("sat", detSat ? 1 : 0); evEnd();
        if (detOverrange)           { sysState = ST_IDLE; apEnd("overrange", true); }
        else                        { apPhase = AP_SETTLE; apT0 = millis(); }
      } else if (rampDone) {
        rampDone = false;
        evBegin("ramp_peak"); evKV("i", rampPeak, 2); evKV("z", rampPeakZ, 5); evEnd();
        apRetract();
        apPhase = AP_RETRACT;
      }
      break;
    case AP_SETTLE:
      reportDetPeak("approach");
      if (setOk >= settleNeed() && !pkLeft) {
        reportSettle("approach");
        casState(ST_APPROACH, ST_TUNNELING);
        evSimple("tunneling");
        apEnd("tunneling", false);
      } else if (millis() - apT0 > (uint32_t)PRM(settle_timeout_ms)) {
        reportSettle("approach");
        // never settled on the low pass, but the loop is closed and the 0.5 s mean is inside the band: tunneling
        if (zMode == ZM_FB && fabsf(setSlow) <= logf(1.0f + PRM(fb_tol)) && !pkLeft) {
          casState(ST_APPROACH, ST_TUNNELING);
          evSimple("settled_mean");
          evSimple("tunneling");
          apEnd("tunneling", false);
        } else {
          ctlRetract();
          sysState = ST_IDLE;
          apEnd("nosettle", true);
        }
      }
      break;
    default:
      apPhase = AP_OFF;
  }
}

// ============================================================== approach speed test
// From TUNNELING: open the loop, retract by dz, ramp back at speed v with the approach detection, close the loop
// exactly like the approach does, and report the overshoot (peak |I| over 50 ms after the detection). One trial per
// command; the PC runs the series of speeds and stops before the trip level. Ends in TUNNELING (or IDLE/FAULT).
static float    sptV = 0, sptDz = 0, sptZ0 = 0;
static uint32_t sptT0 = 0;

static void speedtestEnd(const char *reason) {
  evBegin("speedtest_end"); evKS("reason", reason); evKV("z", zcmd, 5); evKV("i", iAbsLP, 2); evEnd();
  sptPhase = SPT_OFF;
  if (sysState == ST_CALIB) sysState = (zMode == ZM_FB) ? ST_TUNNELING : ST_IDLE;
}

static bool startSpeedtest(float v, float dz) {
  if (sysState != ST_TUNNELING || zMode != ZM_FB || scanPhase != SC_OFF || dcPhase != DC_OFF || ivPhase != IV_OFF ||
      srPhase != SR_OFF) { err("speedtest needs TUNNELING with the loop closed (no scan, decay, I-V or stream)"); return false; }
  if (!(v >= 0.01f && v <= 20.0f)) { err("speedtest <speed_V/s 0.01..20> [dz_V 0.02..2]"); return false; }
  if (!(dz >= 0.02f && dz <= 2.0f)) { err("speedtest <speed_V/s 0.01..20> [dz_V 0.02..2]"); return false; }
  const float zl = zmaxFor(xcmd, ycmd);
  if (zcmd + dz > zl) { err("speedtest: no room to retract by dz (Z too close to its limit)"); return false; }
  sptV = v; sptDz = dz; sptZ0 = zcmd;
  ctlSetTargets(xt, yt, zcmd + dz, bt, PRM(retract_slew_Vps));   // opens the loop
  sysState = ST_CALIB;
  sptPhase = SPT_UP;
  evBegin("speedtest_start"); evKV("v", v, 4); evKV("dz", dz, 4); evKV("z0", sptZ0, 5); evKV("i0", iAbsLP, 2); evEnd();
  return true;
}

static void speedtestTick() {
  if (sptPhase == SPT_OFF) return;
  if (sysState == ST_FAULT) { speedtestEnd("fault"); return; }
  switch (sptPhase) {
    case SPT_UP:
      if (atTargets()) {
        // ramp back toward the surface; not found within dz below the start: give up (the surface drifted away)
        ctlStartRamp(-1, sptV, sptZ0 - sptDz, true, false, DA_APPROACH);
        sptPhase = SPT_RAMP;
      }
      break;
    case SPT_RAMP:
      if (detHit) {
        detHit = false;
        evBegin("speedtest"); evKV("v", sptV, 4); evKV("zd", detZ, 5); evKV("i", detI, 2); evKI("sat", detSat ? 1 : 0);
        evKV("z0", sptZ0, 5); evEnd();
        if (detOverrange) { sysState = ST_IDLE; speedtestEnd("overrange"); }
        else { sptPhase = SPT_PEAK; sptT0 = millis(); }
      } else if (rampDone) {
        rampDone = false;
        ctlRetract();
        sysState = ST_IDLE;
        speedtestEnd("lost");
      }
      break;
    case SPT_PEAK:
      if (pkDone) { reportDetPeak("speedtest"); sptPhase = SPT_SETTLE; sptT0 = millis(); }
      break;
    case SPT_SETTLE:
      if (setOk >= settleNeed()) speedtestEnd("done");
      else if (millis() - sptT0 > (uint32_t)PRM(settle_timeout_ms)) { reportSettle("speedtest"); speedtestEnd("nosettle"); }
      break;
    default:
      sptPhase = SPT_OFF;
  }
}

// ============================================================== step size and backlash test (stepcal)
// Started in tunneling (or IDLE with the surface in reach). The surface is found with a probe ramp at the approach
// speed (stop at the detection threshold, retract at once) before any move (k = 0) and after every coarse unit:
//   reverse phase: one reverse unit per probe. Zc stays put while the backlash is taken up, then drops by one step
//                  in volts per unit. Ends after max_back units, or when the surface leaves the Z range.
//   forward phase: one forward unit per probe until Zc is back near its start value (the tip is where it began),
//                  which also shows the forward backlash. Then a normal approach closes the loop again.
enum { SCL_OFF = 0, SCL_RETRACT, SCL_RAMP, SCL_AFTER, SCL_STEP, SCL_WAIT };
static uint8_t  scPhase = SCL_OFF;
static int      scK = 0, scMax = 0, scKf = 0;
static bool     scFwd = false, scHaveZ0 = false, scBack = false, scHavePrev = false;
static float    scPrevZc = 0, scStepEst = 0;   // largest drop between two reverse contacts: one step in volts (0 = not seen)
static float    scZc0 = 0;
static uint32_t scT0 = 0;
static const float SCL_BACK_V = 1.0f;     // forward phase ends when Zc is within this of its start value
static const int   SCL_FWD_EXTRA = 30;    // forward units allowed beyond the reverse units (forward backlash)

static bool startApproach();
static void stepcalEnd(const char *reason) {
  evBegin("stepcal_end"); evKS("reason", reason); evKI("rev", scK); evKI("fwd", scKf); evEnd();
  scPhase = SCL_OFF;
  if (sysState == ST_CALIB) sysState = ST_IDLE;
}

static void stepcalProbe() {
  scPhase = SCL_RAMP;
  ctlStartRamp(-1, PRM(approach_speed_Vps), -zmaxFor(xcmd, ycmd), true, false, DA_PROBE);
}

static bool startStepcal(int maxBack) {
  if (sysState != ST_IDLE && sysState != ST_TUNNELING) { err("stepcal needs state IDLE or TUNNELING"); return false; }
  if (!zeroiDone)          { err("run zeroi first"); return false; }
  if (bt == 0.0f)          { err("set a bias first"); return false; }
  if (!biasSettled())      { err("bias settling"); return false; }
  if (!ensureStepSign())   { err("stepper direction unknown (no MSCNT response from the driver)"); return false; }
  if (stepBusy() || sjPhase != SJ_OFF || ulPhase != UL_OFF || scanPhase != SC_OFF || dcPhase != DC_OFF || ivPhase != IV_OFF) { err("busy"); return false; }
  if (maxBack < 1 || maxBack > 60) { err("stepcal [max_back 1..60]"); return false; }
  const float zStart = zcmd;
  ctlSetTargets(0.0f, 0.0f, zmaxFor(0.0f, 0.0f), bt, PRM(retract_slew_Vps));   // opens the loop, retracts
  scK = 0; scKf = 0; scMax = maxBack; scFwd = false; scHaveZ0 = false; scBack = false; scHavePrev = false; scStepEst = 0;
  scPhase = SCL_RETRACT;
  sysState = ST_CALIB;
  evBegin("stepcal_start"); evKI("max", maxBack); evKV("z_start", zStart, 5); evKV("speed", PRM(approach_speed_Vps), 3);
  evKI("ustep", (long)PRM(step_mode)); evEnd();
  return true;
}

static void stepcalTick() {
  if (scPhase == SCL_OFF) return;
  if (sysState == ST_FAULT) { stepcalEnd("fault"); return; }
  switch (scPhase) {
    case SCL_RETRACT:
      if (atTargets()) stepcalProbe();
      break;
    case SCL_RAMP: {
      bool found = false, none = false;
      float zc = 0;
      if (detHit) {
        detHit = false;
        if (detOverrange) {                                      // saturated at the detection: never probe again
          evBegin("stepcal"); evKI("k", scFwd ? scKf : scK); evKS("dir", scFwd ? "f" : "r"); evKV("zc", detZ, 5);
          evKV("i", detI, 2); evKI("sat", 1); evEnd();
          stepcalEnd("overrange");
          break;
        }
        found = true; zc = detZ;
        evBegin("stepcal"); evKI("k", scFwd ? scKf : scK); evKS("dir", scFwd ? "f" : "r"); evKV("zc", detZ, 5);
        evKV("i", detI, 2); evKI("sat", 0); evEnd();
      } else if (rampDone) {
        rampDone = false;
        none = true;
        evBegin("stepcal"); evKI("k", scFwd ? scKf : scK); evKS("dir", scFwd ? "f" : "r"); evKS("zc", "none"); evEnd();
        ctlRetract();
      }
      if (!found && !none) break;
      if (found && !scHaveZ0) { scZc0 = zc; scHaveZ0 = true; }
      if (!scHaveZ0) { stepcalEnd("lost"); break; }               // not even the first probe found the surface
      if (!scFwd && (none || scK >= scMax)) { scFwd = true; }     // reverse phase over: come back
      if (!scFwd && found) {                                     // the step in volts, from the reverse contacts
        if (scHavePrev && scPrevZc - zc > scStepEst) scStepEst = scPrevZc - zc;
        scPrevZc = zc; scHavePrev = true;
      }
      if (scFwd && found && scKf > 0 && zc >= scZc0 - SCL_BACK_V) scBack = true;   // back where it started
      // never a forward unit that could put the surface beyond the retracted tip: with the surface found at zc, one
      // more unit brings it about one step closer; unknown step = assume it is as large as the range
      if (scFwd && found && zc + (scStepEst > 0.3f ? 1.3f * scStepEst : 2.0f * zmaxFor(0.0f, 0.0f)) + 0.5f > zmaxFor(0.0f, 0.0f))
        scBack = true;                                           // close enough: the approach takes over (it looks first)
      if (scFwd && scKf >= scK + SCL_FWD_EXTRA) { stepcalEnd("fwd_limit"); break; }
      scPhase = SCL_AFTER;                                       // the ISR retracts after a detection
      break;
    }
    case SCL_AFTER:
      reportDetPeak("stepcal");
      if (atTargets()) {
        if (scBack) {                                            // retracted: a normal approach closes the loop again
          stepcalEnd("done");                                    // (look first: the surface is in reach)
          startApproach();
          break;
        }
        if (stepStart(scFwd ? +1 : -1, 1)) { scPhase = SCL_STEP; }
        else { info("stepcal aborted: the stepper could not move"); stepcalEnd("stepper"); }
      }
      break;
    case SCL_STEP:
      reportDetPeak("stepcal");
      if (!stepBusy()) { if (scFwd) scKf++; else scK++; scPhase = SCL_WAIT; scT0 = millis(); }
      break;
    case SCL_WAIT:
      if (millis() - scT0 >= (uint32_t)PRM(approach_wait_ms)) stepcalProbe();
      break;
    default:
      scPhase = SCL_OFF;
  }
}

// ============================================================== decay test
static const float DC_OVER_FRAC = 0.5f;               // return leg may go this fraction of the outward travel past z0
static float       dcZ0 = 0, dcSpeed = 0;
static const char *dcReason = "span";

static bool startDecay(float span, float speed) {
  if (sysState != ST_TUNNELING || zMode != ZM_FB || scanPhase != SC_OFF || dcPhase != DC_OFF) { err("decay needs TUNNELING with the loop closed"); return false; }
  if (srPhase != SR_OFF) { err("decay: a stream is running"); return false; }
  if (span <= 0 || speed <= 0) { err("decay: span and speed must be > 0"); return false; }
  dcZ0 = zcmd; dcSpeed = speed; dcReason = "span";
  float limit = dcZ0 + span;
  const float zl = zmaxFor(xcmd, ycmd);
  if (limit > zl) limit = zl;
  evBegin("decay_start"); evKV("z0", dcZ0, 5); evKV("i0", iAbsLP, 2); evEnd();
  streamAll = true;
  ctlStartRamp(+1, speed, limit, false, true);
  dcPhase = DC_OUT;
  return true;
}

static bool        dcReturned = false;
static uint32_t    dcDrainT0 = 0;

static void decayEnd(const char *reason, bool returned) {
  streamAll = false;
  evBegin("decay_end"); evKV("z", zcmd, 5); evKS("reason", reason); evKI("returned", returned ? 1 : 0); evEnd();
  dcPhase = DC_OFF;
}

static void decayTick() {
  if (dcPhase == DC_OFF) return;
  if (dcPhase == DC_DRAIN) {
    if (recTail == recHead || millis() - dcDrainT0 > 3000) decayEnd(dcReason, dcReturned);
    return;
  }
  if (dcPhase == DC_OUT) {
    if (rampDone || floorHit) {
      dcReason = floorHit ? "floor" : "span";
      // Piezo hysteresis: after the reversal the tip is still short of where the commanded Z says, so the
      // return goes on past z0 (up to DC_OVER_FRAC of the way out) until detection closes the loop.
      const float out = zcmd - dcZ0;
      ctlStartRamp(-1, dcSpeed, dcZ0 - DC_OVER_FRAC * out, true, false, DA_DECAY);
      dcPhase = DC_BACK;
    }
  } else if (detHit || rampDone) {
    rampDone = false;
    dcReturned = detHit && !detOverrange;
    if (!dcReturned) {                                   // no current found (or saturated): open loop, back at z0
      if (detOverrange) ctlRetract(); else ctlHoldZ();
      if (!detOverrange) { uint32_t pm = irqSave(); zt = dcZ0; irqRestore(pm); }
      sysState = ST_IDLE;
    }
    dcPhase = DC_DRAIN;                                  // send the queued samples before announcing the end
    dcDrainT0 = millis();
  }
}

// ============================================================== I-V sweep at fixed Z
// The loop opens, the bias goes to min, waits for the bias low pass (0.88 Hz), then ramps min -> max -> min at a
// constant rate with every sample streamed, returns to the old bias and closes the loop again. A tunnel junction
// gives a curved I(V), an ohmic contact a straight line.
// Z: held where the loop had it, or (zff_V/s, from the PC: the Z drift the closed loop showed just before) moved at
// that rate, so the gap stays put while the sample drifts. Guards: the trip level, and the current each time the
// (filtered) bias passes the old bias: more than iv_ref_factor away from the start current stops the sweep.
static const uint32_t IV_SETTLE_MS = 1000;                // about 5 time constants of the 0.88 Hz bias low pass
static const uint32_t IV_TAIL_MS = 500;                   // keep streaming while the filtered bias catches up
static const float    IV_BIAS_TAU_S = 0.181f;             // 1 / (2 pi 0.88 Hz): model of the bias low pass
static const float    IV_ZFF_MAX = 0.1f;                  // V/s: largest accepted drift feed-forward (6 V/min)
static float       ivB0 = 0, ivMin = 0, ivMax = 0, ivRate = 0, ivI0 = 0;
static float       ivZ0 = 0, ivZff = 0, ivBf = 0;          // Z at the start, feed-forward rate, filtered bias model
static uint32_t    ivT0 = 0, ivTz = 0, ivUs = 0;
static int         ivLeft = 0;                             // up/down cycles still to run (iv_cycles)
static const char *ivReason = "done";

static void ivSetBias(float b, float rate) {
  uint32_t pm = irqSave();
  bt = b; brate = rate;
  irqRestore(pm);
}

static void ivEnd(const char *reason, bool returned) {
  streamAll = false;
  brate = 0.0f;
  evBegin("iv_end"); evKS("reason", reason); evKI("returned", returned ? 1 : 0); evKV("i_end", iAbsLP, 2); evEnd();
  ivPhase = IV_OFF;
}

static bool startIv(float mn, float mx, float tm, float zff) {
  if (sysState != ST_TUNNELING || zMode != ZM_FB || scanPhase != SC_OFF || dcPhase != DC_OFF || ivPhase != IV_OFF) {
    err("iv needs TUNNELING with the loop closed (no scan or decay)"); return false;
  }
  if (srPhase != SR_OFF)    { err("iv: a stream is running"); return false; }
  if (!biasSettled())       { err("bias settling"); return false; }
  if (!(mn < mx))           { err("iv [min_V] [max_V] [time_s]: min must be below max"); return false; }
  if (tm < 0.2f || tm > 60.0f) { err("iv: time per leg must be 0.2..60 s"); return false; }
  if (!(fabsf(zff) <= IV_ZFF_MAX)) { err("iv: zff (Z drift feed-forward) must be within +-0.1 V/s"); return false; }
  if (!checkMove(xt, yt, zt, mn) || !checkMove(xt, yt, zt, mx)) { Serial.print("! refused: "); Serial.println(whyBuf); return false; }
  ivB0 = bt; ivMin = mn; ivMax = mx; ivRate = (mx - mn) / tm; ivI0 = iAbsLP;
  ivLeft = (int)PRM(iv_cycles);
  ctlHoldZ();                                              // loop open, Z stays where the loop had it
  ivZ0 = zcmd; ivZff = zff; ivTz = millis(); ivBf = bcmd; ivUs = micros(); ivReason = "done";
  evBegin("iv_start"); evKV("z0", zcmd, 5); evKV("bias0", ivB0, 4); evKV("i0", ivI0, 2);
  evKV("min", mn, 4); evKV("max", mx, 4); evKV("time", tm, 3); evKI("cycles", ivLeft); evKV("zff", zff, 6);
  evKV("ref_factor", PRM(iv_ref_factor), 2); evEnd();
  ivSetBias(mn, 0.0f);
  ivPhase = IV_GO;
  return true;
}

static void ivTick() {
  if (ivPhase == IV_OFF) return;
  if (ivPhase <= IV_TAIL) {                                // loop open: guard against a crash at the frozen Z
    const float f = PRM(trip_factor);
    const float b0 = fmaxf(fabsf(ivB0), 1e-3f);
    const float lim = (f > 0.0f ? f : 20.0f) * PRM(setpoint_pA) * fmaxf(1.0f, fabsf(bcmd) / b0);
    if (lastSat || iAbsLP > lim) {
      ctlRetract();
      ivSetBias(ivB0, 0.0f);
      biasT = millis();
      sysState = ST_IDLE;
      ivEnd(lastSat ? "sat" : "trip", false);
      return;
    }
  }
  if (ivPhase <= IV_BACKWAIT && ivZff != 0.0f) {           // Z follows the drift until the loop takes over again
    uint32_t pm = irqSave();
    zt = ivZ0 + ivZff * 1e-3f * (float)(millis() - ivTz);
    irqRestore(pm);
  }
  {                                                        // the bias the junction sees (0.88 Hz low pass)
    const uint32_t us = micros();
    const float dt = 1e-6f * (float)(us - ivUs);
    ivUs = us;
    const float prev = ivBf;
    ivBf += (bcmd - ivBf) * (1.0f - expf(-dt / IV_BIAS_TAU_S));
    const float f = PRM(iv_ref_factor);
    if ((ivPhase == IV_UP || ivPhase == IV_DOWN || ivPhase == IV_TAIL) && prev != ivBf &&
        (prev - ivB0) * (ivBf - ivB0) <= 0.0f) {          // the filtered bias passed the old bias
      const float ratio = iAbsLP / fmaxf(ivI0, 1.0f);
      evBegin("iv_ref"); evKV("b", ivBf, 4); evKV("i", iAbsLP, 2); evKV("ratio", ratio, 3); evEnd();
      if (f > 0.0f && (ratio > f || ratio < 1.0f / f)) {   // the gap moved: stop, back to the old bias, close the loop
        evBegin("iv_leg"); evKS("dir", "end"); evKV("b", bcmd, 4); evKV("rate", 0.0f, 4); evEnd();
        ivReason = "ref";
        ivPhase = IV_DRAIN; ivT0 = millis();
      }
    }
  }
  const bool there = (bcmd == bt);
  switch (ivPhase) {
    case IV_GO:
      if (there) { ivPhase = IV_SETTLE; ivT0 = millis(); }
      break;
    case IV_SETTLE:
      if (millis() - ivT0 >= IV_SETTLE_MS) {
        streamAll = true;
        evBegin("iv_leg"); evKS("dir", "up"); evKV("b", bcmd, 4); evKV("rate", ivRate, 4); evEnd();
        ivSetBias(ivMax, ivRate);
        ivPhase = IV_UP;
      }
      break;
    case IV_UP:
      if (there) {
        evBegin("iv_leg"); evKS("dir", "down"); evKV("b", bcmd, 4); evKV("rate", -ivRate, 4); evEnd();
        ivSetBias(ivMin, ivRate);
        ivPhase = IV_DOWN;
      }
      break;
    case IV_DOWN:
      if (there) {
        if (--ivLeft > 0) {                                // another up/down cycle (drift averages out between legs)
          evBegin("iv_leg"); evKS("dir", "up"); evKV("b", bcmd, 4); evKV("rate", ivRate, 4); evEnd();
          ivSetBias(ivMax, ivRate);
          ivPhase = IV_UP;
        } else {
          evBegin("iv_leg"); evKS("dir", "end"); evKV("b", bcmd, 4); evKV("rate", 0.0f, 4); evEnd();
          ivPhase = IV_TAIL; ivT0 = millis();
        }
      }
      break;
    case IV_TAIL:
      if (millis() - ivT0 >= IV_TAIL_MS) { ivPhase = IV_DRAIN; ivT0 = millis(); }
      break;
    case IV_DRAIN:                                         // send the queued samples, then back to the old bias
      if (recTail == recHead || millis() - ivT0 > 3000) {
        streamAll = false;
        ivSetBias(ivB0, 0.0f);
        biasT = millis();
        ivPhase = IV_BACK;
      }
      break;
    case IV_BACK:
      if (there) { ivPhase = IV_BACKWAIT; ivT0 = millis(); }
      break;
    case IV_BACKWAIT:
      if (millis() - ivT0 >= IV_SETTLE_MS) {
        const bool back = canEnableFb();
        if (back) ctlStartFb();
        else {                                             // too close (gap drifted shut): retract, else hold
          if (iAbsLP > tripLevel()) ctlRetract(); else ctlHoldZ();
          sysState = ST_IDLE;
        }
        ivEnd(ivReason, back);
      }
      break;
    default:
      ivPhase = IV_OFF;
  }
}

// ============================================================== raw stream for the noise spectrum
static uint32_t srT0 = 0, srMs = 0;

static uint32_t srDrops0 = 0;                            // recDrops when the stream started
static void streamEnd(const char *reason) {
  streamAll = false;
  evBegin("stream_end"); evKS("reason", reason); evKI("drops", (long)(recDrops - srDrops0)); evEnd();
  srPhase = SR_OFF;
}

static bool startStream(float s) {
  if (s < 0.5f || s > 30.0f) { err("stream <seconds>: 0.5..30"); return false; }
  if (streamAll || dcPhase != DC_OFF || ivPhase != IV_OFF || srPhase != SR_OFF) {
    err("stream: busy (decay, I-V sweep or another stream)"); return false;
  }
  srT0 = millis(); srMs = (uint32_t)(s * 1000.0f); srDrops0 = recDrops;
  evBegin("stream_start"); evKV("s", s, 2); evKS("state", STATE_NAME[sysState]); evKI("fb", zMode == ZM_FB ? 1 : 0); evEnd();
  streamAll = true;
  srPhase = SR_RUN;
  return true;
}

static void streamTick() {
  if (srPhase == SR_RUN) {
    if (millis() - srT0 >= srMs) { srPhase = SR_DRAIN; srT0 = millis(); }
  } else if (srPhase == SR_DRAIN) {
    if (recTail == recHead || millis() - srT0 > 3000) streamEnd("done");
  }
}

// ============================================================== unload
static int32_t ulLeft = 0;

static bool startUnload(long n) {
  if (sysState == ST_APPROACH || sysState == ST_SCANNING || sysState == ST_UNLOAD || sysState == ST_CALIB) { err("unload not possible in this state"); return false; }
  if (!ensureStepSign()) { err("stepper direction unknown (no MSCNT response from the driver)"); return false; }
  if (stepBusy()) { err("stepper busy, wait for the move to finish"); return false; }
  if (n < 0) n = 0;
  cancelSequences("unload");                              // ends a running decay or manual step job
  ctlSetTargets(xt, yt, zmaxFor(xt, yt), bt, PRM(retract_slew_Vps));
  ulLeft = n + (long)PRM(backlash_units);
  ulPhase = UL_RETRACT;
  sysState = ST_UNLOAD;
  evBegin("unload_start"); evKI("n", n); evEnd();
  return true;
}

static void unloadTick() {
  if (ulPhase == UL_OFF) return;
  if (sysState != ST_UNLOAD) { ulPhase = UL_OFF; return; }
  if (ulPhase == UL_RETRACT) {
    if (atTargets()) ulPhase = UL_MOVE;
  } else if (!stepBusy()) {
    if (ulLeft > 0) {
      const int32_t u = min(ulLeft, (int32_t)PRM(step_chunk));
      if (stepStart(-1, (uint16_t)u)) ulLeft -= u;
      else { info("unload aborted: the stepper could not move"); ulPhase = UL_OFF; sysState = ST_IDLE; }
    } else {
      homeUnits = 0; nMoves = 0;
      ulPhase = UL_OFF;
      sysState = ST_IDLE;
      evSimple("unload_done");
    }
  }
}

// ============================================================== manual coarse steps
static int32_t sjLeft = 0;
static int8_t  sjDir  = +1;                // sign of the manual step job: negative n = backwards (away from the sample)

static bool startStepJob(long n) {
  if (sysState != ST_IDLE || zMode != ZM_DC) { err("step needs state IDLE (loop open)"); return false; }
  if (n == 0 || n > 100000L || n < -100000L) { err("step <n>: n = -100000..100000, not 0 (negative = backwards, away from the sample)"); return false; }
  if (!ensureStepSign())   { err("stepper direction unknown (no MSCNT response from the driver)"); return false; }
  if (stepBusy() || sjPhase != SJ_OFF) { err("stepper busy"); return false; }
  // retract first, never step with Z extended; step_hold_z0 (temporary, blunt-tip work) goes to Z = 0 V instead, but
  // only for a forward move that is not a reversal: reversing first moves the tip toward the sample (about 300 nm)
  const bool hold0 = PRM(step_hold_z0) > 0.5f && n > 0 && g_lastDir >= 0;
  ctlSetTargets(xt, yt, hold0 ? 0.0f : zmaxFor(xt, yt), bt, PRM(retract_slew_Vps));
  sjDir = (n > 0) ? +1 : -1;
  sjLeft = labs(n);
  sjPhase = SJ_RETRACT;
  return true;
}

static void stepJobTick() {
  if (sjPhase == SJ_OFF) return;
  if (sjPhase == SJ_RETRACT) {
    if (atTargets()) sjPhase = SJ_MOVE;
  } else if (!stepBusy()) {
    if (sjLeft > 0) {
      const long u = min((long)sjLeft, (long)PRM(step_chunk));
      if (stepStart(sjDir, (uint16_t)u)) sjLeft -= u;
      else { info("step aborted: the stepper could not move"); sjPhase = SJ_OFF; }
    } else {
      sjPhase = SJ_OFF;
    }
  }
}

// ============================================================== scan
static uint16_t linesReported = 0;

static bool startScan() {
  const uint8_t mode = (uint8_t)PRM(scan_mode);
  if (dcPhase != DC_OFF || ivPhase != IV_OFF || sptPhase != SPT_OFF) { err("scan: a decay, I-V sweep or speed test is running"); return false; }
  bool openLoop = false;
  if (mode == SM_HOLD) {
    // Z held, no loop: from IDLE (anywhere, e.g. retracted, to see artefacts) or from TUNNELING (the loop is opened,
    // but only after every check below has passed)
    openLoop = (sysState == ST_TUNNELING && zMode == ZM_FB);
    if (!openLoop && (sysState != ST_IDLE || zMode != ZM_DC)) { err("scan_mode 2 (Z held) needs IDLE or TUNNELING"); return false; }
    if (stepBusy() || sjPhase != SJ_OFF || ulPhase != UL_OFF) { err("stepper busy"); return false; }
  } else if (sysState != ST_TUNNELING || zMode != ZM_FB) {
    err("scan needs TUNNELING with the loop closed (scan_mode 2 scans with Z held, also without tunneling)"); return false;
  }
  if (!biasSettled()) { err("bias settling"); return false; }
  const float size = PRM(scan_size_V), x0 = PRM(scan_x0_V), y0 = PRM(scan_y0_V);
  // the loop needs 1 V of room (a held Z none), plus what the tilt feed-forward adds at the corners
  const float zneed = fabsf(zcmd) + (mode == SM_HOLD ? 0.0f : 1.0f) +
                      (fabsf(PRM(scan_tilt_x)) + fabsf(PRM(scan_tilt_y))) * (size * 0.7072f + fmaxf(fabsf(x0), fabsf(y0)));   // corners up to size/sqrt2 off when rotated
  // the four corners of the (rotated) scan frame
  const float ang = PRM(scan_angle_deg) * (float)(M_PI / 180.0), ca = cosf(ang), sa = sinf(ang);
  const bool swp = PRM(scan_swap_xy) > 0.5f;
  for (int sx = -1; sx <= 1; sx += 2) {
    for (int sy = -1; sy <= 1; sy += 2) {
      const float u = sx * size / 2, v = sy * size / 2, a = swp ? v : u, b = swp ? u : v;
      const float cx = x0 + a * ca - b * sa, cy = y0 + a * sa + b * ca;
      if (!checkMove(cx, cy, 0.0f, 0.0f)) { Serial.print("! refused: scan area: "); Serial.println(whyBuf); return false; }
      if (zmaxFor(cx, cy) < zneed) {
        Serial.print("! refused: scan corner ("); Serial.print(cx, 2); Serial.print(", "); Serial.print(cy, 2);
        Serial.print(") V leaves Z range "); Serial.print(zmaxFor(cx, cy), 1);
        Serial.print(" V, the loop needs "); Serial.print(zneed, 1); Serial.println(" V");
        return false;
      }
    }
  }
  const uint16_t nx = (uint16_t)PRM(scan_nx), ny = (uint16_t)PRM(scan_ny);
  const float lt = PRM(line_time_s);
  linesReported = 0;
  if (openLoop) { ctlStopFb(); sysState = ST_IDLE; }
  ctlStartScan(size, x0, y0, nx, ny, lt, mode);
  sysState = ST_SCANNING;
  evBegin("scan_start");
  evKI("nx", nx); evKI("ny", ny); evKV("size", size, 4); evKV("x0", x0, 4); evKV("y0", y0, 4);
  evKV("line_time", lt, 3); evKV("bias", bt, 4); evKV("sp", PRM(setpoint_pA), 2);
  evKI("mode", mode); evKV("scale", PRM(scan_loop_scale), 3); evKV("tx", PRM(scan_tilt_x), 5); evKV("ty", PRM(scan_tilt_y), 5);
  {
    const int raster = (int)PRM(scan_raster);
    evKI("raster", raster); evKV("ff", PRM(scan_flyback_factor), 2);
    evKI("repeat", raster == SR_SAME ? 1 : 0); evKI("bwd", raster <= SR_SAME ? 1 : 0);   // bwd: a backward image too
  }
  evKV("z0", zcmd, 5);
  evKV("angle", PRM(scan_angle_deg), 2); evKI("swap", PRM(scan_swap_xy) > 0.5f ? 1 : 0);
  evEnd();
  // a pixel clock at a simple multiple or fraction of 100 Hz would put the 100 Hz line at a fixed image position
  const float r = ((float)nx / lt) / 100.0f;
  for (int k = 1; k <= 4; k++) {
    const float m = r * k;
    if (roundf(m) >= 1.0f && fabsf(m - roundf(m)) < 0.01f * m) {
      info("note: the pixel rate is close to a simple multiple or fraction of 100 Hz; change the line time (a 100 Hz line is present)");
      break;
    }
  }
  return true;
}

static uint32_t pixDropsReported = 0;
static void scanLoopTick() {
  if (pixTail != pixHead) return;                          // pixels first, so P never follows line_done / scan_done
  while (linesReported < scLinesDone) {
    linesReported++;
    evBegin("line_done"); evKI("n", linesReported); evKI("holds", (long)scHoldsTotal); evEnd();
  }
  if (scanDoneFlag) {
    const uint8_t why = scanDoneFlag;
    scanDoneFlag = 0;
    if (pixDrops != pixDropsReported) {
      Serial.print("# WARNING: "); Serial.print(pixDrops - pixDropsReported);
      Serial.println(" pixels were lost (pixel buffer overflow): use a longer line time or fewer pixels");
      pixDropsReported = pixDrops;
    }
    static const char *const WHY[] = { "stopped", "done", "stopped", "trip", "lost", "guard" };
    evBegin("scan_done"); evKS("reason", WHY[why <= 5 ? why : 2]);
    if (why != 1) { evKI("line", scEndLine); evKI("px", scEndPx); evKS("pass", scEndPass == 1 ? "bwd" : (scEndPass == 2 ? "fly" : "fwd")); }
    if (why == 3 || why == 5) { evKV("i", tripI, 0); evKI("sat", tripSat ? 1 : 0); }
    evKI("holds", (long)scHoldsTotal);
    evEnd();
    if (sysState == ST_SCANNING) sysState = (zMode == ZM_FB) ? ST_TUNNELING : ST_IDLE;
  }
}

// ============================================================== cancel, retract, faults
static void cancelSequences(const char *reason) {
  if (apPhase != AP_OFF) apEnd(reason, false);
  if (scPhase != SCL_OFF) stepcalEnd("abort");
  if (sptPhase != SPT_OFF) speedtestEnd("abort");
  if (sysState == ST_APPROACH) sysState = ST_IDLE;
  if (dcPhase != DC_OFF) decayEnd("abort", false);
  if (ivPhase != IV_OFF) { ivSetBias(ivB0, 0.0f); biasT = millis(); ivEnd("abort", false); }
  if (srPhase != SR_OFF) streamEnd("abort");
  if (ulPhase != UL_OFF) { ulPhase = UL_OFF; if (sysState == ST_UNLOAD) sysState = ST_IDLE; }
  sjPhase = SJ_OFF;
}

// retract: accepted in every state. Stops everything, opens the loop, pulls Z to full retract.
// The stepper is not touched (a running move finishes, so the bookkeeping stays valid).
static void doRetract(const char *reason) {
  ctlScanStop();                                           // lateral targets back to the centre first
  ctlRetract();
  cancelSequences(reason);
  idleUnlessFault();
}

static bool rtReported = false;
static void isrEventsTick() {
  if (rtFault && !rtReported) {
    rtReported = true;
    Serial.print("# FAULT runtime assert: an electrode reached "); Serial.print(rtFaultV, 2);
    Serial.println(" V. All channels forced to 0 V; send 'retract' then 'clear'.");
    evBegin("fault"); evKS("reason", "runtime"); evEnd();
    cancelSequences("fault");
  }
  if (tripHit) {
    tripHit = false;
    Serial.print("# FAULT tip protection: |I| = "); Serial.print(tripI, 0);
    Serial.print(" pA, saturated="); Serial.print(tripSat ? 1 : 0);
    Serial.println(guardHit ? "; edge guard held the scan longer than scan_guard_ms: loop opened, retracting. "
                              "Send 'clear' to continue." : "; loop opened, retracting. Send 'clear' to continue.");
    evBegin("fault"); evKS("reason", guardHit ? "guard" : "tip"); evKV("i", tripI, 0); evKI("sat", tripSat ? 1 : 0);
    evEnd();
    cancelSequences("fault");
  }
  if (lostHit) {
    lostHit = false;
    evSimple("tunnel_lost");
    cancelSequences("lost");
  }
}

static void powerTick() {
  if (powerDownPending && fabsf(xcmd) + fabsf(ycmd) + fabsf(zcmd) + fabsf(bcmd) < 0.004f) {
    doPowerOff();
    evSimple("power_off");
  }
}

static void sequencesTick() {
  isrEventsTick();
  zeroiTick();
  approachTick();
  stepcalTick();
  speedtestTick();
  decayTick();
  ivTick();
  streamTick();
  unloadTick();
  stepJobTick();
  scanLoopTick();
  powerTick();
}

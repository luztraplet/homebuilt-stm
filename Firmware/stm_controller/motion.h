// motion.h : the control ISR (20 kHz) and everything it owns:
//   slew-limited DC moves, the Z feedback loop (PI, updated once per new ADC sample),
//   the approach ramp with contact detection, the decay ramp, the raster generator (four line
//   patterns with raised-cosine moves, three scan modes, tilt feed-forward), the runtime assert and the DAC writes
//   (optionally with first-order sigma-delta dither on X, Y and Z).
// The ISR never blocks. loop() runs the sequences (sequences.h) and talks to the ISR only
// through the ctl*() helpers below (which briefly disable interrupts) and the flags.
#pragma once

// ============================================================== commanded values
// Logical values in volts (raw DAC convention for Z: positive = tip away from the surface).
static volatile float xcmd = 0, ycmd = 0, zcmd = 0, bcmd = 0;     // what is being output now
static volatile float xt = 0, yt = 0, zt = 0, bt = 0;              // DC targets
static volatile float zrate = 10.0f;                               // V/s, DC moves of Z
static volatile float brate = 0.0f;                                // V/s, bias ramp of the I-V sweep (0 = slew_Vps)

enum { ZM_DC = 0, ZM_FB, ZM_RAMP };
static volatile uint8_t zMode = ZM_DC;

// ============================================================== current measurement
static volatile float    offsetPA = 0.0f;           // TIA / ADC offset from zeroi
static volatile bool     zeroiDone = false;
static volatile uint32_t zeroiN = 0;                // samples still to average
static double            zeroiAcc = 0;
static volatile bool     zeroiFinished = false;
static volatile float    lastI = 0.0f;              // signed, as reported
static volatile float    iAbsLP = 0.0f;             // |I| low pass over ~10 samples
static volatile bool     lastSat = false;
static volatile float    ipkSince = 0.0f;           // per-sample peak |I| since the last status line (reset on '?')
static volatile bool     ipkSat = false;            // the ADC saturated since the last status line
static volatile uint32_t isrMaxCyc = 0;             // longest control ISR since the last status line (CPU cycles)

// ============================================================== feedback state
static float             zint = 0.0f;
static bool              fbWasLog = false;               // controller type of the last sample (linear or log)
static float             fbLastKp = -1.0f;               // proportional gain of the last sample (-1 = none yet): gain changes are bumpless
static const float       LOG_RATIO_MIN = 0.05f;          // log loop: |I|/setpoint is limited to 1/20 ...
static const float       LOG_E_MAX = 3.0f;               // ... and the error to +3 ln units (20 x), so the drive stays bounded
static float             pinT = 0.0f;
static volatile uint32_t okSamples = 0;             // consecutive samples within the tunneling window
// Settle check (approach, speed test): a low pass of ln(|I| / setpoint) must stay within ln(1 + fb_tol) for
// settle_req_ms. Raw single samples are too noisy for this: counting raw samples in a row (340 within +-30 %), one
// outlier resets the count, and 13 of 34 approaches on HOPG ended 'nosettle' at the setpoint.
static volatile float    setLP = 3.0f, setSlow = 3.0f; // ln error: low pass settle_tau_ms, and 0.5 s
static volatile uint32_t setOk = 0;                  // samples in a row with |setLP| inside the band
static volatile uint32_t stN = 0, stIn = 0, stRun = 0, stRunMax = 0;   // raw samples: count, in band, runs
static volatile float    stSum = 0.0f, stSum2 = 0.0f;                  // sum and sum of squares of the ln error
static inline void settleResetISR() {
  setLP = setSlow = 3.0f; setOk = 0;
  stN = stIn = stRun = stRunMax = 0; stSum = stSum2 = 0.0f;
}
static volatile uint32_t graceTicks = 0;            // trip / over-range ignored while > 0
static volatile bool     tripHit = false, tripSat = false, lostHit = false;
static volatile float    tripI = 0.0f;
static volatile bool     rtFault = false;
static volatile float    rtFaultV = 0.0f;

// ============================================================== ramp, detection, press
static volatile bool     rampActive = false, rampDone = false;
static volatile int8_t   rampDir = -1;
static volatile float    rampSpeed = 1.0f, rampLimit = 0.0f;
static volatile bool     detectOn = false, floorOn = false, floorHit = false;
enum { DA_APPROACH = 0, DA_PROBE, DA_DECAY };       // what detection does: close the loop (approach, speed test), report and retract (step test), close the loop without back-off (decay return)
static volatile uint8_t  detectAction = DA_APPROACH;
static volatile uint8_t  detDeb = 0;
static volatile uint32_t floorLow = 0;
static volatile float    rampPeak = 0.0f, rampPeakZ = 0.0f;
static volatile bool     detHit = false, detSat = false, detOverrange = false;
static volatile float    detZ = 0.0f, detI = 0.0f;
// Overshoot after a detection: the peak |I| over PEAK_SAMPLES samples from the detection on (det_peak event).
// The approach speed test measures it; the approach and the step test report it too.
static volatile uint32_t pkLeft = 0;
static volatile float    pkI = 0.0f, pkZ = 0.0f;
static volatile bool     pkSat = false, pkDone = false;

// ============================================================== sample records and pixels
struct Rec { uint64_t t; float i, x, y, z; uint8_t flags; };
static const uint16_t RECN = 512;
static Rec recq[RECN];
static volatile uint16_t recHead = 0, recTail = 0;
static volatile uint32_t recDrops = 0;
static volatile bool     streamAll = false;         // every sample goes out as a T line (decay test)

static inline void pushRec(uint64_t t, float i, bool sat) {
  uint16_t h = recHead;
  uint16_t nh = (h + 1) % RECN;
  if (nh == recTail) { recDrops++; return; }
  recq[h].t = t; recq[h].i = i; recq[h].x = xcmd; recq[h].y = ycmd; recq[h].z = zcmd;
  recq[h].flags = sat ? 1 : 0;
  __asm__ volatile ("" ::: "memory");
  recHead = nh;
}

struct Pix { uint16_t line, px; float z, i; uint8_t dir; };      // dir 0 forward, 1 backward
static const uint16_t PIXN = 1024;
static Pix pixq[PIXN];
static volatile uint16_t pixHead = 0, pixTail = 0;
static volatile uint32_t pixDrops = 0;

static inline void pushPix(uint16_t line, uint16_t px, float z, float i, uint8_t dir) {
  uint16_t h = pixHead;
  uint16_t nh = (h + 1) % PIXN;
  if (nh == pixTail) { pixDrops++; return; }
  pixq[h].line = line; pixq[h].px = px; pixq[h].z = z; pixq[h].i = i; pixq[h].dir = dir;
  __asm__ volatile ("" ::: "memory");
  pixHead = nh;
}

// ============================================================== scan state (ISR owned)
// scan_raster picks the pattern of one line (pixels dir 0 = recorded forward, dir 1 = recorded backward):
//   0 forward/backward: SC_FWD, SC_RET at the same Y (both recorded), then SC_YSTEP to the next line
//   1 same line:        SC_FWD, SC_RET, no Y move (the same line again)
//   2 serpentine:       one recorded pass per line, the direction alternates (even lines SC_FWD, odd SC_RET), SC_YSTEP between
//   3 fast flyback:     SC_FWD recorded, then SC_FLY back to the line start together with the move to the next line,
//                       not recorded, in line_time / scan_flyback_factor
// The unrecorded moves (to the first corner, Y step, flyback) follow a raised cosine: no velocity jump at either end.
enum { SC_OFF = 0, SC_GOTO, SC_SETTLE, SC_FWD, SC_RET, SC_YSTEP, SC_FLY };
enum { SM_CC = 0, SM_SLOW, SM_HOLD };                 // scan_mode: constant current, slow loop / constant height, Z held (no loop)
enum { SR_FWDBWD = 0, SR_SAME, SR_SERP, SR_FLY };     // scan_raster
static volatile uint8_t  scanPhase = SC_OFF;
static uint8_t           scMode = SM_CC;
static float             scSize, scX0, scY0, scTiltX = 0, scTiltY = 0, scLoopScale = 1.0f;
// Scan geometry: the raster runs in scan coordinates u (fast axis) and v (slow axis), both -size/2 .. +size/2 about
// the centre. scan_swap_xy exchanges them (fast axis along Y), then scan_angle_deg rotates the frame:
//   x = x0 + a cos - b sin,  y = y0 + a sin + b cos,   (a, b) = (u, v), or (v, u) with the swap.
static float             scCos = 1.0f, scSin = 0.0f, scU = 0, scV = 0, scVFrom = 0, scUFrom = 0;
static float             scGoX = 0, scGoY = 0;        // where the move to the first corner started
static bool              scSwap = false;
static uint8_t           scRaster = SR_FWDBWD;
static uint32_t          scLineTicks = 1, scYTicks = 1, scFlyTicks = 1, scGoTicks = 1, scTick = 0;
static uint16_t          scNx = 0, scNy = 0, scLine = 0, scPx = 0;
static float             accZ = 0, accI = 0;
static uint16_t          accN = 0;
static volatile uint16_t scLinesDone = 0;
static volatile uint8_t  scanDoneFlag = 0;          // 1 finished, 2 stopped, 3 trip, 4 lost, 5 guard; cleared by loop()
static uint16_t          scEndLine = 0, scEndPx = 0;   // where the scan ended (line, pixel, pass)
static uint8_t           scEndPass = 0;            // 0 forward, 1 backward, 2 flyback
// Edge guard: with the loop closed, |I| above scan_guard_factor x setpoint stops the raster (X, Y wait, no
// pixels are recorded) until the loop has the current back within 2x of the setpoint for ~5 ms; longer than
// scan_guard_ms is a fault. An uphill step edge then does not trip the scan at once.
static volatile bool     scHold = false;
static uint32_t          scHoldSamples = 0, scHoldOk = 0;
static volatile uint32_t scHoldsTotal = 0;
static volatile float    zff = 0.0f;                  // tilt feed-forward added to Z while a scan runs (V)

static inline void scanMap(float u, float v, float *x, float *y) {
  const float a = scSwap ? v : u, b = scSwap ? u : v;
  *x = scX0 + a * scCos - b * scSin;
  *y = scY0 + a * scSin + b * scCos;
}

// ============================================================== helpers
// raised cosine: fraction of the way at time fraction f (0..1); zero velocity at both ends, peak pi/2 x the mean
static inline float rcos(float f) {
  if (f <= 0.0f) return 0.0f;
  if (f >= 1.0f) return 1.0f;
  return 0.5f * (1.0f - cosf((float)M_PI * f));
}

static inline float slewTo(float cur, float tgt, float rate, float dt) {
  const float step = rate * dt;
  if (fabsf(tgt - cur) <= step) return tgt;
  return cur + (tgt > cur ? step : -step);
}

static inline void ctlRetractISR() {                 // ISR context or interrupts disabled
  rampActive = false; detectOn = false; floorOn = false;
  zMode = ZM_DC;
  zt = zmaxFor(xt, yt);                              // the DC branch below clamps to the actual X, Y
  zrate = PRM(retract_slew_Vps);
}

// End of a scan: the feed-forward is folded into the loop integrator (or the DC target) so Z does not step.
static inline void scanFinishISR(uint8_t why) {
  scEndLine = scLine; scEndPx = scPx; scEndPass = (scanPhase == SC_RET) ? 1 : ((scanPhase == SC_FLY) ? 2 : 0);
  scHold = false;
  // loop closed: fold the feed-forward into the integrator (no step; the loop follows the surface back).
  // Z held (no loop, no trip guard after the scan): keep only a positive feed-forward (tip farther away); a negative
  // one is dropped, so Z moves away from the surface while X, Y go back to the centre, never toward it
  if (zMode == ZM_FB) zint += zff; else zt += fmaxf(zff, 0.0f);
  zff = 0.0f;
  scanPhase = SC_OFF;
  xt = scX0; yt = scY0;
  scanDoneFlag = why;
}
static inline void scanAbortISR(uint8_t why) {
  if (scanPhase != SC_OFF) scanFinishISR(why);
}

static volatile bool guardHit = false;              // the last fault came from the edge guard
static void tipFault(float ia, bool sat, bool guard = false) {
  scanAbortISR(guard ? 5 : 3);
  guardHit = guard;
  ctlRetractISR();
  tripI = ia; tripSat = sat; tripHit = true;
  sysState = ST_FAULT;
}

static void handleDetection(float iRep, bool sat) {
  pkLeft = PEAK_SAMPLES; pkI = fabsf(iRep); pkZ = zcmd; pkSat = sat; pkDone = false;
  if (detectAction == DA_PROBE) {                    // stepcal: report the contact position, retract at once
    detZ = zcmd; detI = iRep; detSat = sat; detHit = true; detOverrange = sat;
    detectOn = false; rampActive = false;
    ctlRetractISR();
    return;
  }
  if (detectAction == DA_DECAY) {                    // decay return: close the loop at once
    detZ = zcmd; detI = iRep; detSat = sat; detHit = true;
    detectOn = false; rampActive = false;
    if (sat) {
      detOverrange = true;
      ctlRetractISR();
    } else {
      detOverrange = false;
      zint = zcmd; pinT = 0.0f; okSamples = 0; fbLastKp = -1.0f; settleResetISR();
      graceTicks = GRACE_TICKS;
      zMode = ZM_FB;
    }
    return;
  }
  detZ = zcmd; detI = iRep; detSat = sat; detHit = true;
  detOverrange = false;
  detectOn = false;
  if (sat) {                                         // over-range: a crash, not tunneling
    detOverrange = true;
    ctlRetractISR();
  } else {                                           // close the loop right here, the overshoot is pulled back
    rampActive = false;
    // detect_backoff_V (default 0): step Z back by about the overshoot that the detection delay lets through
    // (speed x latency) before the loop takes over, so the loop starts near the setpoint instead of at the overshoot
    const float zl = zmaxFor(xcmd, ycmd);
    float z = zcmd + PRM(detect_backoff_V);
    if (z > zl) z = zl;
    zcmd = z;
    zint = zcmd; pinT = 0.0f; okSamples = 0; fbLastKp = -1.0f; settleResetISR();
    graceTicks = GRACE_TICKS;
    zMode = ZM_FB;
  }
}

// ============================================================== once per new ADC sample
static uint32_t zeroiTotal = 1000;                   // samples zeroi averages (ZEROI_SAMPLES at its start)
static void onSample(float raw_pA, bool sat, uint64_t t) {
  if (zeroiN > 0) {
    zeroiAcc += raw_pA;
    if (--zeroiN == 0) {
      offsetPA = (float)(zeroiAcc / (double)zeroiTotal);
      zeroiDone = true; zeroiFinished = true;
    }
  }
  const float iRep = PRM(isign) * (raw_pA - offsetPA);
  const float ia = fabsf(iRep);
  lastI = iRep; lastSat = sat;
  iAbsLP += (ia - iAbsLP) * 0.1f;
  pushRec(t, iRep, sat);
  if (ia > ipkSince) ipkSince = ia;
  if (sat) ipkSat = true;
  if (pkLeft > 0) {                                  // overshoot after a detection
    if (ia > pkI) { pkI = ia; pkZ = zcmd; }
    if (sat) pkSat = true;
    if (--pkLeft == 0) pkDone = true;
  }
  const bool scanning = (scanPhase == SC_FWD || scanPhase == SC_RET || scanPhase == SC_YSTEP || scanPhase == SC_FLY);

  const float sp = PRM(setpoint_pA);
  switch (zMode) {
    case ZM_FB: {
      const float trip = PRM(trip_factor) * sp;          // 0 = off
      if (sat || (graceTicks == 0 && trip > 0.0f && ia > trip)) {    // saturation: at once, also during the grace time
        tipFault(ia, sat);
        break;
      }
      const float e = ia - sp;                           // linear error in pA: settle check, T lines
      const float zl = zmaxFor(xcmd, ycmd);
      const bool  logLoop = PRM(loop_log) > 0.5f;
      float eu, kpu, kiu;                                // what the PI controller works on
      if (logLoop) {                                     // error in ln units: loop gain does not depend on the current
        float r = ia / sp;
        if (r < LOG_RATIO_MIN) r = LOG_RATIO_MIN;
        eu = logf(r);
        if (eu > LOG_E_MAX) eu = LOG_E_MAX;
        kpu = PRM(kp_log); kiu = PRM(ki_log);
      } else {
        eu = e; kpu = PRM(kp); kiu = PRM(ki);
      }
      if (scanning && scMode == SM_SLOW) { kpu *= scLoopScale; kiu *= scLoopScale; }   // slow loop / constant height
      if (logLoop != fbWasLog || kpu != fbLastKp) {      // loop type or gain changed while running: no step in Z
        if (fbLastKp >= 0.0f) zint = zcmd - zff - kpu * eu;   // (not on the first sample after the loop closed)
        fbWasLog = logLoop;
        fbLastKp = kpu;
      }
      zint += kiu * eu * ADC_DT;
      if (zint > zl) zint = zl;
      if (zint < -zl) zint = -zl;
      float z = zint + kpu * eu + zff;
      if (z > zl) z = zl;
      if (z < -zl) z = -zl;
      zcmd = z;
      if (fabsf(e) <= PRM(fb_tol) * sp) okSamples++; else okSamples = 0;
      {                                                  // settle check on a low pass, and statistics
        float r = ia / sp;
        if (r < LOG_RATIO_MIN) r = LOG_RATIO_MIN;
        float le = logf(r);
        if (le > LOG_E_MAX) le = LOG_E_MAX;
        const float tau = PRM(settle_tau_ms) * 1e-3f;
        setLP += (le - setLP) * (ADC_DT / (tau + ADC_DT));
        setSlow += (le - setSlow) * (ADC_DT / (0.5f + ADC_DT));
        if (fabsf(setLP) <= logf(1.0f + PRM(fb_tol))) setOk++; else setOk = 0;
        stN++; stSum += le; stSum2 += le * le;
        if (fabsf(e) <= PRM(fb_tol) * sp) { stIn++; if (++stRun > stRunMax) stRunMax = stRun; } else stRun = 0;
      }
      if (scanning && PRM(scan_guard_factor) > 0.0f) {   // edge guard
        if (!scHold) {
          if (ia > PRM(scan_guard_factor) * sp) { scHold = true; scHoldSamples = 0; scHoldOk = 0; scHoldsTotal++; }
        } else {
          scHoldSamples++;
          if (ia < 2.0f * sp && ia > 0.5f * sp) { if (++scHoldOk >= GUARD_OK_SAMPLES) scHold = false; }
          else scHoldOk = 0;
          if (scHold && (float)scHoldSamples * ADC_DT * 1000.0f > PRM(scan_guard_ms)) { tipFault(ia, sat, true); break; }
        }
      }
      if (fabsf(z) >= zl - 1e-4f) {                  // Z pinned at a limit: tunneling lost
        pinT += ADC_DT;
        if (pinT * 1000.0f >= PRM(z_pin_ms)) {
          scanAbortISR(4);
          ctlRetractISR();
          lostHit = true;
          sysState = ST_IDLE;
        }
      } else {
        pinT = 0.0f;
      }
      break;
    }
    case ZM_RAMP:
      if (rampActive) {
        if (ia > rampPeak) { rampPeak = ia; rampPeakZ = zcmd; }
        if (detectOn) {
          if (ia >= PRM(detect_frac) * sp) { if (detDeb < 255) detDeb++; } else detDeb = 0;
          if (sat || detDeb >= (uint8_t)PRM(detect_n)) { handleDetection(iRep, sat); break; }
        }
        if (floorOn) {
          if (ia < 2.0f * NOISE_PA) floorLow++; else floorLow = 0;
          if (floorLow >= FLOOR_SAMPLES) { floorHit = true; rampActive = false; }
        }
      }
      break;
    case ZM_DC:
      // Z held while a scan runs without the loop (scan_mode 2): the tip may come near the surface, so the same
      // protection as with the loop closed applies
      if (scanPhase != SC_OFF && scMode == SM_HOLD) {
        const float trip = (PRM(trip_factor) > 0.0f ? PRM(trip_factor) : 20.0f) * sp;
        if (sat || ia > trip) tipFault(ia, sat);
      }
      break;
    default:
      break;
  }

  if ((scanPhase == SC_FWD || scanPhase == SC_RET) && !scHold) { accZ += zcmd; accI += iRep; accN++; }
}

// ============================================================== raster, once per control tick
static inline void flushPixels(float frac, uint8_t dir) {
  // pixels are numbered in forward order on both passes: the backward pass fills them from nx-1 down to 0
  uint16_t nNow = (uint16_t)fminf(frac * (float)scNx, (float)scNx);
  while (scPx < nNow && scPx < scNx) {
    const uint16_t px = dir ? (uint16_t)(scNx - 1 - scPx) : scPx;
    if (accN > 0) pushPix(scLine, px, accZ / accN, accI / accN, dir);
    else          pushPix(scLine, px, zcmd, lastI, dir);
    scPx++; accZ = accI = 0; accN = 0;
  }
}

static inline void scanPassISR(uint8_t phase) {      // start a recorded pass (SC_FWD or SC_RET)
  scanPhase = phase; scTick = 0; scPx = 0; accZ = accI = 0; accN = 0;
}
static inline float scanLineV(uint16_t line) {        // slow-axis position of a line
  return -0.5f * scSize + scSize * (float)line / (float)(scNy > 1 ? scNy - 1 : 1);
}
// A line is complete: count it, then on to the next one in the pattern of scan_raster.
static void scanLineDoneISR() {
  scLinesDone++;
  scLine++;
  if (scLine >= scNy) { scanFinishISR(1); return; }
  switch (scRaster) {
    case SR_SAME: scanPassISR(SC_FWD); break;                       // Y stays, the same line again
    case SR_FLY:  scanPhase = SC_FLY; scTick = 0; scUFrom = scU; scVFrom = scV; break;
    default:      scanPhase = SC_YSTEP; scTick = 0; scVFrom = scV; break;   // forward/backward, serpentine
  }
}

static void scanTick() {
  switch (scanPhase) {
    case SC_GOTO: {                                   // to the first corner, raised cosine, not recorded
      scTick++;
      const float f = rcos((float)scTick / (float)scGoTicks);
      xcmd = scGoX + (xt - scGoX) * f;
      ycmd = scGoY + (yt - scGoY) * f;
      if (scTick >= scGoTicks) { xcmd = xt; ycmd = yt; scanPhase = SC_SETTLE; scTick = 0; }
      break;
    }
    case SC_SETTLE:
      if (++scTick >= (uint32_t)CTL_HZ) scanPassISR(SC_FWD);
      break;
    case SC_FWD: {
      if (scHold) break;                              // edge guard: wait for the loop
      scTick++;
      float frac = (float)scTick / (float)scLineTicks;
      if (frac > 1.0f) frac = 1.0f;
      scU = -0.5f * scSize + scSize * frac;
      { float x, y; scanMap(scU, scV, &x, &y); xcmd = xt = x; ycmd = yt = y; }
      flushPixels(frac, 0);
      if (scTick >= scLineTicks) {
        if (scRaster == SR_FWDBWD || scRaster == SR_SAME) scanPassISR(SC_RET);   // the same line backwards
        else scanLineDoneISR();                       // serpentine, flyback: one recorded pass per line
      }
      break;
    }
    case SC_RET: {                                    // backwards, recorded (the same line, or an odd serpentine line)
      if (scHold) break;
      scTick++;
      float f = (float)scTick / (float)scLineTicks;
      if (f > 1.0f) f = 1.0f;
      scU = 0.5f * scSize - scSize * f;
      { float x, y; scanMap(scU, scV, &x, &y); xcmd = xt = x; ycmd = yt = y; }
      flushPixels(f, 1);
      if (scTick >= scLineTicks) scanLineDoneISR();
      break;
    }
    case SC_YSTEP: {                                  // to the next line, raised cosine, not recorded
      if (scHold) break;
      scTick++;
      const float f = rcos((float)scTick / (float)scYTicks);
      scV = scVFrom + (scanLineV(scLine) - scVFrom) * f;
      { float x, y; scanMap(scU, scV, &x, &y); xcmd = xt = x; ycmd = yt = y; }
      if (scTick >= scYTicks) scanPassISR((scRaster == SR_SERP && (scLine & 1)) ? SC_RET : SC_FWD);
      break;
    }
    case SC_FLY: {                                    // fast flyback to the line start plus the move to the next line
      if (scHold) break;
      scTick++;
      const float f = rcos((float)scTick / (float)scFlyTicks);
      scU = scUFrom + (-0.5f * scSize - scUFrom) * f;
      scV = scVFrom + (scanLineV(scLine) - scVFrom) * f;
      { float x, y; scanMap(scU, scV, &x, &y); xcmd = xt = x; ycmd = yt = y; }
      if (scTick >= scFlyTicks) scanPassISR(SC_FWD);
      break;
    }
    default:
      break;
  }
  // tilt feed-forward: a plane through the scan centre, continuous in every phase (also on the way to the corner)
  if (scanPhase != SC_OFF) zff = scTiltX * (xcmd - scX0) + scTiltY * (ycmd - scY0);
}

// ============================================================== the control ISR
static float ditherAcc[NCH] = { 0, 0, 0, 0 };

// DAC code with first-order sigma-delta modulation (error-feedback noise shaping), for X, Y and Z only (never the
// bias): the target is resolved to 1/div of a DAC step, and the fraction is carried to the next tick, so the mean code
// over a few ticks equals the target. At 20 kHz the +-1 LSB toggling lies far above the piezo (316 Hz), TIA (796 Hz)
// and ADC bandwidths; about 12 DAC updates fall into one ADC sample, so div above 8 to 16 gains nothing.
static inline uint16_t toCodeSD(int c, float v, float div) {
  const float fs = DAC_FS[c];
  if (!(v == v)) v = 0.0f;                               // NaN -> 0 V, never a rail
  if (v > fs)  v = fs;
  if (v < -fs) v = -fs;
  const float kt = roundf((v / fs + 1.0f) * 32767.5f * div) / div;   // target, resolved to 1/div of a step
  const float k = kt + ditherAcc[c];
  long n = lroundf(k);
  if (n < 0) n = 0;
  if (n > 65535) n = 65535;
  float e = k - (float)n;
  if (e > 1.0f) e = 1.0f;                                // at the rails the error cannot be paid back: no wind-up
  if (e < -1.0f) e = -1.0f;
  ditherAcc[c] = e;
  return (uint16_t)n;
}

void controlISR() {
  if (!pwr) return;
  const uint32_t c0 = ARM_DWT_CYCCNT;
  if (graceTicks > 0) graceTicks--;

  // ---- new ADC sample
  static uint32_t seen = 0;
  uint32_t seq;
  int32_t  acode;
  uint8_t  fl;
  uint64_t t64;
  {                                                  // the ADC ISR (priority 32) must not tear the copy
    uint32_t pm = irqSave();
    seq = adcSeq; acode = adcCode; fl = adcFlags; t64 = adcT;
    irqRestore(pm);
  }
  if (seq != seen) {
    seen = seq;
    if (!(fl & (2 | 8))) {                           // skip invalid frames and the OSR transition sample
      const float raw = (float)((double)acode * ADC_VLSB / RF_OHM * 1e12);      // pA
      onSample(raw, (fl & 1) != 0, t64);
    }
  }

  // ---- lateral channels: DC slew, or the raster
  if (scanPhase == SC_OFF) {
    xcmd = slewTo(xcmd, xt, PRM(slew_Vps), CTL_DT);
    ycmd = slewTo(ycmd, yt, PRM(slew_Vps), CTL_DT);
  }
  if (scanPhase != SC_OFF) scanTick();
  bcmd = slewTo(bcmd, bt, (brate > 0.0f) ? brate : PRM(slew_Vps), CTL_DT);

  // ---- Z
  switch (zMode) {
    case ZM_DC: {
      const float zl = zmaxFor(xcmd, ycmd);          // Z follows X and Y in: never outside the summer headroom
      const float z = zt + zff;                      // zff is 0 unless a scan with tilt feed-forward runs
      const float tgt = (z > zl) ? zl : ((z < -zl) ? -zl : z);
      zcmd = slewTo(zcmd, tgt, zrate, CTL_DT);
      break;
    }
    case ZM_RAMP:
      if (rampActive) {
        const float zl = zmaxFor(xcmd, ycmd);
        zcmd += (float)rampDir * rampSpeed * CTL_DT;
        bool done = (rampDir > 0) ? (zcmd >= rampLimit) : (zcmd <= rampLimit);
        if (zcmd > zl) { zcmd = zl; done = true; }
        if (zcmd < -zl) { zcmd = -zl; done = true; }
        if (done) { if ((rampDir > 0 && zcmd > rampLimit) || (rampDir < 0 && zcmd < rampLimit)) zcmd = rampLimit; rampActive = false; rampDone = true; }
      }
      break;
    default:                                          // ZM_FB: zcmd is set once per ADC sample
      break;
  }

  // ---- DAC
  uint16_t code[NCH];
  if (rtFault) {
    for (int c = 0; c < NCH; c++) code[c] = 32768;
  } else {
    float xd, yd, zd;
    toDac(xcmd, ycmd, zcmd, &xd, &yd, &zd);
    const float sdDiv = PRM(dac_sd_div);
    if (sdDiv > 1.5f) {
      code[CH_X] = toCodeSD(CH_X, xd, sdDiv);
      code[CH_Y] = toCodeSD(CH_Y, yd, sdDiv);
      code[CH_Z] = toCodeSD(CH_Z, zd, sdDiv);
    } else {
      code[CH_X] = toCode(CH_X, xd);
      code[CH_Y] = toCode(CH_Y, yd);
      code[CH_Z] = toCode(CH_Z, zd);
      ditherAcc[CH_X] = ditherAcc[CH_Y] = ditherAcc[CH_Z] = 0.0f;
    }
    code[CH_B] = toCode(CH_B, bcmd);
    const float worst = electrodeWorst(codeToV(CH_X, code[CH_X]), codeToV(CH_Y, code[CH_Y]), codeToV(CH_Z, code[CH_Z]));
    if (worst > SUMMER_HARD) {                        // runtime assert: everything to 0 V right now
      rtFault = true; rtFaultV = worst;
      rampActive = false; detectOn = false; floorOn = false; zMode = ZM_DC;
      scanAbortISR(2);
      zff = 0.0f;
      xcmd = ycmd = zcmd = 0; xt = yt = zt = 0; bt = bcmd = 0;
      sysState = ST_FAULT;
      for (int c = 0; c < NCH; c++) code[c] = 32768;
    }
  }
  for (int c = 0; c < NCH; c++) {
    if (code[c] != dacLast[c]) {
      dacWrite(DAC_ADDR[c], code[c]);
      dacLast[c] = code[c];
    }
  }
  const uint32_t dc = ARM_DWT_CYCCNT - c0;
  if (dc > isrMaxCyc) isrMaxCyc = dc;
}

// ============================================================== helpers for loop()
static IntervalTimer ctlTimer;

static void ctlSetTargets(float x, float y, float z, float b, float zr) {
  uint32_t pm = irqSave();
  xt = x; yt = y; zt = z; bt = b; zrate = zr;
  zMode = ZM_DC; rampActive = false; detectOn = false; floorOn = false;
  irqRestore(pm);
}

static void ctlRetract() { uint32_t pm = irqSave(); ctlRetractISR(); irqRestore(pm); }

static void ctlHoldZ() {                              // open loop, stay where we are
  uint32_t pm = irqSave();
  rampActive = false; detectOn = false; floorOn = false;
  zMode = ZM_DC; zt = zcmd - zff; zrate = PRM(slew_Vps);   // the DC branch adds zff back: Z stays where it is
  irqRestore(pm);
}

static void ctlStartFb() {                            // bumpless
  uint32_t pm = irqSave();
  zint = zcmd - zff; pinT = 0.0f; okSamples = 0; fbLastKp = -1.0f; settleResetISR();
  rampActive = false;
  zMode = ZM_FB;
  irqRestore(pm);
}

static void ctlStopFb() { ctlHoldZ(); }

static void ctlStartRamp(int8_t dir, float speed, float limit, bool detect, bool floor, uint8_t action = DA_APPROACH) {
  uint32_t pm = irqSave();
  detectAction = action;
  rampDir = dir; rampSpeed = speed; rampLimit = limit;
  rampDone = false; floorHit = false; detHit = false;
  pkLeft = 0; pkDone = false;
  detDeb = 0; floorLow = 0; rampPeak = 0.0f; rampPeakZ = zcmd;
  detectOn = detect; floorOn = floor;
  rampActive = true;
  zMode = ZM_RAMP;
  irqRestore(pm);
}

static bool atTargets() {
  return fabsf(zcmd - zt) < 1e-3f && fabsf(xcmd - xt) < 1e-3f && fabsf(ycmd - yt) < 1e-3f;
}

// Raster setup. Everything is validated before; this just arms the ISR.
static void ctlStartScan(float size, float x0, float y0, uint16_t nx, uint16_t ny, float lineTime, uint8_t mode) {
  uint32_t pm = irqSave();
  scSize = size; scX0 = x0; scY0 = y0;
  const float ang = PRM(scan_angle_deg) * (float)(M_PI / 180.0);
  scCos = cosf(ang); scSin = sinf(ang); scSwap = PRM(scan_swap_xy) > 0.5f;
  scU = -0.5f * size; scV = -0.5f * size;
  scNx = nx; scNy = ny;
  scMode = mode;
  scTiltX = PRM(scan_tilt_x); scTiltY = PRM(scan_tilt_y);
  scLoopScale = PRM(scan_loop_scale);
  scRaster = (uint8_t)PRM(scan_raster);
  // the plane is anchored at the scan centre; whatever it is at the present X, Y is taken out of the loop
  // integrator (or the DC target), so Z does not step when the feed-forward comes on
  zff = scTiltX * (xcmd - x0) + scTiltY * (ycmd - y0);
  if (zMode == ZM_FB) zint -= zff; else zt -= zff;    // Z itself does not step when the feed-forward comes on
  if (mode == SM_HOLD) { zMode = ZM_DC; zt = zcmd - zff; zrate = PRM(slew_Vps); rampActive = false; detectOn = false; floorOn = false; }
  scLineTicks = (uint32_t)(lineTime * CTL_HZ);
  if (scLineTicks < 1) scLineTicks = 1;
  scYTicks = scLineTicks / 20;                         // the move to the next line: 5 % of a line time
  if (scYTicks < 1) scYTicks = 1;
  scFlyTicks = (uint32_t)((float)scLineTicks / PRM(scan_flyback_factor));   // flyback: line time / factor
  if (scFlyTicks < 1) scFlyTicks = 1;
  scLine = 0; scPx = 0; scTick = 0; scLinesDone = 0; scHold = false; scHoldsTotal = 0;
  accZ = accI = 0; accN = 0;
  scanDoneFlag = 0;
  float xs, ys;
  scanMap(scU, scV, &xs, &ys);                         // the first corner
  xt = xs; yt = ys;
  // to the corner on a raised cosine whose peak speed is 8 V/s: time = pi/2 x distance / 8 V/s
  scGoX = xcmd; scGoY = ycmd;
  const float dGo = sqrtf((xs - xcmd) * (xs - xcmd) + (ys - ycmd) * (ys - ycmd));
  scGoTicks = (uint32_t)(1.5708f * dGo / 8.0f * CTL_HZ);
  if (scGoTicks < 1) scGoTicks = 1;
  scanPhase = SC_GOTO;
  irqRestore(pm);
}

static void ctlScanStop() { uint32_t pm = irqSave(); scanAbortISR(2); irqRestore(pm); }

static bool atTargets();
// Returns false (and changes nothing) while the tip is still on its way to the retracted position.
static bool clearFaultState() {
  if (!rtFault && !atTargets()) return false;
  uint32_t pm = irqSave();
  if (rtFault) {                                     // the ISR already forced 0 V; start again from there
    xcmd = ycmd = zcmd = bcmd = 0; xt = yt = zt = bt = 0;
  }
  rtFault = false;
  zMode = ZM_DC; zrate = PRM(slew_Vps);
  irqRestore(pm);
  return true;
}

// ============================================================== power
static void doPowerOn() {
  digitalWrite(PIN_PWR, HIGH);
  delay(2);                                           // digital supply up: force 0 V now
  for (int c = 0; c < NCH; c++) dacWrite(DAC_ADDR[c], 32768);
  delay(500);                                         // LDOs, references, LTC2440 POR
  for (int c = 0; c < NCH; c++) { dacWrite(DAC_ADDR[c], 32768); dacLast[c] = 32768; }   // after the DAC's own POR
  xcmd = ycmd = zcmd = bcmd = 0; xt = yt = zt = bt = 0;
  zMode = ZM_DC; zrate = PRM(slew_Vps);
  adcInFlight = 0x18;                                 // power-up default OSR 256: flag the first sample again
  rtFault = false; tripHit = lostHit = false;
  scanPhase = SC_OFF; rampActive = false;
  recHead = recTail = 0; pixHead = pixTail = 0;
  ctlTimer.priority(64);
  ctlTimer.begin(controlISR, 1e6f / CTL_HZ);
  attachInterrupt(digitalPinToInterrupt(PIN_BUSY), busyISR, FALLING);
  NVIC_SET_PRIORITY(IRQ_GPIO6789, 32);                // ADC timestamps beat the control ISR
  lastSampleCyc = 0;                                  // watchdog kicks the first read
  pwr = true;
}

static void doPowerOff() {
  detachInterrupt(digitalPinToInterrupt(PIN_BUSY));
  ctlTimer.end();
  for (int c = 0; c < NCH; c++) { dacWrite(DAC_ADDR[c], 32768); dacLast[c] = 32768; }
  delay(1);
  digitalWrite(PIN_PWR, LOW);
  pwr = false; powerDownPending = false;
  sysState = ST_OFF;
  streamAll = false;
}

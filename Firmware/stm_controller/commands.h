// commands.h : the serial command parser. One command per line; every command
// answers "# ok <verb>" or "! <reason>". Long actions answer at once and report through events.
#pragma once

// ============================================================== status and parameters
static void printStatus() {
  Serial.print("S "); printNowUs();
  Serial.print(" state="); Serial.print(STATE_NAME[sysState]);
  Serial.print(" pwr="); Serial.print(pwr ? 1 : 0);
  Serial.print(" fb="); Serial.print(zMode == ZM_FB ? 1 : 0);
  Serial.print(" bias="); Serial.print(bt, 5);
  Serial.print(" home="); Serial.print(homeUnits);
  Serial.print(" moves="); Serial.print(nMoves);
  Serial.print(" drops="); Serial.print(recDrops + pixDrops);
  Serial.print(" fault="); Serial.print((sysState == ST_FAULT) ? 1 : 0);
  Serial.print(" zeroi="); Serial.print(zeroiDone ? 1 : 0);
  Serial.print(" X="); Serial.print(xcmd, 5);
  Serial.print(" Y="); Serial.print(ycmd, 5);
  Serial.print(" Z="); Serial.print(zcmd, 5);
  Serial.print(" bsettled="); Serial.print(biasSettled() ? 1 : 0);
  Serial.print(" rate="); Serial.print(measuredRate, 1);
  Serial.print(" stepsign="); Serial.print(g_stepSign);
  Serial.print(" dirfwd="); Serial.print(DIR_INVERT ? "LOW" : "HIGH");
  Serial.print(" proto="); Serial.print(FW_PROTO);
  {                                                  // peaks since the last status line, then reset
    uint32_t pm = irqSave();
    const float ipk = ipkSince; const bool isat = ipkSat; const uint32_t cyc = isrMaxCyc;
    ipkSince = 0.0f; ipkSat = false; isrMaxCyc = 0;
    irqRestore(pm);
    Serial.print(" ipk="); Serial.print(ipk, 2);
    Serial.print(" ipksat="); Serial.print(isat ? 1 : 0);
    Serial.print(" isr_us="); Serial.print((float)cyc / (float)cycPerUs(), 1);
  }
  for (int i = 0; i < NPARAM; i++) { Serial.print(' '); Serial.print(PNAME[i]); Serial.print('='); printG(pv[i]); }
  Serial.println();
}

static void printParams() {
  for (int i = 0; i < NPARAM; i += 6) {
    Serial.print("# param");
    for (int j = i; j < i + 6 && j < NPARAM; j++) { Serial.print(' '); Serial.print(PNAME[j]); Serial.print('='); printG(pv[j]); }
    Serial.println();
  }
}

static void printHelp() {
  info("commands: p 0|1, ?, zeroi, bias <V>, param [name value], step <n>, approach, stepcal [n], fb 0|1,");
  info("  decay [span_V] [speed_V/s], iv [min_V] [max_V] [time_s] [zff_V/s], stream <s>, scan | scan stop, unload [n], home,");
  info("  speedtest <speed_V/s> [dz_V], retract (abort), dc <ch> <V>, zero, clear");
  info("parameters: param <name> <value> sets one, param <name> reads one, param lists all (? = status line)");
  info("  diagnostic: jog <microsteps> (raw stepper move, + = forward level, piezo retracted, tip far away!), dirinfo");
  info("Z is the raw DAC convention: positive = tip away.");
}

static void applyParam(int idx) {
  switch (idx) {
    case PI_current_mA: applyCurrent(); break;
    case PI_step_mode:  applyStepMode(); break;
    case PI_dir_invert: calibrateStepSign(); resyncSlot(); break;     // MSCNT direction under the new DIR level
    case PI_adc_osr:    setAdcOsr(PRM(adc_osr)); break;
    default: break;
  }
}

// ============================================================== parser
// Finite numbers only: NaN and inf pass every range comparison, so they are rejected here.
static bool parseNum(const char *s, float *out) {
  char *end = nullptr;
  float v = strtof(s, &end);
  if (end == s || *end || !isfinite(v)) return false;
  *out = v;
  return true;
}

static void cmdParam(char **tok, int nt) {
  if (nt == 1) { printParams(); ok("param"); return; }
  if (nt == 2) {                                     // read one: param <name>
    const int i = paramFind(tok[1]);
    if (i < 0) { err("unknown parameter"); return; }
    Serial.print("# param "); Serial.print(PNAME[i]); Serial.print('='); printG(pv[i]); Serial.println();
    ok("param");
    return;
  }
  if (nt != 3) { err("param <name> <value>   (param <name> reads one, param lists all)"); return; }
  int idx = paramFind(tok[1]);
  if (idx < 0) { err("unknown parameter"); return; }
  float v;
  if (!parseNum(tok[2], &v)) { err("param: value must be a finite number"); return; }
  if (v < PLO[idx] || v > PHI[idx]) {
    Serial.print("! "); Serial.print(PNAME[idx]); Serial.print(" must be in ");
    printG(PLO[idx]); Serial.print(".."); printG(PHI[idx]); Serial.println();
    return;
  }
  if (idx == PI_step_mode && v != 32.0f && v != 64.0f && v != 128.0f && v != 256.0f && v != 512.0f && v != 1024.0f) {
    err("step_mode must be 32, 64, 128, 256, 512 or 1024"); return;
  }
  if (idx == PI_z_invert && (stepBusy() || (sysState != ST_IDLE && sysState != ST_OFF) || zMode != ZM_DC ||
                             fabsf(zcmd) > 0.5f || fabsf(zt) > 0.5f)) {
    err("z_invert: needs IDLE (or OFF) with the loop open, nothing running and Z within 0.5 V of 0 (dc Z 0 first)"); return;
  }
  if (idx == PI_trip_factor && v > 0.0f && v < 1.5f) { err("trip_factor must be 0 (off) or at least 1.5"); return; }
  if (idx == PI_adc_osr && v != 64.0f && v != 128.0f) { err("adc_osr must be 128 or 64 (64 is the fastest LTC2440 setting)"); return; }
  if (idx == PI_adc_osr && (zMode == ZM_FB || apPhase != AP_OFF || scanPhase != SC_OFF || dcPhase != DC_OFF ||
                            ivPhase != IV_OFF || srPhase != SR_OFF || sptPhase != SPT_OFF || scPhase != SCL_OFF || zeroiN > 0)) {
    err("adc_osr: only with the loop open and nothing running (fb 0 first)"); return;
  }
  if (idx == PI_dac_sd_div && v != 1.0f && v != 2.0f && v != 4.0f && v != 8.0f && v != 16.0f) {
    err("dac_sd_div must be 1 (off), 2, 4, 8 or 16"); return;
  }
  if ((idx == PI_scan_angle_deg || idx == PI_scan_swap_xy) && scanPhase != SC_OFF) { err("scan geometry: stop the scan first"); return; }
  if ((idx == PI_step_mode || idx == PI_current_mA || idx == PI_dir_invert) &&
      (stepBusy() || sjPhase != SJ_OFF || ulPhase != UL_OFF || apPhase != AP_OFF || scPhase != SCL_OFF || dcPhase != DC_OFF ||
       sptPhase != SPT_OFF)) {
    err("stepper busy"); return;
  }
  pv[idx] = v;
  applyParam(idx);
  evBegin("param"); evKS("name", PNAME[idx]); Serial.print(" value="); printG(v); evEnd();
  ok("param");
}

static bool parseCh(const char *s, int *c) {
  if (!s || !s[0] || s[1]) return false;
  switch (toupper(s[0])) {
    case 'X': *c = CH_X; return true;
    case 'Y': *c = CH_Y; return true;
    case 'Z': *c = CH_Z; return true;
    case 'B': *c = CH_B; return true;
  }
  return false;
}

static void refused() { Serial.print("! refused: "); Serial.println(whyBuf); }

static void handleLine(char *line) {
  char *tok[8]; int nt = 0;
  for (char *p = strtok(line, " \t"); p && nt < 8; p = strtok(NULL, " \t")) tok[nt++] = p;
  if (nt == 0) return;
  char verb[12];
  strncpy(verb, tok[0], sizeof(verb) - 1); verb[sizeof(verb) - 1] = 0;
  for (char *q = verb; *q; q++) *q = tolower(*q);
  if (!strcmp(verb, "abort")) strcpy(verb, "retract");

  // ---- always available
  if (!strcmp(verb, "?"))     { printStatus(); ok("?"); return; }
  if (!strcmp(verb, "h") || !strcmp(verb, "help")) { printHelp(); ok("h"); return; }
  if (!strcmp(verb, "param")) { cmdParam(tok, nt); return; }
  if (!strcmp(verb, "p")) {
    if (nt < 2 || (tok[1][0] != '0' && tok[1][0] != '1')) { err("p 0|1"); return; }
    if (tok[1][0] == '1') {
      if (!pwr) { doPowerOn(); sysState = ST_IDLE; evSimple("power_on"); }
      powerDownPending = false;
    } else if (pwr && !powerDownPending) {
      ctlScanStop();
      cancelSequences("power");
      ctlSetTargets(0, 0, 0, 0, PRM(retract_slew_Vps));
      biasT = millis();
      powerDownPending = true;
    }
    ok("p");
    return;
  }
  if (!strcmp(verb, "retract")) {
    if (pwr) doRetract("retract");
    ok("retract");
    return;
  }
  if (!strcmp(verb, "clear")) {
    if (sysState == ST_FAULT) {
      if (!clearFaultState()) { err("clear refused: the tip is still retracting, try again in a moment"); return; }
      rtReported = false;
      sysState = ST_IDLE;
    }
    ok("clear");
    return;
  }

  // ---- everything below needs power
  if (!pwr || powerDownPending) { err("power is off (send 'p 1')"); return; }
  if (sysState == ST_FAULT) { err("refused: FAULT active; send 'retract' then 'clear'"); return; }

  if (!strcmp(verb, "zeroi")) {
    if (sysState != ST_IDLE) { err("zeroi needs state IDLE (loop open, tip retracted)"); return; }
    startZeroi();
    ok("zeroi");
    return;
  }
  if (!strcmp(verb, "bias")) {
    if (nt < 2) { err("bias <V>"); return; }
    float v;
    if (!parseNum(tok[1], &v)) { err("bias <V>: not a finite number"); return; }
    if (!checkMove(xt, yt, zt, v)) { refused(); return; }
    bt = v; biasT = millis();
    ok("bias");
    return;
  }
  if (!strcmp(verb, "dc")) {
    int c;
    if (nt < 3 || !parseCh(tok[1], &c)) { err("dc <X|Y|Z|B> <volts>"); return; }
    if (sysState != ST_IDLE || zMode != ZM_DC) { err("dc needs state IDLE (loop open)"); return; }
    if (stepBusy() || sjPhase != SJ_OFF) { err("stepper busy"); return; }
    float v;
    if (!parseNum(tok[2], &v)) { err("dc <X|Y|Z|B> <volts>: not a finite number"); return; }
    float x = xt, y = yt, z = zt, b = bt;
    if (c == CH_X) x = v; else if (c == CH_Y) y = v; else if (c == CH_Z) z = v; else b = v;
    if (!checkMove(x, y, z, b)) { refused(); return; }
    uint32_t pm = irqSave();
    xt = x; yt = y; zt = z; bt = b; zrate = PRM(slew_Vps);
    irqRestore(pm);
    if (c == CH_B) biasT = millis();
    ok("dc");
    return;
  }
  if (!strcmp(verb, "zero")) {
    if (stepBusy()) { err("stepper busy: wait for the move, or use retract"); return; }
    ctlScanStop();
    cancelSequences("zero");
    ctlSetTargets(0, 0, 0, 0, PRM(slew_Vps));
    biasT = millis();
    if (sysState == ST_TUNNELING || sysState == ST_SCANNING) sysState = ST_IDLE;
    ok("zero");
    return;
  }
  if (!strcmp(verb, "home")) { homeUnits = 0; nMoves = 0; evSimple("home"); ok("home"); return; }
  if (!strcmp(verb, "step")) {
    if (nt < 2) { err("step <n>"); return; }
    if (startStepJob(atol(tok[1]))) { printDirInfo(); ok("step"); }
    return;
  }
  if (!strcmp(verb, "dirinfo")) { printDirInfo(); ok("dirinfo"); return; }
  if (!strcmp(verb, "jog")) {
    float v;
    if (nt < 2 || !parseNum(tok[1], &v) || fabsf(v) < 1.0f || fabsf(v) > 20000.0f) { err("jog <microsteps>, 1..20000, sign = direction"); return; }
    if (sysState != ST_IDLE || zMode != ZM_DC) { err("jog needs state IDLE (loop open)"); return; }
    if (stepBusy() || sjPhase != SJ_OFF || ulPhase != UL_OFF) { err("stepper busy"); return; }
    if (zcmd < zmaxFor(xcmd, ycmd) - 0.5f) { err("jog needs the piezo retracted: send 'retract' first"); return; }
    if (stepStartRaw((int32_t)v)) { printDirInfo(); ok("jog"); }
    return;
  }
  if (!strcmp(verb, "unload")) {
    long n = (nt > 1) ? atol(tok[1]) : (long)homeUnits;
    if (startUnload(n)) ok("unload");
    return;
  }
  if (!strcmp(verb, "approach")) {
    if (startApproach()) ok("approach");
    return;
  }
  if (!strcmp(verb, "speedtest")) {
    float v, dz = 0.3f;
    if (nt < 2 || !parseNum(tok[1], &v) || (nt > 2 && !parseNum(tok[2], &dz))) { err("speedtest <speed_V/s> [dz_V]"); return; }
    if (startSpeedtest(v, dz)) ok("speedtest");
    return;
  }
  if (!strcmp(verb, "stepcal")) {
    int n = 25;
    if (nt > 1) { float v; if (!parseNum(tok[1], &v)) { err("stepcal [max_back]"); return; } n = (int)v; }
    if (startStepcal(n)) ok("stepcal");
    return;
  }
  if (!strcmp(verb, "fb")) {
    if (nt < 2 || (tok[1][0] != '0' && tok[1][0] != '1')) { err("fb 0|1"); return; }
    if (tok[1][0] == '0') {
      if (zMode == ZM_FB) {
        ctlScanStop();                               // first: folds the tilt feed-forward into the loop (no Z step)
        ctlStopFb();
        cancelSequences("fb_off");
        if (sysState == ST_TUNNELING || sysState == ST_SCANNING) sysState = ST_IDLE;
      }
      ok("fb");
      return;
    }
    if (zMode == ZM_FB) { ok("fb"); return; }
    if (!biasSettled()) { err("bias settling"); return; }
    if (sysState != ST_IDLE) { err("fb 1 needs state IDLE"); return; }
    if (stepBusy() || sjPhase != SJ_OFF) { err("stepper busy"); return; }
    if (!canEnableFb()) {
      Serial.print("! fb 1 refused: |I| = "); Serial.print(iAbsLP * 1e-3f, 3);
      Serial.print(" nA is outside "); Serial.print(PRM(detect_frac) * PRM(setpoint_pA) * 1e-3f, 3);
      Serial.print(" .. "); Serial.print(tripLevel() * 1e-3f, 3); Serial.println(" nA (detection threshold to trip level)");
      return;
    }
    sysState = ST_TUNNELING;                         // before the loop closes, so a trip in the first sample keeps FAULT
    ctlStartFb();
    ok("fb");
    return;
  }
  if (!strcmp(verb, "decay")) {
    float span = PRM(decay_span_V), speed = PRM(decay_speed_Vps);
    if (nt > 1 && !parseNum(tok[1], &span)) { err("decay [span_V] [speed_V/s]: not a finite number"); return; }
    if (nt > 2 && !parseNum(tok[2], &speed)) { err("decay [span_V] [speed_V/s]: not a finite number"); return; }
    if (startDecay(span, speed)) ok("decay");
    return;
  }
  if (!strcmp(verb, "iv")) {
    float mn = PRM(iv_min_V), mx = PRM(iv_max_V), tm = PRM(iv_time_s), zff = 0.0f;
    if ((nt > 1 && !parseNum(tok[1], &mn)) || (nt > 2 && !parseNum(tok[2], &mx)) || (nt > 3 && !parseNum(tok[3], &tm)) ||
        (nt > 4 && !parseNum(tok[4], &zff))) {
      err("iv [min_V] [max_V] [time_s] [zff_V/s]: not a finite number"); return;
    }
    if (startIv(mn, mx, tm, zff)) ok("iv");
    return;
  }
  if (!strcmp(verb, "stream")) {
    float s = 5.0f;
    if (nt > 1 && !parseNum(tok[1], &s)) { err("stream <seconds>: not a finite number"); return; }
    if (startStream(s)) ok("stream");
    return;
  }
  if (!strcmp(verb, "scan")) {
    if (nt > 1 && !strcmp(tok[1], "stop")) { ctlScanStop(); ok("scan"); return; }
    if (startScan()) ok("scan");
    return;
  }
  err("unknown command (h for help)");
}

static char lineBuf[120];
static int  lineLen = 0;
static void pollSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < (int)sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
}

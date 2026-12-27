/*
 * ADC_DAC.ino
 * ===========
 * DAC (DAC8814, SPI1) and ADC (LTC2440, SPI) firmware for the noise and crosstalk
 * characterisation, driven by noise_xtalk_host.py (every command also works from the serial
 * monitor, newline ending).
 *
 * ADC stream:  D <t_us> <code29> <flags>     volts = code29 * 2.5 / 2^28 (9.3 nV per count)
 *   flags: 1 over/underrange, 2 invalid frame, 4 samples dropped before this one,
 *          8 converted at the previous OSR (discard)
 * DAC: X, Y, Z -10..+10 V, B -2.5..+2.5 V at the DAC board, updated at 20 kHz (default):
 * DC with slew-limited moves plus an optional sine or triangle, phase-locked to the ADC
 * timestamps (software lock-in on the host).
 *
 * Commands (one per line; each answers "# ok <verb>" or "! <reason>")
 *   p 1 | p 0          power enable on  /  ramp everything to 0, then off
 *   osr <n>            LTC2440 OSR: 64 128 256 512 1024 2048 4096 8192 16384 32768
 *   node <name>        declare what the twinax receiver is wired to:
 *                      NONE SHORT ZPX ZMX ZPY ZMY BIAS TIA
 *                      (only accepted when idle with all channels at 0 V)
 *   verify             the host has confirmed sign and gain of the node's K row;
 *                      switches from sign-agnostic to signed node limits
 *   dc <ch> <V>        ramp one channel (X Y Z B) to V
 *   set X=.. Z=..      ramp several channels together along a straight line
 *   sin <ch> <A> <f>   add a sine, amplitude A (V peak) at f (Hz), around dc
 *   tri <ch> <A> <f>   add a triangle (slope 4*A*f V/s), zero at phase 0
 *   stop <ch|all>      stop a waveform at its next zero crossing
 *   zero               stop all waveforms and ramp all channels to 0 V
 *   spi 0|1            1 = rewrite every channel on every tick (digital crosstalk test)
 *   upd <Hz>           waveform update rate, 1000..50000 (only when idle)
 *   slew <V/s>         DC ramp rate (default 10 V/s)
 *   stream 0|1         D lines on/off
 *   ?                  status line "S <t_us> key=value ..."
 *   n                  noise report of the samples since the last report
 *   mark <text>        echo "E <t_us> <text>" into the log
 *   clear              clear a latched fault
 *   h                  help
 *
 * Safety: every command is checked against the DAC ranges, the +-13 V summer limit and the
 * receiver / ADC input limits of the declared node (checkConfig). The waveform ISR checks the
 * written values again and sets everything to 0 V on a violation (isrSafe, cleared with "clear").
 * Do not have a DAC output wired into the receiver at power-up: the outputs can sit at -FS for
 * the 2 ms before midscale is written.
 */

#include <Arduino.h>
#include <SPI.h>
#include <IntervalTimer.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>

// ============================================================== hardware
static const int PIN_PWR    = 7;   // power enable for the analog boards
static const int PIN_CS_DAC = 8;   // DAC8814 /CS  (SPI1)
static const int PIN_BUSY   = 9;   // LTC2440 BUSY (high while converting)
static const int PIN_CS_ADC = 10;  // LTC2440 /CS  (SPI)

static const uint32_t ADC_SPI_HZ = 4000000;   // LTC2440 accepts up to 20 MHz
static const uint32_t DAC_SPI_HZ = 10000000;  // as in your DACTest sketch

// ============================================================== safety limits
// Receiver (second LT1994) and LTC2440 absolute limits, as verified for this
// board (5 V / GND rails, VREF 5 V). Do not loosen these.
static const float ADC_PIN_MIN   = -0.3f;  // LTC2440 IN+/IN- >= GND - 0.3 V
static const float ADC_PIN_MAX   =  5.3f;  // LTC2440 IN+/IN- <= VCC + 0.3 V
static const float ADC_DIFF_MAX  =  2.5f;  // LTC2440 |IN+ - IN-| <= VREF/2
static const float RX_CM_MIN     = -2.5f;  // LT1994 input common mode, min
static const float RX_CM_MAX     =  5.0f;  // LT1994 input common mode, max
static const float RX_DIFF_MAX   =  5.0f;  // LT1994 |input differential|
static const float RX_VOCM       =  2.5f;  // receiver output common mode (REF3425)
static const float RX_GAIN       =  1.0f;  // receiver differential gain (3k/3k)
static const float SAFETY_MARGIN =  0.1f;  // kept from every limit when planning

static float rxWinLo = 0, rxWinHi = 0;   // derived in setup() from the limits above

static const float PIEZO_LIMIT = 13.0f;  // keep the +-15 V summers linear
static const float PIEZO_HARD  = 14.5f;  // runtime assert
static const float TIA_Z_LIMIT = 2.0f;   // Z excursion while the head is wired
static const float TIA_B_LIMIT = 2.4f;

// ============================================================== DAC channels
enum { CH_X = 0, CH_Y, CH_Z, CH_B, NCH };
static const char    CH_NAME[NCH]  = { 'X', 'Y', 'Z', 'B' };
static const uint8_t DAC_ADDR[NCH] = { 0b10, 0b01, 0b00, 0b11 };  // C, B, A, D
static const float   DAC_FS[NCH]   = { 10.0f, 10.0f, 10.0f, 2.5f };

// ============================================================== nodes
// K[node][ch]: voltage at that node per volt on each board-1 channel.
// Board 2 uses inverting summers with 3k input and feedback resistors.
// !! If your Z-X / Z-Y lines are built with the opposite sign of X / Y,
// !! the host's DC check will stop and tell you; then fix this table AND
// !! NODE_K in stm_noise_analysis.py (the host uses the Python copy).
enum { N_NONE = 0, N_SHORT, N_ZPX, N_ZMX, N_ZPY, N_ZMY, N_BIAS, N_TIA, N_COUNT };
static const char* NODE_NAME[N_COUNT] = {
  "NONE", "SHORT", "ZPX", "ZMX", "ZPY", "ZMY", "BIAS", "TIA" };
static const float K[N_COUNT][NCH] = {
  //  X     Y     Z     B
  {  0,    0,    0,    0 },   // NONE   nothing wired to the receiver
  {  0,    0,    0,    0 },   // SHORT  receiver input shorted (baselines)
  { -1,    0,   -1,    0 },   // ZPX  = -(Z + X)
  { +1,    0,   -1,    0 },   // ZMX  = -(Z - X)
  {  0,   -1,   -1,    0 },   // ZPY  = -(Z + Y)
  {  0,   +1,   -1,    0 },   // ZMY  = -(Z - Y)
  {  0,    0,    0,   +1 },   // BIAS = +B  (RC, LTC6240 follower, 3k series)
  {  0,    0,    0,    0 },   // TIA  normal ADC chain, head connected
};
static inline bool isPiezo(int n)    { return n >= N_ZPX && n <= N_ZMY; }
static inline bool isMeasured(int n) { return n >= N_ZPX && n <= N_BIAS; }

// ============================================================== ADC speeds
// First SDI byte = OSR4..OSR0 in bits 7..3 (datasheet Table 3).
struct Speed { uint16_t osr; uint8_t cfg; float rateHz; float noiseUv; };
static const Speed SPEEDS[] = {
  {    64, 0x08, 3515.6f, 23.0f  },
  {   128, 0x10, 1757.8f,  3.5f  },
  {   256, 0x18,  878.9f,  2.0f  },   // X0011 (0x00 = "SDI low" also gives 880 Hz)
  {   512, 0x20,  439.5f,  1.4f  },
  {  1024, 0x28,  219.7f,  1.0f  },
  {  2048, 0x30,  109.9f,  0.75f },
  {  4096, 0x38,   54.9f,  0.51f },
  {  8192, 0x40,   27.5f,  0.375f},
  { 16384, 0x48,   13.7f,  0.25f },
  { 32768, 0x78,    6.9f,  0.2f  },
};
static const int NSPEED = sizeof(SPEEDS) / sizeof(SPEEDS[0]);

// ============================================================== state
static IntervalTimer dacTimer;
static volatile bool pwr = false;
static volatile bool powerDownPending = false;
static volatile int  node = N_NONE;
static volatile bool verified = false;
static volatile bool spiDummy = false;
static volatile bool streamOn = true;
static float fupd = 20000.0f;    // waveform engine rate, Hz
static float slewVps = 10.0f;    // DC ramp rate, V/s

struct Chan {
  volatile float    dcTarget;
  volatile float    dcNow;       // owned by the ISR while powered
  volatile float    dcStep;
  volatile int32_t  steps;
  volatile uint8_t  wave;        // 0 none, 1 sine, 2 triangle
  volatile float    amp;
  volatile double   freq;
  volatile uint64_t t0;          // cycle count at phase 0
  volatile bool     stopReq;
  volatile double   lastFrac;
  volatile uint16_t lastCode;
  volatile bool     force;
};
static Chan ch[NCH];

// ============================================================== time base
// 64-bit cycle counter. ARM_DWT_CYCCNT wraps every ~7.2 s at 600 MHz; this is
// called from both ISRs and every loop() pass, which is far more often.
static inline uint32_t irqSave() {
#if defined(__arm__)
  uint32_t pm;
  __asm__ volatile ("mrs %0, primask" : "=r" (pm) :: "memory");
  __disable_irq();
  return pm;
#else
  return 0;
#endif
}
static inline void irqRestore(uint32_t pm) { if (!pm) __enable_irq(); }

static uint32_t cycHi = 0, cycLast = 0;
static inline uint64_t cyc64() {
  uint32_t pm = irqSave();
  uint32_t c = ARM_DWT_CYCCNT;
  if (c < cycLast) cycHi++;
  cycLast = c;
  uint64_t r = ((uint64_t)cycHi << 32) | c;
  irqRestore(pm);
  return r;
}
static inline uint32_t cycPerUs() { return F_CPU_ACTUAL / 1000000; }
static inline uint64_t cycToUs(uint64_t c) { return c / cycPerUs(); }

// ============================================================== printing helpers
static int fmtU64(char *buf, uint64_t v) {          // returns length
  char tmp[24]; int n = 0;
  do { tmp[n++] = '0' + (v % 10); v /= 10; } while (v);
  for (int i = 0; i < n; i++) buf[i] = tmp[n - 1 - i];
  return n;
}
static int fmtI32(char *buf, int32_t v) {
  if (v < 0) { buf[0] = '-'; return 1 + fmtU64(buf + 1, (uint64_t)(-(int64_t)v)); }
  return fmtU64(buf, (uint64_t)v);
}
static void printU64(uint64_t v) { char b[24]; int n = fmtU64(b, v); Serial.write(b, n); }
static void printNowUs() { printU64(cycToUs(cyc64())); }
static void ok(const char *verb) { Serial.print("# ok "); Serial.println(verb); }
static void err(const char *msg) { Serial.print("! "); Serial.println(msg); }

// ============================================================== DAC
static inline void dacWrite(uint8_t addr, uint16_t code) {
  // Right-justified 18-bit word in 24 bits: [000000 A1 A0] [D15..D8] [D7..D0]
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
  if (v > fs)  v = fs;
  if (v < -fs) v = -fs;
  long k = lroundf((v / fs + 1.0f) * 32767.5f);     // midscale 32768 = 0 V
  if (k < 0) k = 0;
  if (k > 65535) k = 65535;
  return (uint16_t)k;
}

static inline float shape(uint8_t w, double frac) {
  if (w == 1) return sinf(6.28318530718f * (float)frac);
  float f = (float)frac;                            // triangle: 0, +1, 0, -1, 0
  if (f < 0.25f) return 4.0f * f;
  if (f < 0.75f) return 2.0f - 4.0f * f;
  return 4.0f * f - 4.0f;
}

static volatile uint32_t dacTicks = 0, dacWrites = 0;
static volatile bool fault = false;
static bool isrSafe(const float v[NCH]);
static inline float codeToV(int c, uint16_t code);

// Waveform engine. Runs at fupd with priority 64 (below the ADC's 32).
// Computes all four channels first, asserts the result (isrSafe), then writes.
void dacISR() {
  const uint64_t now = cyc64();
  const double cpuHz = (double)F_CPU_ACTUAL;
  uint16_t code[NCH];
  float vq[NCH];
  for (int c = 0; c < NCH; c++) {
    Chan &k = ch[c];
    if (k.steps > 0) {
      k.dcNow = k.dcNow + k.dcStep;
      k.steps = k.steps - 1;
      if (k.steps == 0) k.dcNow = k.dcTarget;       // land exactly
    }
    float v = k.dcNow;
    if (k.wave) {
      int64_t dt = (int64_t)(now - k.t0);
      if (dt >= 0) {
        double ph = (double)dt * k.freq / cpuHz;
        double frac = ph - floor(ph);
        if (k.stopReq && frac < k.lastFrac) {        // phase wrapped: zero crossing
          k.wave = 0;
          k.stopReq = false;
        } else {
          v += k.amp * shape(k.wave, frac);
        }
        k.lastFrac = frac;
      }
    }
    code[c] = toCode(c, v);
    vq[c] = codeToV(c, code[c]);
  }
  if (fault || !isrSafe(vq)) {
    // Emergency: everything to 0 V right now, no ramp.
    if (!fault) fault = true;
    for (int c = 0; c < NCH; c++) {
      ch[c].wave = 0; ch[c].stopReq = false; ch[c].steps = 0;
      ch[c].dcTarget = 0; ch[c].dcNow = 0;
      code[c] = 32768;
    }
  }
  for (int c = 0; c < NCH; c++) {
    Chan &k = ch[c];
    if (spiDummy || k.force || code[c] != k.lastCode) {
      dacWrite(DAC_ADDR[c], code[c]);
      k.lastCode = code[c];
      k.force = false;
      dacWrites++;
    }
  }
  dacTicks++;
}

static bool isIdle() {
  for (int c = 0; c < NCH; c++) if (ch[c].steps > 0 || ch[c].wave) return false;
  return true;
}

// ============================================================== ADC
struct Sample { uint64_t t; int32_t code; uint8_t flags; };
static const uint32_t RB = 8192;
static Sample rb[RB];
static volatile uint32_t rbHead = 0, rbTail = 0;
static volatile bool rbOverflow = false;
static volatile uint8_t speedSel = 1;        // OSR 128
static volatile uint8_t speedInFlight = 2;   // power-up default is OSR 256
static volatile uint64_t lastSampleCyc = 0;
static volatile uint32_t nSamples = 0, nDrops = 0;

// Read one result. Called from the BUSY ISR, or from loop() with interrupts
// disabled by the watchdog. t = cycle count at the end of the conversion.
static void adcReadStore(uint64_t t) {
  const uint8_t sel = speedSel;
  SPI.beginTransaction(SPISettings(ADC_SPI_HZ, MSBFIRST, SPI_MODE0));
  digitalWriteFast(PIN_CS_ADC, LOW);
  uint32_t raw = (uint32_t)SPI.transfer(SPEEDS[sel].cfg) << 24;  // OSR bits on SDI
  raw |= (uint32_t)SPI.transfer(0x00) << 16;
  raw |= (uint32_t)SPI.transfer(0x00) << 8;
  raw |= (uint32_t)SPI.transfer(0x00);
  digitalWriteFast(PIN_CS_ADC, HIGH);                // next conversion starts
  SPI.endTransaction();

  uint8_t flags = 0;
  if (raw & 0xC0000000u) flags |= 2;                 // EOC or DMY set: bad frame
  const bool sig = (raw >> 29) & 1, msb = (raw >> 28) & 1;
  int32_t code = (int32_t)(raw << 3) >> 3;           // 29-bit two's complement
  if (sig == msb) {                                  // over- or underrange
    flags |= 1;
    code = sig ? (1 << 28) : -(1 << 28);
  }
  // This result was converted with the OSR sent during the previous read.
  if (speedInFlight != sel) flags |= 8;
  speedInFlight = sel;

  lastSampleCyc = t;
  nSamples++;
  uint32_t h = rbHead;
  if (h - rbTail >= RB) { rbOverflow = true; nDrops++; return; }
  if (rbOverflow) { flags |= 4; rbOverflow = false; }
  rb[h % RB].t = t;
  rb[h % RB].code = code;
  rb[h % RB].flags = flags;
  __asm__ volatile ("" ::: "memory");
  rbHead = h + 1;
}

void busyISR() { adcReadStore(cyc64()); }

// If BUSY is already low when we attach the interrupt (or an edge was missed),
// no falling edge will ever come. Read once by hand to restart the cycle.
static void adcWatchdog() {
  if (!pwr) return;
  const uint64_t now = cyc64();
  if (now - lastSampleCyc < (uint64_t)(F_CPU_ACTUAL / 2)) return;   // 0.5 s
  noInterrupts();
  if (digitalReadFast(PIN_BUSY) == LOW) adcReadStore(cyc64());
  interrupts();
}

// ============================================================== noise accumulator
struct Welford {
  uint32_t n; double mean, m2;
  void reset() { n = 0; mean = 0; m2 = 0; }
  void add(double v) { n++; double d = v - mean; mean += d / n; m2 += d * (v - mean); }
} acc;

static void drainSamples() {
  char buf[64];
  while (rbTail != rbHead) {
    if (streamOn && Serial.availableForWrite() < 48) break;
    __asm__ volatile ("" ::: "memory");
    const Sample s = rb[rbTail % RB];
    rbTail = rbTail + 1;
    if (!(s.flags & (1 | 2 | 8))) acc.add(s.code * (2.5 / 268435456.0));
    if (!streamOn) continue;
    int n = 0;
    buf[n++] = 'D'; buf[n++] = ' ';
    n += fmtU64(buf + n, cycToUs(s.t)); buf[n++] = ' ';
    n += fmtI32(buf + n, s.code);       buf[n++] = ' ';
    n += fmtU64(buf + n, s.flags);      buf[n++] = '\n';
    Serial.write(buf, n);
  }
}

static void printNoiseReport() {
  Serial.print("# noise: n="); Serial.print(acc.n);
  if (acc.n < 2) { Serial.println(" (not enough samples)"); acc.reset(); return; }
  const double sd = sqrt(acc.m2 / (acc.n - 1));
  Serial.print(" mean="); Serial.print(acc.mean * 1e6, 3);
  Serial.print(" uV std="); Serial.print(sd * 1e6, 3);
  Serial.print(" uV  datasheet ADC-only at OSR ");
  Serial.print(SPEEDS[speedSel].osr); Serial.print(": ");
  Serial.print(SPEEDS[speedSel].noiseUv, 3); Serial.println(" uV");
  acc.reset();
}

// ============================================================== safety check
// All receiver/ADC conditions for one voltage V that may reach the receiver
// as "+" = V, "-" = GND. Every condition is linear in V, so checking the two
// ends of a range [lo, hi] covers every value in between.
// No struct in any function signature: the Arduino IDE puts auto-generated
// prototypes above the sketch body, before user-defined types exist.
static const char* rxViolation(float v, float m) {
  const float cmIn    = 0.5f * v;
  const float diffIn  = v;
  const float adcDiff = RX_GAIN * v;
  const float adcPinP = RX_VOCM + 0.5f * RX_GAIN * v;
  const float adcPinN = RX_VOCM - 0.5f * RX_GAIN * v;
  if (cmIn < RX_CM_MIN + m || cmIn > RX_CM_MAX - m)          return "receiver input common mode";
  if (fabsf(diffIn) > RX_DIFF_MAX - m)                        return "receiver input differential";
  if (fabsf(adcDiff) > ADC_DIFF_MAX - m)                      return "ADC differential";
  if (adcPinP < ADC_PIN_MIN + m || adcPinP > ADC_PIN_MAX - m) return "ADC IN+ pin";
  if (adcPinN < ADC_PIN_MIN + m || adcPinN > ADC_PIN_MAX - m) return "ADC IN- pin";
  return NULL;
}
static bool rxRangeOk(float lo, float hi, const char *what) {
  const float ends[2] = { lo, hi };
  for (int i = 0; i < 2; i++) {
    const char *why = rxViolation(ends[i], SAFETY_MARGIN);
    if (why) {
      Serial.print("! refused: "); Serial.print(what);
      Serial.print(" could reach "); Serial.print(ends[i], 3);
      Serial.print(" V at the receiver -> violates "); Serial.print(why);
      Serial.print(" (with 0.1 V margin). Allowed: ");
      Serial.print(rxWinLo, 3); Serial.print(" .. "); Serial.print(rxWinHi, 3); Serial.println(" V");
      return false;
    }
  }
  return true;
}

// Prints the reason and returns false if the configuration is not allowed.
static bool checkConfig(const float dc[NCH], const float amp[NCH]) {
  for (int c = 0; c < NCH; c++) {
    if (fabsf(dc[c]) + amp[c] > DAC_FS[c] + 1e-4f) {
      Serial.print("! refused: channel "); Serial.print(CH_NAME[c]);
      Serial.print(": |dc|+amp = "); Serial.print(fabsf(dc[c]) + amp[c], 3);
      Serial.print(" V exceeds the DAC range of "); Serial.println(DAC_FS[c], 1);
      return false;
    }
  }
  for (int n = N_ZPX; n <= N_ZMY; n++) {
    float vdc = 0, vac = 0;
    for (int c = 0; c < NCH; c++) { vdc += K[n][c] * dc[c]; vac += fabsf(K[n][c]) * amp[c]; }
    if (fabsf(vdc) + vac > PIEZO_LIMIT) {
      Serial.print("! refused: piezo line "); Serial.print(NODE_NAME[n]);
      Serial.print(" would reach "); Serial.print(fabsf(vdc) + vac, 2);
      Serial.println(" V (limit 13 V, the summer would saturate)");
      return false;
    }
  }
  const int nd = node;
  char what[48];
  if (nd == N_TIA) {
    if (fabsf(dc[CH_Z]) + amp[CH_Z] > TIA_Z_LIMIT + 1e-4f) {
      err("refused: Z limited to 2.0 V while the head is wired (tip safety)"); return false;
    }
    if (fabsf(dc[CH_B]) + amp[CH_B] > TIA_B_LIMIT + 1e-4f) {
      err("refused: B limited to 2.4 V in TIA mode"); return false;
    }
    return true;
  }
  // Every single channel, in case it is (mis)wired straight into the receiver
  // or the K table is wrong. For the declared node's own channels this is
  // superseded by the node check below only after "verify".
  for (int c = 0; c < NCH; c++) {
    const bool own = isMeasured(nd) && K[nd][c] != 0;
    if (own && verified) continue;
    const float a = fabsf(dc[c]) + amp[c];
    snprintf(what, sizeof(what), "channel %c", CH_NAME[c]);
    if (!rxRangeOk(-a, a, what)) return false;
  }
  for (int n = N_ZPX; n <= N_BIAS; n++) {
    const bool declared = (n == nd);
    if (isMeasured(nd) && !declared) continue;         // only the wired node matters
    float s = 0, vdc = 0, vac = 0;
    for (int c = 0; c < NCH; c++) {
      s   += fabsf(K[n][c]) * (fabsf(dc[c]) + amp[c]);
      vdc += K[n][c] * dc[c];
      vac += fabsf(K[n][c]) * amp[c];
    }
    snprintf(what, sizeof(what), "node %s", NODE_NAME[n]);
    if (declared && verified) {
      if (!rxRangeOk(vdc - vac, vdc + vac, what)) return false;
    } else {
      if (!rxRangeOk(-s, s, what)) return false;    // sign-agnostic
    }
  }
  return true;
}

// Runtime assert on the values actually written to the DAC (no margin).
static volatile int  faultNode = -1;
static volatile float faultV = 0;
static inline float codeToV(int c, uint16_t code) {
  return ((float)code / 32767.5f - 1.0f) * DAC_FS[c];
}
static bool isrSafe(const float v[NCH]) {
  const int nd = node;
  for (int n = N_ZPX; n <= N_ZMY; n++) {
    float x = 0;
    for (int c = 0; c < NCH; c++) x += K[n][c] * v[c];
    if (fabsf(x) > PIEZO_HARD) { faultNode = n; faultV = x; return false; }
  }
  if (nd == N_TIA) {
    if (fabsf(v[CH_Z]) > TIA_Z_LIMIT + 0.1f) { faultNode = N_TIA; faultV = v[CH_Z]; return false; }
    if (fabsf(v[CH_B]) > TIA_B_LIMIT + 0.1f) { faultNode = N_TIA; faultV = v[CH_B]; return false; }
    return true;
  }
  for (int n = N_ZPX; n <= N_BIAS; n++) {
    if (isMeasured(nd) && n != nd) continue;
    float x = 0;
    for (int c = 0; c < NCH; c++) x += K[n][c] * v[c];
    if (rxViolation(x, 0.0f)) { faultNode = n; faultV = x; return false; }
  }
  return true;
}

static void snapshot(float tgt[NCH], float now[NCH], float amp[NCH]) {
  uint32_t pm = irqSave();
  for (int c = 0; c < NCH; c++) {
    tgt[c] = ch[c].dcTarget;
    now[c] = ch[c].dcNow;
    amp[c] = ch[c].wave ? ch[c].amp : 0.0f;
  }
  irqRestore(pm);
}

// Coordinated move: all channels arrive together, so the path is a straight
// line in channel space and every node voltage changes linearly.
static void startMove(const float newT[NCH]) {
  uint32_t pm = irqSave();
  float maxd = 0;
  for (int c = 0; c < NCH; c++) maxd = fmaxf(maxd, fabsf(newT[c] - ch[c].dcNow));
  int32_t n = (int32_t)ceilf(maxd / slewVps * fupd);
  if (n < 1) n = 1;
  for (int c = 0; c < NCH; c++) {
    ch[c].dcTarget = newT[c];
    ch[c].dcStep = (newT[c] - ch[c].dcNow) / n;
    ch[c].steps = n;
  }
  irqRestore(pm);
}

static bool applyTargets(const float newT[NCH]) {
  float tgt[NCH], now[NCH], amp[NCH];
  snapshot(tgt, now, amp);
  if (!checkConfig(newT, amp)) return false;
  if (!checkConfig(now, amp)) return false;
  startMove(newT);
  return true;
}

static bool startWave(int c, uint8_t type, float A, double f) {
  if (ch[c].wave) { err("waveform already running on this channel; stop it first"); return false; }
  if (!(A > 0.0f) || !(f >= 0.01 && f <= 2000.0)) { err("need A > 0 and 0.01 <= f <= 2000 Hz"); return false; }
  float tgt[NCH], now[NCH], amp[NCH];
  snapshot(tgt, now, amp);
  amp[c] = A;
  if (!checkConfig(tgt, amp)) return false;
  if (!checkConfig(now, amp)) return false;
  const uint64_t t0 = cyc64() + F_CPU_ACTUAL / 500;   // start 2 ms from now, at phase 0
  uint32_t pm = irqSave();
  ch[c].amp = A; ch[c].freq = f; ch[c].t0 = t0;
  ch[c].lastFrac = 0.0; ch[c].stopReq = false; ch[c].wave = type;
  irqRestore(pm);
  // Metadata for the host's lock-in: exact frequency and phase-0 time.
  const uint32_t cpu = cycPerUs();
  Serial.print("M "); printNowUs();
  Serial.print(" wave ch="); Serial.print(CH_NAME[c]);
  Serial.print(type == 1 ? " type=sin" : " type=tri");
  Serial.print(" amp="); Serial.print(A, 6);
  Serial.print(" f="); Serial.print(f, 9);
  Serial.print(" t0_us="); printU64(t0 / cpu); Serial.print('.');
  uint32_t milli = (uint32_t)((t0 % cpu) * 1000 / cpu);
  if (milli < 100) Serial.print('0');
  if (milli < 10) Serial.print('0');
  Serial.print(milli);
  Serial.print(" dc="); Serial.println(tgt[c], 5);
  return true;
}

// ============================================================== power
static void doPowerOn() {
  digitalWrite(PIN_PWR, HIGH);
  delay(2);                                     // digital supply up: force 0 V now
  for (int c = 0; c < NCH; c++) dacWrite(DAC_ADDR[c], 32768);
  delay(500);                                   // LDOs, references, LTC2440 POR
  for (int c = 0; c < NCH; c++) {
    ch[c].dcTarget = 0; ch[c].dcNow = 0; ch[c].dcStep = 0; ch[c].steps = 0;
    ch[c].wave = 0; ch[c].amp = 0; ch[c].stopReq = false;
    ch[c].lastCode = 32768; ch[c].force = false;
    dacWrite(DAC_ADDR[c], 32768);               // again, after the DAC's own POR
  }
  dacTimer.priority(64);
  dacTimer.begin(dacISR, 1e6f / fupd);
  attachInterrupt(digitalPinToInterrupt(PIN_BUSY), busyISR, FALLING);
  NVIC_SET_PRIORITY(IRQ_GPIO6789, 32);          // ADC timestamps beat DAC updates
  lastSampleCyc = 0;                            // watchdog kicks the first read
  acc.reset();
  pwr = true;
}

static void doPowerOff() {
  detachInterrupt(digitalPinToInterrupt(PIN_BUSY));
  dacTimer.end();
  for (int c = 0; c < NCH; c++) dacWrite(DAC_ADDR[c], 32768);
  delay(1);
  digitalWrite(PIN_PWR, LOW);
  pwr = false; powerDownPending = false; node = N_NONE; verified = false; spiDummy = false;
  Serial.println("# power off");
}

// ============================================================== status
static float measuredRate = 0;
static void printStatus() {
  float tgt[NCH], now[NCH], amp[NCH];
  snapshot(tgt, now, amp);
  Serial.print("S "); printNowUs();
  Serial.print(" pwr="); Serial.print(pwr ? 1 : 0);
  Serial.print(" node="); Serial.print(NODE_NAME[node]);
  Serial.print(" ver="); Serial.print(verified ? 1 : 0);
  Serial.print(" osr="); Serial.print(SPEEDS[speedSel].osr);
  Serial.print(" idle="); Serial.print(isIdle() ? 1 : 0);
  Serial.print(" spi="); Serial.print(spiDummy ? 1 : 0);
  Serial.print(" upd="); Serial.print(fupd, 1);
  Serial.print(" slew="); Serial.print(slewVps, 3);
  for (int c = 0; c < NCH; c++) { Serial.print(' '); Serial.print(CH_NAME[c]); Serial.print('='); Serial.print(tgt[c], 5); }
  for (int c = 0; c < NCH; c++) { Serial.print(" a"); Serial.print(CH_NAME[c]); Serial.print('='); Serial.print(amp[c], 5); }
  Serial.print(" rate="); Serial.print(measuredRate, 1);
  Serial.print(" drops="); Serial.print(nDrops);
  Serial.print(" pd="); Serial.print(powerDownPending ? 1 : 0);
  Serial.print(" fault="); Serial.print(fault ? 1 : 0);
  Serial.println();
}

static bool faultReported = false;

static void printHelp() {
  Serial.println("# commands: p 0|1, osr <n>, node <NONE|SHORT|ZPX|ZMX|ZPY|ZMY|BIAS|TIA>, verify,");
  Serial.println("#   dc <ch> <V>, set X=.. Y=.. Z=.. B=.., sin <ch> <A> <f>, tri <ch> <A> <f>,");
  Serial.println("#   stop <ch|all>, zero, spi 0|1, upd <Hz>, slew <V/s>, stream 0|1, ?, n, mark <text>, clear");
  Serial.print("# receiver window (all limits, 0.1 V margin): ");
  Serial.print(rxWinLo, 3); Serial.print(" .. "); Serial.print(rxWinHi, 3); Serial.println(" V");
}

// ============================================================== commands
static int parseCh(const char *s) {
  if (!s || !s[0] || s[1]) return -1;
  switch (toupper(s[0])) {
    case 'X': return CH_X; case 'Y': return CH_Y; case 'Z': return CH_Z; case 'B': return CH_B;
  }
  return -1;
}

static void handleLine(char *line) {
  char *tok[12]; int nt = 0;
  for (char *p = strtok(line, " \t"); p && nt < 12; p = strtok(NULL, " \t")) tok[nt++] = p;
  if (nt == 0) return;
  char verb[16];
  strncpy(verb, tok[0], sizeof(verb) - 1); verb[sizeof(verb) - 1] = 0;
  for (char *q = verb; *q; q++) *q = tolower(*q);

  if (!strcmp(verb, "?")) { printStatus(); ok("?"); return; }
  if (!strcmp(verb, "h") || !strcmp(verb, "help")) { printHelp(); ok("h"); return; }
  if (!strcmp(verb, "stream")) { streamOn = nt > 1 && atoi(tok[1]); ok("stream"); return; }
  if (!strcmp(verb, "mark")) {
    Serial.print("E "); printNowUs();
    for (int i = 1; i < nt; i++) { Serial.print(' '); Serial.print(tok[i]); }
    Serial.println(); ok("mark"); return;
  }
  if (!strcmp(verb, "osr")) {
    if (nt < 2) { err("osr <n>"); return; }
    int o = atoi(tok[1]);
    for (int i = 0; i < NSPEED; i++) if (SPEEDS[i].osr == o) { speedSel = i; acc.reset(); ok("osr"); return; }
    err("unknown OSR"); return;
  }
  if (!strcmp(verb, "n")) { printNoiseReport(); ok("n"); return; }
  if (!strcmp(verb, "p")) {
    if (nt < 2) { err("p 0|1"); return; }
    if (atoi(tok[1])) {
      if (!pwr) doPowerOn();
      powerDownPending = false;
      ok("p");
    } else {
      if (pwr) {
        for (int c = 0; c < NCH; c++) if (ch[c].wave) ch[c].stopReq = true;
        const float z[NCH] = { 0, 0, 0, 0 };
        startMove(z);
        powerDownPending = true;
      }
      ok("p");
    }
    return;
  }

  // ---- everything below needs power
  if (!pwr || powerDownPending) { err("power is off (send 'p 1')"); return; }

  if (!strcmp(verb, "clear")) {
    if (!isIdle()) { err("not idle"); return; }
    fault = false; faultReported = false; faultNode = -1;
    ok("clear"); return;
  }
  if (fault && strcmp(verb, "zero") && strcmp(verb, "stop") && strcmp(verb, "spi")) {
    err("refused: FAULT active (runtime assert tripped); send 'clear'"); return;
  }

  if (!strcmp(verb, "node")) {
    if (nt < 2) { err("node <name>"); return; }
    int nd = -1;
    for (int i = 0; i < N_COUNT; i++) {
      const char *a = NODE_NAME[i], *b = tok[1]; bool same = true;
      while (*a || *b) { if (toupper(*a) != toupper(*b)) { same = false; break; } a++; b++; }
      if (same) { nd = i; break; }
    }
    if (nd < 0) { err("unknown node"); return; }
    float tgt[NCH], now[NCH], amp[NCH];
    snapshot(tgt, now, amp);
    bool allZero = true;
    for (int c = 0; c < NCH; c++) if (tgt[c] != 0 || now[c] != 0) allZero = false;
    if (!isIdle() || !allZero) { err("send 'zero' and wait until idle before changing the node"); return; }
    node = nd; verified = false;
    ok("node"); return;
  }
  if (!strcmp(verb, "verify")) {
    if (!isMeasured(node)) { err("verify only applies to ZPX ZMX ZPY ZMY BIAS"); return; }
    verified = true; ok("verify"); return;
  }
  if (!strcmp(verb, "dc")) {
    int c = nt > 2 ? parseCh(tok[1]) : -1;
    if (c < 0) { err("dc <X|Y|Z|B> <volts>"); return; }
    float tgt[NCH], now[NCH], amp[NCH];
    snapshot(tgt, now, amp);
    tgt[c] = atof(tok[2]);
    if (applyTargets(tgt)) ok("dc");
    return;
  }
  if (!strcmp(verb, "set")) {
    float tgt[NCH], now[NCH], amp[NCH];
    snapshot(tgt, now, amp);
    for (int i = 1; i < nt; i++) {
      char *eq = strchr(tok[i], '=');
      if (!eq) { err("set X=<V> Y=<V> ..."); return; }
      *eq = 0;
      int c = parseCh(tok[i]);
      if (c < 0) { err("set: unknown channel"); return; }
      tgt[c] = atof(eq + 1);
    }
    if (applyTargets(tgt)) ok("set");
    return;
  }
  if (!strcmp(verb, "sin") || !strcmp(verb, "tri")) {
    int c = nt > 3 ? parseCh(tok[1]) : -1;
    if (c < 0) { err("sin|tri <ch> <amp V> <freq Hz>"); return; }
    if (startWave(c, verb[0] == 's' ? 1 : 2, atof(tok[2]), atof(tok[3]))) ok(verb);
    return;
  }
  if (!strcmp(verb, "stop")) {
    if (nt < 2) { err("stop <ch|all>"); return; }
    if (!strcmp(tok[1], "all") || !strcmp(tok[1], "ALL")) {
      for (int c = 0; c < NCH; c++) if (ch[c].wave) ch[c].stopReq = true;
    } else {
      int c = parseCh(tok[1]);
      if (c < 0) { err("stop <ch|all>"); return; }
      if (ch[c].wave) ch[c].stopReq = true;
    }
    ok("stop"); return;
  }
  if (!strcmp(verb, "zero")) {
    for (int c = 0; c < NCH; c++) if (ch[c].wave) ch[c].stopReq = true;
    const float z[NCH] = { 0, 0, 0, 0 };
    startMove(z);                                // always safe (convexity)
    ok("zero"); return;
  }
  if (!strcmp(verb, "spi")) { spiDummy = nt > 1 && atoi(tok[1]); ok("spi"); return; }
  if (!strcmp(verb, "upd")) {
    float hz = nt > 1 ? atof(tok[1]) : 0;
    if (hz < 1000 || hz > 50000) { err("upd 1000..50000"); return; }
    if (!isIdle()) { err("upd only when idle"); return; }
    fupd = hz; dacTimer.update(1e6f / fupd);
    ok("upd"); return;
  }
  if (!strcmp(verb, "slew")) {
    float s = nt > 1 ? atof(tok[1]) : 0;
    if (s < 0.1f || s > 100.0f) { err("slew 0.1..100 V/s"); return; }
    slewVps = s; ok("slew"); return;
  }
  err("unknown command (h for help)");
}

static char lineBuf[160];
static int lineLen = 0;
static void pollSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < (int)sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
}

// Report when the ISR finished a waveform (stopped at a zero crossing).
static uint8_t prevWave[NCH] = { 0, 0, 0, 0 };
static void waveEvents() {
  for (int c = 0; c < NCH; c++) {
    uint8_t w = ch[c].wave;
    if (prevWave[c] && !w) {
      Serial.print("E "); printNowUs();
      Serial.print(" wave_stopped ch="); Serial.println(CH_NAME[c]);
    }
    prevWave[c] = w;
  }
}

static void faultReport() {
  if (fault && !faultReported) {
    faultReported = true;
    Serial.print("# FAULT runtime assert: ");
    Serial.print(faultNode >= 0 ? NODE_NAME[faultNode] : "?");
    Serial.print(" reached "); Serial.print(faultV, 4);
    Serial.println(" V. All channels forced to 0 V; send 'clear' to continue.");
  }
}

static uint32_t rateMs = 0, rateN = 0;
static void rateUpdate() {
  uint32_t ms = millis();
  if (ms - rateMs >= 1000) {
    uint32_t n = nSamples;
    measuredRate = (n - rateN) * 1000.0f / (ms - rateMs);
    rateN = n; rateMs = ms;
  }
}

// ============================================================== entry points
void setup() {
  pinMode(PIN_PWR, OUTPUT);    digitalWrite(PIN_PWR, LOW);
  pinMode(PIN_CS_DAC, OUTPUT); digitalWrite(PIN_CS_DAC, HIGH);
  pinMode(PIN_CS_ADC, OUTPUT); digitalWrite(PIN_CS_ADC, HIGH);
  pinMode(PIN_BUSY, INPUT);
  SPI.begin();
  SPI1.begin();
  Serial.begin(115200);
  delay(200);
  // Derive the allowed receiver window from the limits (scan in 1 mV steps)
  // and refuse to run at all if the limits are inconsistent.
  rxWinLo = 0; rxWinHi = 0;
  for (int i = 1; i <= 20000 && !rxViolation(i * 0.001f - 1e-5f, SAFETY_MARGIN); i++) rxWinHi = i * 0.001f;
  for (int i = 1; i <= 20000 && !rxViolation(-i * 0.001f + 1e-5f, SAFETY_MARGIN); i++) rxWinLo = -i * 0.001f;
  if (rxViolation(0.0f, SAFETY_MARGIN) || rxWinHi < 0.5f || -rxWinLo < 0.5f) {
    while (1) { Serial.println("! FATAL: receiver limits inconsistent, check the constants"); delay(1000); }
  }
  Serial.println("# ADC_DAC ready, power OFF (h for help)");
  Serial.print("# receiver window (all limits, 0.1 V margin): ");
  Serial.print(rxWinLo, 3); Serial.print(" .. "); Serial.print(rxWinHi, 3); Serial.println(" V");
}

void loop() {
  (void)cyc64();
  pollSerial();
  drainSamples();
  adcWatchdog();
  waveEvents();
  faultReport();
  rateUpdate();
  if (powerDownPending && isIdle()) doPowerOff();
}

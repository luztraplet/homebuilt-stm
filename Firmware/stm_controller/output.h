// output.h : time base and the line writers of the serial protocol
//   # ok <verb> | ! <reason> | # <info> | E <t_us> <event> k=v ... | T ... | P ... | S ...
#pragma once

// ============================================================== time base
// 64-bit cycle counter. ARM_DWT_CYCCNT wraps every ~7.2 s at 600 MHz; cyc64() is called from
// the ISRs and every loop() pass, far more often than that.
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
static int fmtU64(char *buf, uint64_t v) {
  char tmp[24]; int n = 0;
  do { tmp[n++] = '0' + (v % 10); v /= 10; } while (v);
  for (int i = 0; i < n; i++) buf[i] = tmp[n - 1 - i];
  return n;
}
static void printU64(uint64_t v) { char b[24]; int n = fmtU64(b, v); Serial.write(b, n); }
static void printNowUs() { printU64(cycToUs(cyc64())); }
static void printG(float v) { char b[24]; snprintf(b, sizeof(b), "%.7g", (double)v); Serial.print(b); }

static void ok(const char *verb)   { Serial.print("# ok "); Serial.println(verb); }
static void err(const char *msg)   { Serial.print("! "); Serial.println(msg); }
static void info(const char *msg)  { Serial.print("# "); Serial.println(msg); }

// events: evBegin("name"); evKV(...); evEnd();
static void evBegin(const char *name) { Serial.print("E "); printNowUs(); Serial.print(' '); Serial.print(name); }
static void evKV(const char *k, float v, int digits = 3) { Serial.print(' '); Serial.print(k); Serial.print('='); Serial.print(v, digits); }
static void evKI(const char *k, long v) { Serial.print(' '); Serial.print(k); Serial.print('='); Serial.print(v); }
static void evKS(const char *k, const char *v) { Serial.print(' '); Serial.print(k); Serial.print('='); Serial.print(v); }
static void evEnd() { Serial.println(); }
static void evSimple(const char *name) { evBegin(name); evEnd(); }

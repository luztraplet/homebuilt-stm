// safety.h : the voltage limits that remain in the real setup
//   - DAC range: X, Y, Z within +-10 V, bias within +-2.5 V
//   - summer headroom: |Z|+|X| <= 13 V and |Z|+|Y| <= 13 V (the +-15 V summers saturate near 13 V)
// The planning check works on the commanded values; the offset trims and the feed-forward are
// below 0.3 V and are absorbed by the margin up to the 14.5 V hard limit, which the runtime
// assert in the control ISR checks on the real electrode voltages.
#pragma once

static inline float zmaxFor(float x, float y) {
  float m = SUMMER_LIMIT - fmaxf(fabsf(x), fabsf(y));
  return fmaxf(0.0f, fminf(DAC_FS[CH_Z], m));
}

// Commanded (logical) values to DAC channel values: X_dac = X + x0, Y_dac = Y + y0,
// Z_dac = Z + z0 - eps*(X+Y). Raw DAC convention for Z: positive = tip away.
static inline void toDac(float x, float y, float z, float *xd, float *yd, float *zd) {
  *xd = x + PRM(x0_V);
  *yd = y + PRM(y0_V);
  // z_invert flips only the Z drive itself. The trim z0 and the lateral feed-forward z_eps were characterised in
  // DAC space (they cancel a fixed offset and a leak of X, Y onto the electrodes), so they keep their sign.
  const float zs = (PRM(z_invert) > 0.5f) ? -z : z;
  *zd = zs + PRM(z0_V) - PRM(z_eps) * (x + y);
}

// Electrode lines: ZPX = -(Z+X), ZMX = -(Z-X), ZPY = -(Z+Y), ZMY = -(Z-Y).
static inline float electrodeWorst(float xd, float yd, float zd) {
  float a = fabsf(zd + xd), b = fabsf(zd - xd), c = fabsf(zd + yd), d = fabsf(zd - yd);
  return fmaxf(fmaxf(a, b), fmaxf(c, d));
}

static char whyBuf[110];

// Planning check. Returns true if allowed, otherwise whyBuf holds the reason.
static bool checkMove(float x, float y, float z, float bias) {
  const float v[3] = { x, y, z };
  const int ch[3] = { CH_X, CH_Y, CH_Z };
  for (int i = 0; i < 3; i++) {
    if (fabsf(v[i]) > DAC_FS[ch[i]] + 1e-4f) {
      snprintf(whyBuf, sizeof(whyBuf), "%c = %.3f V is beyond the DAC range of %.0f V",
               CH_NAME[ch[i]], (double)v[i], (double)DAC_FS[ch[i]]);
      return false;
    }
  }
  if (fabsf(bias) > DAC_FS[CH_B] + 1e-4f) {
    snprintf(whyBuf, sizeof(whyBuf), "bias = %.3f V is beyond the DAC range of %.1f V", (double)bias, (double)DAC_FS[CH_B]);
    return false;
  }
  if (fabsf(z) + fabsf(x) > SUMMER_LIMIT + 1e-4f) {
    snprintf(whyBuf, sizeof(whyBuf), "|Z|+|X| = %.2f V exceeds %.0f V (summer would saturate)",
             (double)(fabsf(z) + fabsf(x)), (double)SUMMER_LIMIT);
    return false;
  }
  if (fabsf(z) + fabsf(y) > SUMMER_LIMIT + 1e-4f) {
    snprintf(whyBuf, sizeof(whyBuf), "|Z|+|Y| = %.2f V exceeds %.0f V (summer would saturate)",
             (double)(fabsf(z) + fabsf(y)), (double)SUMMER_LIMIT);
    return false;
  }
  return true;
}

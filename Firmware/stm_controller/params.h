// params.h : every setting, as one table. Compile-time defaults, changeable with
//   param <name> <value>      and listed with    param
// Nothing is stored; a reset restores the defaults. The table must match PARAMS in
// Software/stm/protocol.py (Software/tests/test_firmware_params.py checks this).
//   X(name, default, min, max)
#pragma once

#define PARAM_LIST(X) \
  /* stepper */ \
  X(step_mode,          512,    32,     1024)   \
  X(units_per_move,     1,      1,      500)    \
  X(current_mA,         300,    50,     550)    \
  X(move_ms,            40,     1,      1000)   \
  X(prewait_ms,         20,     0,      5000)   \
  X(hold_ms,            20,     0,      5000)   \
  X(settle_ms,          20,     0,      5000)   \
  X(cur_ramp_ms,        20,     1,      1000)   \
  X(soft,               1,      0,      1)      \
  X(backlash_units,     12,     0,      100)    \
  X(step_chunk,         1,      1,      500)     \
  X(dir_invert,         1,      0,      1)      \
  X(step_hold_z0,       0,      0,      1)      \
  X(z_invert,           1,      0,      1)      \
  /* feedback */ \
  X(setpoint_pA,        100.0,  1.0,    50e3)   \
  X(kp,                 2e-6,   0.0,    1.0)    \
  X(ki,                 2e-3,   0.0,    10.0)   \
  X(loop_log,           0,      0,      1)      \
  X(kp_log,             2.5e-3, 0.0,    1.0)    \
  X(ki_log,             1.0,    0.0,    100.0)  \
  X(isign,              1,      -1,     1)      \
  X(trip_factor,        10.0,   0.0,    1000.0) \
  X(fb_tol,             0.3,    0.05,   1.0)    \
  X(settle_tau_ms,      20,     1,      500)    \
  X(settle_req_ms,      200,    20,     2000)   \
  X(settle_timeout_ms,  10000,  1000,   60000)  \
  X(z_pin_ms,           500,    10,     60000)  \
  /* approach */ \
  X(approach_span_V,    20.0,   0.1,    20.0)   \
  X(approach_speed_Vps, 1.0,    0.01,   20.0)   \
  X(approach_wait_ms,   100,    0,      5000)   \
  X(detect_frac,        0.5,    0.05,   5.0)    \
  X(detect_n,           3,      1,      5)      \
  X(detect_backoff_V,   0.0,    0.0,    0.5)    \
  X(max_steps,          2000,   1,      100000) \
  X(approach_center,    0,      0,      1)      \
  X(approach_mid_V,     0.0,    -10.0,  10.0)   \
  /* scan */ \
  X(scan_size_V,        1.0,    0.001,  20.0)   \
  X(scan_nx,            256,    4,      1024)   \
  X(scan_ny,            256,    4,      1024)   \
  X(line_time_s,        0.5,    0.01,   60.0)   \
  X(scan_x0_V,          0.0,    -10.0,  10.0)   \
  X(scan_y0_V,          0.0,    -10.0,  10.0)   \
  X(scan_mode,          0,      0,      2)      \
  X(scan_loop_scale,    0.05,   0.0,    1.0)    \
  X(scan_tilt_x,        0.0,    -1.0,   1.0)    \
  X(scan_tilt_y,        0.0,    -1.0,   1.0)    \
  X(scan_raster,        0,      0,      3)      \
  X(scan_flyback_factor, 4,     1,      20)     \
  X(scan_angle_deg,     0.0,    -180.0, 180.0)  \
  X(scan_swap_xy,       0,      0,      1)      \
  X(scan_guard_factor,  10.0,   0.0,    1000.0) \
  X(scan_guard_ms,      300,    10,     5000)   \
  /* decay test */ \
  X(decay_span_V,       0.02,   0.001,  5.0)    \
  X(decay_speed_Vps,    0.05,   0.001,  5.0)    \
  /* I-V sweep */ \
  X(iv_min_V,           -0.5,   -2.5,   2.5)    \
  X(iv_max_V,           0.5,    -2.5,   2.5)    \
  X(iv_time_s,          2.0,    0.2,    60.0)   \
  X(iv_cycles,          1,      1,      10)     \
  X(iv_ref_factor,      3.0,    0.0,    100.0)  \
  /* motion and compensation */ \
  X(slew_Vps,           10.0,   0.1,    100.0)  \
  X(retract_slew_Vps,   100.0,  1.0,    100.0)  \
  X(tel_hz,             100,    1,      1000)   \
  X(dac_sd_div,         1,      1,      16)     \
  X(adc_osr,            128,    64,     128)    \
  X(x0_V,               0.0023, -0.5,   0.5)    \
  X(y0_V,               0.0021, -0.5,   0.5)    \
  X(z0_V,               0.1035, -0.5,   0.5)    \
  X(z_eps,              0.0081, -0.1,   0.1)

enum ParamIndex {
#define X(n, d, lo, hi) PI_##n,
  PARAM_LIST(X)
#undef X
  NPARAM
};

static const char* const PNAME[NPARAM] = {
#define X(n, d, lo, hi) #n,
  PARAM_LIST(X)
#undef X
};

static float pv[NPARAM] = {
#define X(n, d, lo, hi) (float)(d),
  PARAM_LIST(X)
#undef X
};

static const float PLO[NPARAM] = {
#define X(n, d, lo, hi) (float)(lo),
  PARAM_LIST(X)
#undef X
};

static const float PHI[NPARAM] = {
#define X(n, d, lo, hi) (float)(hi),
  PARAM_LIST(X)
#undef X
};

#define PRM(n) (pv[PI_##n])

static int paramFind(const char* name) {
  for (int i = 0; i < NPARAM; i++) if (!strcmp(PNAME[i], name)) return i;
  return -1;
}

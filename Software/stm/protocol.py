"""
Serial protocol of the STM controller: line formats, parameters, limits.

This module is the contract between the Teensy firmware
(Firmware/stm_controller/), the simulator (sim.py) and the PC software.
Any change to a line format is made here, in sim.py and in the firmware
together.

Line types, Teensy -> PC (one per line, ASCII, '\\n' terminated):

    T <t_us> <I_pA> <err_pA> <X_V> <Y_V> <Z_V> <state> <flags>   telemetry
    P <line> <px> <Z_V> <I_pA> <dir>                             one scan pixel (dir 0 forward, 1 backward;
                                                                 px in forward order on both passes)
    E <t_us> <event> key=val ...                                 event
    S <t_us> key=val ...                                         status (reply to '?')
    # ok <verb>                                                  command accepted
    ! <reason>                                                   command refused
    # FAULT <text>                                               latched fault
    # <text>                                                     info

Z is the raw DAC convention: positive Z = tip away from the surface = height up.
Voltages are board-1 DAC channel voltages (X, Y, Z within +-10 V, bias within +-2.5 V).
"""

from collections import namedtuple

# ----------------------------------------------------------------- constants
SCAN_RASTERS = ["0  forward/backward", "1  same line", "2  serpentine", "3  fast flyback"]   # scan_raster
FW_PROTO = 3                   # protocol version this software speaks (config.h FW_PROTO, 'proto=' in the status line)
NM_PER_V = 50.0                 # Z piezo constant: working value between the HOPG step edges (43 nm/V, one graphite
                                # layer of 0.335 nm = 7.7 to 7.9 mV) and the step test (56 nm/V)
NM_PER_V_LAT = 78.0             # X and Y constant: mean of X 71.9 and Y 84.0 nm/V from the HOPG lattice
                                # (small signal, 20 mV windows; the axes are 4.4 deg from square)
KZ_UNCERT = 0.3                 # relative uncertainty of that working value (the approach coverage planner uses it)
RF_OHM = 20e6                   # TIA feedback resistor
ADC_RATE_HZ = 1689.0            # LTC2440 at OSR 128 (measured)
# LTC2440 speed settings this software uses (param adc_osr). The datasheet (rev E, Table 6) gives the conversion time
# as fO/5298 at OSR 128 and fO/2738 at OSR 64, so the measured 1689 S/s at OSR 128 means about 3270 S/s at OSR 64.
# OSR 64 is the fastest setting of the part (Table 3: no OSR 32, no 2x mode).
ADC_OSR_RATES = {128: 1689.0, 64: 3270.0}


def adc_rate(osr=128):
    """Nominal ADC sample rate (S/s) for an OSR setting (128 or 64)."""
    return ADC_OSR_RATES.get(int(round(float(osr))), ADC_RATE_HZ)


def rate_of(params):
    """The ADC rate a parameter set implies (adc_osr, default 128)."""
    return adc_rate((params or {}).get("adc_osr", 128))


ADC_FS_PA = 125e3               # TIA / ADC saturation: 2.5 V / 20 MOhm = 125 nA
NOISE_PA = 1.9                  # rms current noise per ADC sample (38 uV / 20 MOhm)
ADC_LSB_PA = 2.5 / 2 ** 28 / RF_OHM * 1e12     # 0.47 fA per ADC count: far below the noise, the noise is the resolution
CTL_HZ = 20000.0                # control ISR and DAC update rate
DAC_BITS = 16
STEP_NM_PER_USTEP = 0.390625    # 256 microsteps = one full step = 100 nm at the tip (nominal)
ELECTRODE_GAIN = {"X": 0.92, "Y": 0.92, "Z": 0.8865}    # electrode volts per DAC volt (noise / crosstalk report)

STATES = ("OFF", "IDLE", "APPROACH", "TUNNELING", "SCANNING", "UNLOAD", "CALIB", "FAULT")

FLAG_OVERRANGE = 1              # bit 0 of the T flags: ADC/TIA over-range (value clipped)

# ----------------------------------------------------------------- voltage limits
DAC_FS = {"X": 10.0, "Y": 10.0, "Z": 10.0, "B": 2.5}
DAC_LSB_V = {k: 2.0 * v / (2 ** DAC_BITS - 1) for k, v in DAC_FS.items()}    # 305 uV for X, Y, Z; 76 uV for the bias
SUMMER_LIMIT = 13.0             # |Z| + |X| and |Z| + |Y| (the +-15 V summers saturate near 13 V)
SUMMER_HARD = 14.5              # runtime assert in the firmware


def zmax(x_dac=0.0, y_dac=0.0):
    """Largest |Z| that keeps the summers linear at the given lateral position."""
    return max(0.0, min(DAC_FS["Z"], SUMMER_LIMIT - max(abs(x_dac), abs(y_dac))))


def check_move(x=0.0, y=0.0, z=0.0, bias=0.0):
    """Planning check on final DAC values. Returns a list of violation texts (empty = allowed)."""
    bad = []
    for name, v in (("X", x), ("Y", y), ("Z", z)):
        if abs(v) > DAC_FS[name] + 1e-9:
            bad.append(f"{name} = {v:+.3f} V is beyond the DAC range of {DAC_FS[name]:.0f} V")
    if abs(bias) > DAC_FS["B"] + 1e-9:
        bad.append(f"bias = {bias:+.3f} V is beyond the DAC range of {DAC_FS['B']:.1f} V")
    for lat, v in (("X", x), ("Y", y)):
        s = abs(z) + abs(v)
        if s > SUMMER_LIMIT + 1e-9:
            bad.append(f"|Z| + |{lat}| = {s:.2f} V exceeds {SUMMER_LIMIT:.0f} V (summer would saturate)")
    return bad


# ----------------------------------------------------------------- parameters
# name: (default, min, max, unit, description). Same table as params.h in the firmware.
PARAMS = {
    # stepper
    "step_mode":          (512,    32,    1024,  "ustep", "microsteps per unit (256 = one full step = 100 nm): 32 = 1/8 step (12.5 nm), 64 = 1/4 (25 nm), 128 = 1/2 (50 nm), 256 = FULL (100 nm), 512 = DOUBLE (200 nm), 1024 = QUAD (400 nm); only 512 and 1024 have characterised park slots"),
    "units_per_move":     (1,      1,     500,   "",      "units per coarse move"),
    "current_mA":         (300,    50,    550,   "mA",    "motor current, rms"),
    "move_ms":            (40,     1,     1000,  "ms",    "move time per full step"),
    "prewait_ms":         (20,     0,     5000,  "ms",    "wait after energising the coils"),
    "hold_ms":            (20,     0,     5000,  "ms",    "hold after a move"),
    "settle_ms":          (20,     0,     5000,  "ms",    "settle time"),
    "cur_ramp_ms":        (20,     1,     1000,  "ms",    "soft current ramp time"),
    "soft":               (1,      0,     1,     "",      "soft current ramps on/off"),
    "backlash_units":     (12,     0,     100,   "units", "extra units added to unload for the reversal dead zone"),
    "step_chunk":         (1,      1,     500,   "units", "units per move for manual step and unload: one move = one energize and one raised-cosine profile without a pause (1 = most characterised; more = less heat; 100 units at the default move_ms take about 8 s)"),
    "dir_invert":         (1,      0,     1,     "",      "wiring: DIR pin level of forward. 1 (default) = forward moves the tip toward the sample on this hardware. Not in the GUI; use step -n for a manual move backwards"),
    "step_hold_z0":       (0,      0,     1,     "",      "TEMPORARY: 1 = a manual forward step goes to Z = 0 V instead of retracting to the Z limit (blunt tip). Not for a reverse step or the first forward step after one (a reversal first moves the tip about 300 nm toward the sample), not approach or unload. The tip can touch"),
    "z_invert":           (1,      0,     1,     "",      "polarity of the Z drive at the DAC. 1 (default) is what this hardware needs: raw Z positive = electrodes positive = tip away (with 0 the tip moves the opposite way). 0 reverses the polarity, then retract, approach and feedback act the wrong way round. z0_V and z_eps keep their sign. Only changeable with Z within 0.5 V of 0, loop open"),
    # feedback
    "setpoint_pA":        (100.0,  1.0,   50e3,  "pA",    "current setpoint"),
    "kp":                 (2e-6,   0.0,   1.0,   "V/pA", "proportional gain"),
    "ki":                 (2e-3,   0.0,   10.0,  "V/pA/s", "integral gain"),
    "loop_log":           (0,      0,     1,     "",      "feedback type. 0 = linear (default): PI on |I| - setpoint in pA with kp, ki; the loop gain per sample grows with the current (kp x |I| x s). 1 = logarithmic: PI on ln(|I| / setpoint) with kp_log, ki_log; the loop gain per sample is kp_log x s at every current, so one setting works from 10 pA to 10 nA. The ratio is limited to 1/20 and the error to +3, so the drive stays bounded. Can be switched while the loop runs (Z does not step)"),
    "kp_log":             (2.5e-3, 0.0,   1.0,   "V/ln", "proportional gain of the logarithmic loop (loop_log 1): P = kp_log x s per sample, with s = -d ln|I| / dZ in 1/V"),
    "ki_log":             (1.0,    0.0,   100.0, "V/ln/s", "integral gain of the logarithmic loop: I = ki_log x s / ADC rate per sample"),
    "isign":              (1,      -1,    1,     "",      "flips the reported current sign (loop uses |I|)"),
    "trip_factor":        (10.0,   0.0,   1000.0, "x setpoint", "|I| above trip_factor x setpoint with the loop closed retracts the tip (0 = off)"),
    "fb_tol":             (0.3,    0.05,  1.0,   "",      "settle band: |I| within setpoint +- tol*setpoint. The approach and the speed test count as settled when a low pass (settle_tau_ms) of ln(|I| / setpoint) stays within ln(1 + tol) for settle_req_ms"),
    "settle_tau_ms":      (20,     1,     500,   "ms",    "time constant of the low pass of ln(|I| / setpoint) the settle check uses (single raw samples are too noisy: one sample outside the band would reset the count)"),
    "settle_req_ms":      (200,    20,    2000,  "ms",    "settle check: the low-passed error must stay inside the fb_tol band this long"),
    "settle_timeout_ms":  (10000,  1000,  60000, "ms",    "settle check gives up after this long: an approach still goes to tunneling when the loop is closed and the 0.5 s mean of the error is inside the band (event settled_mean), else it retracts (nosettle); also the speed test's settle time"),
    "z_pin_ms":           (500,    10,    60000, "ms",    "Z pinned at a limit this long = lost tunneling"),
    # approach
    "approach_span_V":    (20.0,   0.1,   20.0,  "V",     "Z ramp span per coarse step (20 V = the full +-10 V range, clamped to +-Zmax)"),
    "approach_speed_Vps": (1.0,    0.01,  20.0,  "V/s",   "Z ramp speed during approach"),
    "approach_wait_ms":   (100,    0,     5000,  "ms",    "wait after a coarse step before ramping"),
    "detect_frac":        (0.5,    0.05,  5.0,   "",      "detection threshold as a fraction of the setpoint"),
    "detect_n":           (3,      1,     5,     "samples", "detection needs this many ADC samples in a row above the threshold (each costs 0.59 ms of latency: the overshoot grows with it; fewer = more false detections from noise)"),
    "detect_backoff_V":   (0.0,    0.0,   0.5,   "V",     "at a detection (approach, speed test) Z first steps back by this much before the loop closes: about speed x detection latency cancels the overshoot. 0 = off (default)"),
    "max_steps":          (2000,   1,     100000, "",     "abort the approach after this many coarse steps"),
    "approach_center":    (0,      0,     1,     "",      "1 = the approach ramps only cover approach_mid_V +- approach_span_V / 2 (retract to the top of that window, not to the full range). 0 (default) = retract fully, ramp approach_span_V down from the top"),
    "approach_mid_V":     (0.0,    -10.0, 10.0,  "V",     "centre of the approach window with approach_center 1 (Z where tunneling should start, e.g. 0 V leaves room for drift both ways)"),
    # scan
    "scan_size_V":        (1.0,    0.001, 20.0,  "V",     "scan width (X and Y, square), board-1 volts; up to the full +-10 V when Z leaves the headroom"),
    "scan_nx":            (256,    4,     1024,  "",      "pixels per line"),
    "scan_ny":            (256,    4,     1024,  "",      "number of lines"),
    "line_time_s":        (0.5,    0.01,  60.0,  "s",     "duration of one recorded sweep (a backward pass takes the same; see scan_raster)"),
    "scan_x0_V":          (0.0,    -10.0, 10.0,  "V",     "scan centre X"),
    "scan_y0_V":          (0.0,    -10.0, 10.0,  "V",     "scan centre Y"),
    "scan_mode":          (0,      0,     2,     "",      "0 = constant current (loop closed, default); 1 = slow loop / constant height: the loop gains are multiplied by scan_loop_scale while the scan runs (0 = Z frozen), so atoms show in the current while drift and tilt are still followed; 2 = Z held, no loop: also without tunneling (e.g. retracted, to see artefacts of the X/Y drive). Modes 1 and 2 keep the trip protection"),
    "scan_loop_scale":    (0.05,   0.0,   1.0,   "",      "scan_mode 1: factor on kp, ki (or kp_log, ki_log) during the scan"),
    "scan_tilt_x":        (0.0,    -1.0,  1.0,   "V/V",   "tilt feed-forward: Z += scan_tilt_x x (X - scan centre) during a scan (plane fit of a previous image)"),
    "scan_tilt_y":        (0.0,    -1.0,  1.0,   "V/V",   "tilt feed-forward: Z += scan_tilt_y x (Y - scan centre)"),
    "scan_raster":        (0,      0,     3,     "",      "line pattern: 0 = forward/backward (each line forward and backward at the same Y, both recorded, then a short move to the next line; default); 1 = same line (the slow axis does not advance: the same line forward and backward again and again; real features stay vertical, drift slants them, noise does not repeat); 2 = serpentine (each line once, the direction alternates, all lines in one image); 3 = fast flyback (forward recorded, then back to the line start in line_time_s / scan_flyback_factor, not recorded, together with the move to the next line). The unrecorded moves follow a raised cosine"),
    "scan_flyback_factor": (4,     1,     20,    "",      "scan_raster 3: the flyback takes line_time_s / this (its peak speed is pi/2 x this x the scan speed)"),
    "scan_angle_deg":     (0.0,    -180.0, 180.0, "deg",  "rotation of the scan frame about its centre (counter-clockwise from +X): x = x0 + a cos - b sin, y = y0 + a sin + b cos with a the fast and b the slow axis"),
    "scan_swap_xy":       (0,      0,     1,     "",      "1 = the fast axis is Y and the slow axis X (before the rotation); the image keeps fast axis right, slow axis up"),
    "scan_guard_factor":  (10.0,   0.0,   1000.0, "x setpoint", "edge guard (loop closed): |I| above this x setpoint stops the raster (X, Y wait, no pixels are recorded) until the current is back within 2x of the setpoint for 5 ms, so an uphill step edge does not trip the scan at once. 0 = off. Keep it below trip_factor"),
    "scan_guard_ms":      (300,    10,    5000,  "ms",    "edge guard: a hold longer than this is a fault (as a trip: loop opened, tip retracted, scan ends with reason guard)"),
    # decay test
    "decay_span_V":       (0.02,   0.001, 5.0,   "V",     "retract span of the decay test (at 220 to 300 decades/V one decade of current is only about 3.3-4.5 mV: 0.02 V covers 4-6 decades)"),
    "decay_speed_Vps":    (0.05,   0.001, 5.0,   "V/s",   "retract speed of the decay test (the ADC gives about 1.7 kS/s: this keeps 100 or more samples per decade at 220 to 300 decades/V, and is still several times faster than the thermal drift)"),
    # I-V sweep
    "iv_min_V":           (-0.5,   -2.5,  2.5,   "V",     "I-V sweep (command iv [min] [max] [time] [zff_V/s]): lowest bias. The loop opens and Z is held where the loop had it, or moved at zff (the Z drift the closed loop showed just before, sent by the PC) so the gap stays put; the bias goes min -> max -> min and back to the old bias, then the loop closes again"),
    "iv_max_V":           (0.5,    -2.5,  2.5,   "V",     "I-V sweep: highest bias (must be above iv_min_V)"),
    "iv_time_s":          (2.0,    0.2,   60.0,  "s",     "I-V sweep: time per leg. The bias path has a 0.88 Hz low pass (time constant 0.18 s), so legs much shorter than 1 s mostly show the filter; the drift at the frozen Z argues for short legs"),
    "iv_cycles":          (1,      1,     10,    "",      "I-V sweep: number of up/down cycles (several short cycles let the analysis fit the bias filter and cancel linear drift)"),
    "iv_ref_factor":      (3.0,    0.0,   100.0, "",      "I-V sweep: each time the bias (through the 0.88 Hz filter) passes the old bias, the current is compared with the current at the start; more than this factor up or down stops the sweep (reason ref: the gap drifted), back to the old bias and the loop closes. 0 = off. The trip level guards as well"),
    # motion and compensation
    "slew_Vps":           (10.0,   0.1,   100.0, "V/s",   "DC ramp rate"),
    "retract_slew_Vps":   (100.0,  1.0,   100.0, "V/s",   "Z rate of retract"),
    "tel_hz":             (100,    1,     1000,  "Hz",    "telemetry rate"),
    "dac_sd_div":         (1,      1,     16,    "",      "first-order sigma-delta modulation (error-feedback noise shaping) of the X, Y, Z DAC codes at 20 kHz, never the bias: the drive resolves 1/dac_sd_div of a DAC step (305 uV) on average, because the piezo (316 Hz) and the ADC average the toggling. 1 = off, plain rounding (default); 2, 4, 8 or 16. About 12 DAC updates fall into one ADC sample, so more than 8 to 16 gains nothing. Check the noise spectrum with it on and off before using it"),
    "adc_osr":            (128,    64,    128,   "",      "LTC2440 oversampling ratio: 128 (default, 1.7 kS/s, 3.5 uV ADC noise) or 64 (about 3.3 kS/s, 23 uV; the fastest setting of the part, datasheet Table 3). OSR 64 halves the one-sample dead time of the Z loop, so the loop keeps more margin (or can take more gain). The loop gains are per second, so they carry over; detect_n stays in samples, so the detection latency halves. Only with the loop open and nothing running"),
    "x0_V":               (0.0023, -0.5,  0.5,   "V",     "X offset trim"),
    "y0_V":               (0.0021, -0.5,  0.5,   "V",     "Y offset trim"),
    "z0_V":               (0.1035, -0.5,  0.5,   "V",     "Z offset trim"),
    "z_eps":              (0.0081, -0.1,  0.1,   "",      "Z feed-forward: Z_dac = Z + z0 - eps*(X+Y)"),
}


def param_defaults():
    return {k: v[0] for k, v in PARAMS.items()}


def check_param(name, value):
    """Returns (ok, message)."""
    if name not in PARAMS:
        return False, "unknown parameter"
    _, lo, hi, _, _ = PARAMS[name]
    if not (lo <= value <= hi):
        return False, f"{name} must be in {lo}..{hi}"
    if name == "step_mode" and value not in (32, 64, 128, 256, 512, 1024):
        return False, "step_mode must be 32, 64, 128, 256, 512 or 1024"
    if name == "trip_factor" and 0.0 < value < 1.5:
        return False, "trip_factor must be 0 (off) or at least 1.5"
    if name == "dac_sd_div" and value not in (1, 2, 4, 8, 16):
        return False, "dac_sd_div must be 1 (off), 2, 4, 8 or 16"
    if name == "adc_osr" and value not in (64, 128):
        return False, "adc_osr must be 128 or 64 (64 is the fastest LTC2440 setting)"
    return True, ""


# ----------------------------------------------------------------- command builders
def cmd_param(name, value):
    return f"param {name} {value:g}" if isinstance(value, (int, float)) else f"param {name} {value}"


def cmd_bias(v):
    return f"bias {v:.5f}"


def cmd_decay(span=None, speed=None):
    if span is None:
        return "decay"
    if speed is None:
        return f"decay {span:g}"
    return f"decay {span:g} {speed:g}"


def cmd_step(n, back=False):
    """step <n>: positive = forward (toward the sample), negative = backwards. back=True forces the minus sign."""
    n = int(n)
    return f"step {-abs(n) if back else n}"


def cmd_unload(n=None):
    return "unload" if n is None else f"unload {int(n)}"


# ----------------------------------------------------------------- parsers
Telemetry = namedtuple("Telemetry", "t_us i_pA err_pA x y z state flags")
Pixel = namedtuple("Pixel", "line px z i_pA dir")
Event = namedtuple("Event", "t_us name data")
Status = namedtuple("Status", "t_us data")
Reply = namedtuple("Reply", "ok text")      # ok True: '# ok <verb>', False: '! <reason>'
Info = namedtuple("Info", "text")
Fault = namedtuple("Fault", "text")


def _kv(tokens):
    d = {}
    for tok in tokens:
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    return d


def parse_line(line):
    """Parse one received line. Returns a namedtuple (Telemetry, Pixel, Event, Status,
    Reply, Fault, Info) or None for an empty or malformed line."""
    line = line.strip()
    if not line:
        return None
    c = line[0]
    try:
        if c == "T":
            p = line.split()
            if len(p) != 9:
                return None
            return Telemetry(int(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5]),
                             float(p[6]), p[7], int(p[8]))
        if c == "P":
            p = line.split()
            if len(p) not in (5, 6):                        # protocol 1 had no direction field (forward only)
                return None
            return Pixel(int(p[1]), int(p[2]), float(p[3]), float(p[4]), int(p[5]) if len(p) == 6 else 0)
        if c == "E":
            p = line.split()
            if len(p) < 3:
                return None
            return Event(int(p[1]), p[2], _kv(p[3:]))
        if c == "S":
            p = line.split()
            if len(p) < 2:
                return None
            return Status(int(p[1]), _kv(p[2:]))
    except ValueError:
        return None
    if line.startswith("# ok"):
        return Reply(True, line[4:].strip())
    if c == "!":
        return Reply(False, line[1:].strip())
    if line.startswith("# FAULT"):
        return Fault(line[7:].strip())
    if c == "#":
        return Info(line[1:].strip())
    return Info(line)


def fmt_T(t_us, i_pA, err_pA, x, y, z, state, flags):
    return f"T {t_us} {i_pA:.2f} {err_pA:.2f} {x:.5f} {y:.5f} {z:.5f} {state} {flags}"


def fmt_P(line, px, z, i_pA, direction=0):
    return f"P {line} {px} {z:.5f} {i_pA:.2f} {direction}"


def fmt_E(t_us, name, **kv):
    extra = "".join(f" {k}={v}" for k, v in kv.items())
    return f"E {t_us} {name}{extra}"

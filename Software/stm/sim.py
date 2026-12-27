"""
Simulated Teensy: speaks the protocol of protocol.py so the PC software can be
developed and tested without hardware.

Two layers:
  SimCore    pure state machine in virtual time (no threads, no sleeping), used by the tests.
  SimTeensy  file-like wrapper (in_waiting, read, write, close) that advances a SimCore in real
             time, optionally faster (speedup). Selected with --port SIM.

Physics (simple; the constants differ a little from the PC's working values, so the calibration and
sign tests have something to find):
  gap_nm = G_coarse + kz * Z_piezo - surface_height(x, y)      Z positive = tip away (param z_invert 1, the default)
  |I| = I_REF * (bias / 0.2 V) * exp(-DECAY_PER_NM * (gap - GAP_REF))     gap <= 0: contact, saturated
  The TIA output sign is HW_SIGN, the ADC saturates at 125 nA.
  Defaults: kz 28 nm/V and 2 kappa 16.5 /nm, about 200 decades/V (PtIr on HOPG).
Piezo: first-order lag of 316 Hz. The ADC result arrives one sample late (conversion time). The X, Y, Z drive is
quantised to the 16-bit DAC step (305 uV), or with dac_sd_div > 1 to 1/div of a step (sigma-delta dither). Coarse step: 200 nm +- 4 nm, with a 1.56 um dead zone on reversal.
"""

import collections
import math
import threading
import time

import numpy as np

from . import protocol as P

# ---- hidden "real instrument" constants
K_Z_NM_PER_V = 28.0
K_LAT_NM_PER_V = 23.0
DECAY_PER_NM = 16.5              # 2*kappa: about one decade per 0.14 nm (s = 2 kappa kz = 462 per V)
GAP_REF = 0.6                    # nm, gap at which |I| = I_REF at 0.2 V
I_REF = 100.0                    # pA
HW_SIGN = +1.0                   # TIA output sign for positive bias (measured: positive current for positive bias)
HW_OFFSET_PA = 3.0
STEP_NM = 200.0
STEP_SD_NM = 4.0
DEAD_ZONE_NM = 1560.0
PIEZO_TAU = 1.0 / (2 * math.pi * 316.0)
BIAS_TAU = 1.0 / (2 * math.pi * 0.88)
BIAS_SETTLE_S = 3.0
PEAK_SAMPLES = 85                # samples after a detection over which the overshoot peak is tracked (det_peak)
DEC_OVER_FRAC = 0.5             # decay return leg may go this fraction of the way out past z0 (piezo hysteresis)
IV_V0 = 0.7                     # tunnel-like I(V): I ~ V (1 + (V/V0)^2), normalised at 0.2 V
IV_SETTLE_S = 1.0               # I-V sweep: wait for the bias low pass, as the firmware
IV_TAIL_S = 0.5
IV_BIAS_TAU_S = 0.181           # firmware model of the 0.88 Hz bias low pass (iv_ref check)
IV_ZFF_MAX = 0.1                # V/s: largest accepted I-V drift feed-forward
GRACE_S = 0.05                  # after the approach closes the loop, the overshoot may exceed the trip level


def surface_height_nm(x_nm, y_nm):
    """Synthetic surface: a 0.3 nm step, a bump, an atomic-like lattice and a small tilt."""
    h = 0.3 / (1.0 + math.exp(-(x_nm - 3.0) / 0.2))
    h += 0.25 * math.exp(-((x_nm + 5.0) ** 2 + (y_nm - 4.0) ** 2) / (2 * 2.0 ** 2))
    h += 0.04 * math.sin(2 * math.pi * (x_nm + y_nm) / 0.9)
    h += 0.02 * x_nm
    return h


class SimCore:
    def __init__(self, gap_nm=600.0, seed=1, surface=True, drift_nm_per_s=0.0, kz_nm_per_V=None):
        self.kz = K_Z_NM_PER_V if kz_nm_per_V is None else float(kz_nm_per_V)
        self.rng = np.random.default_rng(seed)
        self.drift = drift_nm_per_s      # thermal drift of the gap: positive = the tip drifts away from the surface
        self.p = P.param_defaults()
        self.surface = surface
        self.rel_noise = 0.0             # extra noise of the junction: ln(I) per sample (about 0.05 .. 0.15 on HOPG)
        self.t = 0.0
        self.out = collections.deque()
        self.powered = False
        self.state = "OFF"
        self.fault = False
        # channels
        self.xcmd = self.ycmd = self.zcmd = 0.0
        self.xt = self.yt = self.zt = 0.0          # DC targets
        self.zp = 0.0                              # piezo Z after the lag
        self.hyst_V = 0.0                          # piezo play (hysteresis half-width in V of commanded Z), 0 = none
        self.zplay = 0.0
        self.xp = self.yp = 0.0
        self.zff = 0.0                             # tilt feed-forward of a running scan (V)
        self.bias_cmd = 0.0
        self.bias_eff = 0.0
        self.bias_t = -1e9
        self.zrate = None
        # coarse stage
        self.G = gap_nm
        self.dir = 0
        self.dead = 0.0
        self.units = 0                             # units since home
        self.n_moves = 0
        self.move = None                           # {'units','t_end','dir'}
        self.pending_steps = 0
        self.pending_dir = 1                       # sign of the manual step job
        # measurement
        self.off_est = 0.0
        self.zeroi_done = False
        self.i_rep = 0.0
        self.i_lp = 0.0                 # |I| low pass over about 10 samples (as iAbsLP in the firmware)
        self.sat = False
        self.crashed = False
        self.adc_pipe = None            # the ADC result of the previous sample (conversion delay)
        self.ipk = 0.0                  # peak |I| since the last status line
        self.ipk_sat = False
        self.pk = None                  # overshoot tracking after a detection (det_peak)
        # feedback
        self.fb = False
        self.zint = 0.0
        self.fb_was_log = False
        self.fb_last_kp = -1.0
        self.pin_t = 0.0
        self.grace_until = 0.0          # trip / over-range ignored until then (loop just closed by approach)
        # sequences
        self.ap = None
        self.dec = None
        self.iv = None                  # I-V sweep state
        self.iv_v0 = IV_V0              # None = ohmic junction (linear I(V))
        self.stream = None              # raw stream state
        self.scan = None
        self.unl = None
        self.cal = None                 # stepcal state
        self.spt = None                 # approach speed test state
        # telemetry
        self.tel_acc = []
        self.tel_t = 0.0
        self.stream_all = False

    # ------------------------------------------------------------ output helpers
    def now_us(self):
        return int(self.t * 1e6) + 1_000_000

    def line(self, s):
        self.out.append(s + "\n")

    def info(self, s):
        self.line("# " + s)

    def ev(self, name, **kv):
        self.line(P.fmt_E(self.now_us(), name, **kv))

    def ok(self, verb):
        self.line(f"# ok {verb}")

    def err(self, why):
        self.line(f"! {why}")

    def set_state(self, s):
        self.state = s

    # ------------------------------------------------------------ geometry
    def zmax(self, x=None, y=None):
        return P.zmax(self.xcmd if x is None else x, self.ycmd if y is None else y)

    def bias_settled(self):
        return (self.t - self.bias_t) >= BIAS_SETTLE_S

    # ------------------------------------------------------------ commands
    def feed(self, text):
        p = text.split()
        if not p:
            return
        verb = p[0].lower()
        args = p[1:]
        if verb == "abort":
            verb = "retract"
        free = ("p", "?", "h", "param", "retract", "clear")
        if not self.powered and verb not in free:
            self.err("power is off (send 'p 1')")
            return
        fn = getattr(self, "c_" + {"?": "status"}.get(verb, verb), None)
        if fn is None:
            self.err("unknown command (h for help)")
            return
        fn(args)

    def c_h(self, a):
        self.info("commands: p 0|1, ?, zeroi, bias <V>, param [name value], step <n>, approach, stepcal [n], fb 0|1,")
        self.info("  decay [span] [speed], iv, stream <s>, scan | scan stop, unload [n], home, speedtest <v> [dz],")
        self.info("  retract, dc <ch> <V>, zero, clear")
        self.ok("h")

    def c_status(self, a):
        d = {"state": self.state, "pwr": int(self.powered), "fb": int(self.fb), "bias": f"{self.bias_cmd:.5f}",
             "home": self.units, "moves": self.n_moves, "drops": 0, "fault": int(self.fault),
             "zeroi": int(self.zeroi_done), "X": f"{self.xcmd:.5f}", "Y": f"{self.ycmd:.5f}",
             "Z": f"{self.zcmd:.5f}", "bsettled": int(self.bias_settled()), "rate": f"{self.adc_rate():.1f}",
             "proto": P.FW_PROTO, "ipk": f"{self.ipk:.2f}", "ipksat": int(self.ipk_sat), "isr_us": "4.0"}
        self.ipk, self.ipk_sat = 0.0, False
        for k, v in self.p.items():
            d[k] = f"{v:g}"
        self.line(f"S {self.now_us()} " + " ".join(f"{k}={v}" for k, v in d.items()))
        self.ok("?")

    def c_p(self, a):
        if not a or a[0] not in ("0", "1"):
            self.err("p 0|1")
            return
        if a[0] == "1":
            if not self.powered:
                self.powered = True
                self.set_state("IDLE")
                self.ev("power_on")
        else:
            if self.powered:
                self.cancel_all("power")
                self.fb = False
                self.xt = self.yt = self.zt = 0.0
                self.zcmd = self.xcmd = self.ycmd = 0.0
                self.bias_cmd = 0.0
                self.powered = False
                self.set_state("OFF")
                self.ev("power_off")
        self.ok("p")

    def c_param(self, a):
        if not a:
            self.info("param " + " ".join(f"{k}={v:g}" for k, v in self.p.items()))
            self.ok("param")
            return
        if len(a) == 1:                                        # read one
            if a[0] not in self.p:
                self.err("unknown parameter")
                return
            self.info(f"param {a[0]}={self.p[a[0]]:g}")
            self.ok("param")
            return
        if len(a) != 2:
            self.err("param <name> <value>   (param <name> reads one, param lists all)")
            return
        try:
            v = float(a[1])
        except ValueError:
            self.err("param: value must be a number")
            return
        good, msg = P.check_param(a[0], v)
        if not good:
            self.err(msg)
            return
        if a[0] in ("step_mode", "current_mA", "dir_invert") and (
                self.move is not None or self.pending_steps or self.ap or self.cal or self.dec or self.unl or self.spt):
            self.err("stepper busy")
            return
        if a[0] == "z_invert" and (self.state not in ("IDLE", "OFF") or self.fb or self.move is not None
                                   or abs(self.zcmd) > 0.5 or abs(self.zt) > 0.5):
            self.err("z_invert: needs IDLE (or OFF) with the loop open, nothing running and Z within 0.5 V of 0 (dc Z 0 first)")
            return
        if a[0] in ("scan_angle_deg", "scan_swap_xy") and self.scan is not None:
            self.err("scan geometry: stop the scan first")
            return
        if a[0] == "adc_osr" and (self.fb or self.ap or self.scan is not None or self.dec or self.iv or self.stream
                                  or self.spt or self.cal):
            self.err("adc_osr: only with the loop open and nothing running (fb 0 first)")
            return
        self.p[a[0]] = v
        self.line(P.fmt_E(self.now_us(), "param") + f" name={a[0]} value={v:g}")   # key is called name on the wire
        self.ok("param")

    def c_zeroi(self, a):
        if self.state != "IDLE":
            self.err("zeroi needs state IDLE (loop open, tip retracted)")
            return
        self.off_est = HW_OFFSET_PA + self.rng.normal(0, 0.1)
        self.zeroi_done = True
        self.info(f"zeroi offset={self.off_est:.2f} pA")
        self.ok("zeroi")

    def c_bias(self, a):
        try:
            v = float(a[0])
        except (IndexError, ValueError):
            self.err("bias <V>")
            return
        bad = P.check_move(bias=v)
        if bad:
            self.err("refused: " + "; ".join(bad))
            return
        self.bias_cmd = v
        self.bias_t = self.t
        self.ok("bias")

    def c_dc(self, a):
        if self.fb or self.state not in ("IDLE",):
            self.err("dc needs state IDLE (loop open)")
            return
        try:
            ch, v = a[0].upper(), float(a[1])
        except (IndexError, ValueError):
            self.err("dc <X|Y|Z|B> <volts>")
            return
        x, y, z = self.xt, self.yt, self.zt
        if ch == "B":
            self.c_bias([a[1]])
            return
        if ch == "X":
            x = v
        elif ch == "Y":
            y = v
        elif ch == "Z":
            z = v
        else:
            self.err("dc <X|Y|Z|B> <volts>")
            return
        bad = P.check_move(x, y, z)
        if bad:
            self.err("refused: " + "; ".join(bad))
            return
        self.xt, self.yt, self.zt = x, y, z
        self.zrate = None
        self.ok("dc")

    def c_zero(self, a):
        if self.move is not None:
            self.err("stepper busy: wait for the move, or use retract")
            return
        self.cancel_all("zero")
        self.fb = False
        self.xt = self.yt = self.zt = 0.0
        self.bias_cmd = 0.0
        self.bias_t = self.t
        if self.state in ("TUNNELING", "APPROACH", "SCANNING"):
            self.set_state("IDLE")
        self.ok("zero")

    def c_clear(self, a):
        if self.fault:
            self.fault = False
            if self.powered:
                self.set_state("IDLE")
        self.ok("clear")

    def c_home(self, a):
        self.units = 0
        self.n_moves = 0
        self.ev("home")
        self.ok("home")

    def c_retract(self, a):
        self.cancel_all("retract")
        self.fb = False
        if self.powered and self.state not in ("FAULT",):
            self.set_state("IDLE")
        self.zt = self.zmax()
        self.zrate = self.p["retract_slew_Vps"]
        self.ok("retract")

    def cancel_all(self, reason):
        if self.cal is not None:
            self.cal_end("abort")
        if self.spt is not None:
            self.spt_end("abort")
        if self.ap is not None:
            self.ev("approach_end", reason=reason)
            self.ap = None
        if self.scan is not None:
            self.finish_scan("stopped")
        if self.dec is not None:
            self.ev("decay_end", z=f"{self.zcmd:.5f}", reason="abort", returned=0)
            self.dec = None
            self.stream_all = False
        if self.iv is not None:
            self.bias_cmd = self.iv["b0"]
            self.bias_t = self.t
            self.iv_end("abort", False)
        if self.stream is not None:
            self.stream_end("abort")
        if self.unl is not None:
            self.unl = None
        self.move = None
        self.pending_steps = 0

    # ---- stepper
    def c_step(self, a):
        if self.state not in ("IDLE",) or self.fb:
            self.err("step needs state IDLE (loop open)")
            return
        try:
            n = int(a[0])
        except (IndexError, ValueError):
            self.err("step <n>")
            return
        if n == 0 or abs(n) > 100000:
            self.err("step <n>: n = -100000..100000, not 0 (negative = backwards, away from the sample)")
            return
        self.pending_dir = 1 if n > 0 else -1
        self.pending_steps = abs(n)
        # step_hold_z0 only for a forward move that is not a reversal (reversing moves the tip toward the sample first)
        hold0 = self.p["step_hold_z0"] > 0.5 and n > 0 and self.dir >= 0
        self.zt = 0.0 if hold0 else self.zmax()
        self.zrate = self.p["retract_slew_Vps"]
        self.ok("step")

    def move_time(self, units):
        per_unit = 2.0 * self.p["move_ms"] * 1e-3 * (self.p["step_mode"] / 512.0) \
            + (self.p["prewait_ms"] + self.p["hold_ms"] + self.p["settle_ms"]) * 1e-3
        return units * per_unit

    def start_move(self, units, direction):
        self.move = {"units": units, "dir": direction, "t_end": self.t + self.move_time(units)}

    def finish_move(self):
        m = self.move
        self.move = None
        nm = m["units"] * (self.p["step_mode"] / 512.0) * STEP_NM + self.rng.normal(0, STEP_SD_NM)
        if m["dir"] != self.dir and self.dir != 0:
            self.dead = DEAD_ZONE_NM
        self.dir = m["dir"]
        if m["dir"] > 0:
            take = min(self.dead, nm)
            self.dead -= take
            self.G -= (nm - take)
        else:
            take = min(self.dead, nm)
            self.dead -= take
            self.G += (nm - take)
        if m["dir"] > 0:
            self.units += m["units"]
            self.n_moves += 1
            self.ev("step", n=self.n_moves, total=self.units)
        else:
            self.units -= m["units"]            # every finished reverse move shortens the home counter
            self.ev("stepback", total=self.units)

    def c_unload(self, a):
        if self.state in ("APPROACH", "SCANNING", "UNLOAD", "CALIB"):
            self.err("unload not possible while " + self.state)
            return
        try:
            n = int(a[0]) if a else self.units
        except ValueError:
            self.err("unload [n]")
            return
        self.cancel_all("unload")                  # ends a running decay or manual step job
        self.fb = False
        self.zt = self.zmax()
        self.zrate = self.p["retract_slew_Vps"]
        self.unl = {"left": n + int(self.p["backlash_units"]), "phase": "retract", "n": n}
        self.set_state("UNLOAD")
        self.ev("unload_start", n=n)
        self.ok("unload")

    # ---- feedback
    def c_fb(self, a):
        if not a or a[0] not in ("0", "1"):
            self.err("fb 0|1")
            return
        if a[0] == "0":
            if self.fb:
                if self.scan is not None:                       # first: fold the feed-forward into the loop
                    self.finish_scan("stopped")
                self.fb = False
                self.zt = self.zcmd - self.zff
                self.zrate = None
                if self.state in ("TUNNELING", "SCANNING", "APPROACH"):
                    self.cancel_all("fb_off")
                    self.set_state("IDLE")
            self.ok("fb")
            return
        if self.fb:
            self.ok("fb")
            return
        if not self.bias_settled():
            self.err("bias settling")
            return
        if self.state not in ("IDLE",):
            self.err("fb 1 needs state IDLE")
            return
        sp = self.p["setpoint_pA"]
        lo, hi = self.p["detect_frac"] * sp, self.trip_level()
        if not (lo <= self.i_lp <= hi):
            self.err(f"fb 1 refused: |I| = {self.i_lp / 1000:.3f} nA is outside {lo / 1000:.3f} .. {hi / 1000:.3f} nA "
                     f"(detection threshold to trip level)")
            return
        self.start_fb()
        self.set_state("TUNNELING")
        self.ok("fb")

    def trip_level(self):
        f = self.p["trip_factor"]
        return (f if f > 0 else 20.0) * self.p["setpoint_pA"]

    def start_fb(self):
        self.fb = True
        self.zint = self.zcmd - self.zff
        self.fb_last_kp = -1.0
        self.pin_t = 0.0

    def detection_closes_loop(self):
        """Approach and speed test: back off by detect_backoff_V, then close the loop (motion.h handleDetection)."""
        self.zcmd = min(self.zcmd + self.p["detect_backoff_V"], self.zmax())
        self.start_fb()
        self.grace_until = self.t + GRACE_S

    def settle_reset(self):
        """motion.h settleResetISR: the low passes start far off, so they must come down to count."""
        self.st = {"lp": 3.0, "slow": 3.0, "ok_t": 0.0, "n": 0, "in": 0, "run": 0, "run_max": 0, "sum": 0.0, "sum2": 0.0}

    def settle_update(self, dt, i_abs):
        """motion.h: low pass of ln(|I|/sp) (settle_tau_ms) inside ln(1 + fb_tol) for settle_req_ms; statistics."""
        if not hasattr(self, "st"):
            self.settle_reset()
        st, sp, tol = self.st, self.p["setpoint_pA"], self.p["fb_tol"]
        le = min(math.log(max(i_abs / sp, 0.05)), 3.0)
        tau = self.p["settle_tau_ms"] * 1e-3
        st["lp"] += (le - st["lp"]) * dt / (tau + dt)
        st["slow"] += (le - st["slow"]) * dt / (0.5 + dt)
        st["ok_t"] = st["ok_t"] + dt if abs(st["lp"]) <= math.log(1.0 + tol) else 0.0
        st["n"] += 1
        st["sum"] += le
        st["sum2"] += le * le
        if abs(i_abs - sp) <= tol * sp:
            st["in"] += 1
            st["run"] += 1
            st["run_max"] = max(st["run_max"], st["run"])
        else:
            st["run"] = 0

    def report_settle(self, what):
        st = self.st
        n = max(st["n"], 1)
        mean = st["sum"] / n
        rms = math.sqrt(max(st["sum2"] / n - mean * mean, 0.0))
        self.ev("settle", what=what, n=st["n"], in_frac=f"{st['in'] / n:.3f}", run_ms=f"{st['run_max'] / self.adc_rate() * 1e3:.1f}",
                mean_ln=f"{mean:.3f}", rms_ln=f"{rms:.3f}", lp_ln=f"{st['lp']:.3f}", slow_ln=f"{st['slow']:.3f}")

    def start_peak(self, what):
        left = max(1, int(round(PEAK_SAMPLES * self.adc_rate() / P.ADC_RATE_HZ)))      # 50 ms at any rate
        self.pk = {"left": left, "i": abs(self.i_rep), "z": self.zcmd, "sat": self.sat, "what": what}

    def detected_now(self, deb, i_abs):
        """Detection debounce: detect_n samples in a row at or above the threshold, or saturation."""
        return self.sat or deb >= int(self.p["detect_n"])

    # ---- approach
    def ap_centered(self):
        return self.p["approach_center"] > 0.5

    def ap_top(self):
        return self.p["approach_mid_V"] + 0.5 * self.p["approach_span_V"]

    def ap_bottom(self):
        return self.p["approach_mid_V"] - 0.5 * self.p["approach_span_V"]

    def c_approach(self, a):
        why = self.start_approach()
        if why:
            self.err(why)
        else:
            self.ok("approach")

    def start_approach(self):
        """Returns None when the approach started, else the refusal text."""
        if self.state != "IDLE":
            return "approach needs state IDLE"
        if not self.zeroi_done:
            return "run zeroi first"
        if self.bias_cmd == 0.0:
            return "set a bias first"
        if not self.bias_settled():
            return "bias settling"
        if self.move is not None or self.pending_steps or self.unl is not None:
            return "stepper busy"
        if self.ap_centered():
            zl = self.zmax(0.0, 0.0)
            if self.ap_top() > zl + 1e-4 or self.ap_bottom() < -zl - 1e-4:
                return (f"centred approach window {self.ap_bottom():.2f} .. {self.ap_top():.2f} V leaves the Z range "
                        f"+-{zl:.1f} V (approach_mid_V, approach_span_V)")
        self.xt = self.yt = 0.0
        self.zt = self.zcmd                          # hold Z: the check ramp starts from where it is
        self.zrate = self.p["slew_Vps"]
        self.ap = {"phase": "check", "steps": 0, "peak": 0.0, "peak_z": 0.0, "deb": 0, "t0": 0.0,
                   "skip": False, "span": 1e9, "limit": -1e9}
        self.set_state("APPROACH")
        self.ev("approach_start", units=int(self.p["units_per_move"]), span=f"{self.p['approach_span_V']:.3f}",
                speed=f"{self.p['approach_speed_Vps']:.3f}", center=int(self.ap_centered()),
                mid=f"{self.p['approach_mid_V']:.3f}")
        return None

    def ap_end(self, reason, fail=False):
        if fail:
            self.ev("approach_fail", reason=reason, steps=self.ap["steps"] if self.ap else 0)
        else:
            self.ev("approach_end", reason=reason, steps=self.ap["steps"] if self.ap else 0)
        self.ap = None

    def ap_retract(self):
        # the full range also in the centred window when the next (forward) move is a reversal
        self.zt = self.ap_top() if self.ap_centered() and self.dir >= 0 else self.zmax()
        self.zrate = self.p["retract_slew_Vps"]

    def ap_tick(self, dt, i_abs):
        ap = self.ap
        ph = ap["phase"]
        if ph == "check":
            if abs(self.zcmd - self.zt) < 1e-3 and abs(self.xcmd) < 1e-3 and abs(self.ycmd) < 1e-3:
                contact = self.i_lp >= self.p["detect_frac"] * self.p["setpoint_pA"]
                self.ev("approach_check", z0=f"{self.zcmd:.5f}", result="contact" if contact else "ramp")
                if contact:                          # already in reach or touching: retract, ramp again, no step
                    ap["skip"] = True
                    ap["phase"] = "retract"
                    self.ap_retract()
                else:                                # extend from the current Z all the way (or the window bottom)
                    ap["phase"] = "ramp"
                    ap["zstart"] = self.zcmd
                    ap["peak"], ap["peak_z"], ap["deb"] = 0.0, self.zcmd, 0
                    ap["span"] = 1e9
                    ap["limit"] = min(self.ap_bottom(), self.zcmd) if self.ap_centered() else -1e9
        elif ph == "retract":
            if abs(self.zcmd - self.zt) < 1e-3 and abs(self.xcmd) < 1e-3 and abs(self.ycmd) < 1e-3:
                if ap["steps"] >= self.p["max_steps"]:
                    self.zt = self.zcmd
                    self.set_state("IDLE")
                    self.ap_end("max_steps", fail=True)
                    return
                if ap.get("skip"):
                    ap["skip"] = False
                    ap["phase"] = "wait"
                    ap["t0"] = self.t
                    return
                ap["phase"] = "step"
                self.start_move(int(self.p["units_per_move"]), +1)
        elif ph == "step":
            if self.move is None:
                ap["steps"] += 1
                ap["phase"] = "wait"
                ap["t0"] = self.t
        elif ph == "wait":
            if self.t - ap["t0"] >= self.p["approach_wait_ms"] * 1e-3:
                ap["phase"] = "ramp"
                ap["zstart"] = self.zcmd
                ap["peak"] = 0.0
                ap["peak_z"] = self.zcmd
                ap["deb"] = 0
                if self.ap_centered():                  # always down to the bottom of the window
                    ap["span"] = 1e9
                    ap["limit"] = self.ap_bottom()
                else:
                    ap["span"] = self.p["approach_span_V"]
                    ap["limit"] = -1e9
        elif ph == "ramp":
            self.zcmd -= self.p["approach_speed_Vps"] * dt
            self.zcmd = max(self.zcmd, -self.zmax(), ap["limit"])
            if i_abs > ap["peak"]:
                ap["peak"], ap["peak_z"] = i_abs, self.zcmd
            thr = self.p["detect_frac"] * self.p["setpoint_pA"]
            ap["deb"] = ap["deb"] + 1 if i_abs >= thr else 0
            if self.detected_now(ap["deb"], i_abs):
                self.ev("detected", z=f"{self.zcmd:.5f}", i=f"{self.i_rep:.2f}", sat=int(self.sat))
                self.start_peak("approach")
                if self.sat:
                    self.zt = self.zmax()
                    self.zrate = self.p["retract_slew_Vps"]
                    self.set_state("IDLE")
                    self.ap_end("overrange", fail=True)
                    return
                self.detection_closes_loop()
                ap["phase"] = "settle"
                ap["t0"] = self.t
                self.settle_reset()
                return
            if ((ap["zstart"] - self.zcmd) >= ap.get("span", self.p["approach_span_V"]) - 1e-9 or self.zcmd <= -self.zmax() + 1e-9
                    or self.zcmd <= ap["limit"] + 1e-9):
                self.ev("ramp_peak", i=f"{ap['peak']:.2f}", z=f"{ap['peak_z']:.5f}")
                self.ap_retract()
                ap["phase"] = "retract"
        elif ph == "settle":
            self.settle_update(dt, i_abs)
            tol_ln = math.log(1.0 + self.p["fb_tol"])
            if self.st["ok_t"] * 1e3 >= self.p["settle_req_ms"] and self.pk is None:
                self.report_settle("approach")
                self.set_state("TUNNELING")
                self.ev("tunneling")
                self.ap_end("tunneling")
            elif (self.t - ap["t0"]) * 1e3 > self.p["settle_timeout_ms"]:
                self.report_settle("approach")
                if self.fb and abs(self.st["slow"]) <= tol_ln and self.pk is None:
                    self.set_state("TUNNELING")
                    self.ev("settled_mean")
                    self.ev("tunneling")
                    self.ap_end("tunneling")
                else:
                    self.fb = False
                    self.zt = self.zmax()
                    self.zrate = self.p["retract_slew_Vps"]
                    self.set_state("IDLE")
                    self.ap_end("nosettle", fail=True)

    # ---- step versus piezo range
    def c_stepcal(self, a):
        if self.state not in ("IDLE", "TUNNELING"):
            self.err("stepcal needs state IDLE or TUNNELING")
            return
        if not self.zeroi_done:
            self.err("run zeroi first")
            return
        if self.bias_cmd == 0.0:
            self.err("set a bias first")
            return
        if not self.bias_settled():
            self.err("bias settling")
            return
        if (self.move is not None or self.pending_steps or self.unl is not None or self.scan is not None or self.dec is not None
                or self.iv is not None):
            self.err("busy")
            return
        try:
            n = int(float(a[0])) if a else 25
        except ValueError:
            self.err("stepcal [max_back]")
            return
        if not 1 <= n <= 60:
            self.err("stepcal [max_back 1..60]")
            return
        z_start = self.zcmd
        self.fb = False
        self.xt = self.yt = 0.0
        self.zt = self.zmax(0.0, 0.0)
        self.zrate = self.p["retract_slew_Vps"]
        self.cal = {"phase": "retract", "k": 0, "kf": 0, "max": n, "deb": 0, "t0": 0.0, "fwd": False, "zc0": None,
                    "back": False}
        self.set_state("CALIB")
        self.ev("stepcal_start", max=n, z_start=f"{z_start:.5f}", speed=f"{self.p['approach_speed_Vps']:.3f}",
                ustep=int(self.p["step_mode"]))
        self.ok("stepcal")

    def cal_end(self, reason):
        c = self.cal
        self.ev("stepcal_end", reason=reason, rev=c["k"] if c else 0, fwd=c["kf"] if c else 0)
        self.cal = None
        if self.state == "CALIB":
            self.set_state("IDLE")

    def cal_start_ramp(self):
        self.cal["phase"] = "ramp"
        self.cal["deb"] = 0

    def cal_tick(self, dt, i_abs):
        """Reverse units until the surface leaves the range (or max), then forward units until Zc is back near its
        start value, then a normal approach (sequences.h stepcalTick)."""
        c = self.cal
        ph = c["phase"]
        at_z = abs(self.zcmd - self.zt) < 1e-3
        k_now = c["kf"] if c["fwd"] else c["k"]
        dirc = "f" if c["fwd"] else "r"
        if ph == "retract":
            if at_z and abs(self.xcmd) < 1e-3 and abs(self.ycmd) < 1e-3:
                self.cal_start_ramp()
        elif ph == "ramp":
            self.zcmd = max(self.zcmd - self.p["approach_speed_Vps"] * dt, -self.zmax())
            c["deb"] = c["deb"] + 1 if i_abs >= self.p["detect_frac"] * self.p["setpoint_pA"] else 0
            found = none = False
            if self.detected_now(c["deb"], i_abs):
                self.start_peak("stepcal")
                if self.sat:
                    self.ev("stepcal", k=k_now, dir=dirc, zc=f"{self.zcmd:.5f}", i=f"{self.i_rep:.2f}", sat=1)
                    self.zt = self.zmax()
                    self.zrate = self.p["retract_slew_Vps"]
                    self.cal_end("overrange")
                    return
                found, zc = True, self.zcmd
                self.ev("stepcal", k=k_now, dir=dirc, zc=f"{self.zcmd:.5f}", i=f"{self.i_rep:.2f}", sat=0)
                self.zt = self.zmax()
                self.zrate = self.p["retract_slew_Vps"]
            elif self.zcmd <= -self.zmax() + 1e-9:
                none = True
                self.ev("stepcal", k=k_now, dir=dirc, zc="none")
                self.zt = self.zmax()
                self.zrate = self.p["retract_slew_Vps"]
            if not (found or none):
                return
            if found and c["zc0"] is None:
                c["zc0"] = zc
            if c["zc0"] is None:
                self.cal_end("lost")
                return
            if not c["fwd"] and (none or c["k"] >= c["max"]):
                c["fwd"] = True
            if not c["fwd"] and found:                           # the step in volts from the reverse contacts
                if c.get("prev") is not None and c["prev"] - zc > c.get("step_est", 0.0):
                    c["step_est"] = c["prev"] - zc
                c["prev"] = zc
            if c["fwd"] and found and c["kf"] > 0 and zc >= c["zc0"] - 1.0:
                c["back"] = True
            est = c.get("step_est", 0.0)                         # no forward unit that could reach the retracted tip
            if c["fwd"] and found and zc + (1.3 * est if est > 0.3 else 2.0 * self.zmax(0.0, 0.0)) + 0.5 > self.zmax(0.0, 0.0):
                c["back"] = True
            if c["fwd"] and c["kf"] >= c["k"] + 30:
                self.cal_end("fwd_limit")
                return
            c["phase"] = "after"
        elif ph == "after":
            if at_z:
                if c["back"]:
                    self.cal_end("done")
                    self.start_approach()
                    return
                self.start_move(1, 1 if c["fwd"] else -1)
                c["phase"] = "step"
        elif ph == "step":
            if self.move is None:
                if c["fwd"]:
                    c["kf"] += 1
                else:
                    c["k"] += 1
                c["phase"] = "wait"
                c["t0"] = self.t
        elif ph == "wait":
            if self.t - c["t0"] >= self.p["approach_wait_ms"] * 1e-3:
                self.cal_start_ramp()

    # ---- approach speed test (sequences.h speedtestTick)
    def c_speedtest(self, a):
        try:
            v = float(a[0])
            dz = float(a[1]) if len(a) > 1 else 0.3
        except (IndexError, ValueError):
            self.err("speedtest <speed_V/s> [dz_V]")
            return
        if (self.state != "TUNNELING" or not self.fb or self.scan is not None or self.dec is not None or self.iv is not None
                or self.stream is not None):
            self.err("speedtest needs TUNNELING with the loop closed (no scan, decay, I-V or stream)")
            return
        if not (0.01 <= v <= 20.0 and 0.02 <= dz <= 2.0):
            self.err("speedtest <speed_V/s 0.01..20> [dz_V 0.02..2]")
            return
        if self.zcmd + dz > self.zmax():
            self.err("speedtest: no room to retract by dz (Z too close to its limit)")
            return
        self.spt = {"phase": "up", "v": v, "dz": dz, "z0": self.zcmd, "deb": 0, "t0": 0.0, "ok_t": 0.0}
        self.fb = False
        self.zt = self.zcmd + dz
        self.zrate = self.p["retract_slew_Vps"]
        self.set_state("CALIB")
        self.ev("speedtest_start", v=f"{v:.4f}", dz=f"{dz:.4f}", z0=f"{self.zcmd:.5f}", i0=f"{self.i_lp:.2f}")
        self.ok("speedtest")

    def spt_end(self, reason):
        self.ev("speedtest_end", reason=reason, z=f"{self.zcmd:.5f}", i=f"{self.i_lp:.2f}")
        self.spt = None
        if self.state == "CALIB":
            self.set_state("TUNNELING" if self.fb else "IDLE")

    def spt_tick(self, dt, i_abs):
        s = self.spt
        ph = s["phase"]
        if ph == "up":
            if abs(self.zcmd - self.zt) < 1e-3:
                s["phase"] = "ramp"
        elif ph == "ramp":
            self.zcmd = max(self.zcmd - s["v"] * dt, s["z0"] - s["dz"])
            s["deb"] = s["deb"] + 1 if i_abs >= self.p["detect_frac"] * self.p["setpoint_pA"] else 0
            if self.detected_now(s["deb"], i_abs):
                self.ev("speedtest", v=f"{s['v']:.4f}", zd=f"{self.zcmd:.5f}", i=f"{self.i_rep:.2f}", sat=int(self.sat),
                        z0=f"{s['z0']:.5f}")
                self.start_peak("speedtest")
                if self.sat:
                    self.zt = self.zmax()
                    self.zrate = self.p["retract_slew_Vps"]
                    self.set_state("IDLE")
                    self.spt_end("overrange")
                    return
                self.detection_closes_loop()
                self.settle_reset()
                s["phase"] = "peak"
            elif self.zcmd <= s["z0"] - s["dz"] + 1e-9:
                self.zt = self.zmax()
                self.zrate = self.p["retract_slew_Vps"]
                self.set_state("IDLE")
                self.spt_end("lost")
        elif ph == "peak":
            if self.pk is None:
                s["phase"], s["t0"] = "settle", self.t
        elif ph == "settle":
            self.settle_update(dt, i_abs)
            if self.st["ok_t"] * 1e3 >= self.p["settle_req_ms"]:
                self.spt_end("done")
            elif (self.t - s["t0"]) * 1e3 > self.p["settle_timeout_ms"]:
                self.report_settle("speedtest")
                self.spt_end("nosettle")

    # ---- decay
    def c_decay(self, a):
        if self.state != "TUNNELING" or not self.fb or self.scan is not None:
            self.err("decay needs TUNNELING with the loop closed")
            return
        try:
            span = float(a[0]) if len(a) > 0 else self.p["decay_span_V"]
            speed = float(a[1]) if len(a) > 1 else self.p["decay_speed_Vps"]
        except ValueError:
            self.err("decay [span_V] [speed_V/s]")
            return
        if self.stream is not None:
            self.err("decay: a stream is running")
            return
        if span <= 0 or speed <= 0:
            self.err("decay: span and speed must be > 0")
            return
        i0 = abs(self.i_rep)
        self.fb = False
        self.dec = {"z0": self.zcmd, "span": span, "speed": speed, "phase": "out", "low": 0.0,
                    "reason": "span"}
        self.stream_all = True
        self.ev("decay_start", z0=f"{self.zcmd:.5f}", i0=f"{i0:.2f}")
        self.ok("decay")

    def dec_tick(self, dt, i_abs):
        d = self.dec
        zlim = self.zmax()
        if d["phase"] == "out":
            self.zcmd = min(self.zcmd + d["speed"] * dt, zlim)
            if i_abs < 2.0 * P.NOISE_PA:
                d["low"] += dt
            else:
                d["low"] = 0.0
            if self.zcmd - d["z0"] >= d["span"] - 1e-9 or self.zcmd >= zlim - 1e-9:
                d["phase"], d["reason"] = "back", "span"
            elif d["low"] >= 0.05:
                d["phase"], d["reason"] = "back", "floor"
        else:
            # past z0 by up to DEC_OVER_FRAC of the way out (piezo hysteresis), until detection closes the loop
            if "limit" not in d:
                d["limit"] = d["z0"] - DEC_OVER_FRAC * (self.zcmd - d["z0"])
                d["deb"] = 0
            self.zcmd = max(self.zcmd - d["speed"] * dt, d["limit"], -zlim)
            d["deb"] = d["deb"] + 1 if i_abs >= self.p["detect_frac"] * self.p["setpoint_pA"] else 0
            hit = self.detected_now(d["deb"], i_abs)
            if hit or self.zcmd <= max(d["limit"], -zlim) + 1e-9:
                back = hit and not self.sat
                self.stream_all = False
                if back:
                    self.start_fb()
                    self.grace_until = self.t + GRACE_S
                elif self.sat:
                    self.zt = self.zmax()
                    self.zrate = self.p["retract_slew_Vps"]
                    self.set_state("IDLE")
                else:
                    self.zt = d["z0"]
                    self.zrate = self.p["slew_Vps"]
                    self.set_state("IDLE")
                self.ev("decay_end", z=f"{self.zcmd:.5f}", reason=d["reason"], returned=int(back))
                self.dec = None

    # ---- I-V sweep (firmware sequences.h ivTick)
    def c_iv(self, a):
        if self.state != "TUNNELING" or not self.fb or self.scan is not None or self.dec is not None or self.iv is not None:
            self.err("iv needs TUNNELING with the loop closed (no scan or decay)")
            return
        if self.stream is not None:
            self.err("iv: a stream is running")
            return
        if not self.bias_settled():
            self.err("bias settling")
            return
        try:
            mn = float(a[0]) if len(a) > 0 else self.p["iv_min_V"]
            mx = float(a[1]) if len(a) > 1 else self.p["iv_max_V"]
            tm = float(a[2]) if len(a) > 2 else self.p["iv_time_s"]
            zff = float(a[3]) if len(a) > 3 else 0.0
        except ValueError:
            self.err("iv [min_V] [max_V] [time_s] [zff_V/s]: not a finite number")
            return
        if not mn < mx:
            self.err("iv [min_V] [max_V] [time_s]: min must be below max")
            return
        if not 0.2 <= tm <= 60.0:
            self.err("iv: time per leg must be 0.2..60 s")
            return
        if not abs(zff) <= IV_ZFF_MAX:
            self.err("iv: zff (Z drift feed-forward) must be within +-0.1 V/s")
            return
        bad = P.check_move(bias=mn) + P.check_move(bias=mx)
        if bad:
            self.err("refused: " + "; ".join(bad))
            return
        self.fb = False
        self.zt = self.zcmd
        self.zrate = None
        self.iv = {"b0": self.bias_cmd, "min": mn, "max": mx, "rate": (mx - mn) / tm, "phase": "go", "t0": self.t,
                   "left": int(self.p["iv_cycles"]), "z0": self.zcmd, "zff": zff, "tz": self.t, "bf": self.bias_cmd,
                   "i0": self.i_lp, "reason": "done"}
        self.ev("iv_start", z0=f"{self.zcmd:.5f}", bias0=f"{self.bias_cmd:.4f}", i0=f"{self.i_lp:.2f}",
                min=f"{mn:.4f}", max=f"{mx:.4f}", time=f"{tm:.3f}", cycles=int(self.p["iv_cycles"]),
                zff=f"{zff:.6f}", ref_factor=f"{self.p['iv_ref_factor']:.2f}")
        self.ok("iv")

    def iv_end(self, reason, returned):
        self.stream_all = False
        self.ev("iv_end", reason=reason, returned=int(returned), i_end=f"{self.i_lp:.2f}")
        self.iv = None

    def iv_tick(self, dt):
        v = self.iv
        ph = v["phase"]
        if ph in ("go", "settle", "up", "down", "tail"):         # loop open: guard against a crash at the frozen Z
            f = self.p["trip_factor"]
            lim = (f if f > 0 else 20.0) * self.p["setpoint_pA"] * max(1.0, abs(self.bias_cmd) / max(abs(v["b0"]), 1e-3))
            if self.sat or self.i_lp > lim:
                self.zt = self.zmax()
                self.zrate = self.p["retract_slew_Vps"]
                self.bias_cmd = v["b0"]
                self.bias_t = self.t
                self.set_state("IDLE")
                self.iv_end("sat" if self.sat else "trip", False)
                return
        if v["zff"]:                                            # Z follows the drift until the loop takes over
            self.zt = v["z0"] + v["zff"] * (self.t - v["tz"])
        prev = v["bf"]                                          # the bias the junction sees (0.88 Hz low pass)
        v["bf"] += (self.bias_cmd - v["bf"]) * (1.0 - math.exp(-dt / IV_BIAS_TAU_S))
        if ph in ("up", "down", "tail") and prev != v["bf"] and (prev - v["b0"]) * (v["bf"] - v["b0"]) <= 0:
            ratio = self.i_lp / max(v["i0"], 1.0)
            self.ev("iv_ref", b=f"{v['bf']:.4f}", i=f"{self.i_lp:.2f}", ratio=f"{ratio:.3f}")
            f = self.p["iv_ref_factor"]
            if f > 0 and (ratio > f or ratio < 1.0 / f):        # the gap moved: stop, back to the old bias
                self.ev("iv_leg", dir="end", b=f"{self.bias_cmd:.4f}", rate="0.0000")
                v["reason"] = "ref"
                self.stream_all = False
                self.bias_t = self.t
                v["phase"] = "back"
                return
        if ph == "go":
            self.bias_cmd = self.slew(self.bias_cmd, v["min"], self.p["slew_Vps"], dt)
            if self.bias_cmd == v["min"]:
                v["phase"], v["t0"] = "settle", self.t
        elif ph == "settle":
            if self.t - v["t0"] >= IV_SETTLE_S:
                self.stream_all = True
                self.ev("iv_leg", dir="up", b=f"{self.bias_cmd:.4f}", rate=f"{v['rate']:.4f}")
                v["phase"] = "up"
        elif ph == "up":
            self.bias_cmd = self.slew(self.bias_cmd, v["max"], v["rate"], dt)
            if self.bias_cmd == v["max"]:
                self.ev("iv_leg", dir="down", b=f"{self.bias_cmd:.4f}", rate=f"{-v['rate']:.4f}")
                v["phase"] = "down"
        elif ph == "down":
            self.bias_cmd = self.slew(self.bias_cmd, v["min"], v["rate"], dt)
            if self.bias_cmd == v["min"]:
                v["left"] -= 1
                if v["left"] > 0:
                    self.ev("iv_leg", dir="up", b=f"{self.bias_cmd:.4f}", rate=f"{v['rate']:.4f}")
                    v["phase"] = "up"
                else:
                    self.ev("iv_leg", dir="end", b=f"{self.bias_cmd:.4f}", rate="0.0000")
                    v["phase"], v["t0"] = "tail", self.t
        elif ph == "tail":
            if self.t - v["t0"] >= IV_TAIL_S:
                self.stream_all = False
                self.bias_t = self.t
                v["phase"] = "back"
        elif ph == "back":
            self.bias_cmd = self.slew(self.bias_cmd, v["b0"], self.p["slew_Vps"], dt)
            if self.bias_cmd == v["b0"]:
                v["phase"], v["t0"] = "backwait", self.t
        elif ph == "backwait":
            if self.t - v["t0"] >= IV_SETTLE_S:
                sp = self.p["setpoint_pA"]
                back = self.p["detect_frac"] * sp <= self.i_lp <= self.trip_level()
                if back:
                    self.start_fb()
                else:                                    # too close (gap drifted shut): retract, else hold
                    if self.i_lp > self.trip_level():
                        self.zt = self.zmax()
                        self.zrate = self.p["retract_slew_Vps"]
                    else:
                        self.zt = self.zcmd
                    self.set_state("IDLE")
                self.iv_end(v["reason"], back)

    # ---- raw stream for the noise spectrum
    def c_stream(self, a):
        try:
            sec = float(a[0]) if a else 5.0
        except ValueError:
            self.err("stream <seconds>: not a finite number")
            return
        if not 0.5 <= sec <= 30.0:
            self.err("stream <seconds>: 0.5..30")
            return
        if self.stream_all or self.dec is not None or self.iv is not None or self.stream is not None:
            self.err("stream: busy (decay, I-V sweep or another stream)")
            return
        self.ev("stream_start", s=f"{sec:.2f}", state=self.state, fb=int(self.fb))
        self.stream = {"t_end": self.t + sec}
        self.stream_all = True
        self.ok("stream")

    def stream_end(self, reason):
        self.stream_all = False
        self.ev("stream_end", reason=reason)
        self.stream = None

    def stream_tick(self):
        if self.t >= self.stream["t_end"]:
            self.stream_end("done")

    # ---- scan
    def c_scan(self, a):
        if a and a[0] == "stop":
            if self.scan is not None:
                self.finish_scan("stopped")
            self.ok("scan")
            return
        mode = int(self.p["scan_mode"])
        if self.dec is not None or self.iv is not None or self.spt is not None:
            self.err("scan: a decay, I-V sweep or speed test is running")
            return
        open_loop = False
        if mode == 2:
            open_loop = self.state == "TUNNELING" and self.fb    # Z held: the loop is opened after all checks
            if not open_loop and (self.state != "IDLE" or self.fb):
                self.err("scan_mode 2 (Z held) needs IDLE or TUNNELING")
                return
            if self.move is not None or self.pending_steps or self.unl is not None:
                self.err("stepper busy")
                return
        elif self.state != "TUNNELING" or not self.fb:
            self.err("scan needs TUNNELING with the loop closed (scan_mode 2 scans with Z held, also without tunneling)")
            return
        if not self.bias_settled():
            self.err("bias settling")
            return
        p = self.p
        size, x0, y0 = p["scan_size_V"], p["scan_x0_V"], p["scan_y0_V"]
        geo = {"x0": x0, "y0": y0, "ca": math.cos(math.radians(p["scan_angle_deg"])),
               "sa": math.sin(math.radians(p["scan_angle_deg"])), "swap": p["scan_swap_xy"] > 0.5}
        corners = [self.scan_map(geo, sx * size / 2, sy * size / 2) for sx in (-1, 1) for sy in (-1, 1)]
        zneed = abs(self.zcmd) + (0.0 if mode == 2 else 1.0) + \
            (abs(p["scan_tilt_x"]) + abs(p["scan_tilt_y"])) * (size * 0.7072 + max(abs(x0), abs(y0)))
        for cx, cy in corners:
            bad = P.check_move(cx, cy, 0.0)
            if bad:
                self.err("refused: scan area: " + "; ".join(bad))
                return
            if self.zmax(cx, cy) < zneed:
                self.err(f"refused: scan corner ({cx:+.2f}, {cy:+.2f}) V leaves Z range "
                         f"{self.zmax(cx, cy):.1f} V, loop needs {zneed:.1f} V")
                return
        nx, ny = int(p["scan_nx"]), int(p["scan_ny"])
        if open_loop:
            self.fb = False
            self.zt = self.zcmd - self.zff
            self.zrate = None
            self.set_state("IDLE")
        self.scan = {"phase": "goto", "line": 0, "nx": nx, "ny": ny, "size": size, "x0": x0, "y0": y0,
                     "u": -size / 2, "v": -size / 2, **geo, "tl": p["line_time_s"],
                     "t0": self.t, "px": 0, "accz": 0.0, "acci": 0.0, "acc_n": 0, "mode": mode,
                     "tx": p["scan_tilt_x"], "ty": p["scan_tilt_y"], "scale": p["scan_loop_scale"],
                     "raster": int(p["scan_raster"]), "ff": p["scan_flyback_factor"]}
        # the feed-forward plane is anchored at the scan centre; what it is now is taken out of the loop (no Z step)
        self.zff = self.scan["tx"] * (self.xcmd - x0) + self.scan["ty"] * (self.ycmd - y0)
        if self.fb:
            self.zint -= self.zff
        else:
            self.zt = self.zcmd - self.zff
            self.zrate = None
        self.xt, self.yt = self.scan_map(self.scan, -size / 2, -size / 2)
        # to the corner on a raised cosine with 8 V/s as its peak speed (motion.h ctlStartScan)
        self.scan.update({"go_x": self.xcmd, "go_y": self.ycmd,
                          "go_t": max(math.pi / 2 * math.hypot(self.xt - self.xcmd, self.yt - self.ycmd) / 8.0, 1e-4)})
        self.set_state("SCANNING")
        self.ev("scan_start", nx=nx, ny=ny, size=f"{size:g}", x0=f"{x0:g}", y0=f"{y0:g}",
                line_time=f"{p['line_time_s']:g}", bias=f"{self.bias_cmd:g}", sp=f"{p['setpoint_pA']:g}",
                mode=mode, scale=f"{p['scan_loop_scale']:g}", tx=f"{p['scan_tilt_x']:g}", ty=f"{p['scan_tilt_y']:g}",
                raster=self.scan["raster"], ff=f"{self.scan['ff']:g}", repeat=int(self.scan["raster"] == 1),
                bwd=int(self.scan["raster"] <= 1), z0=f"{self.zcmd:.5f}",
                angle=f"{p['scan_angle_deg']:g}", swap=int(geo["swap"]))
        self.ok("scan")

    def finish_scan(self, reason):
        sc = self.scan
        self.scan = None
        extra = {}
        if reason != "done":
            extra = {"line": sc["line"], "px": sc["px"],
                     "pass": {"ret": "bwd", "fly": "fly"}.get(sc["phase"], "fwd")}
        if reason in ("trip", "guard"):
            extra.update({"i": f"{self.trip_i:.0f}", "sat": int(self.sat)})
        extra["holds"] = sc.get("holds", 0)
        if self.fb:                                              # fold the feed-forward in: Z does not step
            self.zint += self.zff
        else:                                                    # held Z: keep only what moves the tip away
            self.zt += max(self.zff, 0.0)
        self.zff = 0.0
        self.xt, self.yt = sc["x0"], sc["y0"]
        if self.state == "SCANNING":
            self.set_state("TUNNELING" if self.fb else "IDLE")
        self.ev("scan_done", reason=reason, **extra)

    def scan_flush(self, s, frac, direction):
        px_now = min(int(frac * s["nx"]), s["nx"])
        while s["px"] < px_now and s["px"] < s["nx"]:
            n = max(s["acc_n"], 1)
            px = s["px"] if direction == 0 else s["nx"] - 1 - s["px"]
            self.line(P.fmt_P(s["line"], px, s["accz"] / n, s["acci"] / n, direction))
            s["px"] += 1
            s["accz"] = s["acci"] = 0.0
            s["acc_n"] = 0

    @staticmethod
    def scan_map(g, u, v):
        """Scan coordinates (u fast, v slow, about the centre) to X, Y (motion.h scanMap)."""
        a, b = (v, u) if g["swap"] else (u, v)
        return g["x0"] + a * g["ca"] - b * g["sa"], g["y0"] + a * g["sa"] + b * g["ca"]

    @staticmethod
    def rcos(f):
        """Raised cosine: fraction of the way at time fraction f (motion.h rcos)."""
        f = min(max(f, 0.0), 1.0)
        return 0.5 * (1.0 - math.cos(math.pi * f))

    def scan_line_v(self, s):
        return -s["size"] / 2 + s["size"] * s["line"] / max(s["ny"] - 1, 1)

    def scan_pass(self, s, phase):
        """Start a recorded pass ("fwd" or "ret")."""
        s["phase"], s["t0"], s["px"] = phase, self.t, 0
        s["accz"] = s["acci"] = 0.0
        s["acc_n"] = 0

    def scan_line_done(self, s):
        """A line is complete: on to the next one in the pattern of scan_raster (motion.h scanLineDoneISR)."""
        self.ev("line_done", n=s["line"] + 1, holds=s.get("holds", 0))
        s["line"] += 1
        if s["line"] >= s["ny"]:
            self.finish_scan("done")
            return
        if s["raster"] == 1:                                     # same line again
            self.scan_pass(s, "fwd")
        elif s["raster"] == 3:                                   # fast flyback with the move to the next line
            s["phase"], s["t0"], s["u_from"], s["v_from"] = "fly", self.t, s["u"], s["v"]
        else:                                                    # forward/backward, serpentine
            s["phase"], s["t0"], s["v_from"] = "ystep", self.t, s["v"]

    def scan_tick(self, dt, i_rep):
        """The raster of scan_raster: 0 forward + backward, 1 the same line, 2 serpentine, 3 fast flyback; the
        unrecorded moves on a raised cosine (motion.h scanTick)."""
        s = self.scan
        if s["phase"] == "goto":
            f = self.rcos((self.t - s["t0"]) / s["go_t"])
            self.xcmd = s["go_x"] + (self.xt - s["go_x"]) * f
            self.ycmd = s["go_y"] + (self.yt - s["go_y"]) * f
            if self.t - s["t0"] >= s["go_t"]:
                self.xcmd, self.ycmd = self.xt, self.yt
                s["phase"] = "settle"
                s["t0"] = self.t
        elif s["phase"] == "settle":
            if self.t - s["t0"] >= 1.0:
                self.scan_pass(s, "fwd")
        elif s["phase"] in ("fwd", "ret", "ystep", "fly") and s.get("hold"):
            s["t0"] += dt                                        # edge guard: the raster waits, no pixels
        elif s["phase"] in ("fwd", "ret"):
            frac = (self.t - s["t0"]) / s["tl"]
            f = min(frac, 1.0)
            fwd = s["phase"] == "fwd"
            s["u"] = -s["size"] / 2 + s["size"] * (f if fwd else 1.0 - f)
            self.xt, self.yt = self.xcmd, self.ycmd = self.scan_map(s, s["u"], s["v"])
            s["accz"] += self.zcmd
            s["acci"] += i_rep
            s["acc_n"] += 1
            self.scan_flush(s, frac, 0 if fwd else 1)
            if frac >= 1.0:
                if fwd and s["raster"] in (0, 1):
                    self.scan_pass(s, "ret")                     # the same line backwards
                else:
                    self.scan_line_done(s)
                    if self.scan is None:
                        return
        elif s["phase"] == "ystep":
            ty = max(s["tl"] / 20.0, 1e-4)
            f = self.rcos((self.t - s["t0"]) / ty)
            s["v"] = s["v_from"] + (self.scan_line_v(s) - s["v_from"]) * f
            self.xt, self.yt = self.xcmd, self.ycmd = self.scan_map(s, s["u"], s["v"])
            if self.t - s["t0"] >= ty:
                self.scan_pass(s, "ret" if s["raster"] == 2 and s["line"] % 2 else "fwd")
        elif s["phase"] == "fly":
            tf = max(s["tl"] / s["ff"], 1e-4)
            f = self.rcos((self.t - s["t0"]) / tf)
            s["u"] = s["u_from"] + (-s["size"] / 2 - s["u_from"]) * f
            s["v"] = s["v_from"] + (self.scan_line_v(s) - s["v_from"]) * f
            self.xt, self.yt = self.xcmd, self.ycmd = self.scan_map(s, s["u"], s["v"])
            if self.t - s["t0"] >= tf:
                self.scan_pass(s, "fwd")
        if self.scan is not None:
            self.zff = s["tx"] * (self.xcmd - s["x0"]) + s["ty"] * (self.ycmd - s["y0"])

    # ------------------------------------------------------------ physics tick
    def slew(self, cur, tgt, rate, dt):
        step = rate * dt
        if abs(tgt - cur) <= step:
            return tgt
        return cur + math.copysign(step, tgt - cur)

    def tick(self, dt):
        p = self.p
        self.t += dt
        if not self.powered:
            return
        self.G += self.drift * dt
        # bias low-pass
        self.bias_eff += (self.bias_cmd - self.bias_eff) * dt / (BIAS_TAU + dt)
        # lateral channels (the scan drives xcmd/ycmd itself)
        if self.scan is None:
            self.xcmd = self.slew(self.xcmd, self.xt, p["slew_Vps"], dt)
            self.ycmd = self.slew(self.ycmd, self.yt, p["slew_Vps"], dt)
        # step engine
        if self.move is not None and self.t >= self.move["t_end"]:
            self.finish_move()
        if self.pending_steps and self.move is None and self.ap is None and self.unl is None:
            if abs(self.zcmd - self.zt) < 1e-3:
                k = min(self.pending_steps, int(self.p["step_chunk"]))
                self.start_move(k, self.pending_dir)
                self.pending_steps -= k
        # Z command
        i_abs_prev = abs(self.i_rep)
        if self.fb:
            sp = p["setpoint_pA"]
            e = i_abs_prev - sp
            zl = self.zmax()
            log_loop = p["loop_log"] > 0.5
            if log_loop:                                 # same as motion.h: error in ln units, bounded
                eu = min(math.log(max(i_abs_prev / sp, 0.05)), 3.0)
                kpu, kiu = p["kp_log"], p["ki_log"]
            else:
                eu, kpu, kiu = e, p["kp"], p["ki"]
            sc = self.scan
            if sc is not None and sc["mode"] == 1 and sc["phase"] in ("fwd", "ret", "ystep", "fly"):
                kpu, kiu = kpu * sc["scale"], kiu * sc["scale"]       # slow loop / constant height
            if log_loop != self.fb_was_log or kpu != self.fb_last_kp:  # changed while running: no step in Z
                if self.fb_last_kp >= 0.0:
                    self.zint = self.zcmd - self.zff - kpu * eu
                self.fb_was_log = log_loop
                self.fb_last_kp = kpu
            self.zint = min(max(self.zint + kiu * eu * dt, -zl), zl)
            self.zcmd = min(max(self.zint + kpu * eu + self.zff, -zl), zl)
            if abs(self.zcmd) >= zl - 1e-9:
                self.pin_t += dt
                if self.pin_t * 1e3 >= p["z_pin_ms"]:
                    self.lost_tunneling()
            else:
                self.pin_t = 0.0
        elif ((self.ap is not None and self.ap["phase"] == "ramp") or self.dec is not None
              or (self.cal is not None and self.cal["phase"] == "ramp")
              or (self.spt is not None and self.spt["phase"] == "ramp")):
            pass                                   # the sequence drives zcmd itself
        else:
            rate = self.zrate if self.zrate is not None else p["slew_Vps"]
            zl = self.zmax()
            self.zcmd = self.slew(self.zcmd, min(max(self.zt + self.zff, -zl), zl), rate, dt)
        # what the DAC puts out: 16-bit steps, or with sigma-delta modulation 1/div of a step on average (the 20 kHz
        # toggling averages out within one ADC sample)
        q = P.DAC_LSB_V["Z"] / max(p["dac_sd_div"], 1.0)
        z_out, x_out, y_out = (round(v / q) * q for v in (self.zcmd, self.xcmd, self.ycmd))
        # piezo lag and gap
        a = dt / (PIEZO_TAU + dt)
        self.zplay = min(max(self.zplay, z_out - self.hyst_V), z_out + self.hyst_V)
        self.zp += (self.zplay - self.zp) * a
        gap = self.G + self.kz * self.zp * (1.0 if self.p["z_invert"] > 0.5 else -1.0)      # z_invert 1: raw positive = away
        if self.surface:
            gap -= surface_height_nm(x_out * K_LAT_NM_PER_V, y_out * K_LAT_NM_PER_V)
        # current
        if gap <= 0.0:
            i_true = P.ADC_FS_PA * 10.0
            self.crashed = True
        else:
            i_true = I_REF * abs(self.bias_eff / 0.2) * math.exp(-DECAY_PER_NM * (gap - GAP_REF))
            if self.iv_v0:
                i_true *= (1.0 + (self.bias_eff / self.iv_v0) ** 2) / (1.0 + (0.2 / self.iv_v0) ** 2)
            if self.rel_noise:
                i_true *= math.exp(self.rng.normal(0.0, self.rel_noise))
        raw = HW_SIGN * math.copysign(1.0, self.bias_eff if self.bias_eff else 1.0) * i_true
        raw += HW_OFFSET_PA + self.rng.normal(0.0, P.NOISE_PA)
        # the conversion takes one sample: what the firmware sees now is the previous sample's current
        raw, self.adc_pipe = (self.adc_pipe if self.adc_pipe is not None else raw), raw
        self.sat = abs(raw) >= P.ADC_FS_PA
        if self.sat:
            raw = math.copysign(P.ADC_FS_PA, raw)
        self.i_rep = p["isign"] * (raw - self.off_est)
        i_abs = abs(self.i_rep)
        self.i_lp += (i_abs - self.i_lp) * 0.1
        if i_abs > self.ipk:
            self.ipk = i_abs
        self.ipk_sat = self.ipk_sat or self.sat
        if self.pk is not None:                    # overshoot after a detection
            if i_abs > self.pk["i"]:
                self.pk["i"], self.pk["z"] = i_abs, self.zcmd
            self.pk["sat"] = self.pk["sat"] or self.sat
            self.pk["left"] -= 1
            if self.pk["left"] <= 0:
                pk, self.pk = self.pk, None
                self.ev("det_peak", what=pk["what"], i=f"{pk['i']:.2f}", z=f"{pk['z']:.5f}", sat=int(pk["sat"]))
        # protection with the loop closed, and in a Z-held scan
        trip = p["trip_factor"] * p["setpoint_pA"]
        if self.fb and (self.sat or (self.t >= self.grace_until and p["trip_factor"] > 0 and i_abs > trip)):
            self.tip_fault(i_abs)
        elif self.fb and self.scan is not None and self.scan["phase"] in ("fwd", "ret", "ystep", "fly") \
                and p["scan_guard_factor"] > 0:                  # edge guard (motion.h)
            sc, sp = self.scan, p["setpoint_pA"]
            if not sc.get("hold"):
                if i_abs > p["scan_guard_factor"] * sp:
                    sc.update({"hold": True, "hold_t": 0.0, "hold_ok": 0, "holds": sc.get("holds", 0) + 1})
            else:
                sc["hold_t"] += dt
                sc["hold_ok"] = sc["hold_ok"] + 1 if 0.5 * sp < i_abs < 2.0 * sp else 0
                if sc["hold_ok"] >= max(1, round(0.005 * self.adc_rate())):
                    sc["hold"] = False
                elif sc["hold_t"] * 1e3 > p["scan_guard_ms"]:
                    self.tip_fault(i_abs, guard=True)
        elif (self.scan is not None and self.scan["mode"] == 2
              and (self.sat or i_abs > (trip if p["trip_factor"] > 0 else 20.0 * p["setpoint_pA"]))):
            self.tip_fault(i_abs)
        # sequences
        if self.ap is not None:
            self.ap_tick(dt, i_abs)
        if self.cal is not None:
            self.cal_tick(dt, i_abs)
        if self.spt is not None:
            self.spt_tick(dt, i_abs)
        if self.dec is not None:
            self.dec_tick(dt, i_abs)
        if self.iv is not None:
            self.iv_tick(dt)
        if self.stream is not None:
            self.stream_tick()
        if self.scan is not None:
            self.scan_tick(dt, self.i_rep)
        if self.unl is not None:
            self.unl_tick()
        # telemetry
        x_dac, y_dac = self.xcmd, self.ycmd
        self.tel_acc.append((self.i_rep, i_abs - p["setpoint_pA"], x_dac, y_dac, self.zcmd, int(self.sat)))
        if self.stream_all:
            self.emit_T()
        elif self.t - self.tel_t >= 1.0 / p["tel_hz"]:
            self.emit_T()
            self.tel_t = self.t

    def emit_T(self):
        a = np.array(self.tel_acc)
        self.tel_acc = []
        if len(a) == 0:
            return
        m = a.mean(axis=0)
        self.line(P.fmt_T(self.now_us(), m[0], m[1], m[2], m[3], m[4], self.state, int(a[:, 5].max())))

    def tip_fault(self, i_abs, guard=False):
        self.fb = False
        self.trip_i = i_abs
        if self.scan is not None:
            self.finish_scan("guard" if guard else "trip")
        self.cancel_all("fault")
        self.zt = self.zmax()
        self.zrate = self.p["retract_slew_Vps"]
        self.fault = True
        self.set_state("FAULT")
        self.line(f"# FAULT tip protection: |I| = {i_abs:.0f} pA, saturated={int(self.sat)}; loop opened, retracting")
        self.ev("fault", reason="guard" if guard else "tip", i=f"{i_abs:.0f}", sat=int(self.sat))

    def lost_tunneling(self):
        self.fb = False
        if self.scan is not None:
            self.finish_scan("lost")
        self.cancel_all("lost")
        self.zt = self.zmax()
        self.zrate = self.p["retract_slew_Vps"]
        self.set_state("IDLE")
        self.ev("tunnel_lost")

    def unl_tick(self):
        u = self.unl
        if u["phase"] == "retract":
            if abs(self.zcmd - self.zt) < 1e-3:
                u["phase"] = "moving"
                self.start_unload_move()
        elif u["phase"] == "moving" and self.move is None:
            if u["left"] > 0:
                self.start_unload_move()
            else:
                self.units = 0
                self.n_moves = 0
                self.unl = None
                self.set_state("IDLE")
                self.ev("unload_done")

    def start_unload_move(self):
        u = self.unl
        k = min(u["left"], int(self.p["step_chunk"]))
        u["left"] -= k
        self.start_move(k, -1)

    # ------------------------------------------------------------ run
    def adc_rate(self):
        """The ADC rate of the chosen OSR (the simulated converter runs at it)."""
        return P.adc_rate(self.p.get("adc_osr", 128))

    def advance(self, dt_total):
        rate = self.adc_rate()
        n = int(round(dt_total * rate))
        dt = 1.0 / rate
        for _ in range(max(n, 0)):
            self.tick(dt)

    def drain(self):
        s = "".join(self.out)
        self.out.clear()
        return s


class SimTeensy:
    """File-like wrapper that runs a SimCore in real time (times `speedup`)."""

    def __init__(self, speedup=1.0, gap_nm=600.0, seed=1, surface=True, drift_nm_per_s=0.0, kz_nm_per_V=None, **_):
        self.core = SimCore(gap_nm=gap_nm, seed=seed, surface=surface, drift_nm_per_s=drift_nm_per_s, kz_nm_per_V=kz_nm_per_V)
        self.speedup = speedup
        self.lock = threading.Lock()
        self.buf = b""
        self.closed = False
        self._t_last = time.monotonic()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()
        with self.lock:
            self.core.info("stm simulator ready, power OFF (h for help)")

    def _run(self):
        while not self.closed:
            time.sleep(0.01)
            now = time.monotonic()
            # never more than 30 ms of real time per pass: when the PC cannot keep up with the speedup the simulation
            # runs slower instead of trying to catch up with ever larger chunks (which starved the GUI thread)
            dt = min(now - self._t_last, 0.03) * self.speedup
            self._t_last = now
            with self.lock:
                self.core.advance(dt)
                self.buf += self.core.drain().encode("ascii")

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.buf)

    def read(self, n=1):
        for _ in range(20):
            with self.lock:
                if self.buf:
                    out, self.buf = self.buf[:n], self.buf[n:]
                    return out
            time.sleep(0.005)
        return b""

    def write(self, data):
        with self.lock:
            for ln in data.decode("ascii", "ignore").splitlines():
                self.core.feed(ln)
            self.buf += self.core.drain().encode("ascii")
        return len(data)

    def close(self):
        self.closed = True

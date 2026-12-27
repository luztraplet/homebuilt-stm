"""
Physics and control model of the instrument: the numbers the control window shows next to the measured ones.

Predictions from a few constants. Each test (decay, step test, approach speed test, loop tuning test) measures
one of them, and the result can be written back (App.use_* in gui.py).

Units: Z in volts of the commanded DAC value (raw convention: positive = tip away), current in pA, distances in nm.
The decay constant s = -d ln|I| / dZ (1/V) is what the junction does to the loop: s = 2 kappa x kz.
"""

import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import protocol as P

KAPPA_PER_NM = 5.123            # kappa in 1/nm = 5.123 x sqrt(phi in eV)
G0_S = 7.748e-5                 # conductance quantum (S): a point contact carries about G0 x bias
PHI_DEFAULT_EV = 2.2            # apparent barrier of PtIr on HOPG in air (cautious default, gives a low loop
                                # gain; 250 decades/V at the working kz of 50 nm/V is about 1.3 eV)
TAU_PIEZO_S = 1.0 / (2 * math.pi * 316.0)      # piezo drive path, fitted single pole (noise / crosstalk report)
TAU_TIA_S = 1.0 / (2 * math.pi * 796.0)        # TIA, 20 MOhm with 10 pF
T_ADC_S = 1.0 / P.ADC_RATE_HZ                  # default (OSR 128); the functions take the rate of the chosen OSR
DITHER_TICKS = P.CTL_HZ / P.ADC_RATE_HZ        # DAC updates per ADC sample (11.8 at OSR 128, 6.1 at OSR 64)
MS_MAX = 1.5                    # aim for the peak sensitivity max |1/(1+L)|
GM_MIN = 3.0
PM_MIN_DEG = 60.0


def t_adc(adc_rate=None):
    """ADC sample period (s) at a rate (S/s); None = OSR 128."""
    return 1.0 / (adc_rate or P.ADC_RATE_HZ)


def dither_ticks(adc_rate=None):
    """DAC updates per ADC sample: the finest sigma-delta step that averages out within one sample."""
    return P.CTL_HZ / (adc_rate or P.ADC_RATE_HZ)


# ================================================================== junction
def s_from_kz(kz_nm_per_V, phi_eV=PHI_DEFAULT_EV):
    """Decay constant (1/V) for a piezo constant and an apparent barrier."""
    return 2.0 * KAPPA_PER_NM * math.sqrt(max(phi_eV, 1e-6)) * kz_nm_per_V


def phi_from(s_per_V, kz_nm_per_V):
    """Apparent barrier (eV) from a measured decay constant and a piezo constant."""
    if kz_nm_per_V <= 0:
        return float("nan")
    return (s_per_V / (2.0 * KAPPA_PER_NM * kz_nm_per_V)) ** 2


def decades_per_V(s_per_V):
    return s_per_V / math.log(10.0)


@dataclass
class Constants:
    """What the model knows. s_per_V None = from kz and phi."""
    kz_nm_per_V: float = P.NM_PER_V
    kz_uncert: float = P.KZ_UNCERT
    s_per_V: float = None
    s_source: str = "kz x 2 kappa (phi 2.2 eV)"
    phi_eV: float = PHI_DEFAULT_EV
    step_uncert: float = 0.10           # relative scatter of one coarse unit (stalls, park slots)
    t_lat_s: float = None               # measured detection latency (speed test); None = from the components
    loop_gain_corr: float = 1.0         # measured / predicted gain margin (loop tuning test)
    notes: dict = field(default_factory=dict)

    def s(self):
        return self.s_per_V if self.s_per_V else s_from_kz(self.kz_nm_per_V, self.phi_eV)


# ================================================================== detection latency and approach overshoot
def detection_latency_s(detect_n=3, components=False, adc_rate=None):
    """Time from the moment the true current crosses the threshold until Z stops moving toward the surface.

    (detect_n - 1) samples of debounce, about one sample for the averaging ADC conversion and the random phase of the
    crossing within a sample, the TIA pole, and the piezo pole (the piezo goes on moving by speed x tau after the
    command stops)."""
    t = t_adc(adc_rate)
    parts = {"debounce": (detect_n - 1) * t, "adc": t, "tia": TAU_TIA_S, "piezo": TAU_PIEZO_S}
    return parts if components else sum(parts.values())


def overshoot_ln(speed_Vps, s_per_V, t_lat_s, backoff_V=0.0):
    """Predicted overshoot zeta = ln(peak |I| / threshold) after a detection at ramp speed v."""
    return max(0.0, s_per_V * (speed_Vps * t_lat_s - backoff_V))


def approach_limits(setpoint_pA, detect_frac, trip_factor, bias_V):
    """The currents the overshoot must stay below: trip level, ADC saturation, point contact (G0 x bias)."""
    thr = detect_frac * setpoint_pA
    out = {"threshold_pA": thr, "sat_pA": P.ADC_FS_PA, "contact_pA": G0_S * abs(bias_V) * 1e12}
    out["trip_pA"] = trip_factor * setpoint_pA if trip_factor > 0 else float("inf")
    for k in ("trip", "sat", "contact"):
        lim = out[f"{k}_pA"]
        out[f"{k}_margin_ln"] = math.log(lim / thr) if (thr > 0 and np.isfinite(lim) and lim > thr) else (
            float("inf") if not np.isfinite(lim) else 0.0)
    return out


def speed_for_overshoot(zeta_ln, s_per_V, t_lat_s, backoff_V=0.0):
    """Ramp speed (V/s) at which the overshoot reaches zeta (ln units)."""
    if s_per_V <= 0 or t_lat_s <= 0 or not np.isfinite(zeta_ln):
        return float("inf")
    return (zeta_ln / s_per_V + backoff_V) / t_lat_s


def approach_prediction(c, speed_Vps, setpoint_pA, detect_frac, trip_factor, bias_V, detect_n=3, backoff_V=0.0,
                        adc_rate=None):
    """Everything the approach section shows: predicted peak current at this speed, the speed limits, the
    recommended speed (overshoot at half the trip margin)."""
    s = c.s()
    t_lat = c.t_lat_s if c.t_lat_s else detection_latency_s(detect_n, adc_rate=adc_rate)
    lim = approach_limits(setpoint_pA, detect_frac, trip_factor, bias_V)
    zeta = overshoot_ln(speed_Vps, s, t_lat, backoff_V)
    out = dict(lim)
    out.update({"s_per_V": s, "t_lat_s": t_lat, "zeta_ln": zeta, "peak_pA": lim["threshold_pA"] * math.exp(zeta),
                "overshoot_V": max(0.0, speed_Vps * t_lat - backoff_V),
                "v_trip_Vps": speed_for_overshoot(lim["trip_margin_ln"], s, t_lat, backoff_V),
                "v_sat_Vps": speed_for_overshoot(lim["sat_margin_ln"], s, t_lat, backoff_V),
                "v_contact_Vps": speed_for_overshoot(lim["contact_margin_ln"], s, t_lat, backoff_V)})
    first = min(lim["trip_margin_ln"], lim["sat_margin_ln"], lim["contact_margin_ln"])
    out["v_recommended_Vps"] = speed_for_overshoot(0.5 * first, s, t_lat, backoff_V)
    out["backoff_suggested_V"] = speed_Vps * t_lat
    out["nm_per_s"] = speed_Vps * c.kz_nm_per_V
    return out


# ================================================================== approach coverage planner
def step_nm_per_unit(step_mode):
    return step_mode * P.STEP_NM_PER_USTEP


def coverage_plan(c, span_V, step_mode, units_per_move, margin_nm=5.0):
    """Can a coarse move of units_per_move units jump past distance the ramp has not looked at?

    The ramp shows that the span x kz in front of the tip is empty. The worst case move is units x step x
    (1 + step_uncert) + a small fixed margin, the worst case covered distance is span x kz x (1 - kz_uncert).
    Returns covered_nm (worst case), move_nm (worst case), ok, ratio, max_units (largest safe number of units at this
    span), and the nominal step in volts."""
    step = step_nm_per_unit(step_mode)
    covered = span_V * c.kz_nm_per_V * (1.0 - c.kz_uncert)
    move = units_per_move * step * (1.0 + c.step_uncert) + margin_nm
    max_units = int(math.floor(max(0.0, covered - margin_nm) / (step * (1.0 + c.step_uncert))))
    return {"covered_nm": covered, "move_nm": move, "ok": move <= covered, "ratio": covered / move if move > 0 else 0.0,
            "max_units": max_units, "step_nm": step, "step_V": step / c.kz_nm_per_V,
            "min_span_V": (units_per_move * step * (1.0 + c.step_uncert) + margin_nm) / (c.kz_nm_per_V * (1.0 - c.kz_uncert))
            if c.kz_uncert < 1 else float("inf")}


def approach_time_per_step_s(params, span_V=None):
    """Rough time of one approach cycle: retract, coarse move, wait, ramp (the ramp dominates)."""
    span = params["approach_span_V"] if span_V is None else span_V
    units = params["units_per_move"]
    unit_s = 2.0 * params["move_ms"] * 1e-3 * (params["step_mode"] / 512.0)
    overhead = (params["prewait_ms"] + params["hold_ms"] + params["settle_ms"] + 2 * params["cur_ramp_ms"]) * 1e-3
    return (span / params["retract_slew_Vps"] + units * unit_s + overhead + params["approach_wait_ms"] * 1e-3
            + span / max(params["approach_speed_Vps"], 1e-6))


# ================================================================== feedback loop
def loop_gains_per_sample(params, s_per_V, setpoint_pA=None):
    """Proportional and integral loop gain per ADC sample: how far one sample of error moves ln|I|. The integral gain
    per sample follows the ADC rate of the parameters (adc_osr)."""
    sp = params["setpoint_pA"] if setpoint_pA is None else setpoint_pA
    t = t_adc(P.rate_of(params))
    if params.get("loop_log", 0) > 0.5:
        return params["kp_log"] * s_per_V, params["ki_log"] * s_per_V * t
    return params["kp"] * sp * s_per_V, params["ki"] * sp * s_per_V * t


def loop_response(gp, gi, f=None, delay_samples=1.0, tau_piezo=TAU_PIEZO_S, tau_tia=TAU_TIA_S, adc_rate=None):
    """Open-loop transfer L(f) of the Z loop: discrete PI (gains per sample) x one sample of delay (ADC averaging and
    the zero-order hold) x the piezo and TIA poles, at the ADC rate (None = OSR 128). Returns f, L."""
    rate = adc_rate or P.ADC_RATE_HZ
    t = 1.0 / rate
    if f is None:
        f = np.logspace(-1, math.log10(0.499 * rate), 1200)
    w = 2 * np.pi * np.asarray(f, dtype=float)
    z = np.exp(1j * w * t)
    ctrl = gp + gi / (1.0 - 1.0 / z)
    plant = np.exp(-1j * w * t * delay_samples) / (1 + 1j * w * tau_piezo) / (1 + 1j * w * tau_tia)
    return np.asarray(f), ctrl * plant


def loop_margins(gp, gi, **kw):
    """Crossover frequency, phase margin, gain margin (factor), the -3 dB bandwidth of the closed loop, and the peak
    sensitivity ms = max |1/(1+L)| with its frequency: how much the loop amplifies a disturbance (gap noise) there at
    worst. ms is also 1 / (shortest distance of the Nyquist curve to -1), and ms >= 1 / (1 - 1/gm)."""
    f, L = loop_response(gp, gi, **kw)
    mag = np.abs(L)
    ph = np.unwrap(np.angle(L))
    out = {"f_c_Hz": float("nan"), "pm_deg": float("nan"), "gm": float("inf"), "f_180_Hz": float("nan"),
           "bw_Hz": float("nan"), "ms": float("nan"), "f_ms_Hz": float("nan")}
    if gp <= 0 and gi <= 0:
        return out
    k = np.where(mag < 1.0)[0]
    if len(k):
        i = k[0]
        out["f_c_Hz"] = float(f[i])
        out["pm_deg"] = float(180.0 + np.degrees(ph[i]))
    j = np.where(ph <= -np.pi)[0]
    if len(j):
        out["f_180_Hz"] = float(f[j[0]])
        out["gm"] = float(1.0 / max(mag[j[0]], 1e-12))
    S = np.abs(1.0 / (1.0 + L))
    if len(S):
        k_ms = int(np.argmax(S))
        out["ms"], out["f_ms_Hz"] = float(S[k_ms]), float(f[k_ms])
    T = np.abs(L / (1 + L))
    low = T[0] if len(T) else 1.0
    b = np.where(T < low / math.sqrt(2))[0]
    if len(b):
        out["bw_Hz"] = float(f[b[0]])
    return out


def loop_verdict(m):
    """unstable / ringing / marginal / ok. ok needs GM >= 3, PM >= 60 deg and Ms <= 1.5 (the loop then amplifies no
    disturbance by more than 1.5x and keeps a factor 3 against the uncertainty of s)."""
    if m["gm"] < 1.0:
        return "unstable"
    if m["gm"] < 1.5 or m["pm_deg"] < 30:
        return "ringing"
    if m["gm"] >= GM_MIN and m["pm_deg"] >= PM_MIN_DEG and m["ms"] <= MS_MAX:
        return "ok"
    return "marginal"


def loop_prediction(c, params, setpoint_pA=None):
    s = c.s() * c.loop_gain_corr
    gp, gi = loop_gains_per_sample(params, s, setpoint_pA)
    rate = P.rate_of(params)
    m = loop_margins(gp, gi, adc_rate=rate)
    m.update({"gp": gp, "gi": gi, "s_per_V": s, "adc_rate": rate})
    m["verdict"] = loop_verdict(m)
    return m


def suggest_gains(s_per_V, adc_rate=None, ms_max=MS_MAX, gm_min=GM_MIN, pm_min=PM_MIN_DEG):
    """Log-loop gains (kp_log, ki_log) for a decay constant s and an ADC rate: among the gains with GM >= gm_min,
    PM >= pm_min and Ms <= ms_max, the largest ki_log (most rejection of drift and slow disturbances), and of those
    the lowest Ms. Grid search over the loop model. Returns (kp_log, ki_log, margins) or None."""
    if not s_per_V or s_per_V <= 0:
        return None
    t = t_adc(adc_rate)
    best = None
    f = np.logspace(-1, math.log10(0.499 / t), 700)
    for kp in np.linspace(0.02, 1.0, 50) / s_per_V:                   # proportional gain per sample 0.02 .. 1
        for ki in np.geomspace(0.5, 4000.0, 70) / s_per_V:             # integral: crossover from ~0.1 Hz to ~600 Hz
            m = loop_margins(kp * s_per_V, ki * s_per_V * t, f=f, adc_rate=adc_rate)
            if not (m["gm"] >= gm_min and m["pm_deg"] >= pm_min and m["ms"] <= ms_max):
                continue
            key = (round(ki, 12), -m["ms"])
            if best is None or key > best[0]:
                best = (key, kp, ki, m)
    if best is None:
        return None
    return best[1], best[2], best[3]


def suggest_log_gains(s_per_V, f_c_Hz=60.0):
    """Log-loop gains for a crossover near f_c with a comfortable margin (integral dominated, small P)."""
    ki = 2 * math.pi * f_c_Hz / s_per_V
    kp = 0.15 / s_per_V
    return kp, ki


# ================================================================== resolution
def image_time_s(params):
    """Time of one image for the raster of scan_raster: 0 and 1 a forward and a backward pass per line, 2 one pass
    per line, 3 one pass plus the flyback (line time / scan_flyback_factor); 0 and 2 add the Y step (5 % of a line)."""
    lt, ny = params["line_time_s"], params["scan_ny"]
    raster = int(params.get("scan_raster", 0))
    if raster == 1:
        return 2 * ny * lt
    if raster == 2:
        return ny * lt * 1.05
    if raster == 3:
        return ny * lt * (1.0 + 1.0 / max(float(params.get("scan_flyback_factor", 4)), 1.0))
    return 2 * ny * lt * 1.05


def resolution(c, params, setpoint_pA=None):
    """What one step of everything is worth (A5 in the plan): pixels, DAC, ADC, loop against the pixel rate."""
    sp = params["setpoint_pA"] if setpoint_pA is None else setpoint_pA
    nx = max(int(params["scan_nx"]), 1)
    lt = params["line_time_s"]
    size = params["scan_size_V"]
    lsb = P.DAC_LSB_V["Z"]
    s = c.s()
    k_lat = c.notes.get("k_lat_nm_per_V", c.kz_nm_per_V)
    px_V = size / nx
    rate = P.rate_of(params)
    spp = rate * lt / nx
    sd_div = max(1.0, float(params.get("dac_sd_div", 1)))
    dither = sd_div > 1.5
    z_res_V = lsb / min(sd_div, dither_ticks(rate))
    loop = loop_prediction(c, params, sp)
    out = {
        "px_V": px_V, "px_lsb": px_V / P.DAC_LSB_V["X"], "px_nm": px_V * k_lat, "samples_per_px": spp,
        "px_rate_Hz": nx / lt if lt > 0 else float("inf"), "z_lsb_V": lsb, "z_lsb_pm": lsb * c.kz_nm_per_V * 1e3,
        "z_lsb_current_pct": (math.exp(s * lsb) - 1.0) * 100.0, "z_res_V": z_res_V,
        "z_res_pm": z_res_V * c.kz_nm_per_V * 1e3, "bias_lsb_uV": P.DAC_LSB_V["B"] * 1e6,
        "adc_lsb_fA": P.ADC_LSB_PA * 1e3, "noise_sample_pA": P.NOISE_PA,
        "noise_px_pA": P.NOISE_PA / math.sqrt(max(spp, 1.0)), "noise_px_rel": P.NOISE_PA / math.sqrt(max(spp, 1.0)) / max(sp, 1e-9),
        "loop_bw_Hz": loop["bw_Hz"], "dither": dither, "sd_div": sd_div, "image_s": image_time_s(params),
        "adc_rate": rate, "dither_ticks": dither_ticks(rate),
    }
    # the loop follows a feature of period p pixels if pixel_rate / p is below its bandwidth
    bw = loop["bw_Hz"]
    out["loop_follows_px"] = out["px_rate_Hz"] / bw if (bw and np.isfinite(bw) and bw > 0) else float("inf")
    out["loop_follows_pm"] = out["loop_follows_px"] * px_V * k_lat * 1e3
    warn = []
    if out["px_lsb"] < 1.0:
        warn.append("pixel step below one DAC LSB (pixels repeat; use sigma-delta, dac_sd_div > 1)")
    if spp < 1.0:
        warn.append("less than one ADC sample per pixel")
    out["warnings"] = warn
    return out


def resolution_text(r):
    """The one-line summary in the scan section."""
    return (f"pixel {r['px_V'] * 1e3:.3g} mV = {r['px_lsb']:.2g} DAC LSB ~ {r['px_nm'] * 1e3:.0f} pm (prov.)   "
            f"{r['samples_per_px']:.2g} samples/px   {r['px_rate_Hz']:.0f} px/s   Z follows features longer than "
            f"{r['loop_follows_pm']:.0f} pm (prov.)   image {r['image_s'] / 60:.1f} min"
            + (("   WARNING: " + "; ".join(r["warnings"])) if r["warnings"] else ""))


# ================================================================== one piezo constant from all tests
PHI_PRIOR_FACTOR = 2.0          # the apparent barrier is known to a factor of about 2 (0.5 .. 4 eV in air)
STEP_SYSTEMATIC = 0.05          # one coarse unit is 200 nm nominal; the stepper report found 175 .. 218 nm
RECENT_S = 24 * 3600.0          # a test counts as recent for this long
KINDS = {"step": "step size test", "decay": "decay test", "setpoint": "setpoint-step test"}


def _ivw(values, rels):
    """Inverse-variance weighted mean in log space. values > 0, rels = relative (1 sigma) errors.
    Returns (mean, relative error, weights normalised to 1, chi2, dof)."""
    v = np.log(np.asarray(values, dtype=float))
    s = np.asarray(rels, dtype=float)
    w = 1.0 / s ** 2
    m = float(np.sum(w * v) / np.sum(w))
    chi2 = float(np.sum(w * (v - m) ** 2))
    return math.exp(m), float(1.0 / math.sqrt(np.sum(w))), w / np.sum(w), chi2, len(v) - 1


def kz_estimate(records, phi_eV=PHI_DEFAULT_EV, phi_factor=PHI_PRIOR_FACTOR, step_sys=STEP_SYSTEMATIC, now=None):
    """Combine every recorded test into one Z constant with an uncertainty.

    records: dicts with kind ('step': value = kz in nm/V; 'decay' or 'setpoint': value = s in 1/V), rel (relative
    1-sigma statistical error), good (bool), included (bool), t (epoch seconds).
    1. The decay constant s: inverse-variance mean of the decay and setpoint-step tests (log space).
    2. kz from s: kz = s / (2 x 5.123 x sqrt(phi)). All of these share the same assumed barrier, so they are combined
       first and the barrier prior (ln sigma = ln(phi_factor) / 2, about 35 %) is added ONCE.
    3. kz from the step tests: inverse-variance mean, then the 5 % step-length systematic once.
    4. The two kz estimates are combined by inverse variance; their pull (difference / combined sigma) and the chi2
       within each group flag disagreement. Returns a dict for the "Piezo constant" window."""
    now = time.time() if now is None else now
    use = [r for r in records if r.get("included", True) and r.get("good", True) and r.get("value", 0) > 0
           and r.get("rel", 0) > 0]
    out = {"ok": False, "warnings": [], "rows": [], "phi_assumed_eV": phi_eV, "phi_factor": phi_factor,
           "step_sys": step_sys}
    s_recs = [r for r in use if r["kind"] in ("decay", "setpoint")]
    k_recs = [r for r in use if r["kind"] == "step"]
    weights = {}
    groups = []
    if s_recs:
        s_m, s_rel, w, chi2, dof = _ivw([r["value"] for r in s_recs], [r["rel"] for r in s_recs])
        sig_phi = 0.5 * math.log(phi_factor)
        kz_s = s_m / (2.0 * KAPPA_PER_NM * math.sqrt(phi_eV))
        kz_s_rel = math.hypot(s_rel, sig_phi)
        out.update({"s_per_V": s_m, "s_rel": s_rel, "s_chi2": chi2, "s_dof": dof, "kz_from_s": kz_s,
                    "kz_from_s_rel": kz_s_rel})
        groups.append(("s", kz_s, kz_s_rel, s_recs, w))
        if dof > 0 and chi2 / dof > 4.0:
            out["warnings"].append(f"the decay and setpoint-step tests scatter more than their errors "
                                   f"(chi2/dof {chi2 / dof:.1f})")
    if k_recs:
        k_m, k_rel, w, chi2, dof = _ivw([r["value"] for r in k_recs], [r["rel"] for r in k_recs])
        k_tot = math.hypot(k_rel, step_sys)
        out.update({"kz_from_steps": k_m, "kz_from_steps_rel": k_tot, "steps_chi2": chi2, "steps_dof": dof})
        groups.append(("step", k_m, k_tot, k_recs, w))
        if dof > 0 and chi2 / dof > 4.0:
            out["warnings"].append(f"the step tests scatter more than their errors (chi2/dof {chi2 / dof:.1f})")
    if not groups:
        out["warnings"].append("no usable test recorded yet: the typed Z constant stays")
        return out
    kz, rel, gw, _, _ = _ivw([g[1] for g in groups], [g[2] for g in groups])
    for (name, gk, grel, recs, w), gweight in zip(groups, gw):
        for r, wi in zip(recs, w):
            weights[id(r)] = float(wi * gweight)
    if len(groups) == 2:
        pull = abs(math.log(groups[0][1] / groups[1][1])) / math.hypot(groups[0][2], groups[1][2])
        out["pull"] = pull
        if pull > 3.0:
            out["warnings"].append(f"the step tests ({groups[1][1]:.1f} nm/V) and the decay-based value "
                                   f"({groups[0][1]:.1f} nm/V at {phi_eV:g} eV) disagree by {pull:.1f} sigma: "
                                   "check the tests before applying")
    else:
        out["pull"] = None
    if not k_recs:
        out["warnings"].append(f"no step size test: kz rests on an assumed barrier ({phi_eV:g} eV, factor "
                               f"{phi_factor:g}), about +-{100 * out['kz_from_s_rel']:.0f} %")
    for kind in KINDS:
        recent = [r for r in use if r["kind"] == kind and now - r.get("t", 0) <= RECENT_S]
        if not recent:
            out["warnings"].append(f"no good {KINDS[kind]} in the last 24 h")
    for r in records:
        out["rows"].append({**r, "weight": weights.get(id(r), 0.0),
                            "used": id(r) in weights})
    out.update({"ok": True, "kz_nm_per_V": kz, "kz_rel": rel})
    if "s_per_V" in out:
        out["phi_eV"] = phi_from(out["s_per_V"], kz)
    return out

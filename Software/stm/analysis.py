"""
Pure analysis helpers (no GUI, no serial): decay-curve fit and display levelling.
"""

import math

import numpy as np

from . import protocol as P

PHI_COEFF = 0.9526      # eV * A^2: phi = PHI_COEFF * s^2 with s = -d ln I / dz in 1/A


DECAY_GOOD = ("exponential", "short range")     # verdicts whose decay constant is used (short range: larger error)


def decay_verdict(r2, decades_covered):
    """How trustworthy a decay fit is: 'exponential' (R2 >= 0.95 over at least one decade), 'short range' (a good fit
    but less than one decade: the slope is less certain), 'noisy' (R2 0.85 .. 0.95), else 'not exponential'."""
    if r2 >= 0.95 and decades_covered >= 1.0:
        return "exponential"
    if r2 >= 0.95 and decades_covered >= 0.4:
        return "short range"
    if r2 >= 0.85 and decades_covered >= 0.4:
        return "noisy"
    return "not exponential"


def split_decay(z):
    """Index of the turning point (maximum Z) separating the retract curve from the return."""
    z = np.asarray(z, dtype=float)
    return int(np.argmax(z)) if len(z) else 0


def steep_onset(z, ln_i, frac=0.5):
    """Index where the steep exponential part starts, for samples ordered from the high-current end.

    The first part of a retract curve is often flat: the piezo lags behind the commanded Z after the reversal
    (hysteresis and creep). A sliding straight-line fit of ln|I| against the distance from the first sample gives
    the local steepness; the onset is the centre of the first window that reaches ``frac`` of the steepest one.
    A curve that is steep from the start returns 0 (nothing is trimmed).
    """
    z = np.asarray(z, dtype=float)
    y = np.asarray(ln_i, dtype=float)
    n = len(z)
    if n < 24:
        return 0
    x = np.abs(z - z[0])
    w = int(min(max(8, n // 6), n // 2))
    slopes = np.empty(n - w + 1)
    for k in range(len(slopes)):
        xs = x[k:k + w]
        if np.ptp(xs) <= 0:
            slopes[k] = 0.0
            continue
        slopes[k] = -np.polyfit(xs, y[k:k + w], 1)[0]
    smax = float(slopes.max())
    if smax <= 0:
        return 0
    hit = np.nonzero(slopes >= frac * smax)[0]
    if len(hit) == 0 or hit[0] == 0:
        return 0
    return int(hit[0] + w // 2)


def fit_decay(z_V, i_pA, flags=None, noise_pA=P.NOISE_PA, nm_per_V=P.NM_PER_V,
              min_snr=5.0, min_points=15, auto_onset=True):
    """Fit ln|I| = a + s*Z to the retract part of a decay curve.

    Uses the samples that are not flagged as over-range, with |I| above min_snr * noise
    and not larger than the start current. Z is the raw DAC Z (positive = retract).
    With auto_onset the flat start of the curve (piezo hysteresis after the reversal) is detected
    (steep_onset) and left out, so only the steep exponential part is fitted.

    Returns a dict. ``ok`` is False if there is not enough usable data. Otherwise:
      slope_per_V     d ln|I| / dZ (negative for tunneling)
      decades_per_nm  decades of current lost per nm of retraction (uses nm_per_V)
      decades_per_A   same per angstrom
      decay_length_A  1/e length of the current in angstrom
      phi_eV          apparent barrier height 0.9526 * (d ln I / dz [1/A])^2 (provisional: depends on nm_per_V)
      r2, resid_rms   fit quality in ln units
      decades_covered log10(max/min) of the fitted current range
      n               number of fitted points
      mask            boolean array over the input, True where the point was used
      onset_z         raw Z (V) where the steep part starts (None if nothing was trimmed), n_trimmed
      verdict         'exponential', 'short range', 'noisy' or 'not exponential' (decay_verdict)
    """
    z = np.asarray(z_V, dtype=float)
    i = np.abs(np.asarray(i_pA, dtype=float))
    n_in = len(z)
    out = {"ok": False, "n": 0, "mask": np.zeros(n_in, dtype=bool), "verdict": "no data"}
    if n_in < min_points:
        return out
    good = np.ones(n_in, dtype=bool)
    if flags is not None:
        good &= (np.asarray(flags, dtype=int) & P.FLAG_OVERRANGE) == 0
    i_start = np.max(i[:max(3, n_in // 100)])          # start current: largest of the first few samples
    good &= i >= min_snr * noise_pA
    good &= i <= max(i_start * 1.2, min_snr * noise_pA)
    if good.sum() < min_points:
        out["verdict"] = "too little signal above the noise"
        return out
    onset_z, n_trim = None, 0
    if auto_onset:
        n_trim = steep_onset(z[good], np.log(i[good]))
        if n_trim > 0 and good.sum() - n_trim >= max(6, min_points // 2):
            onset_z = float(z[good][n_trim])
            good[np.nonzero(good)[0][:n_trim]] = False
        else:
            n_trim = 0
    zz, ii = z[good], np.log(i[good])
    if np.ptp(zz) <= 0:
        return out
    s, a = np.polyfit(zz, ii, 1)
    fit = a + s * zz
    ss_res = float(np.sum((ii - fit) ** 2))
    ss_tot = float(np.sum((ii - ii.mean()) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    covered = float((ii.max() - ii.min()) / np.log(10.0))
    s_nm = s / nm_per_V                      # ln per nm
    s_A = s_nm / 10.0                        # ln per angstrom
    out.update({
        "ok": True, "n": int(good.sum()), "mask": good, "onset_z": onset_z, "n_trimmed": int(n_trim),
        "slope_per_V": float(s), "intercept": float(a),
        "decades_per_nm": float(-s_nm / np.log(10.0)),
        "decades_per_A": float(-s_A / np.log(10.0)),
        "decay_length_A": float(-1.0 / s_A) if s_A < 0 else float("inf"),
        "phi_eV": float(PHI_COEFF * s_A ** 2),
        "r2": float(r2), "resid_rms": float(np.sqrt(ss_res / len(zz))),
        "decades_covered": covered,
    })
    if s >= 0:
        out["verdict"] = "not exponential (current does not fall with retraction)"
    else:
        out["verdict"] = decay_verdict(r2, covered)
    return out


KAPPA2_RANGE = (10.0, 22.0)    # 2*kappa in 1/nm: apparent barrier of about 1 eV (blunt tip in air) to 4.5 eV


def kz_from_decay_constant(s_per_V, kappa2=KAPPA2_RANGE):
    """Range of the Z piezo constant in nm/V from s = -d ln|I| / dZ = 2*kappa*kz (1/V).
    The barrier is not known, so the answer is a range (a factor of about 2), never one exact number."""
    return s_per_V / kappa2[1], s_per_V / kappa2[0]


def fit_decay_two_legs(t, z, i, flags=None, noise_pA=P.NOISE_PA, min_snr=5.0, min_points=30, auto_onset=True):
    """Drift-corrected fit of a whole decay curve (retract leg and return leg together).

    Model: ln|I| = a - s * (Z + delta * t) + h * leg, with leg = 0 on the way out and 1 on the way back.
    Z and t are independent because the two legs run opposite ways, so the decay constant s (1/V) and the
    gap drift delta (V/s, in Z-equivalent volts) can both be fitted; h absorbs hysteresis between the legs.
    With auto_onset the flat part at the high-current end of each leg (piezo lag after a reversal) is detected
    (steep_onset) and left out of the fit.

    Returns a dict (ok False if there is not enough signal):
      s_per_V, decades_per_V, drift_V_per_s, hyst_ln, r2, resid_rms, decades_covered,
      n_out, n_back, mask, model (ln|I| model at the used samples, nan elsewhere),
      ramp_speed_V_per_s, drift_confounds (|delta| > 30 % of the ramp speed), verdict.
    """
    t = np.asarray(t, dtype=float)
    z = np.asarray(z, dtype=float)
    a = np.abs(np.asarray(i, dtype=float))
    n = len(t)
    out = {"ok": False, "mask": np.zeros(n, dtype=bool), "model": np.full(n, np.nan), "verdict": "no data"}
    if n < min_points:
        return out
    j = int(np.argmax(z))
    leg = (np.arange(n) > j).astype(float)
    good = np.ones(n, dtype=bool)
    if flags is not None:
        good &= (np.asarray(flags, dtype=int) & P.FLAG_OVERRANGE) == 0
    start = np.max(a[:max(3, n // 100)])
    good &= a >= min_snr * noise_pA
    good &= a <= min(max(start * 30.0, min_snr * noise_pA), 0.5 * P.ADC_FS_PA)   # the return leg may overshoot the start
    onset = {}
    if auto_onset:
        for name, lg, order in (("out", 0, 1), ("back", 1, -1)):     # the return leg is read from its high-current end
            idx = np.nonzero(good & (leg == lg))[0][::order]
            if len(idx) < 24:
                continue
            k = steep_onset(z[idx], np.log(a[idx]))
            if k > 0 and len(idx) - k >= 10:
                good[idx[:k]] = False
                onset[name] = float(z[idx[k]])
    n_out, n_back = int((good & (leg == 0)).sum()), int((good & (leg == 1)).sum())
    out.update({"n_out": n_out, "n_back": n_back, "onset_z": onset})
    if n_out < 10 or n_back < 10 or good.sum() < min_points:
        out["verdict"] = "too little signal on one of the legs"
        return out
    y = np.log(a[good])
    X = np.column_stack([np.ones(good.sum()), z[good], t[good], leg[good]])
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    c0, c1, c2, h = coef
    fit = X @ coef
    ss_res = float(np.sum((y - fit) ** 2))
    try:                                         # standard error of the slope (samples treated as independent)
        cov = np.linalg.inv(X.T @ X) * ss_res / max(len(y) - 4, 1)
        s_se = float(np.sqrt(max(cov[1, 1], 0.0)))
    except np.linalg.LinAlgError:
        s_se = float("nan")
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    s = -c1
    dt = np.diff(t)
    dz = np.diff(z)
    ok_speed = np.abs(dt) > 0
    speed = float(np.median(np.abs(dz[ok_speed] / dt[ok_speed]))) if ok_speed.any() else 0.0
    covered = float((y.max() - y.min()) / np.log(10.0))
    model = np.full(n, np.nan)
    model[good] = fit
    drift = float(c2 / c1) if c1 != 0 else 0.0
    out.update({
        "ok": True, "mask": good, "model": model,
        "s_per_V": float(s), "s_se": s_se, "decades_per_V": float(s / np.log(10.0)), "drift_V_per_s": drift,
        "hyst_ln": float(h), "r2": float(r2), "resid_rms": float(np.sqrt(ss_res / len(y))),
        "decades_covered": covered, "ramp_speed_V_per_s": speed,
        "drift_confounds": bool(speed > 0 and abs(drift) > 0.3 * speed),
    })
    if s <= 0:
        out["verdict"] = "not exponential (current does not fall with retraction)"
    else:
        out["verdict"] = decay_verdict(r2, covered)
    return out


def fit_setpoint_steps(t, z, i, switch_times, t_end=None, drop_frac=0.4, noise_pA=P.NOISE_PA):
    """Z shift per decade of current from a loop-closed setpoint modulation (drift immune).

    The setpoint alternates between two values; the switch times come from the firmware's param events.
    For each half period the settled part (the first drop_frac is dropped) gives a mean Z and a mean
    ln|I|. Then Z = a + b*t + g*ln|I| is fitted to all half periods: g (V per ln unit, negative) is the
    Z change per e-fold of current, b the linear drift (V/s) that alternation cancels.
    s = 1/|g| is the decay constant in 1/V (= 2*kappa*kz), kz follows as a range (kz_from_decay_constant).
    """
    t = np.asarray(t, dtype=float)
    z = np.asarray(z, dtype=float)
    a = np.abs(np.asarray(i, dtype=float))
    edges = list(switch_times) + [t_end if t_end is not None else float(t[-1])]
    tm, zm, lm = [], [], []
    for k in range(len(edges) - 1):
        lo = edges[k] + drop_frac * (edges[k + 1] - edges[k])
        sel = (t >= lo) & (t < edges[k + 1])
        if sel.sum() < 5:
            continue
        tm.append(float(t[sel].mean()))
        zm.append(float(z[sel].mean()))
        lm.append(float(np.log(max(a[sel].mean(), noise_pA))))
    out = {"ok": False, "n": len(tm), "points": (np.array(tm), np.array(zm), np.array(lm)), "verdict": "not enough half periods"}
    if len(tm) < 6:
        return out
    tm, zm, lm = np.array(tm), np.array(zm), np.array(lm)
    if np.ptp(lm) < 0.3:
        out["verdict"] = "the current did not change between the setpoints: the loop is not tracking"
        return out
    X = np.column_stack([np.ones(len(tm)), tm, lm])
    coef, *_ = np.linalg.lstsq(X, zm, rcond=None)
    a0, b, g = coef
    res = zm - X @ coef
    dof = max(len(tm) - 3, 1)
    sigma2 = float(np.sum(res ** 2)) / dof
    try:
        cov = sigma2 * np.linalg.inv(X.T @ X)
        se_g = float(np.sqrt(max(cov[2, 2], 0.0)))
    except np.linalg.LinAlgError:
        se_g = float("nan")
    out.update({"g_V_per_ln": float(g), "drift_V_per_s": float(b), "resid_rms": float(np.sqrt(sigma2)),
                "dlnI": float(np.ptp(lm))})
    if g >= 0:
        out["verdict"] = "Z moved the wrong way for a tunnel junction (more current should mean a closer tip)"
        return out
    s = 1.0 / abs(g)
    lo_kz, hi_kz = kz_from_decay_constant(s)
    out.update({
        "ok": True, "s_per_V": float(s), "decades_per_V": float(s / np.log(10.0)),
        "rel_err": float(se_g / abs(g)) if np.isfinite(se_g) else float("nan"),
        "kz_lo": float(lo_kz), "kz_hi": float(hi_kz), "kz_mid": float(np.sqrt(lo_kz * hi_kz)),
        "verdict": "ok",
    })
    return out


def analyze_stepcal(k, zc, t, zmax=10.0, step_nm=200.0, jump_V=0.5):
    """Evaluate a stepcal run: the contact position Zc of the surface after k reverse units.

    k   unit numbers (0 = baseline), zc  contact Z in volts (nan = no contact within the range), t  firmware time.
    Reversing first uses up the backlash (about 8 units, the tip does not move: a plateau, whose slope is the
    thermal drift), then every unit moves the tip away by one step, so the contact needs more extension
    (more negative Z): Zc drops by the step in volts per unit.

    Returns a dict: lost, backlash_units, drift_V_per_s, step_V (mean full step, if two contacts follow the
    first move), step_sd_V, kz_nm_per_V = step_nm / step_V, step_over_range, or, if the contact left the range
    right after the first move, step_V_min and kz_max (step larger than the visible range).
    """
    k = np.asarray(k, dtype=int)
    zc = np.asarray(zc, dtype=float)
    t = np.asarray(t, dtype=float)
    valid = np.isfinite(zc)
    out = {"ok": False, "lost": bool(len(zc) and not valid[-1]), "n": int(valid.sum()), "verdict": ""}
    kv, zv, tv = k[valid], zc[valid], t[valid]
    if len(kv) < 3:
        out["verdict"] = "need at least 3 contacts"
        return out
    d = np.diff(zv)
    jumps = np.where(d < -jump_V)[0]
    if len(jumps) == 0:
        out["verdict"] = "no motion seen: the backlash is longer than the test (or the step is very small)"
        if len(kv) >= 3:
            out["drift_V_per_s"] = float(np.polyfit(tv, zv, 1)[0])
        return out
    j = int(jumps[0])                                    # zv[j] is the last point before the first move
    n_plat = j + 1
    drift = float(np.polyfit(tv[:n_plat], zv[:n_plat], 1)[0]) if n_plat >= 3 else 0.0
    out.update({"backlash_units": int(kv[j] - kv[0]), "drift_V_per_s": drift, "first_move_index": int(kv[j + 1]),
                "first_move_V": float(-d[j]), "plateau_n": n_plat})
    dd = d[j + 1:]
    dk = np.diff(kv)[j + 1:]
    dtt = np.diff(tv)[j + 1:]
    if len(dd) >= 1:
        steps = -(dd - drift * dtt) / np.maximum(dk, 1)
        step_V = float(np.mean(steps))
        if step_V > 0:
            out.update({"ok": True, "step_V": step_V, "step_sd_V": float(np.std(steps)) if len(steps) > 1 else float("nan"),
                        "n_steps": int(len(steps)), "kz_nm_per_V": step_nm / step_V,
                        "step_over_range": step_V / (2.0 * zmax),
                        "partial_fraction": float(out["first_move_V"] / step_V),
                        "verdict": "step measured"})
            return out
    if out["lost"]:
        lower = float(zv[j + 1] + zmax)                  # the next unit would put the contact beyond -zmax
        out.update({"ok": True, "step_V_min": lower, "kz_max": step_nm / lower if lower > 0 else float("inf"),
                    "verdict": "the step is larger than the visible range"})
        return out
    out["verdict"] = "only one contact after the first move: run more units"
    return out


def stepcal_text(res, step_nm=200.0):
    """One-line summary of analyze_stepcal() for the plot title and the control window."""
    if res.get("ok") and "step_V" in res:
        return (f"backlash {res['backlash_units']} units   step {res['step_V']:.2f} V per unit = "
                f"{100 * res['step_over_range']:.0f} % of the full range   -> kz about {res['kz_nm_per_V']:.1f} nm/V "
                f"(assuming {step_nm:g} nm per unit)   drift {res['drift_V_per_s'] * 60:+.2f} V/min")
    if res.get("ok"):
        return (f"backlash {res['backlash_units']} units   {res['verdict']}: more than {res['step_V_min']:.1f} V per unit "
                f"-> kz below {res['kz_max']:.0f} nm/V   drift {res['drift_V_per_s'] * 60:+.2f} V/min")
    return res.get("verdict", "")


def drift_rate(t, z, window_s=30.0, min_points=20):
    """Slope of Z in V/s over the last window_s seconds (least squares), or None if too few points.
    With the loop closed this is the thermal drift of the gap."""
    t = np.asarray(t, dtype=float)
    z = np.asarray(z, dtype=float)
    if len(t) < min_points:
        return None
    sel = t >= t[-1] - window_s
    if sel.sum() < min_points or np.ptp(t[sel]) <= 0:
        return None
    return float(np.polyfit(t[sel], z[sel], 1)[0])


def noise_stats(t, i_pA, z_V, window_s=10.0, min_points=20):
    """Noise of the closed loop over the last window_s seconds (telemetry rate, so up to about 50 Hz).

    Current: rms of the signed current about its mean (pA). Z: rms about a straight line (V), so thermal
    drift does not count. Returns None if there are too few points, else a dict:
      n, span_s, i_mean_pA, i_rms_pA, i_rel (rms / |mean|), z_rms_V.
    """
    t = np.asarray(t, dtype=float)
    i = np.asarray(i_pA, dtype=float)
    z = np.asarray(z_V, dtype=float)
    if len(t) < min_points:
        return None
    sel = t >= t[-1] - window_s
    if sel.sum() < min_points or np.ptp(t[sel]) <= 0:
        return None
    ts, i, z = t[sel], i[sel], z[sel]
    fit = np.polyval(np.polyfit(ts, z, 1), ts)
    mean = float(i.mean())
    rms = float(i.std())
    return {"n": int(sel.sum()), "span_s": float(np.ptp(ts)), "i_mean_pA": mean, "i_rms_pA": rms,
            "i_rel": rms / abs(mean) if mean else float("inf"), "z_rms_V": float(np.std(z - fit))}


P_LOOP, I_LOOP = 0.3, 0.1      # loop gain per ADC sample aimed at (stable below about 0.5)


def suggest_gains(setpoint_pA, s_per_V, p_loop=P_LOOP, i_loop=I_LOOP, adc_rate=None):
    """kp and ki that give the loop gain per ADC sample p_loop (proportional) and i_loop (integral).

    The junction gives dI/dZ = |I| * s with s = -d ln|I| / dZ in 1/V, so one sample changes the current by
    kp * |I| * s (proportional) and ki * dt * |I| * s (integral), with dt = 1 / ADC rate. The values are
    clamped to the parameter ranges. Returns (kp, ki).
    """
    ds = setpoint_pA * abs(s_per_V)
    if ds <= 0:
        raise ValueError("setpoint and decay constant must be positive")
    kp = p_loop / ds
    ki = i_loop * (adc_rate or P.ADC_RATE_HZ) / ds
    lo, hi = P.PARAMS["kp"][1], P.PARAMS["kp"][2]
    kp = min(max(kp, lo), hi)
    lo, hi = P.PARAMS["ki"][1], P.PARAMS["ki"][2]
    ki = min(max(ki, lo), hi)
    return kp, ki


def suggest_gains_log(s_per_V, p_loop=P_LOOP, i_loop=I_LOOP, adc_rate=None):
    """kp_log and ki_log of the logarithmic loop: the error is ln(|I| / setpoint), so one sample moves ln|I| by
    kp_log * s (proportional) and ki_log * dt * s (integral), whatever the current. Clamped to the ranges."""
    if s_per_V <= 0:
        raise ValueError("decay constant must be positive")
    kp = min(max(p_loop / s_per_V, P.PARAMS["kp_log"][1]), P.PARAMS["kp_log"][2])
    ki = min(max(i_loop * (adc_rate or P.ADC_RATE_HZ) / s_per_V, P.PARAMS["ki_log"][1]), P.PARAMS["ki_log"][2])
    return kp, ki


BIAS_LPF_HZ = 0.88            # low pass of the bias path (config.h BIAS_SETTLE_MS): the junction sees a lagging bias


def iv_bias(t, legs, lpf_hz=BIAS_LPF_HZ):
    """Commanded and effective bias at the sample times of an I-V sweep.

    legs: the iv_leg events, dicts with t (s), dir ('up', 'down', 'end'), b (bias at that moment, V) and rate (V/s).
    The command is piecewise linear between the events; the effective bias is the command through a first-order
    low pass (lpf_hz), started settled at the first leg's bias. Returns (v_cmd, v_eff, leg) with leg = 0 up,
    1 down, 2 after the sweep, -1 before it.
    """
    t = np.asarray(t, dtype=float)
    legs = sorted(legs, key=lambda e: e["t"])
    v_cmd = np.full(t.shape, legs[0]["b"] if legs else 0.0)
    leg = np.full(t.shape, -1, dtype=int)
    for k, e in enumerate(legs):
        t1 = legs[k + 1]["t"] if k + 1 < len(legs) else np.inf
        sel = (t >= e["t"]) & (t < t1)
        v_cmd[sel] = e["b"] + e["rate"] * (t[sel] - e["t"])
        if k + 1 < len(legs):                                   # never past the next turning point
            lo, hi = sorted((e["b"], legs[k + 1]["b"]))
            v_cmd[sel] = np.clip(v_cmd[sel], lo, hi)
        leg[sel] = {"up": 0, "down": 1}.get(e["dir"], 2)
    v_eff = np.empty_like(v_cmd)
    if len(t):
        tau = 1.0 / (2.0 * np.pi * lpf_hz)
        v_eff[0] = v_cmd[0]
        dt = np.diff(t, prepend=t[0])
        a = 1.0 - np.exp(-np.maximum(dt, 0.0) / tau)
        for n in range(1, len(t)):
            v_eff[n] = v_eff[n - 1] + (v_cmd[n] - v_eff[n - 1]) * a[n]
    return v_cmd, v_eff, leg


def analyze_iv(t, i_pA, legs, lpf_hz=BIAS_LPF_HZ, nbins=40, tail_s=0.5):
    """I-V sweep at fixed Z: is the junction a tunnel barrier (curved I(V)) or an ohmic contact (straight)?

    Uses the samples of the two legs (plus tail_s after the last event) against the effective bias (iv_bias). A cubic
    I = a + G0 V + c2 V^2 + c3 V^3 gives the low-bias conductance G0 and G(V) = dI/dV; the ratio of G at the
    ends of the sweep to G0 is 1 for an ohmic contact and grows with V for tunneling (Simmons: G ~ 1 + 3 (V/V0)^2).
    Returns a dict: ok, verdict, g_ratio, G0_pA_per_V, coef, v_eff, v_cmd, leg, i, mask, bins (V, I, G/G0),
    leg_mismatch (rms difference of the up and down legs relative to the rms current), n.
    """
    t = np.asarray(t, dtype=float)
    i = np.asarray(i_pA, dtype=float)
    out = {"ok": False, "verdict": "no data", "n": 0}
    if len(t) < 20 or len(legs) < 2:
        out["verdict"] = "no sweep in the data"
        return out
    v_cmd, v_eff, leg = iv_bias(t, legs, lpf_hz)
    # the up and down legs, and the short tail the firmware still streams while the filtered bias catches up
    # (after it the bias returns to the old value, which this model does not follow)
    t_end = max(e["t"] for e in legs)
    m = (leg >= 0) & (t <= t_end + tail_s)
    out.update({"v_cmd": v_cmd, "v_eff": v_eff, "leg": leg, "i": i, "mask": m, "n": int(m.sum())})
    if m.sum() < 40 or np.ptp(v_eff[m]) <= 0:
        out["verdict"] = "too few samples in the sweep"
        return out
    v, y = v_eff[m], i[m]
    coef = np.polyfit(v, y, 3)                                  # c3, c2, G0, a
    c3, c2, g0, a0 = coef
    vmax = float(np.max(np.abs(v)))
    out["coef"] = [float(c) for c in coef]
    out["G0_pA_per_V"] = float(g0)
    # binned curve for the plot and the leg comparison
    edges = np.linspace(v.min(), v.max(), nbins + 1)
    vb, ib = [], []
    for k in range(nbins):
        s = (v >= edges[k]) & (v <= edges[k + 1])
        if s.sum() >= 3:
            vb.append(float(v[s].mean()))
            ib.append(float(y[s].mean()))
    vb, ib = np.array(vb), np.array(ib)
    gb = np.gradient(ib, vb) if len(vb) > 2 else np.array([])
    out["bins"] = {"V": vb, "I_pA": ib, "G_rel": gb / g0 if g0 > 0 else np.full(len(gb), np.nan)}
    # up versus down leg: the same bias should give the same current (else drift or a wrong low-pass model)
    up, dn = m & (leg == 0), m & (leg == 1)
    if up.sum() > 20 and dn.sum() > 20:
        grid = np.linspace(max(v_eff[up].min(), v_eff[dn].min()), min(v_eff[up].max(), v_eff[dn].max()), 50)
        if grid[-1] > grid[0]:
            ou, od = np.argsort(v_eff[up]), np.argsort(v_eff[dn])
            iu = np.interp(grid, v_eff[up][ou], i[up][ou])
            idn = np.interp(grid, v_eff[dn][od], i[dn][od])
            out["leg_mismatch"] = float(np.sqrt(np.mean((iu - idn) ** 2)) / max(np.sqrt(np.mean(y ** 2)), 1e-9))
    if g0 <= 0:
        out["verdict"] = "unclear (the current does not grow with the bias near 0 V)"
        return out
    ends = np.array([v.min(), v.max()])
    g_end = g0 + 2 * c2 * ends + 3 * c3 * ends ** 2
    ratio = float(np.mean(g_end) / g0)
    out.update({"ok": True, "g_ratio": ratio, "vmax": vmax})
    if ratio < 1.2:
        out["verdict"] = "ohmic (linear I(V))"
    elif ratio > 1.5:
        out["verdict"] = "tunnel-like (nonlinear I(V))"
    else:
        out["verdict"] = "unclear"
    return out


def noise_spectrum(t, i_pA, z_V, fs=None, nperseg=1024, n_peaks=3):
    """Amplitude spectral densities of a raw stream (every ADC sample).

    Current: pA/sqrt(Hz) about its mean. Z: V/sqrt(Hz) after removing a straight line (drift).
    Returns a dict: f (Hz), asd_i, asd_z, rms_i_pA, rms_z_V (whole band, without DC), fs, peaks (the largest
    lines of the current spectrum: f, asd, mains = within 1 Hz of a multiple of 50 Hz), n.
    """
    from scipy import signal
    t = np.asarray(t, dtype=float)
    i = np.asarray(i_pA, dtype=float)
    z = np.asarray(z_V, dtype=float)
    out = {"ok": False, "n": len(t)}
    if len(t) < 64:
        out["verdict"] = "too few samples"
        return out
    if fs is None:
        fs = 1.0 / float(np.median(np.diff(t)))
    seg = int(min(nperseg, len(t)))
    f, pi = signal.welch(i, fs=fs, nperseg=seg, detrend="constant")
    _, pz = signal.welch(z, fs=fs, nperseg=seg, detrend="linear")
    df = f[1] - f[0] if len(f) > 1 else 1.0
    asd_i, asd_z = np.sqrt(pi), np.sqrt(pz)
    peaks = []
    if len(f) > 8:
        lg = np.log10(np.maximum(asd_i[1:], 1e-12))
        idx, props = signal.find_peaks(lg, prominence=0.3, height=np.log10(3.0 * np.median(asd_i[1:])))   # lines, not Welch scatter
        order = np.argsort(props["prominences"])[::-1][:n_peaks] if len(idx) else []
        for k in order:
            fk = float(f[1:][idx[k]])
            harm = round(fk / 50.0)
            peaks.append({"f": fk, "asd": float(asd_i[1:][idx[k]]), "mains": bool(harm >= 1 and abs(fk - 50.0 * harm) <= max(1.0, df))})
    out.update({"ok": True, "f": f, "asd_i": asd_i, "asd_z": asd_z, "fs": float(fs),
                "rms_i_pA": float(np.sqrt(np.sum(pi[1:]) * df)), "rms_z_V": float(np.sqrt(np.sum(pz[1:]) * df)),
                "peaks": sorted(peaks, key=lambda p: p["f"])})
    return out


def level_plane(img):
    """Subtract a least-squares plane (display only). NaN pixels are ignored."""
    img = np.asarray(img, dtype=float)
    ok = np.isfinite(img)
    if ok.sum() < 6:
        return img.copy()
    yy, xx = np.mgrid[0:img.shape[0], 0:img.shape[1]]
    A = np.column_stack([xx[ok], yy[ok], np.ones(ok.sum())])
    coef, *_ = np.linalg.lstsq(A, img[ok], rcond=None)
    plane = coef[0] * xx + coef[1] * yy + coef[2]
    return img - plane


def level_lines(img):
    """Subtract the median of every line (display only). NaN pixels are ignored."""
    img = np.asarray(img, dtype=float).copy()
    for r in range(img.shape[0]):
        row = img[r]
        ok = np.isfinite(row)
        if ok.any():
            img[r] = row - np.median(row[ok])
    return img


def image_stats(img):
    """min, max, mean and rms (about the mean) of the finite pixels, or None."""
    img = np.asarray(img, dtype=float)
    ok = np.isfinite(img)
    if not ok.any():
        return None
    v = img[ok]
    return {"min": float(v.min()), "max": float(v.max()), "mean": float(v.mean()),
            "rms": float(v.std()), "n": int(ok.sum())}


# ================================================================== scan figures (low-pass view, forward / backward)
def level_plane_lines(img):
    """Plane fit removed, then the median of every line (slow-axis drift): the levelling of the low-pass figure."""
    return level_lines(level_plane(img))


def _filled(img):
    img = np.asarray(img, dtype=float)
    ok = np.isfinite(img)
    return np.where(ok, img, img[ok].mean() if ok.any() else 0.0)


def gaussian_lowpass(img, sigma):
    """2-D Gaussian low pass (sigma in pixels); missing pixels are filled with the mean first and stay missing."""
    from scipy.ndimage import gaussian_filter
    img = np.asarray(img, dtype=float)
    out = gaussian_filter(_filled(img), sigma, mode="nearest") if sigma > 0 else _filled(img)
    out[~np.isfinite(img)] = np.nan
    return out


def gaussian_cutoff(sigma):
    """-3 dB frequency (cycles per pixel) of a Gaussian of sigma pixels."""
    return np.sqrt(np.log(2.0)) / (2.0 * np.pi * max(sigma, 1e-9))


def fft_log(img):
    """log10 |FFT| with the DC bin replaced by the median (centred)."""
    a = _filled(img)
    F = np.fft.fftshift(np.abs(np.fft.fft2(a - a.mean())))
    F[a.shape[0] // 2, a.shape[1] // 2] = np.median(F)
    return np.log10(np.maximum(F, 1e-30))


def lowpass_views(z, i, sigma):
    """The six panels of the low-pass figure: levelled Z, filtered, FFT; current, filtered, FFT."""
    zl = level_plane_lines(z)
    return {"z_level": zl, "z_lp": gaussian_lowpass(zl, sigma), "fft_z": fft_log(zl),
            "i": np.asarray(i, dtype=float), "i_lp": gaussian_lowpass(i, sigma), "fft_i": fft_log(i)}


def _detrend(y):
    y = np.asarray(y, dtype=float)
    ok = np.isfinite(y)
    if ok.sum() < 3:
        return None
    x = np.arange(len(y))
    c = np.polyfit(x[ok], y[ok], 1)
    out = y - np.polyval(c, x)
    out[~ok] = np.nan
    return out


def _r2(a, b):
    ok = np.isfinite(a) & np.isfinite(b)
    if ok.sum() < 4 or np.std(a[ok]) == 0 or np.std(b[ok]) == 0:
        return float("nan")
    r = np.corrcoef(a[ok], b[ok])[0, 1]
    return float(r * r) if r > 0 else 0.0


def best_lag(a, b, max_lag):
    """Shift (pixels) of b against a that maximises their correlation (positive: b is shifted to larger x)."""
    best, best_r = 0, -2.0
    for lag in range(-max_lag, max_lag + 1):
        if lag >= 0:
            x, y = a[:len(a) - lag], b[lag:]
        else:
            x, y = a[-lag:], b[:len(b) + lag]
        ok = np.isfinite(x) & np.isfinite(y)
        if ok.sum() < 4 or np.std(x[ok]) == 0 or np.std(y[ok]) == 0:
            continue
        r = np.corrcoef(x[ok], y[ok])[0, 1]
        if r > best_r:
            best, best_r = lag, r
    return best


def line_metrics(z, z_b):
    """Per line, with every line detrended (tilt and drift out): R^2 forward vs backward, shift of the backward pass
    (px, from the cross correlation: creep or loop lag shows up as a shift), R^2 against the previous forward line
    (repeatability), the rms of fwd - bwd and the rms of the line. NaN where a line is missing."""
    z = np.asarray(z, dtype=float)
    z_b = np.asarray(z_b, dtype=float) if z_b is not None else np.full(z.shape, np.nan)
    ny, nx = z.shape
    r2_fb, r2_prev, lag, rms_fb, rms_line = (np.full(ny, np.nan) for _ in range(5))
    prev = None
    for n in range(ny):
        a = _detrend(z[n])
        b = _detrend(z_b[n])
        if a is not None:
            rms_line[n] = float(np.nanstd(a))
            if prev is not None:
                r2_prev[n] = _r2(prev, a)
            prev = a
        if a is not None and b is not None:
            r2_fb[n] = _r2(a, b)
            lag[n] = best_lag(a, b, max(1, nx // 8))
            rms_fb[n] = float(np.nanstd(a - b))

    def med(v):
        v = v[np.isfinite(v)]
        return float(np.median(v)) if len(v) else float("nan")
    return {"r2_fb": r2_fb, "r2_prev": r2_prev, "lag_px": lag, "rms_fb_V": rms_fb, "rms_line_V": rms_line,
            "median_r2_fb": med(r2_fb), "median_r2_prev": med(r2_prev), "median_lag_px": med(lag)}


def fit_tilt(z, size_V):
    """Plane of a scan image in volts of Z per volt of X and Y (for the tilt feed-forward scan_tilt_x, _y).
    Pixel x positions as the firmware averages them (pixel centres), lines evenly from -size/2 to +size/2."""
    z = np.asarray(z, dtype=float)
    ny, nx = z.shape
    xs = ((np.arange(nx) + 0.5) / nx - 0.5) * size_V
    ys = (np.arange(ny) / max(ny - 1, 1) - 0.5) * size_V
    xx, yy = np.meshgrid(xs, ys)
    ok = np.isfinite(z)
    if ok.sum() < 6:
        return None
    A = np.column_stack([xx[ok], yy[ok], np.ones(ok.sum())])
    coef, *_ = np.linalg.lstsq(A, z[ok], rcond=None)
    return {"tilt_x": float(coef[0]), "tilt_y": float(coef[1]), "offset_V": float(coef[2]),
            "residual_V": float(np.std(z[ok] - A @ coef))}


# ================================================================== step size and backlash test
STEP_CONSISTENT = 0.35       # a drop belongs to the linear part when it is within this fraction of the typical drop


def _linear_run(k, z, sign):
    """The linear part of one leg: the longest run of consecutive contacts whose drop per unit (sign = +1 when Zc
    falls per unit, -1 when it rises) is within STEP_CONSISTENT of the typical drop. The typical drop is the median
    of the drops above half the largest one, so the backlash region (no drop) and a partial first move do not count.
    Returns (i_start, i_end) inclusive into k, z, or None."""
    if len(k) < 2:
        return None
    d = sign * -np.diff(z) / np.maximum(np.diff(k), 1.0)
    big = d[d > 0.5 * d.max()] if d.max() > 0 else np.array([])
    if len(big) == 0:
        return None
    m = float(np.median(big))
    good = np.abs(d - m) <= STEP_CONSISTENT * m
    best, cur = None, None
    for j, g in enumerate(good):
        if g:
            cur = (cur[0], j) if cur else (j, j)
            if best is None or cur[1] - cur[0] > best[1] - best[0]:
                best = cur
        else:
            cur = None
    return None if best is None else (best[0], best[1] + 1)


def _fit_leg(k, z, sign):
    """Straight line through the linear part of one leg: zc = a - sign * s * k. Returns a dict or None."""
    import math
    run = _linear_run(k, z, sign)
    if run is None:
        return None
    i, j = run
    kk, zz = k[i:j + 1], z[i:j + 1]
    n = len(kk)
    slope, a = np.polyfit(kk, zz, 1)
    s = -sign * float(slope)
    se = float("nan")
    res = float("nan")
    if n >= 3:
        r = zz - (a + slope * kk)
        res = math.sqrt(float(r @ r) / (n - 2))
        se = res / math.sqrt(float(np.sum((kk - kk.mean()) ** 2)))
        if n == 3:
            se = max(se, 0.02 * abs(s))         # one degree of freedom: do not trust a lucky straight line
    return {"a": float(a), "step_V": s, "step_se_V": se, "n": int(n), "k_first": float(kk[0]), "k_last": float(kk[-1]),
            "residual_V": res}


def analyze_step_test(points, step_nm=200.0, zmax=10.0, drift_V_per_s=None):
    """Step size and backlash test (stepcal events with dir r/f), forward and reverse fitted separately.

    Contacts are first corrected by the thermal drift the closed loop showed before the test (drift_V_per_s, Z rate
    in V/s; None or 0 = not corrected). There is no free drift term: it absorbs an uneven plateau as a large drift
    (10 V/min seen). Each leg is fitted only over its linear part (the longest run of consistent drops, _linear_run), not over
    the backlash region or a partial first move.
      reverse: Zc falls by step_rev per unit after the reverse backlash b_r (from the plateau before the run);
      forward: Zc rises by step_fwd per unit after the forward backlash b_f (from the reverse line at the reversal).
    The piezo constant uses the FORWARD step (the stepper report measured forward moves only, and the approach moves
    forward); the reverse step is only reported, unless there is no forward fit (kz_source 'reverse').
    Returns ok, kz_source, step_V (+- step_se_V), kz_nm_per_V, kz_rel_uncert, step_fwd_V, step_rev_V, kz_fwd, kz_rev,
    backlash_rev_units, backlash_fwd_units, drift_V_per_s, n_linear, residual_V, verdict, rev / fwd (the leg fits)."""
    pts = list(points)
    d = float(drift_V_per_s or 0.0)
    t0 = min((p["t"] for p in pts), default=0.0)

    def leg(dirn):
        ps = sorted((p for p in pts if p.get("dir", "r") == dirn and p["zc"] is not None), key=lambda p: p["k"])
        k = np.array([p["k"] for p in ps], dtype=float)
        z = np.array([p["zc"] - d * (p["t"] - t0) for p in ps], dtype=float)
        return k, z

    kr, zr = leg("r")
    kf, zf = leg("f")
    out = {"ok": False, "n_rev": int(len(kr)), "n_fwd": int(len(kf)), "verdict": "", "step_nm": step_nm,
           "n_linear": 0, "drift_V_per_s": d, "drift_corrected": bool(d), "t0": t0}
    if len(kr) < 2:
        out["verdict"] = "need at least 2 reverse contacts"
        return out
    rev = _fit_leg(kr, zr, +1)
    fwd = _fit_leg(kf, zf, -1) if len(kf) >= 2 else None
    if rev is not None and rev["step_V"] <= 0.05:
        rev = None
    if fwd is not None and fwd["step_V"] <= 0.05:
        fwd = None
    if fwd is not None and fwd["n"] == 2 and rev is not None and np.isfinite(rev["residual_V"]):
        # a large step leaves only two forward contacts: one difference, with the scatter of the reverse line
        dk = max(fwd["k_last"] - fwd["k_first"], 1.0)
        fwd["step_se_V"] = max(np.sqrt(2.0) * rev["residual_V"] / dk, 0.02 * fwd["step_V"])
        fwd["se_from"] = "reverse residual"
    out["rev"], out["fwd"] = rev, fwd
    if rev is not None:
        plateau = zr[kr < rev["k_first"]]
        c0 = float(np.median(plateau)) if len(plateau) else float(zr[0])
        out.update({"zc_start_V": c0, "step_rev_V": rev["step_V"], "step_rev_se_V": rev["step_se_V"],
                    "backlash_rev_units": max(0.0, (rev["a"] - c0) / rev["step_V"]), "kz_rev": step_nm / rev["step_V"]})
        if fwd is not None:
            k_end = float(max(p["k"] for p in pts if p.get("dir", "r") == "r"))
            z_end = rev["a"] - rev["step_V"] * k_end           # the reverse line at the reversal
            out["k_rev_end"] = k_end
            out["backlash_fwd_units"] = (fwd["a"] - z_end) / -fwd["step_V"]
    if fwd is not None:
        out.update({"step_fwd_V": fwd["step_V"], "step_fwd_se_V": fwd["step_se_V"], "kz_fwd": step_nm / fwd["step_V"]})
    use = fwd if (fwd is not None and np.isfinite(fwd["step_se_V"])) else rev
    if use is None:
        out["verdict"] = "no linear part: the backlash is longer than the test (or the step is very small)"
        return out
    out["kz_source"] = "forward" if use is fwd else "reverse"
    out.update({"step_V": use["step_V"], "step_se_V": use["step_se_V"], "n_linear": use["n"],
                "residual_V": use["residual_V"]})
    if not np.isfinite(use["step_se_V"]):
        out["verdict"] = "only two contacts in the linear part: the step is about as large as the range, or larger"
        out["step_V_min"] = use["step_V"]
        return out
    s, se = use["step_V"], use["step_se_V"]
    out.update({"ok": True, "kz_nm_per_V": step_nm / s, "kz_rel_uncert": se / s if np.isfinite(se) else float("nan"),
                "step_over_range": s / (2 * zmax),
                "verdict": "step measured" + ("" if use is fwd else " (reverse only: no forward fit)")})
    return out


def step_test_text(res):
    def part(name, key, sek):
        if res.get(key) is None:
            return None
        se = res.get(sek)
        u = f" +-{100 * se / res[key]:.0f} %" if se is not None and np.isfinite(se) else ""
        return f"{name} {res[key]:.2f} V/unit{u} ({res['step_nm'] / res[key]:.0f} nm/V)"
    parts = [p for p in (part("forward", "step_fwd_V", "step_fwd_se_V"), part("reverse", "step_rev_V", "step_rev_se_V")) if p]
    if not parts:
        return res.get("verdict", "")
    t = "   ".join(parts)
    if res.get("ok"):
        t = f"kz {res['kz_nm_per_V']:.1f} nm/V from the {res['kz_source']} step ({res['step_nm']:g} nm/unit):  " + t
    else:
        t += "   " + res.get("verdict", "")
    bl = []
    if res.get("backlash_rev_units") is not None:
        bl.append(f"reverse {res['backlash_rev_units']:.1f}")
    if res.get("backlash_fwd_units") is not None:
        bl.append(f"forward {res['backlash_fwd_units']:.1f}")
    if bl:
        t += "   backlash " + ", ".join(bl) + " units"
    t += (f"   drift {res['drift_V_per_s'] * 60:+.2f} V/min subtracted (loop, before the test)" if res.get("drift_corrected")
          else "   drift not corrected (no closed-loop drift before the test)")
    return t


# ================================================================== approach speed test
def analyze_speedtest(trials, setpoint_pA, detect_frac, trip_factor, s_per_V=None, stop_frac=0.5):
    """Overshoot zeta = ln(peak |I| / threshold) against the ramp speed: zeta = a v + b. With the decay constant s the
    slope gives the detection latency t_lat = a / s. The trip margin ln(trip / threshold) gives the speed at which the
    trip would be reached (extrapolated); the stop level is stop_frac x that margin (where the test run stops).
    Recommended speed: zeta at half the trip margin from the fit, but at most half of the lowest speed at which any
    trial reached the stop level (or saturated), and never the highest speed tried (at most the next lower one)."""
    import math
    thr = detect_frac * setpoint_pA
    good = [tr for tr in trials if tr.get("ipk") is not None and not tr.get("sat") and not tr.get("pk_sat")]
    v = np.array([tr["v"] for tr in good], dtype=float)
    zeta = np.array([math.log(max(tr["ipk"], thr) / thr) for tr in good], dtype=float)
    trip_margin = math.log(trip_factor / detect_frac) if trip_factor > 0 else float("inf")
    out = {"ok": False, "n": int(len(v)), "v": v, "zeta": zeta, "threshold_pA": thr, "verdict": "",
           "trip_margin_ln": trip_margin}
    bad = [tr for tr in trials if tr.get("sat") or tr.get("pk_sat") or tr.get("end") in ("overrange", "fault")]
    out["v_bad_min"] = min((tr["v"] for tr in bad), default=None)
    stop_ln = stop_frac * trip_margin
    over = [tr["v"] for tr in good if math.log(max(tr["ipk"], thr) / thr) > stop_ln] + [tr["v"] for tr in bad]
    out["v_stop_min"] = min(over, default=None)          # lowest speed that reached the stop level (or saturated)
    out["stop_level_ln"] = stop_ln
    if len(np.unique(v)) < 2:
        out["verdict"] = "need trials at two speeds at least"
        return out
    a, b = np.polyfit(v, zeta, 1)
    out.update({"slope_ln_per_Vps": float(a), "offset_ln": float(b)})
    if s_per_V:
        out["t_lat_s"] = float(a / s_per_V)
    within = zeta <= 0.5 * trip_margin
    v_ok_max = float(v[within].max()) if within.any() else float(v.min())
    if a > 0 and np.isfinite(trip_margin):
        out["v_trip_Vps"] = float((trip_margin - b) / a)
        v_half = float((0.5 * trip_margin - b) / a)
    else:
        out["v_trip_Vps"] = float("inf")
        v_half = float(v.max())
    rec = min(max(v_half, float(v.min())), v_ok_max)
    if out["v_stop_min"] is not None:
        rec = min(rec, 0.5 * out["v_stop_min"])
    tried = np.unique(np.array([tr["v"] for tr in trials], dtype=float))
    rec = min(rec, float(tried[-2]))                      # never the highest speed tried (two speeds at least, above)
    out.update({"ok": True, "v_recommended_Vps": rec, "v_half_margin_Vps": v_half, "v_max_tried_Vps": float(tried[-1]),
                "verdict": "recommended speed found"})
    return out


# ================================================================== loop tuning test
def step_metrics(t, ln_err, t_step, sign, window=0.25):
    """Response of e = ln(|I| / setpoint) to a setpoint step at t_step. After the step the error jumps to about
    -sign x ln(ratio) and the loop pulls it back to 0. Returns the rise time (10 to 90 % of the recovery), the
    overshoot (how far the error swings past 0, as a fraction of the jump) and the rms of e before the step."""
    t = np.asarray(t, dtype=float)
    e = np.asarray(ln_err, dtype=float)
    before = (t < t_step) & (t >= t_step - window)
    after = (t >= t_step) & (t < t_step + window)
    if before.sum() < 5 or after.sum() < 10:
        return None
    y = -sign * e[after]                      # starts near -jump, recovers toward 0
    tt = t[after] - t_step
    jump = float(np.min(y[:max(3, len(y) // 8)]))
    if jump >= -1e-6:
        return None
    frac = 1.0 - y / jump                     # 0 at the jump, 1 when recovered
    t10 = tt[np.argmax(frac >= 0.1)] if (frac >= 0.1).any() else float("nan")
    t90 = tt[np.argmax(frac >= 0.9)] if (frac >= 0.9).any() else float("nan")
    over = float(max(0.0, frac.max() - 1.0))
    return {"rise_s": float(t90 - t10), "overshoot": over, "rms_quiet": float(np.std(e[before]))}


def averaged_step(t, ln_err, t_steps, sign, window=0.25, before=0.05, smooth_s=0.003):
    """Average the responses of e = ln(|I| / setpoint) to several equal setpoint steps (sign -1: steps up, +1: steps
    down) on one time grid, low-passed by a moving mean over smooth_s. Single raw samples are noisy (0.05 .. 0.07 ln
    rms in tunneling on HOPG), so the maximum of a raw response reads as 40-50 % overshoot from noise alone; the average of
    n steps and the low pass take that down by sqrt(n x samples in smooth_s).
    Returns {"tt", "e" (mean, smoothed), "n", "n_smooth", "metrics"} or None. metrics as step_metrics, with the
    overshoot corrected by a noise allowance of 2 x the noise left in the averaged curve ("overshoot"; the uncorrected
    value is "overshoot_raw")."""
    t = np.asarray(t, dtype=float)
    e = np.asarray(ln_err, dtype=float)
    if len(t) < 20:
        return None
    dt = float(np.median(np.diff(t)))
    tt = np.arange(-before, window, dt)
    curves = []
    for ts in np.atleast_1d(t_steps):
        if ts - before < t[0] or ts + window > t[-1]:
            continue
        curves.append(np.interp(ts + tt, t, e))
    if not curves:
        return None
    m_raw = np.mean(curves, axis=0)
    m = m_raw
    n_sm = max(1, int(round(smooth_s / dt)))
    if n_sm > 1:                              # the low pass would blur the jump itself: the jump comes from m_raw
        m = np.convolve(m_raw, np.ones(n_sm) / n_sm, mode="same")
    pre = tt < 0
    post = tt >= 0
    rms_raw = float(np.std(np.concatenate([c[pre] for c in curves]))) if pre.sum() > 3 else 0.0
    y = -sign * m[post]
    tp = tt[post]
    y_raw = -sign * m_raw[post]
    jump = float(np.min(y_raw[:max(3, len(y_raw) // 8)]))
    out = {"tt": tt, "e": m, "n": len(curves), "n_smooth": n_sm, "metrics": None}
    if jump >= -1e-6:
        return out
    frac = 1.0 - y / jump
    t10 = tp[np.argmax(frac >= 0.1)] if (frac >= 0.1).any() else float("nan")
    t90 = tp[np.argmax(frac >= 0.9)] if (frac >= 0.9).any() else float("nan")
    over_raw = float(max(0.0, frac.max() - 1.0))
    allowance = 2.0 * rms_raw / math.sqrt(len(curves) * n_sm) / abs(jump)
    out["metrics"] = {"rise_s": float(t90 - t10), "overshoot": max(0.0, over_raw - allowance),
                      "overshoot_raw": over_raw, "rms_quiet": rms_raw}
    return out


def spectral_peak_ratio(t, x, f_lo=20.0):
    """Largest spectral line above f_lo relative to the median floor (ringing of the loop shows as a line)."""
    from scipy import signal
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    if len(t) < 64:
        return None
    fs = 1.0 / float(np.median(np.diff(t)))
    f, p = signal.welch(x - x.mean(), fs=fs, nperseg=min(256, len(x)))
    sel = f >= f_lo
    if sel.sum() < 4:
        return None
    return float(np.sqrt(p[sel].max() / max(np.median(p[sel]), 1e-30)))


def spectral_ringing(run, base_peak_ratio=None):
    """The spectral peak is 5x above the floor AND twice the peak of the lowest gain (a limit cycle between two DAC
    codes gives a fixed line at every gain; that is quantisation, not ringing)."""
    pr = run.get("peak_ratio") or 0
    return pr > 5.0 and pr > 2.0 * (base_peak_ratio or 0)


def is_ringing(run, base_peak_ratio=None):
    """A gain setting rings when its (noise-corrected, averaged) step overshoots by more than 30 %, it tripped, or its
    spectral peak grew (spectral_ringing). Used for the recommendation, not to stop the test (see tune_should_stop)."""
    if run.get("tripped") or (run.get("overshoot") or 0) > 0.3:
        return True
    return spectral_ringing(run, base_peak_ratio)


STOP_OVERSHOOT = 0.6            # the test stops early only at two gains in a row above this (noise-corrected)


def tune_should_stop(runs, run_all=False):
    """Whether the loop tuning test stops after the last gain: always on a trip; otherwise (unless run_all) on a
    spectral peak that grew, or on an overshoot above STOP_OVERSHOOT at the last two gains. Never on the first gain
    alone (noise on a raw response can read as more than 30 % overshoot)."""
    if not runs:
        return False
    last = runs[-1]
    if last.get("tripped"):
        return True
    if run_all or len(runs) < 2:
        return False
    base = runs[0].get("peak_ratio")
    if spectral_ringing(last, base):
        return True
    return all((r.get("overshoot") or 0) > STOP_OVERSHOOT for r in runs[-2:])


def analyze_loop_tune(runs):
    """runs: dicts with mult, rms, overshoot, rise_s, peak_ratio (spectral peak / floor), tripped, and optionally
    ms_model (the loop model's peak sensitivity at that gain). The recommended multiplier has the lowest rms with
    overshoot <= 20 %, at most half of the first multiplier that rang (overshoot > 30 %, a trip, or a spectral peak
    that grew: see is_ringing), and, where the model's Ms is known, Ms <= 1.5."""
    ok_runs = [r for r in runs if r.get("rms") is not None or r.get("tripped")]
    out = {"ok": False, "verdict": "", "onset_mult": None}
    base = next((r.get("peak_ratio") for r in ok_runs if r.get("peak_ratio") is not None), None)
    ringing = [r["mult"] for r in ok_runs if is_ringing(r, base)]
    onset = min(ringing) if ringing else None
    out["onset_mult"] = onset
    cand = [r for r in ok_runs if r.get("rms") is not None and (r.get("overshoot") or 0) <= 0.2 and not r.get("tripped")
            and (onset is None or r["mult"] <= 0.5 * onset + 1e-9)
            and (r.get("ms_model") is None or r["ms_model"] <= 1.5)]
    if not cand:
        out["verdict"] = "no setting met the criteria (overshoot <= 20 %, at most half the ringing gain, model Ms <= 1.5)"
        return out
    best = min(cand, key=lambda r: r["rms"])
    out.update({"ok": True, "mult": best["mult"], "best": best,
                "verdict": f"x{best['mult']:g} of the start gains" + (f" (ringing from x{onset:g})" if onset else
                                                                         " (no ringing seen up to the largest gain)")})
    return out


# ================================================================== I-V sweep with drift and bias-filter correction
def analyze_iv_v2(t, i_pA, legs, drift_V_per_s=0.0, s_per_V=None, taus=None, nbins=40):
    """I-V sweep with one or more up/down cycles. Two things spoil a sweep at a frozen Z: the bias low pass (its time
    constant is only roughly known) and the thermal drift of the gap. Here
      - the drift is taken out with the Z drift measured just before the sweep (loop closed) and the decay constant:
        the loop moved Z by drift x dt to keep the current, so at a frozen Z the current changes by exp(s x drift x dt)
        (drift toward the sample, i.e. Z falling, raises it) and is divided by that;
      - the time constant of the bias filter is fitted: the one that makes the up and down legs agree best.
    Returns the analyze_iv result for the corrected current at the best time constant, plus tau_s, lpf_hz,
    drift_corrected, i_corr and mismatch_by_tau."""
    t = np.asarray(t, dtype=float)
    i = np.asarray(i_pA, dtype=float)
    if len(t) < 20 or len(legs) < 2:
        return {"ok": False, "verdict": "no sweep in the data", "n": 0}
    t_mid = 0.5 * (min(e["t"] for e in legs) + max(e["t"] for e in legs))
    corr = bool(drift_V_per_s) and bool(s_per_V)
    i_corr = i * np.exp(s_per_V * drift_V_per_s * (t - t_mid)) if corr else i.copy()
    taus = np.linspace(0.05, 0.5, 19) if taus is None else np.asarray(taus, dtype=float)
    mism = []
    best = None
    for tau in taus:
        r = analyze_iv(t, i_corr, legs, lpf_hz=1.0 / (2 * np.pi * tau), nbins=nbins)
        m = r.get("leg_mismatch")
        mism.append(m if m is not None else np.nan)
        if m is not None and (best is None or m < best[0]):
            best = (m, tau, r)
    if best is None:
        r = analyze_iv(t, i_corr, legs, nbins=nbins)
        tau = 1.0 / (2 * np.pi * BIAS_LPF_HZ)
    else:
        _, tau, r = best
    r.update({"tau_s": float(tau), "lpf_hz": float(1.0 / (2 * np.pi * tau)), "drift_corrected": corr,
              "i_corr": i_corr, "mismatch_by_tau": (taus, np.array(mism, dtype=float))})
    return r


def tilt_to_xy(tilt_u, tilt_v, angle_deg=0.0, swap=False):
    """Plane slopes along the scan axes (u fast, v slow) to slopes along X and Y. The scan frame is
    x - x0 = a cos - b sin, y - y0 = a sin + b cos with (a, b) = (u, v), or (v, u) when swapped."""
    import math
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    ta, tb = (tilt_v, tilt_u) if swap else (tilt_u, tilt_v)
    # z = ta a + tb b with a = x' c + y' s, b = -x' s + y' c
    return ta * c - tb * s, ta * s + tb * c

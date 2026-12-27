"""
Tests that run on the PC against the firmware: the setpoint-step calibration of the decay constant, the approach
speed test and the loop tuning test.

Setpoint-step calibration of the Z piezo constant (loop closed, fast, immune to linear drift).

With the loop closed the setpoint is alternated between sp and sp / factor. The Z shift per decade of
current gives s = -d ln|I| / dZ in 1/V (= 2 kappa x kz), and kz follows as a RANGE because the apparent
barrier (2 kappa between 10 and 22 per nm) is not known. Alternating the setpoint cancels a linear thermal
drift, and each half period lasts only a fraction of a second.

The runner is written against two callables so it can be tested without threads or hardware:
    send(text)       send a command, return when the firmware answered, raise on a refusal
    wait_fw(t_s)     block until the firmware clock (telemetry time) has reached t_s
"""

import json
import threading
import time
from pathlib import Path

import numpy as np

from . import analysis as A
from . import protocol as P


class CalibError(RuntimeError):
    pass


def _fw_time(state):
    arr = state.snapshot(1)
    return float(arr[0, 0]) if len(arr) else None


def run_setpoint_steps(state, send, wait_fw, factor=10.0, period_s=0.6, cycles=8, abort=None):
    """Run the modulation and return the analysis dict (see analysis.fit_setpoint_steps) with the raw
    data (t, z, i), the switch times and the settings used. The setpoint and the trip factor are always
    restored, also on an abort or an error."""
    if state.sys_state != "TUNNELING" or state.status.get("fb") != "1":
        raise CalibError("the calibration needs TUNNELING with the loop closed")
    if factor <= 1.0 or period_s <= 0.05 or cycles < 3:
        raise CalibError("need factor > 1, period > 0.05 s and at least 3 cycles")
    try:
        sp0 = float(state.status["setpoint_pA"])
        tf0 = float(state.status.get("trip_factor", P.PARAMS["trip_factor"][0]))
    except (KeyError, ValueError):
        raise CalibError("firmware status not known yet (wait a moment and retry)")
    t_first = _fw_time(state)
    switch_times = []
    changed = False
    # the plot window draws Z live while the test runs (the switch times grow as it goes)
    state.calib_live = {"t_start": t_first, "switch_times": switch_times, "factor": factor, "period_s": period_s}
    try:
        if tf0 > 0:
            # the trip level follows the setpoint: at the low setpoint it would sit right at the high-current
            # value and the tip protection would fire. Raise the factor for the duration of the test.
            send(f"param trip_factor {max(tf0, 3.0 * factor):g}")
        changed = True
        for c in range(cycles):
            for level in (sp0, sp0 / factor):
                if abort is not None and abort.is_set():
                    raise CalibError("aborted")
                if state.sys_state != "TUNNELING":
                    raise CalibError(f"the state changed to {state.sys_state}: calibration stopped")
                send(f"param setpoint_pA {level:g}")
                ev = state.param_events[-1] if state.param_events else None
                if ev is None or ev[1] != "setpoint_pA" or abs(ev[2] - level) > 1e-6 * max(level, 1.0):
                    raise CalibError("the firmware did not confirm the setpoint change")
                switch_times.append(float(ev[0]))
                wait_fw(ev[0] + period_s)
        t_end = switch_times[-1] + period_s
    finally:
        if changed:
            try:
                send(f"param setpoint_pA {sp0:g}")
                if tf0 > 0:
                    send(f"param trip_factor {tf0:g}")
            except Exception:
                pass                                   # a dead link is reported by the caller
    arr = state.snapshot(120000)
    sel = (arr[:, 0] >= switch_times[0] - 0.3) & (arr[:, 0] <= t_end + 0.3)
    t, i, z = arr[sel, 0], arr[sel, 1], arr[sel, 5]
    res = A.fit_setpoint_steps(t, z, i, switch_times, t_end=t_end)
    res.update({"t": t, "z": z, "i": i, "switch_times": np.array(switch_times), "t_end": t_end,
                "setpoint_pA": sp0, "factor": factor, "period_s": period_s, "cycles": cycles,
                "nm_per_V_used": state.nm_per_V, "when": time.strftime("%Y-%m-%d %H:%M:%S")})
    state.calib = res
    state.calib_live = None
    return res


def run_threaded(state, link, factor, period_s, cycles, abort, done, root=None):
    """Worker-thread wrapper for the control window: uses the real link and the firmware clock."""

    def send(text):
        rep = link.cmd(text, check=False)
        if rep is None or not rep.ok:
            raise CalibError(f"'{text}' refused: {rep.text if rep else 'no reply'}")
        return rep

    def wait_fw(t_target, timeout=60.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            now = _fw_time(state)
            if now is not None and now >= t_target:
                return
            if abort.is_set():
                raise CalibError("aborted")
            time.sleep(0.01)
        raise CalibError("telemetry stopped during the calibration")

    try:
        res = run_setpoint_steps(state, send, wait_fw, factor, period_s, cycles, abort)
        res["saved"] = save_result(res, root)
        done(res, None)
    except Exception as exc:
        done(None, exc)


def save_result(res, root=None):
    """calib_NNNN.json (numbers) and calib_NNNN.png next to the scan data. Returns the json path."""
    from . import export as X
    root = Path(root) if root else X.DATA_ROOT
    day = root / time.strftime("%Y-%m-%d")
    day.mkdir(parents=True, exist_ok=True)
    n = 1
    while (day / f"calib_{n:04d}.json").exists():
        n += 1
    path = day / f"calib_{n:04d}.json"
    keep = {k: v for k, v in res.items() if k not in ("t", "z", "i", "switch_times", "points")}
    keep = {k: (float(v) if isinstance(v, (np.floating,)) else v) for k, v in keep.items()}
    tm, zm, lm = res.get("points", (np.array([]),) * 3)
    keep["half_periods"] = {"t": np.asarray(tm).tolist(), "z_V": np.asarray(zm).tolist(), "ln_I": np.asarray(lm).tolist()}
    keep["switch_times"] = np.asarray(res.get("switch_times", [])).tolist()
    path.write_text(json.dumps(keep, indent=1, default=float))
    try:
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        fig = Figure(figsize=(7, 5), constrained_layout=True)
        FigureCanvasAgg(fig)
        draw_result(fig, res)
        fig.savefig(path.with_suffix(".png"), dpi=100)
    except Exception as exc:
        print(f"calibration plot failed: {exc}")
    return path


def draw_result(fig, res):
    """Two panels. Top: Z against time with the fitted linear drift removed (so the steps caused by the setpoint
    changes are visible even when the drift is much larger than the steps), the low-setpoint halves shaded.
    Bottom: the mean Z of every half period against its mean ln|I|, with the fit. Both in mV relative to the mean."""
    fig.clear()
    ax1 = fig.add_subplot(211)
    ax2 = fig.add_subplot(212)
    t, z = np.asarray(res["t"], dtype=float), np.asarray(res["z"], dtype=float)
    sw = list(res["switch_times"]) + [res["t_end"]]
    t0 = float(t[0]) if len(t) else 0.0
    ok = bool(res.get("ok"))
    drift = float(res["drift_V_per_s"]) if ok else 0.0
    zd = z - drift * (t - t0)                              # relative time: no huge offset from the firmware clock
    ref = float(np.mean(zd)) if len(zd) else 0.0
    ax1.plot(t, (zd - ref) * 1e3, lw=0.8, color="tab:blue")
    for k in range(1, len(sw) - 1, 2):                  # the low-setpoint halves
        ax1.axvspan(sw[k], sw[k + 1], color="tab:orange", alpha=0.2)
    ax1.set_xlabel("firmware time (s)")
    ax1.set_ylabel("Z minus drift (mV)" if ok else "Z (mV, no fit)")
    ax1.grid(alpha=0.3)
    if ok:
        tm, zm, lm = (np.asarray(a, dtype=float) for a in res["points"])
        zc = zm - drift * (tm - t0) - ref
        ax2.plot(lm, zc * 1e3, "o", color="tab:blue")
        xs = np.array([lm.min(), lm.max()])
        g = float(res["g_V_per_ln"])
        ax2.plot(xs, (zc.mean() + g * (xs - lm.mean())) * 1e3, "-", color="k")
        ax2.set_xlabel("ln |I| (I in pA), mean of each half period")
        ax2.set_ylabel("Z minus drift (mV)")
        ax2.grid(alpha=0.3)
        ax1.set_title(f"kz = {res['kz_lo']:.1f} to {res['kz_hi']:.1f} nm/V (middle {res['kz_mid']:.1f})   "
                      f"{res['decades_per_V']:.1f} decades/V   drift {res['drift_V_per_s'] * 60:+.2f} V/min   "
                      f"error {100 * res['rel_err']:.0f} %", fontsize=9)
    else:
        ax2.text(0.02, 0.5, res.get("verdict", "no result"), transform=ax2.transAxes)
        ax1.set_title(res.get("verdict", "no result"), fontsize=9)


# ================================================================== approach speed test
def run_speed_test(state, send, wait_until, v_start, dz=1.5, factor=1.4, repeats=2, v_max=10.0, stop_frac=0.5,
                   abort=None, s_per_V=None):
    """Approach speed test (firmware 'speedtest <v> <dz>', one trial per command): starting at v_start, every speed
    twice, then factor x faster. Each trial retracts by dz, ramps back at v with the approach detection and closes
    the loop like the approach; the firmware reports the peak current over 50 ms after the detection.

    Stops at the first of: overshoot zeta = ln(peak / threshold) above stop_frac x ln(trip_factor / detect_frac), a
    saturated or over-range trial, a fault, v above v_max, or the tip no longer tunneling. Returns the analysis
    (analysis.analyze_speedtest) with the trials. Nothing is changed in the settings."""
    import math
    if state.sys_state != "TUNNELING" or state.status.get("fb") != "1":
        raise CalibError("the speed test needs TUNNELING with the loop closed")
    try:
        sp = float(state.status["setpoint_pA"])
        df = float(state.status["detect_frac"])
        tf = float(state.status["trip_factor"])
    except (KeyError, ValueError):
        raise CalibError("firmware status not known yet (wait a moment and retry)")
    margin = math.log(tf / df) if tf > 0 else math.log(20.0 / df)
    thr = df * sp
    state.speedtests = []                                 # a new run starts a new graph
    state.speedtest_result = None
    first = 0
    v = float(v_start)
    stop_reason = "v_max"
    while v <= v_max + 1e-9:
        over = False
        for _ in range(repeats):
            if abort is not None and abort.is_set():
                raise CalibError("aborted")
            if state.sys_state != "TUNNELING":
                stop_reason = f"state {state.sys_state}"
                break
            n0 = len(state.speedtests)
            state.speedtest_end = None
            send(f"speedtest {v:.4g} {dz:.4g}")
            if not wait_until(lambda: state.speedtest_end is not None, 30.0):
                raise CalibError("no end of the speed test trial (telemetry stopped?)")
            if len(state.speedtests) == n0:
                stop_reason = f"trial ended without a detection ({state.speedtest_end})"
                over = True
                break
            tr = state.speedtests[-1]
            if tr["sat"] or tr.get("pk_sat") or tr["end"] in ("overrange", "fault"):
                stop_reason = "saturated or over-range"
                over = True
                break
            if tr.get("ipk") is not None and math.log(max(tr["ipk"], thr) / thr) > stop_frac * margin:
                stop_reason = "overshoot reached the stop level"
                over = True
            wait_until(lambda: False, 0.3)                    # let the loop settle between trials
        if over or state.sys_state != "TUNNELING":
            if not over:
                stop_reason = f"state {state.sys_state}"
            break
        v *= factor
    trials = state.speedtests[first:]
    res = A.analyze_speedtest(trials, sp, df, tf, s_per_V=s_per_V, stop_frac=stop_frac)
    res.update({"trials": trials, "stop_reason": stop_reason, "setpoint_pA": sp, "detect_frac": df, "trip_factor": tf,
                "dz_V": dz, "factor": factor, "repeats": repeats, "v_start": v_start, "s_per_V": s_per_V,
                "when": time.strftime("%Y-%m-%d %H:%M:%S")})
    state.speedtest_result = res
    return res


# ================================================================== loop tuning test
def loop_tune_segment(t, i, sp_t, t_up, t_down):
    """Metrics of one gain setting from a raw stream: e = ln(|I| / setpoint(t)) with setpoint steps up at t_up and
    back down at t_down (each a time or a list of times, one per step pair). The responses of all up steps and of all
    down steps are averaged and low-passed (A.averaged_step), so the overshoot is not the largest noise sample.
    Returns rms (quiet part before the first step), overshoot (noise-corrected, mean of up and down), overshoot_raw,
    rise time, peak_ratio and the averaged responses (resp_t in s after the step, resp_up / resp_down in ln)."""
    t = np.asarray(t, dtype=float)
    i = np.asarray(i, dtype=float)
    ups = np.atleast_1d(np.asarray(t_up, dtype=float))
    downs = np.atleast_1d(np.asarray(t_down, dtype=float))
    e = np.log(np.maximum(np.abs(i), 0.05 * np.asarray(sp_t)) / np.asarray(sp_t))
    quiet = t < ups[0]
    out = {"rms": float(np.std(e[quiet])) if quiet.sum() > 10 else None,
           "peak_ratio": A.spectral_peak_ratio(t[quiet], e[quiet]) if quiet.sum() > 64 else None}
    window = 0.25
    if len(ups) and len(downs):
        window = max(0.05, min(0.25, float(np.min(downs - ups)) - 0.01))
    av_up = A.averaged_step(t, e, ups, -1, window=window)
    av_dn = A.averaged_step(t, e, downs, +1, window=window)
    ms = [a["metrics"] for a in (av_up, av_dn) if a is not None and a["metrics"] is not None]
    out["overshoot"] = float(np.mean([m["overshoot"] for m in ms])) if ms else None
    out["overshoot_raw"] = float(np.mean([m["overshoot_raw"] for m in ms])) if ms else None
    out["rise_s"] = float(np.nanmean([m["rise_s"] for m in ms])) if ms else None
    out["n_steps"] = int(min(len(ups), len(downs)))
    if av_up is not None:
        out["resp_t"] = av_up["tt"]
        out["resp_up"] = av_up["e"]
    if av_dn is not None:
        out["resp_down"] = av_dn["e"]
    out["n"] = int(len(t))
    return out


def run_loop_tune(state, send, wait_fw, mults=(0.25, 0.35, 0.5, 0.7, 1.0, 1.4, 2.0, 2.8, 4.0), ratio=2.0,
                  quiet_s=0.5, step_s=0.4, n_steps=3, run_all=False, abort=None, ms_of=None):
    """Loop tuning test in the logarithmic loop (its gain does not depend on the current). For each multiplier m of
    the present kp_log, ki_log: set the gains, stream every sample for quiet_s + n_steps x 2 step_s, then n_steps times
    step the setpoint up by ratio and back after step_s each. Measures the rms of ln(I/sp) in the quiet part, the
    spectral peak, and overshoot and rise time of the averaged steps (loop_tune_segment). Stops early on a trip, a
    spectral peak that grew, or a large overshoot at two gains in a row (A.tune_should_stop); with run_all only on a
    trip. The loop type, gains and setpoint are always restored. ms_of(kp_log, ki_log) -> the loop model's peak
    sensitivity, stored per run (ms_model) and used by the recommendation. Returns analyze_loop_tune's result."""
    if state.sys_state != "TUNNELING" or state.status.get("fb") != "1":
        raise CalibError("the loop tuning test needs TUNNELING with the loop closed")
    try:
        sp0 = float(state.status["setpoint_pA"])
        kp0 = float(state.status["kp_log"])
        ki0 = float(state.status["ki_log"])
        log0 = state.status.get("loop_log", "0") == "1"
        tf0 = float(state.status.get("trip_factor", P.PARAMS["trip_factor"][0]))
    except (KeyError, ValueError):
        raise CalibError("firmware status not known yet (wait a moment and retry)")
    runs = []
    state.loop_tune_result = None
    state.loop_tune_live = runs                           # the plot redraws after every gain setting
    state.loop_tune_meta = {"kp_log0": kp0, "ki_log0": ki0, "ratio": ratio, "setpoint_pA": sp0,
                            "n_steps": n_steps, "run_all": bool(run_all)}
    try:
        if not log0:
            send("param loop_log 1")                          # bumpless in the firmware
        if tf0 > 0:
            send(f"param trip_factor {max(tf0, 3.0 * ratio):g}")
        for m in mults:
            if abort is not None and abort.is_set():
                raise CalibError("aborted")
            if state.sys_state != "TUNNELING":
                runs.append({"mult": m, "tripped": True, "rms": None})
                break
            send(f"param kp_log {kp0 * m:.6g}")
            send(f"param ki_log {ki0 * m:.6g}")
            t_set = state.param_events[-1][0] if state.param_events else 0.0
            wait_fw(t_set + 0.3)
            n_spec = len(state.spectra)
            send(f"stream {quiet_s + 2 * n_steps * step_s + 0.1:.2f}")
            t0 = state._caps.get("stream", {}).get("start", {}).get("t")
            if t0 is None:
                t0 = t_set + 0.3
            wait_fw(t0 + quiet_s)
            t_ups, t_downs = [], []
            for _k in range(n_steps):
                send(f"param setpoint_pA {sp0 * ratio:g}")
                t_ups.append(state.param_events[-1][0])
                wait_fw(t_ups[-1] + step_s)
                send(f"param setpoint_pA {sp0:g}")
                t_downs.append(state.param_events[-1][0])
                wait_fw(t_downs[-1] + step_s)
            t_up, t_down = t_ups[0], t_downs[-1]
            for _ in range(50):                               # the stream ends and its samples arrive (firmware time)
                if len(state.spectra) > n_spec:
                    break
                wait_fw(_fw_time(state) + 0.1)
            if state.sys_state != "TUNNELING" or len(state.spectra) == n_spec:
                runs.append({"mult": m, "tripped": True, "rms": None})
                break
            d = state.spectra[-1]
            tt = np.asarray(d["t"])
            high = np.zeros(len(tt), dtype=bool)
            for a_, b_ in zip(t_ups, t_downs):
                high |= (tt >= a_) & (tt < b_)
            sp_t = np.where(high, sp0 * ratio, sp0)
            r = loop_tune_segment(d["t"], d["i"], sp_t, t_ups, t_downs)
            r.update({"mult": m, "kp_log": kp0 * m, "ki_log": ki0 * m, "t": d["t"], "i": d["i"], "z": d["z"],
                      "t_up": t_up, "t_down": t_down, "t_ups": t_ups, "t_downs": t_downs})
            if ms_of is not None:
                try:
                    r["ms_model"] = float(ms_of(kp0 * m, ki0 * m))
                except Exception:
                    pass
            runs.append(r)
            if A.tune_should_stop(runs, run_all):
                break
    finally:
        for text in ([f"param setpoint_pA {sp0:g}", f"param kp_log {kp0:.6g}", f"param ki_log {ki0:.6g}"] +
                     ([] if log0 else ["param loop_log 0"]) + ([f"param trip_factor {tf0:g}"] if tf0 > 0 else [])):
            try:
                send(text)
            except Exception:
                pass
    res = A.analyze_loop_tune(runs)
    res.update({"runs": runs, "kp_log0": kp0, "ki_log0": ki0, "ratio": ratio, "setpoint_pA": sp0,
                "n_steps": n_steps, "run_all": bool(run_all), "when": time.strftime("%Y-%m-%d %H:%M:%S")})
    if res.get("ok"):
        res["kp_log"] = kp0 * res["mult"]
        res["ki_log"] = ki0 * res["mult"]
    state.loop_tune_result = res
    return res


def threaded(fn, state, link, abort, done, *args, **kw):
    """Run one of the tests above from a worker thread with the real link and the firmware clock."""

    def send(text):
        rep = link.cmd(text, check=False)
        if rep is None or not rep.ok:
            raise CalibError(f"'{text}' refused: {rep.text if rep else 'no reply'}")
        return rep

    def wait_fw(t_target, timeout=60.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            now = _fw_time(state)
            if now is not None and now >= t_target:
                return
            if abort.is_set():
                raise CalibError("aborted")
            time.sleep(0.01)
        raise CalibError("telemetry stopped during the test")

    def wait_until(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if cond():
                return True
            if abort.is_set():
                raise CalibError("aborted")
            time.sleep(0.02)
        return False

    try:
        if fn is run_speed_test:
            res = fn(state, send, wait_until, *args, abort=abort, **kw)
        else:
            res = fn(state, send, wait_fw, *args, abort=abort, **kw)
        done(res, None)
    except Exception as exc:
        done(None, exc)

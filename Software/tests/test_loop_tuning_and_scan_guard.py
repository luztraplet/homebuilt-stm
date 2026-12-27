"""Loop tuning test (averaged steps, noise-corrected overshoot, no stop after the first gain), the approach settle check, the scan end
reason and the edge guard."""

import math

import numpy as np

from stm import analysis as A
from stm import calib as C


def _noisy_steps(rms, n_steps=3, ratio=2.0, tau=0.004, period=None, fs=1700.0, quiet=0.5, step=0.4, seed=1):
    """ln(I/sp) of a loop answering setpoint steps: first order (time constant tau), or with a period an
    underdamped response exp(-t/tau) cos(2 pi t / period) (overshoot exp(-period / 2 tau)), plus white noise of the
    given rms per sample. Returns t, e and the step times."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, quiet + 2 * n_steps * step, 1.0 / fs)
    ups = [quiet + 2 * k * step for k in range(n_steps)]
    downs = [u + step for u in ups]
    jump = math.log(ratio)
    e = np.zeros_like(t)
    for ts, sign in [(u, -1) for u in ups] + [(d, +1) for d in downs]:
        dt = t - ts
        m = (dt >= 0) & (dt < step)
        resp = np.exp(-dt[m] / tau)
        if period:
            resp = resp * np.cos(2 * math.pi * dt[m] / period)
        e[m] += sign * jump * resp
    return t, e + rng.normal(0.0, rms, len(t)), ups, downs


def test_noise_alone_does_not_read_as_ringing():
    # rms 0.05-0.07 ln per sample, a clean loop: the raw maximum alone reads as about 30 % "overshoot"
    t, e, ups, downs = _noisy_steps(0.065, n_steps=1, ratio=1.5)
    raw = A.step_metrics(t, e, ups[0], -1)
    assert raw["overshoot"] > 0.2, raw                        # raw maximum: noise reads as overshoot
    sp = np.ones_like(t)
    i = np.exp(e)
    r = C.loop_tune_segment(t, i, sp, ups, downs)
    assert r["overshoot"] < 0.1, r
    # three averaged steps of 2x
    t, e, ups, downs = _noisy_steps(0.065, n_steps=3, ratio=2.0)
    r3 = C.loop_tune_segment(t, np.exp(e), np.ones_like(t), ups, downs)
    assert r3["overshoot"] < 0.05 and r3["overshoot_raw"] < raw["overshoot"], r3
    assert r3["n_steps"] == 3 and len(r3["resp_t"]) == len(r3["resp_up"])
    assert not A.is_ringing({"overshoot": r3["overshoot"], "peak_ratio": r3["peak_ratio"]}, r3["peak_ratio"])


def test_a_real_overshoot_is_still_measured():
    t, e, ups, downs = _noisy_steps(0.02, n_steps=3, ratio=2.0, tau=0.01, period=0.02)   # 37 % overshoot
    r = C.loop_tune_segment(t, np.exp(e), np.ones_like(t), ups, downs)
    assert 0.25 < r["overshoot"] < 0.45, r


def test_the_test_never_stops_on_the_first_gain_and_run_all_only_on_a_trip():
    noisy = {"mult": 0.25, "overshoot": 0.9, "peak_ratio": 2.0}
    assert not A.tune_should_stop([noisy])
    assert A.tune_should_stop([noisy, {"mult": 0.35, "overshoot": 0.8, "peak_ratio": 2.0}])
    assert not A.tune_should_stop([noisy, {"mult": 0.35, "overshoot": 0.3, "peak_ratio": 2.0}])
    assert A.tune_should_stop([noisy, {"mult": 0.35, "overshoot": 0.1, "peak_ratio": 12.0}])     # spectral ringing
    assert not A.tune_should_stop([noisy, {"mult": 0.35, "overshoot": 0.8, "peak_ratio": 12.0}], run_all=True)
    assert A.tune_should_stop([noisy, {"mult": 0.35, "tripped": True, "rms": None}], run_all=True)


# ---------------------------------------------------------------------------------- approach settle check
def test_approach_settles_on_a_noisy_current_and_reports_the_statistics():
    from test_sim import Rig
    r = Rig(gap_nm=250.0)
    r.core.rel_noise = 0.15            # single samples leave the +-30 % band often (a check on raw samples would never pass)
    r.start()
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling or r.state.approach_end is not None, 200)
    assert r.state.tunneling, r.state.approach_end
    st = r.events("settle")
    assert st, "no settle statistics"
    d = st[-1][2]
    assert float(d["in_frac"]) < 0.99 and float(d["rms_ln"]) > 0.1, d


# ---------------------------------------------------------------------------------- scans: end reason, edge guard
def _scan_rig(d):
    from test_sim import Rig
    r = Rig(gap_nm=250.0, autosave=True, data_root=d)
    r.tunnel()
    for k, v in (("scan_nx", 24), ("scan_ny", 6), ("scan_size_V", 0.4), ("scan_x0_V", 0.13), ("line_time_s", 0.05)):
        assert r.cmd(f"param {k} {v}").ok
    return r


def _scan_json(r):
    import json
    from pathlib import Path
    return json.loads((Path(r.state.last_scan_dir) / "scan.json").read_text())


def test_the_edge_guard_holds_the_raster_instead_of_tripping():
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        r = _scan_rig(d)
        # a fast line across the 0.3 nm step: the guard (1.5 x setpoint) holds, the scan completes
        assert r.cmd("param scan_guard_factor 1.5").ok and r.cmd("param scan_guard_ms 2000").ok
        assert r.cmd("scan").ok
        assert r.run_until(lambda: r.state.scan.finished, 120)
        sc = r.state.scan
        assert not sc.partial and sc.end_reason == "done" and sc.holds > 0, (sc.end_reason, sc.holds)
        assert _scan_json(r)["end_reason"] == "done"


def test_a_scan_that_faults_records_why_and_where():
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        r = _scan_rig(d)
        # slow loop: at the step the current stays high, so a hold cannot end within scan_guard_ms: fault (guard)
        assert r.cmd("param scan_mode 1").ok and r.cmd("param scan_loop_scale 0.02").ok
        assert r.cmd("param scan_guard_factor 1.5").ok and r.cmd("param scan_guard_ms 10").ok
        assert r.cmd("scan").ok
        assert r.run_until(lambda: r.state.scan.finished, 120)
        sc = r.state.scan
        assert sc.partial and sc.end_reason == "guard", sc.end_reason
        js = _scan_json(r)
        assert js["end_reason"] == "guard" and "line" in js and "px" in js and js["i"] > 0, js
        assert r.state.sys_state == "FAULT"

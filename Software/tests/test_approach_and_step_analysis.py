"""Approach and step test analysis: the speed test
recommendation and retract distance, the full retract before reversals, the step test analysis (forward and reverse
apart, no free drift, linear part only), and the I-V sweep with Z drift feed-forward and the reference-current stop."""

import math

import numpy as np

from stm import analysis as A
from stm import calib as C
from stm import protocol as P
from test_sim import Rig


# ---------------------------------------------------------------------------------- 1, 2: approach speed test
def test_speed_test_never_recommends_the_speed_that_reached_the_stop_level():
    # one trial at the fastest speed (5.7 V/s) passed the stop level, so that speed must not be recommended
    thr, margin = 500.0, math.log(30 / 0.5)
    trials = []
    for v, zeta in ((1.0, 0.4), (1.0, 0.45), (1.4, 0.6), (1.4, 0.55), (2.0, 0.8), (2.0, 0.85), (2.9, 1.1),
                    (2.9, 1.2), (4.1, 1.5), (4.1, 1.6), (5.7, 1.7), (5.7, 0.5 * margin + 0.2)):
        trials.append({"v": v, "ipk": thr * math.exp(zeta), "sat": 0, "pk_sat": 0, "end": "done"})
    res = A.analyze_speedtest(trials, 1000.0, 0.5, 30.0, stop_frac=0.5)
    assert res["ok"] and res["v_stop_min"] == 5.7
    assert res["v_recommended_Vps"] <= 0.5 * 5.7 + 1e-9, res["v_recommended_Vps"]
    # with no trial at the stop level, still never the highest speed tried
    res2 = A.analyze_speedtest(trials[:-2], 1000.0, 0.5, 30.0)
    assert res2["v_stop_min"] is None and res2["v_recommended_Vps"] <= 2.9 + 1e-9


def test_speed_test_default_retract_distance():
    import inspect
    assert inspect.signature(C.run_speed_test).parameters["dz"].default >= 1.5


# ---------------------------------------------------------------------------------- 3: full retract before reversals
def test_manual_reverse_step_retracts_fully_even_with_step_hold_z0():
    r = Rig(gap_nm=900.0)
    r.start()
    r.cmd("param step_hold_z0 1")
    zmax = r.core.zmax()
    assert r.cmd("step -1").ok
    assert r.core.zt == zmax                                     # reverse: full retract
    assert r.run_until(lambda: r.core.move is None and not r.core.pending_steps and r.core.dir == -1, 10)
    assert r.cmd("step 1").ok
    assert r.core.zt == zmax                                     # forward after a reverse move: a reversal too
    assert r.run_until(lambda: r.core.move is None and not r.core.pending_steps and r.core.dir == +1, 10)
    assert r.cmd("step 1").ok
    assert r.core.zt == 0.0                                      # forward after forward: step_hold_z0 applies


def test_centred_approach_retracts_fully_before_the_first_step_after_a_reverse_move():
    r = Rig(gap_nm=700.0)
    r.start()
    for k, v in (("approach_center", 1), ("approach_mid_V", 0), ("approach_span_V", 16)):
        r.cmd(f"param {k} {v}")
    r.core.dir = -1                                              # the stepper last moved backwards
    assert r.cmd("approach").ok
    zs = []
    while not (r.state.tunneling or r.state.approach_end):
        r.run(0.25)
        zs.extend(r.state.snapshot(200)[:, 5])
        assert len(zs) < 10_000_000
    assert r.state.tunneling, r.state.approach_end
    zs = np.array(zs)
    assert zs.max() > r.core.zmax() - 0.1                         # the first step: full retract
    steps = int(r.events("approach_end")[-1][2]["steps"])
    assert steps >= 2                                            # later steps again within the window
    assert -8.3 < r.state.detected["z"] < 8.0


# ---------------------------------------------------------------------------------- 4: step test analysis
STEPCAL_HOPG = [                                         # stepcal_0001: (k, dir, zc, t)
    (0, "r", 3.57113, 3327.588), (1, "r", 5.68187, 3329.087), (2, "r", 6.00973, 3330.482), (3, "r", 7.55994, 3331.486),
    (4, "r", 7.19531, 3332.565), (5, "r", 6.4291, 3333.84), (6, "r", 6.41012, 3335.128), (7, "r", 5.71024, 3336.591),
    (8, "r", 5.04892, 3338.226), (9, "r", 2.26331, 3340.565), (10, "r", -0.93119, 3343.73), (11, "r", -4.21486, 3347.748),
    (12, "r", -7.783, 3352.691), (13, "r", None, 3358.224)] + \
    [(k, "f", None, 3358.224 + 5.555 * k) for k in range(1, 8)] + [
    (8, "f", -8.37108, 3402.257), (9, "f", -5.56048, 3406.686), (10, "f", -2.97391, 3410.44),
    (11, "f", -0.43285, 3413.533), (12, "f", 2.2345, 3415.933), (13, "f", 4.8735, 3417.647)]


def test_step_test_fits_forward_and_reverse_apart_on_a_measured_run():
    pts = [{"k": k, "dir": d, "zc": z, "t": t} for k, d, z, t in STEPCAL_HOPG]
    res = A.analyze_step_test(pts, step_nm=200.0)
    # by hand: forward 2.65 V per unit (+-4 %), reverse about 3.3 V; a free drift term would give 3.8 V, 52 nm/V
    assert res["ok"] and res["kz_source"] == "forward"
    assert abs(res["step_fwd_V"] - 2.65) < 0.08 and abs(res["step_V"] - res["step_fwd_V"]) < 1e-12
    assert 3.0 < res["step_rev_V"] < 3.45
    assert 70 < res["kz_nm_per_V"] < 80 and res["kz_rel_uncert"] < 0.05
    assert res["fwd"]["n"] == 6 and res["rev"]["k_first"] >= 8          # the backlash region is not in the fit
    assert not res["drift_corrected"] and "drift" not in res.get("rev", {})
    # the drift measured by the loop before the test is subtracted, not fitted
    res_d = A.analyze_step_test(pts, step_nm=200.0, drift_V_per_s=0.25 / 60)
    assert res_d["drift_corrected"] and res_d["drift_V_per_s"] == 0.25 / 60
    assert abs(res_d["step_fwd_V"] - res["step_fwd_V"]) < 0.05
    assert "forward" in A.step_test_text(res) and "reverse" in A.step_test_text(res)


def test_step_test_with_only_reverse_data_is_not_a_forward_result():
    pts = [{"k": k, "dir": d, "zc": z, "t": t} for k, d, z, t in STEPCAL_HOPG if d == "r"]
    res = A.analyze_step_test(pts, step_nm=200.0)
    assert res["ok"] and res["kz_source"] == "reverse" and "reverse only" in res["verdict"]


# ---------------------------------------------------------------------------------- 5: I-V with drift feed-forward
def _iv_rig(drift_nm_per_s):
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.core.drift = drift_nm_per_s                               # negative: the gap closes
    r.run(25.0)
    arr = r.state.snapshot(4000)
    return r, A.drift_rate(arr[:, 0], arr[:, 5], 20.0)


def test_iv_with_drift_feed_forward_keeps_the_gap():
    r, drift = _iv_rig(-0.05)
    assert drift is not None and drift > 0                       # the loop retracts while the gap closes
    assert r.cmd(f"iv -0.4 0.4 2 {drift:.6f}").ok
    assert r.run_until(lambda: len(r.state.ivs) == 1, 60)
    d = r.state.ivs[0]
    assert d["end"]["reason"] == "done" and int(d["end"]["returned"]) == 1, d["end"]
    assert abs(float(d["start"]["zff"]) - drift) < 1e-5
    assert d["refs"] and all(1 / 3 < ref["ratio"] < 3 for ref in d["refs"]), d["refs"]
    assert d["z"][-1] > d["z"][0] + 0.5 * drift * (d["t"][-1] - d["t"][0])     # Z moved with the drift


def test_iv_without_feed_forward_stops_when_the_reference_current_moves():
    r, drift = _iv_rig(-0.05)
    assert r.cmd("iv -0.4 0.4 2").ok                             # Z held: the gap closes during the sweep
    assert r.run_until(lambda: len(r.state.ivs) == 1, 60)
    d = r.state.ivs[0]
    assert d["end"]["reason"] in ("ref", "trip"), d["end"]
    if d["end"]["reason"] == "ref":
        assert d["refs"][-1]["ratio"] > 3
    r.run(2.0)
    assert r.core.state in ("TUNNELING", "IDLE")
    if int(d["end"]["returned"]) == 0 and float(d["end"]["i_end"]) > r.core.trip_level():
        assert r.core.zcmd > r.core.zmax() - 0.1                  # too close at the end: retracted, not held


def test_iv_feed_forward_limits_and_parameter():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    rep = r.cmd("iv -0.4 0.4 2 0.5")
    assert not rep.ok and "zff" in rep.text
    assert "iv_ref_factor" in P.PARAMS and P.PARAMS["iv_ref_factor"][0] == 3.0

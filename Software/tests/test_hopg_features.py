"""Simulator tests in virtual time and tests of the pure analysis and model functions:
centred approach window, detection debounce and back-off, overshoot report, approach speed test, step size test,
scan modes (slow loop, Z held), backward pass, repeat line, tilt feed-forward, DAC dither, I-V cycles and the
I-V analysis, line metrics, the model and the coverage planner, the alarm rule."""

import math

import numpy as np

from stm import alarm as AL
from stm import analysis as A
from stm import model as M
from stm import protocol as P
from stm import sim as S
from test_sim import Rig


# ---------------------------------------------------------------------------------- protocol
def test_pixel_lines_with_and_without_direction():
    assert P.parse_line("P 3 7 0.12345 101.50 1") == P.Pixel(3, 7, 0.12345, 101.5, 1)
    assert P.parse_line("P 3 7 0.12345 101.50") == P.Pixel(3, 7, 0.12345, 101.5, 0)      # protocol 1: forward
    assert P.parse_line(P.fmt_P(1, 2, 0.5, 3.0, 1)).dir == 1
    assert P.parse_line("P 1 2 3") is None


def test_status_reports_peak_current_and_protocol():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.cmd("?")
    st = r.state.status
    assert st["proto"] == str(P.FW_PROTO) and float(st["ipk"]) > 50.0 and "isr_us" in st
    r.cmd("?")
    assert float(r.state.status["ipk"]) < 2 * 100.0          # reset on read: only the last moment of tunneling
    assert r.state.imax["i_pA"] > 100.0                        # the session maximum keeps the highest


# ---------------------------------------------------------------------------------- approach
def test_centred_approach_stays_inside_its_window():
    r = Rig(gap_nm=700.0)
    r.start()
    r.cmd("param approach_center 1")
    r.cmd("param approach_mid_V 0")
    r.cmd("param approach_span_V 16")
    assert r.cmd("approach").ok
    zs = []
    while not (r.state.tunneling or r.state.approach_end):
        r.run(0.25)
        zs.extend(r.state.snapshot(200)[:, 5])
        assert len(zs) < 10_000_000
    assert r.state.tunneling, r.state.approach_end
    zs = np.array(zs)
    assert zs.max() < 8.0 + 0.05 and zs.min() > -8.0 - 0.3, (zs.min(), zs.max())    # never retracted to +10 V
    assert -8.3 < r.state.detected["z"] < 8.0


def test_centred_window_outside_the_range_is_refused():
    r = Rig()
    r.start()
    r.cmd("param approach_center 1")
    r.cmd("param approach_mid_V 5")
    r.cmd("param approach_span_V 12")
    rep = r.cmd("approach")
    assert not rep.ok and "window" in rep.text


def test_detection_backoff_lowers_the_overshoot():
    peaks = []
    for backoff in (0.0, 0.004):
        r = Rig(gap_nm=250.0)
        r.cmd("param approach_speed_Vps 2")
        r.cmd(f"param detect_backoff_V {backoff}")
        r.tunnel()
        peaks.append(float(r.events("det_peak")[-1][2]["i"]))
    assert peaks[1] < peaks[0], peaks


def test_fewer_detection_samples_detect_earlier():
    zd = []
    for n in (3, 1):
        r = Rig(gap_nm=250.0)
        r.cmd("param approach_speed_Vps 2")
        r.cmd(f"param detect_n {n}")
        r.tunnel()
        zd.append(r.state.detected["z"])
    assert zd[1] > zd[0]                     # detected higher (less extended): less overshoot


# ---------------------------------------------------------------------------------- speed test (firmware part)
def test_speedtest_command_one_trial_and_refusals():
    r = Rig(gap_nm=250.0)
    r.start()
    assert not r.cmd("speedtest 1").ok                         # not tunneling
    r.cmd("approach")
    assert r.run_until(lambda: r.state.tunneling, 200)
    r.run(1.0)
    assert not r.cmd("speedtest 50").ok and not r.cmd("speedtest 1 5").ok
    assert r.cmd("speedtest 1.0 0.2").ok
    assert r.state.sys_state == "CALIB" or r.core.state == "CALIB"
    assert r.run_until(lambda: r.state.speedtest_end is not None, 30)
    tr = r.state.speedtests[-1]
    assert r.state.speedtest_end == "done" and tr["ipk"] is not None and tr["ipk"] >= tr["i_det"] - 1e-6
    assert abs(tr["zd"] - tr["z0"]) < 0.05                     # the surface is where the loop held it
    r.run(0.5)
    assert r.core.state == "TUNNELING" and r.core.fb


def test_speed_test_analysis_finds_slope_and_recommendation():
    trials = [{"v": v, "ipk": 50.0 * math.exp(0.1 + 1.2 * v), "sat": 0, "pk_sat": 0, "end": "done"} for v in (0.5, 0.7, 1.0, 1.4)]
    res = A.analyze_speedtest(trials, 100.0, 0.5, 10.0, s_per_V=460.0)
    assert res["ok"] and abs(res["slope_ln_per_Vps"] - 1.2) < 1e-6 and abs(res["t_lat_s"] - 1.2 / 460) < 1e-9
    margin = math.log(10 / 0.5)
    assert abs(res["v_trip_Vps"] - (margin - 0.1) / 1.2) < 1e-6
    assert res["v_recommended_Vps"] <= (0.5 * margin - 0.1) / 1.2 + 1e-9
    # a saturated trial caps the recommendation at half its speed
    trials.append({"v": 1.0, "ipk": None, "sat": 1, "pk_sat": 1, "end": "overrange"})
    assert A.analyze_speedtest(trials, 100.0, 0.5, 10.0)["v_recommended_Vps"] <= 0.5 + 1e-9


# ---------------------------------------------------------------------------------- scans
def _scan(r, **params):
    for k, v in {"scan_nx": 16, "scan_ny": 6, "scan_size_V": 0.4, "line_time_s": 0.3, **params}.items():
        assert r.cmd(f"param {k} {v}").ok, k
    assert r.cmd("scan").ok
    assert r.run_until(lambda: r.state.scan is not None and r.state.scan.finished, 120)
    return r.state.scan


def test_backward_pass_is_the_same_line_and_y_moves_between_lines():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    sc = _scan(r)
    assert np.isfinite(sc.z_b).all()
    m = A.line_metrics(sc.z, sc.z_b)
    assert m["median_r2_fb"] > 0.5, m["median_r2_fb"]          # static surface: both passes agree
    assert abs(m["median_lag_px"]) <= 2
    yz = [e for e in r.events("line_done")]
    assert len(yz) == 6


def test_repeat_line_scans_the_same_y():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    sc = _scan(r, scan_raster=1)
    # every line is the same line: the rows agree with each other (surface with structure along x)
    m = A.line_metrics(sc.z, sc.z_b)
    assert np.nanmedian(m["r2_prev"]) > 0.8
    assert abs(r.core.ycmd - 0.0) < 1e-6 or r.core.scan is None
    assert sc.raster == 1 and sc.repeat


def _timed_scan(r, **params):
    t0 = r.core.t
    sc = _scan(r, **params)
    return sc, r.core.t - t0


def test_serpentine_fills_every_line_once_in_half_the_time():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    fb, t_fb = _timed_scan(r)
    sp, t_sp = _timed_scan(r, scan_raster=2)
    assert sp.raster == 2 and np.isfinite(sp.z).all() and np.isnan(sp.z_b).all()
    _, _, start = r.events("scan_start")[-1]
    assert start["raster"] == "2" and start["bwd"] == "0"
    assert t_sp < t_fb - 0.8 * 6 * 0.3, (t_sp, t_fb)               # one pass per line instead of two
    # odd lines run backwards but land in forward pixel order: neighbouring lines agree on a static surface
    m = A.line_metrics(sp.z, sp.z_b)
    assert np.nanmedian(m["r2_prev"]) > 0.5, m["r2_prev"]


def test_fast_flyback_records_forward_only_and_returns_quickly():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    sc, t = _timed_scan(r, scan_raster=3, scan_flyback_factor=5)
    assert np.isfinite(sc.z).all() and np.isnan(sc.z_b).all()
    assert len(r.events("line_done")) >= 6
    lines = 6 * 0.3 * (1 + 1 / 5)
    assert lines < t < lines + 2.5, t                              # + the move to the corner and the 1 s settle
    assert P.SCAN_RASTERS[3].startswith("3")


def test_raised_cosine_has_no_velocity_jump():
    f = np.linspace(0.0, 1.0, 2001)
    s = np.array([S.SimCore.rcos(x) for x in f])
    v = np.diff(s) / np.diff(f)
    assert s[0] == 0.0 and s[-1] == 1.0
    assert v[0] < 0.01 and v[-1] < 0.01 and abs(v.max() - math.pi / 2) < 0.01


def test_image_time_follows_the_raster():
    p = {"line_time_s": 1.0, "scan_ny": 100, "scan_flyback_factor": 4}
    assert M.image_time_s({**p, "scan_raster": 0}) == 2 * 100 * 1.05
    assert M.image_time_s({**p, "scan_raster": 2}) == 100 * 1.05
    assert abs(M.image_time_s({**p, "scan_raster": 3}) - 125.0) < 1e-9


def test_slow_loop_scan_shows_the_surface_in_the_current():
    """Constant current, then the slow loop with the tilt of the first image fed forward (without it the slow loop
    cannot follow the tilt of this surface and the trip retracts: that is what the feed-forward is for)."""
    r = Rig(gap_nm=250.0)
    r.tunnel()
    area = {"scan_size_V": 0.2, "scan_x0_V": -0.05, "scan_y0_V": -0.1}    # away from the 0.3 nm step of the sim surface
    cc = _scan(r, **area)
    i_std_cc = np.nanstd(cc.i - np.nanmean(cc.i, axis=1, keepdims=True))
    fit = A.fit_tilt(cc.z, cc.size_V)
    r.cmd(f"param scan_tilt_x {fit['tilt_x']:.6f}")
    r.cmd(f"param scan_tilt_y {fit['tilt_y']:.6f}")
    sl = _scan(r, scan_mode=1, scan_loop_scale=0.02, **area)
    assert not sl.partial
    i_std_slow = np.nanstd(sl.i - np.nanmean(sl.i, axis=1, keepdims=True))
    # Z hardly moves (the plane is fed forward, the loop is 50x slower), so the structure moves into the current
    z_cc = np.nanstd(A.level_plane(cc.z))
    z_sl = np.nanstd(A.level_plane(sl.z))
    assert sl.mode == 1 and z_sl < 0.5 * z_cc and i_std_slow > i_std_cc, (z_cc, z_sl, i_std_cc, i_std_slow)
    assert r.core.state == "TUNNELING" and r.core.fb                  # the normal loop is back afterwards


def test_z_held_scan_without_tunneling_and_its_protection():
    r = Rig(gap_nm=250.0)
    r.start()
    r.cmd("retract")
    r.run(1.0)
    sc = _scan(r, scan_mode=2)
    assert sc.mode == 2 and not sc.partial and r.core.state == "IDLE"
    assert abs(np.nanmean(sc.i)) < 10.0                                # retracted: noise only
    # held close to the surface while the surface rises: the trip protection retracts
    r2 = Rig(gap_nm=250.0)
    r2.tunnel()
    r2.cmd("param scan_mode 2")
    r2.cmd("param scan_ny 30")
    r2.cmd("param line_time_s 0.5")
    assert r2.cmd("scan").ok
    r2.run(0.5)
    r2.core.G -= 0.5                                                   # the gap closes by 0.5 nm
    assert r2.run_until(lambda: r2.core.state == "FAULT", 20)
    assert r2.events("fault")


def test_tilt_feed_forward_flattens_a_tilted_scan_and_does_not_step_z():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    sc = _scan(r)
    fit = A.fit_tilt(sc.z, sc.size_V)
    assert fit is not None and abs(fit["tilt_x"]) > 0.005
    z_before = r.core.zcmd
    r.cmd(f"param scan_tilt_x {fit['tilt_x']:.6f}")
    r.cmd(f"param scan_tilt_y {fit['tilt_y']:.6f}")
    assert r.cmd("scan").ok
    r.run(0.01)
    assert abs(r.core.zcmd - z_before) < 0.01                          # no step when the feed-forward comes on
    assert r.run_until(lambda: r.state.scan.finished, 120)
    assert r.core.zff == 0.0


def test_constant_current_image_shows_the_surface_tilt_whatever_feed_forward_is_on():
    """The pixels hold the total Z (loop + feed-forward). In constant current the loop makes that follow the surface, so
    the plane of the image does not depend on the feed-forward: Tilt from last scan must replace the previous value, not add
    to it (adding walks the tilt off to the limit)."""
    r = Rig(gap_nm=250.0)
    r.tunnel()
    area = {"scan_size_V": 0.2}                      # small: the sim tip sits near -8.9 V, the corners need Z headroom
    fit0 = A.fit_tilt(_scan(r, **area).z, r.state.scan.size_V)
    wrong_x, wrong_y = fit0["tilt_x"] + 0.15, fit0["tilt_y"] - 0.1     # a feed-forward that is clearly wrong
    assert r.cmd(f"param scan_tilt_x {wrong_x:.6f}").ok and r.cmd(f"param scan_tilt_y {wrong_y:.6f}").ok
    fit1 = A.fit_tilt(_scan(r, **area).z, r.state.scan.size_V)
    assert abs(fit1["tilt_x"] - fit0["tilt_x"]) < 0.03, (fit0, fit1)  # the surface, not surface + feed-forward
    assert abs(fit1["tilt_y"] - fit0["tilt_y"]) < 0.03, (fit0, fit1)


def test_scan_figures_from_simulated_data(tmp_dir=None):
    import tempfile
    from pathlib import Path
    from stm import export as X
    r = Rig(gap_nm=250.0)
    r.tunnel()
    sc = _scan(r, scan_nx=24, scan_ny=12)
    with tempfile.TemporaryDirectory() as d:
        X.save_scan_figures(d, "scan_test", sc.z, sc.i, sc.z_b, sc.i_b, sc.size_V, sc.params, 1.0, 30.0, 30.0)
        names = {p.name for p in Path(d).iterdir()}
        assert {"scan_test_lowpass.png", "scan_test_lowpass_bwd.png", "scan_test_fwd_bwd.png"} <= names


# ---------------------------------------------------------------------------------- dither
def test_dither_removes_the_dac_quantisation_in_the_loop():
    rms = []
    for dither in (1, 8):                                  # dac_sd_div: 1 = off, 8 = 1/8 of a step
        r = Rig(gap_nm=250.0, kz=86.0)                     # s = 1400 /V: one DAC step is a 54 % current step
        r.cmd("param approach_speed_Vps 0.2")
        r.cmd("param loop_log 1")
        kp, ki = A.suggest_gains_log(S.DECAY_PER_NM * 86.0)
        r.cmd(f"param kp_log {kp}")
        r.cmd(f"param ki_log {ki}")
        r.cmd(f"param dac_sd_div {dither}")
        r.core.rng = np.random.default_rng(5)
        r.start()
        r.cmd("approach")
        r.run_until(lambda: r.state.tunneling or r.state.approach_end, 300)
        r.run(1.0)
        assert r.cmd("stream 1").ok
        assert r.run_until(lambda: len(r.state.spectra) == 1, 20)
        d = r.state.spectra[-1]
        rms.append(float(np.std(np.log(np.abs(d["i"]) / 100.0))))
    assert rms[1] < 0.7 * rms[0], rms


# ---------------------------------------------------------------------------------- I-V
def test_iv_cycles_and_the_drift_corrected_analysis():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.run(3.0)
    r.cmd("param iv_cycles 3")
    assert r.cmd("iv -0.4 0.4 0.8").ok
    assert r.run_until(lambda: len(r.state.ivs) == 1, 60)
    d = r.state.ivs[0]
    assert sum(1 for leg in d["legs"] if leg["dir"] == "up") == 3
    res = A.analyze_iv_v2(d["t"], d["i"], d["legs"])
    tau_true = S.BIAS_TAU
    assert res["ok"] and abs(res["tau_s"] - tau_true) < 0.06, (res["tau_s"], tau_true)
    assert res["verdict"].startswith("tunnel")


def test_iv_analysis_removes_a_known_drift():
    # synthetic: tunnel-like I(V) through a 0.18 s low pass, the gap drifting closer (I grows 3x over the sweep)
    t = np.arange(0, 8.0, 1 / 1689.0)
    legs = [{"t": 0.0, "dir": "up", "b": -0.4, "rate": 0.4}, {"t": 2.0, "dir": "down", "b": 0.4, "rate": -0.4},
            {"t": 4.0, "dir": "up", "b": -0.4, "rate": 0.4}, {"t": 6.0, "dir": "down", "b": 0.4, "rate": -0.4},
            {"t": 8.0, "dir": "end", "b": -0.4, "rate": 0.0}]
    v_cmd, v_eff, _ = A.iv_bias(t, legs, lpf_hz=1 / (2 * np.pi * 0.18))
    i0 = 500.0 * v_eff * (1 + (v_eff / 0.7) ** 2)
    s, drift = 460.0, -0.0003                                      # Z falling 0.3 mV/s: the gap closes
    i = i0 * np.exp(-s * drift * (t - 4.0))
    raw = A.analyze_iv_v2(t, i, legs)
    fixed = A.analyze_iv_v2(t, i, legs, drift_V_per_s=drift, s_per_V=s)
    assert fixed["leg_mismatch"] < 0.5 * raw["leg_mismatch"], (fixed["leg_mismatch"], raw["leg_mismatch"])
    assert abs(fixed["tau_s"] - 0.18) < 0.03


# ---------------------------------------------------------------------------------- analysis and model
def test_line_metrics_finds_shift_and_agreement():
    x = np.arange(64)
    line = np.sin(2 * np.pi * x / 9.0)
    z = np.tile(line, (5, 1)) + 0.01 * np.arange(5)[:, None]
    z_b = np.roll(z, 2, axis=1)
    m = A.line_metrics(z, z_b)
    assert m["median_lag_px"] == 2 and m["median_r2_prev"] > 0.99
    noise = np.random.default_rng(1).normal(size=z.shape)
    m2 = A.line_metrics(noise, np.random.default_rng(2).normal(size=z.shape))
    assert m2["median_r2_fb"] < 0.3


def test_fit_tilt_recovers_a_plane():
    ny, nx, size = 10, 20, 0.2
    xs = ((np.arange(nx) + 0.5) / nx - 0.5) * size
    ys = (np.arange(ny) / (ny - 1) - 0.5) * size
    xx, yy = np.meshgrid(xs, ys)
    z = 0.3 + 0.05 * xx - 0.02 * yy
    fit = A.fit_tilt(z, size)
    assert abs(fit["tilt_x"] - 0.05) < 1e-9 and abs(fit["tilt_y"] + 0.02) < 1e-9


def test_step_test_analysis_with_partial_first_move():
    pts = []
    t = 0.0
    for k in range(13):                                          # backlash 7.4 units, 6.5 V per unit, from +8 V
        zc = 8.0 - 6.5 * max(0.0, k - 7.4)
        pts.append({"k": k, "zc": zc if zc > -10 else None, "t": t, "dir": "r"})
        t += 5.0
    for kf in range(1, 11):                                      # forward backlash 6 units
        zc = 8.0 - 6.5 * (12 - 7.4) + 6.5 * max(0.0, kf - 6.0)
        pts.append({"k": kf, "zc": zc if -10 < zc < 10 else None, "t": t, "dir": "f"})
        t += 5.0
    res = A.analyze_step_test(pts, step_nm=200.0)
    assert res["ok"] and abs(res["step_V"] - 6.5) < 0.05 and abs(res["backlash_rev_units"] - 7.4) < 0.06, res
    assert abs(res["backlash_fwd_units"] - 6.0) < 0.1 and abs(res["kz_nm_per_V"] - 200 / 6.5) < 0.3


def test_model_matches_the_numbers_used_in_the_plan():
    c = M.Constants(kz_nm_per_V=30.0, s_per_V=460.0)
    assert abs(M.phi_from(460.0, 30.0) - 2.25) < 0.05                  # 200 decades/V at 30 nm/V: about 2.2 eV
    p = P.param_defaults()
    p.update(setpoint_pA=3000, kp=1.59e-6, ki=8.93e-4, loop_log=0)
    assert M.loop_prediction(c, p)["verdict"] == "unstable"            # linear loop, 3 nA, kp 1.59e-6
    p.update(setpoint_pA=100)
    assert M.loop_prediction(c, p)["verdict"] == "ok"
    a = M.approach_prediction(c, 0.5, 3000, 0.5, 10, 0.1)
    assert 1.5 < a["v_trip_Vps"] < 4.0 and a["v_recommended_Vps"] < a["v_trip_Vps"]
    assert a["peak_pA"] < a["trip_pA"] and a["contact_pA"] > 1e6
    res = M.resolution(c, {**P.param_defaults(), "scan_nx": 128, "scan_size_V": 0.05, "line_time_s": 0.5})
    assert abs(res["px_lsb"] - 0.05 / 128 / P.DAC_LSB_V["X"]) < 1e-9 and abs(res["z_lsb_pm"] - 9.16) < 0.1


def test_coverage_planner_scales_with_the_uncertainty():
    rough = M.Constants(kz_nm_per_V=30.0, kz_uncert=0.3)
    known = M.Constants(kz_nm_per_V=30.0, kz_uncert=0.05)
    assert M.coverage_plan(rough, 20.0, 512, 1)["max_units"] == 1
    assert M.coverage_plan(known, 20.0, 512, 1)["max_units"] == 2
    assert M.coverage_plan(known, 20.0, 256, 1)["max_units"] >= 4          # 100 nm units pack finer
    assert not M.coverage_plan(rough, 8.0, 512, 1)["ok"]                   # an 8 V span with the rough constant
    assert M.coverage_plan(known, 8.0, 512, 1)["ok"]


def test_alarm_rule_and_wav():
    assert not AL.should_alarm(10) and AL.should_alarm(11)
    path = AL.wav_file("tunneling")
    assert path.exists() and path.stat().st_size > 10_000


# ---------------------------------------------------------------------------------- scan edge cases
def test_fb_off_during_a_tilted_scan_does_not_move_z():
    r = Rig(gap_nm=700.0)                                       # tunneling mid-range: room for the scan
    r.tunnel()
    r.cmd("param scan_tilt_x -0.5")
    r.cmd("param scan_size_V 1")
    r.cmd("param line_time_s 1")
    assert r.cmd("scan").ok
    r.run(2.0)                                                  # late in the first line: zff about -0.2 V (toward the surface)
    assert abs(r.core.zff) > 0.1
    z_before = r.core.zcmd
    assert r.cmd("fb 0").ok
    r.run(1.0)
    assert r.core.zcmd >= z_before - 0.002, (z_before, r.core.zcmd)      # never toward the surface


def test_held_scan_refused_from_tunneling_keeps_the_loop_closed():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.cmd("param scan_mode 2")
    r.cmd("param scan_x0_V 9.9")                                # refused: a corner beyond the DAC range
    rep = r.cmd("scan")
    assert not rep.ok
    assert r.core.fb and r.core.state == "TUNNELING"


def test_held_scan_end_never_moves_z_toward_the_surface():
    r = Rig(gap_nm=250.0)
    r.start()
    r.cmd("dc Z 5")
    r.run(1.0)
    for k, v in (("scan_mode", 2), ("scan_tilt_x", 0.5), ("scan_size_V", 1), ("scan_nx", 8), ("scan_ny", 4),
                 ("line_time_s", 0.2)):
        r.cmd(f"param {k} {v}")
    assert r.cmd("scan").ok
    assert r.run_until(lambda: r.state.scan is not None and r.state.scan.finished, 60)
    r.run(1.0)
    assert r.core.zcmd >= 5.0 - 1e-3, r.core.zcmd


def test_step_test_forward_phase_keeps_room_for_the_next_unit():
    """Surface first found near the top of the range: the forward phase must hand over to the approach before a
    unit could bring the surface beyond the retracted tip."""
    from test_sim import _stepcal_rig
    r = _stepcal_rig(9.3)
    r.cmd("param approach_speed_Vps 4")
    assert r.cmd("stepcal 20").ok
    zmax_gap = None
    while r.state.stepcal_end is None:
        r.run(0.25)
        assert not r.core.crashed
    assert r.state.stepcal_end == "done"
    assert r.run_until(lambda: r.state.tunneling, 200) and not r.core.crashed


# ---------------------------------------------------------------------------------- verdicts, scan frames, kz estimate
def test_decay_verdicts():
    assert A.decay_verdict(0.966, 1.5) == "exponential"
    assert A.decay_verdict(0.97, 0.6) == "short range"
    assert A.decay_verdict(0.9, 1.5) == "noisy"
    assert A.decay_verdict(0.7, 2.0) == "not exponential"


def test_param_read_one_value():
    r = Rig()
    rep = r.cmd("param kp_log")
    assert rep.ok and any(t.startswith("param kp_log=") for t in r.info)
    assert not r.cmd("param no_such_thing").ok
    assert not r.cmd("param dac_sd_div 3").ok and r.cmd("param dac_sd_div 4").ok


def test_rotated_and_swapped_scan_frames():
    r = Rig(gap_nm=700.0)
    r.tunnel()
    xs, ys = [], []
    r.cmd("param scan_angle_deg 30")
    for k, v in (("scan_nx", 8), ("scan_ny", 4), ("scan_size_V", 0.4), ("line_time_s", 0.2)):
        r.cmd(f"param {k} {v}")
    assert r.cmd("scan").ok
    assert not r.cmd("param scan_angle_deg 0").ok                   # not while scanning
    while not r.state.scan.finished:
        r.run(0.05)
        xs.append(r.core.xcmd)
        ys.append(r.core.ycmd)
    # the frame is a rotated square: X and Y both span more than its side in the axes, less than the diagonal
    span_x, span_y = np.ptp(xs), np.ptp(ys)
    assert 0.4 * 0.95 < span_x < 0.4 * 1.42 and 0.4 * 0.95 < span_y < 0.4 * 1.42, (span_x, span_y)
    assert r.state.scan.params["angle"] == 30
    # swapped: the fast axis is Y. The tilt of the sim surface is along x, so it shows along the slow axis v
    r.cmd("param scan_angle_deg 0")
    r.cmd("param scan_swap_xy 1")
    r.cmd("param scan_nx 12")
    r.cmd("param scan_ny 12")
    assert r.cmd("scan").ok
    assert r.run_until(lambda: r.state.scan.finished and r.state.scan.params.get("swap") == 1, 120)
    fit = A.fit_tilt(r.state.scan.z, r.state.scan.size_V)
    assert abs(fit["tilt_y"]) > 2 * abs(fit["tilt_x"]), fit
    tx, ty = A.tilt_to_xy(fit["tilt_x"], fit["tilt_y"], 0.0, True)
    assert abs(tx) > 2 * abs(ty)                                      # back in X and Y: the tilt is along x
    # a rotated frame whose corner leaves the summer range is refused
    r.cmd("param scan_swap_xy 0")
    r.cmd("param scan_angle_deg 45")
    r.cmd("param scan_size_V 6")
    r.cmd("param scan_x0_V 7")
    assert not r.cmd("scan").ok


def test_tilt_to_xy_rotation():
    tx, ty = A.tilt_to_xy(1.0, 0.0, 90.0, False)                     # fast axis along +Y
    assert abs(tx) < 1e-12 and abs(ty - 1.0) < 1e-12


def test_kz_estimate_combination_and_warnings():
    import time
    now = time.time()
    step = [{"kind": "step", "value": v, "rel": 0.04, "good": True, "t": now} for v in (29.0, 31.0)]
    decay = [{"kind": "decay", "value": 460.0, "rel": 0.1, "good": True, "t": now}]
    setp = [{"kind": "setpoint", "value": 430.0, "rel": 0.08, "good": True, "t": now}]
    one = M.kz_estimate(step[:1] + decay + setp, now=now)
    two = M.kz_estimate(step + decay + setp, now=now)
    assert two["kz_rel"] < one["kz_rel"] and not two["warnings"]
    alone = M.kz_estimate(decay, now=now)
    assert 0.3 < alone["kz_rel"] < 0.4 and any("assumed barrier" in w for w in alone["warnings"])
    bad = M.kz_estimate([{"kind": "step", "value": 93.0, "rel": 0.03, "good": True, "t": now}] + decay + setp, now=now)
    assert bad["pull"] > 3 and any("disagree" in w for w in bad["warnings"])
    old = M.kz_estimate([{**s, "t": now - 3 * 86400} for s in step] + decay + setp, now=now)
    assert any("last 24 h" in w for w in old["warnings"])
    excl = M.kz_estimate(step + [{**decay[0], "included": False}], now=now)
    assert "s_per_V" not in excl

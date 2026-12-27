import numpy as np

from stm import analysis as A
from stm import protocol as P


def _decay_curve(per_nm_decades=10.0, nm_per_V=25.0, i0=100.0, span_V=0.1, n=3000, seed=0):
    rng = np.random.default_rng(seed)
    z = np.linspace(0.0, span_V, n)
    ln_per_V = -per_nm_decades * np.log(10.0) * nm_per_V
    i = i0 * np.exp(ln_per_V * z) + rng.normal(0, P.NOISE_PA, n)
    return z, i


def test_fit_exponential():
    z, i = _decay_curve(per_nm_decades=10.0)             # 1 decade per 0.1 nm = 1 per A
    fit = A.fit_decay(z, i, nm_per_V=25.0)               # the curve was generated with 25 nm/V
    assert fit["ok"] and fit["verdict"] == "exponential", fit["verdict"]
    assert abs(fit["decades_per_nm"] - 10.0) < 0.6
    assert abs(fit["decades_per_A"] - 1.0) < 0.06
    assert fit["r2"] > 0.98 and fit["decades_covered"] >= 1.0
    # phi = 0.9526 * s^2 with s = 2.303 per A -> about 5.05 eV
    assert abs(fit["phi_eV"] - 0.9526 * (np.log(10.0)) ** 2) < 0.4


def test_fit_flat_is_not_exponential():
    z = np.linspace(0, 0.1, 300)
    i = np.full_like(z, 100.0) + np.random.default_rng(1).normal(0, P.NOISE_PA, 300)
    fit = A.fit_decay(z, i)
    assert fit["verdict"] != "exponential"


def test_fit_contact_step_is_not_exponential():
    # saturated and flat, then an abrupt drop to the noise floor
    z = np.linspace(0, 0.1, 400)
    i = np.where(z < 0.04, 125e3, 0.0) + np.random.default_rng(2).normal(0, P.NOISE_PA, 400)
    flags = (z < 0.04).astype(int)
    fit = A.fit_decay(z, i, flags=flags)
    assert fit["verdict"] != "exponential"


def test_fit_ignores_flagged_and_noise_samples():
    z, i = _decay_curve()
    flags = np.zeros(len(z), dtype=int)
    flags[:10] = 1
    i[:10] = 125e3
    fit = A.fit_decay(z, i, flags=flags, nm_per_V=25.0)
    assert fit["ok"] and not fit["mask"][:10].any()
    assert abs(fit["decades_per_nm"] - 10.0) < 0.8
    assert (np.abs(i[fit["mask"]]) >= 5 * P.NOISE_PA).all()


def test_split_decay():
    z = np.concatenate([np.linspace(0, 1, 50), np.linspace(1, 0, 50)])
    assert A.split_decay(z) in (49, 50)


def test_leveling():
    yy, xx = np.mgrid[0:20, 0:30]
    img = 0.01 * xx + 0.02 * yy + 3.0
    img[5, 5] = np.nan
    lv = A.level_plane(img)
    assert np.nanmax(np.abs(lv)) < 1e-9
    rows = np.tile(np.arange(10.0)[:, None], (1, 8)) + np.random.default_rng(3).normal(0, 0.01, (10, 8))
    ll = A.level_lines(rows)
    assert abs(np.nanmedian(ll[3])) < 1e-9
    st = A.image_stats(img)
    assert st["n"] == 20 * 30 - 1 and st["max"] > st["min"]
    assert A.image_stats(np.full((3, 3), np.nan)) is None


def test_drift_rate():
    t = np.linspace(0, 100, 5000)
    z = 2.0 - 0.023 * t + np.random.default_rng(5).normal(0, 0.01, t.size)
    assert abs(A.drift_rate(t, z, 30.0) - (-0.023)) < 0.002
    assert A.drift_rate(t[:5], z[:5]) is None
    # only the last window counts: a change of slope at t = 80 is seen
    z2 = np.where(t < 80, 0.0, 0.1 * (t - 80))
    assert abs(A.drift_rate(t, z2, 15.0) - 0.1) < 0.01


def _two_leg_curve(s=220.0, drift=0.05, speed=0.5, span=0.15, i0=4000.0, hyst=0.0, seed=3, fs=1689.0):
    rng = np.random.default_rng(seed)
    n_leg = int(span / speed * fs)
    t = np.arange(2 * n_leg) / fs
    z = np.concatenate([speed * t[:n_leg], span - speed * t[:n_leg]])
    leg = np.concatenate([np.zeros(n_leg), np.ones(n_leg)])
    ln_i = np.log(i0) - s * (z + drift * t) + hyst * leg
    i = np.exp(ln_i) + rng.normal(0, P.NOISE_PA, t.size)
    return t, z, i


def test_two_leg_fit_removes_the_drift_bias():
    s_true, drift, speed = 220.0, 0.03, 0.2
    t, z, i = _two_leg_curve(s=s_true, drift=drift, speed=speed, span=0.06)
    fit = A.fit_decay_two_legs(t, z, i)
    assert fit["ok"] and fit["verdict"] == "exponential", fit["verdict"]
    assert abs(fit["s_per_V"] - s_true) / s_true < 0.04, fit["s_per_V"]
    assert abs(fit["drift_V_per_s"] - drift) < 0.015, fit["drift_V_per_s"]
    # the plain single-leg fit of the way out is biased by drift / speed = 10 %
    j = A.split_decay(z)
    single = A.fit_decay(z[:j + 1], i[:j + 1], nm_per_V=1.0)
    assert abs(-single["slope_per_V"] - s_true) / s_true > 0.06
    lo, hi = A.kz_from_decay_constant(fit["s_per_V"])
    assert abs(lo - 10.0) < 1.0 and abs(hi - 22.0) < 2.0           # s = 220/V -> 10 to 22 nm/V
    assert not fit["drift_confounds"]
    # a drift as fast as the ramp is flagged
    t2, z2, i2 = _two_leg_curve(s=60.0, drift=0.08, speed=0.2, span=0.1)
    f2 = A.fit_decay_two_legs(t2, z2, i2)
    assert f2["ok"] and f2["drift_confounds"], f2


def test_two_leg_fit_with_hysteresis_and_no_drift():
    t, z, i = _two_leg_curve(s=300.0, drift=0.0, hyst=0.2, speed=0.2, span=0.06)
    fit = A.fit_decay_two_legs(t, z, i)
    assert fit["ok"] and abs(fit["s_per_V"] - 300.0) / 300.0 < 0.04
    assert abs(fit["drift_V_per_s"]) < 0.015                  # the hysteresis term is a nuisance parameter (weakly determined)


def test_two_leg_fit_rejects_a_flat_current():
    n = 3000
    t = np.arange(n) / 1689.0
    z = np.concatenate([np.linspace(0, 0.15, n // 2), np.linspace(0.15, 0, n - n // 2)])
    i = 4000.0 + np.random.default_rng(1).normal(0, P.NOISE_PA, n)
    fit = A.fit_decay_two_legs(t, z, i)
    assert fit["verdict"] != "exponential"


def _lagged_retract(lag_V=0.035, s=130.0, i0=900.0, span=0.2, n=400, seed=7):
    """Retract curve whose first lag_V is flat (piezo hysteresis), then exponential."""
    rng = np.random.default_rng(seed)
    z = np.linspace(0.0, span, n)
    eff = np.maximum(z - lag_V, 0.0)
    i = i0 * np.exp(-s * eff) + rng.normal(0, P.NOISE_PA, n)
    return z, i


def test_fit_leaves_out_the_flat_start_of_the_retract():
    z, i = _lagged_retract()
    fit = A.fit_decay(z, i, nm_per_V=1.0)
    assert fit["ok"] and fit["n_trimmed"] > 0
    assert abs(fit["onset_z"] - 0.035) < 0.012, fit["onset_z"]
    assert abs(-fit["slope_per_V"] - 130.0) / 130.0 < 0.05, fit["slope_per_V"]
    assert fit["verdict"] == "exponential"
    plain = A.fit_decay(z, i, nm_per_V=1.0, auto_onset=False)         # without it the flat start flattens the slope
    assert -plain["slope_per_V"] < 0.9 * 130.0


def test_clean_exponential_is_not_trimmed():
    z, i = _decay_curve(per_nm_decades=10.0)
    fit = A.fit_decay(z, i, nm_per_V=25.0)
    assert fit["n_trimmed"] == 0 and fit["onset_z"] is None


def test_two_leg_fit_trims_the_flat_start_of_the_retract():
    t, z, i = _two_leg_curve(s=60.0, drift=0.0, speed=1.0, span=0.2, i0=4000.0)
    lag, n = 0.035, len(z) // 2
    eff = np.concatenate([np.maximum(z[:n] - lag, 0.0), z[n:] + lag])     # piezo lags 0.035 V behind in both directions
    i = 4000.0 * np.exp(-60.0 * eff) + np.random.default_rng(9).normal(0, P.NOISE_PA, len(z))
    fit = A.fit_decay_two_legs(t, z, i)
    assert fit["ok"] and "out" in fit["onset_z"], fit["verdict"]
    assert abs(fit["onset_z"]["out"] - lag) < 0.012, fit["onset_z"]
    assert abs(fit["s_per_V"] - 60.0) / 60.0 < 0.08, fit["s_per_V"]


def test_noise_stats_ignore_drift():
    rng = np.random.default_rng(11)
    t = np.linspace(0, 30, 3000)
    z = 2.0 - 0.02 * t + rng.normal(0, 0.003, t.size)             # drift 0.02 V/s plus 3 mV noise
    i = 1000.0 + rng.normal(0, 40.0, t.size)
    ns = A.noise_stats(t, i, z, window_s=10.0)
    assert abs(ns["z_rms_V"] - 0.003) < 0.0004, ns
    assert abs(ns["i_rms_pA"] - 40.0) < 4.0 and abs(ns["i_rel"] - 0.04) < 0.005
    assert 9.0 < ns["span_s"] <= 10.0
    assert A.noise_stats(t[:5], i[:5], z[:5]) is None


def test_suggest_gains_give_the_aimed_loop_gain():
    sp, s = 1000.0, 130.0
    kp, ki = A.suggest_gains(sp, s)
    assert abs(kp * sp * s - A.P_LOOP) < 1e-9                         # proportional gain per sample
    assert abs(ki / P.ADC_RATE_HZ * sp * s - A.I_LOOP) < 1e-9         # integral gain per sample
    kp2, ki2 = A.suggest_gains(10 * sp, s)                            # ten times the current: ten times lower gains
    assert abs(kp2 * 10 - kp) < 1e-12 and abs(ki2 * 10 - ki) < 1e-12
    kp3, ki3 = A.suggest_gains(1.0, 1e-3)                             # clamped to the parameter ranges
    assert kp3 == P.PARAMS["kp"][2] and ki3 == P.PARAMS["ki"][2]


def test_suggest_gains_log_do_not_depend_on_the_current():
    kp, ki = A.suggest_gains_log(130.0)
    assert abs(kp * 130.0 - A.P_LOOP) < 1e-9 and abs(ki / P.ADC_RATE_HZ * 130.0 - A.I_LOOP) < 1e-9
    assert A.suggest_gains_log(130.0) == (kp, ki)



def test_iv_bias_model_makes_the_two_legs_coincide():
    fs, rate, vmin, vmax = 1689.0, 0.5, -0.5, 0.5
    tleg = (vmax - vmin) / rate
    legs = [{"t": 0.0, "dir": "up", "b": vmin, "rate": rate}, {"t": tleg, "dir": "down", "b": vmax, "rate": -rate},
            {"t": 2 * tleg, "dir": "end", "b": vmin, "rate": 0.0}]
    t = np.arange(0, 2 * tleg + 0.5, 1 / fs)
    _, v_eff, _ = A.iv_bias(t, legs)
    i = 500.0 * v_eff * (1 + (v_eff / 0.7) ** 2) + np.random.default_rng(3).normal(0, P.NOISE_PA, t.size)
    res = A.analyze_iv(t, i, legs)
    assert res["ok"] and res["verdict"].startswith("tunnel") and res["leg_mismatch"] < 0.03, res
    # without the low-pass model the legs do not overlap (the filter lag looks like hysteresis)
    raw = A.analyze_iv(t, i, legs, lpf_hz=1e4)
    assert raw["leg_mismatch"] > 3 * res["leg_mismatch"]
    lin = A.analyze_iv(t, 500.0 * v_eff + np.random.default_rng(4).normal(0, P.NOISE_PA, t.size), legs)
    assert lin["verdict"].startswith("ohmic") and abs(lin["g_ratio"] - 1) < 0.05


def test_noise_spectrum_finds_a_mains_line():
    fs = 1689.0
    t = np.arange(0, 8.0, 1 / fs)
    rng = np.random.default_rng(6)
    i = 100.0 + rng.normal(0, 2.0, t.size) + 5.0 * np.sin(2 * np.pi * 50.0 * t)
    z = -1.0 + 0.001 * t + rng.normal(0, 1e-4, t.size)            # drift is removed before the Z spectrum
    ns = A.noise_spectrum(t, i, z)
    assert ns["ok"] and any(p["mains"] and abs(p["f"] - 50.0) < 2.0 for p in ns["peaks"]), ns["peaks"]
    assert abs(ns["rms_i_pA"] - np.sqrt(2.0 ** 2 + 5.0 ** 2 / 2)) < 0.4, ns["rms_i_pA"]
    assert abs(ns["rms_z_V"] - 1e-4) < 2e-5, ns["rms_z_V"]
    white = A.noise_spectrum(t, 100.0 + rng.normal(0, 2.0, t.size), z)
    assert white["peaks"] == [], white["peaks"]                   # Welch scatter is not reported as lines


def _setpoint_steps(s=220.0, drift=0.03, sp=4000.0, factor=10.0, period=0.6, cycles=8, zsd=0.002, seed=4):
    rng = np.random.default_rng(seed)
    fs = 100.0
    t = np.arange(0, 2 * cycles * period + 0.3, 1 / fs)
    switches, levels = [], []
    for k in range(2 * cycles):
        switches.append(k * period)
        levels.append(sp if k % 2 == 0 else sp / factor)
    idx = np.minimum((t // period).astype(int), 2 * cycles - 1)
    level = np.array(levels)[idx]
    # a perfect loop: ln I = ln(level); Z follows with  ln I = -s (Z + drift t) + c  ->  Z = (c - ln I)/s - drift t
    z = (np.log(sp) - np.log(level)) / s - drift * t + rng.normal(0, zsd, t.size)
    i = level * np.exp(rng.normal(0, 0.03, t.size))
    return t, z, i, switches, 2 * cycles * period


def test_setpoint_step_fit_recovers_s_and_drift():
    s_true, drift = 220.0, 0.03
    t, z, i, switches, t_end = _setpoint_steps(s=s_true, drift=drift)
    fit = A.fit_setpoint_steps(t, z, i, switches, t_end=t_end)
    assert fit["ok"], fit["verdict"]
    assert abs(fit["s_per_V"] - s_true) / s_true < 0.08, fit["s_per_V"]
    assert abs(fit["drift_V_per_s"] - (-drift)) < 0.01, fit["drift_V_per_s"]
    assert fit["kz_lo"] < 11 < fit["kz_hi"] and fit["kz_lo"] < fit["kz_mid"] < fit["kz_hi"]
    assert fit["n"] == 16


def test_setpoint_step_fit_refuses_when_nothing_changes():
    t, z, i, switches, t_end = _setpoint_steps()
    i_flat = np.full_like(i, 4000.0)
    fit = A.fit_setpoint_steps(t, z, i_flat, switches, t_end=t_end)
    assert not fit["ok"] and "not tracking" in fit["verdict"]
    # Z moving the wrong way
    fit = A.fit_setpoint_steps(t, -z, i, switches, t_end=t_end)
    assert not fit["ok"] and "wrong way" in fit["verdict"]


def _stepcal_data(zc0=8.0, backlash=7, first=1.8, step=9.1, n=20, drift=0.0, dt=2.5, zmax=10.0):
    """Plateau of `backlash` units, a partial first move, then full steps; contacts below -zmax are 'none'."""
    ks, zs, ts = [], [], []
    z = zc0
    for k in range(n + 1):
        if k > backlash:
            z -= first if k == backlash + 1 else step
        t = k * dt
        zk = z + drift * (t)
        ks.append(k)
        ts.append(t)
        zs.append(zk if zk >= -zmax else float("nan"))
        if not np.isfinite(zs[-1]):
            break
    return np.array(ks), np.array(zs), np.array(ts)


def test_stepcal_measures_backlash_step_and_kz():
    k, zc, t = _stepcal_data(zc0=8.0, drift=-0.01)
    res = A.analyze_stepcal(k, zc, t, step_nm=200.0)
    assert res["ok"] and res["verdict"] == "step measured", res
    assert res["backlash_units"] == 7 and abs(res["step_V"] - 9.1) < 0.2, res
    assert abs(res["kz_nm_per_V"] - 200.0 / 9.1) < 0.6
    assert abs(res["drift_V_per_s"] - (-0.01)) < 0.004
    assert abs(res["step_over_range"] - 9.1 / 20.0) < 0.02
    assert "kz about" in A.stepcal_text(res)


def test_stepcal_reports_a_step_larger_than_the_range():
    k, zc, t = _stepcal_data(zc0=-5.0)                 # contact is lost right after the first move
    res = A.analyze_stepcal(k, zc, t)
    assert res["ok"] and "step_V" not in res and res["lost"]
    assert abs(res["step_V_min"] - (-5.0 - 1.8 + 10.0)) < 0.05          # next unit would put the contact beyond -10 V
    assert res["kz_max"] < 200.0 / 3.0 and "larger than the visible range" in res["verdict"]
    assert "more than" in A.stepcal_text(res)


def test_stepcal_without_motion_and_with_too_few_contacts():
    k = np.arange(10)
    zc = np.full(10, 3.0) + np.random.default_rng(2).normal(0, 0.005, 10)
    res = A.analyze_stepcal(k, zc, k * 2.5)
    assert not res["ok"] and "no motion" in res["verdict"]
    assert not A.analyze_stepcal([0, 1], [3.0, 3.0], [0, 2.5])["ok"]

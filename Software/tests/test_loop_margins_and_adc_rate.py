"""Z loop margins: the peak sensitivity Ms in the
loop model, gains chosen for GM >= 3, PM >= 60 deg, Ms <= 1.5, and the switchable ADC rate (OSR 128 or 64)."""

import numpy as np

from stm import model as M
from stm import protocol as P


def test_peak_sensitivity_of_the_present_gains():
    # today's gains at s = 280/V and OSR 128: GM about 1.8, Ms about 2.35 near 370 Hz (the noise is amplified there)
    m = M.loop_margins(0.0026 * 280, 2.9 * 280 / P.ADC_RATE_HZ)
    assert 1.6 < m["gm"] < 2.0 and 2.1 < m["ms"] < 2.6 and 300 < m["f_ms_Hz"] < 450, m
    assert m["ms"] >= 1.0 / (1.0 - 1.0 / m["gm"]) - 1e-6            # Ms is at least the gain-margin bound
    c = M.Constants(kz_nm_per_V=40.0, s_per_V=280.0)
    p = dict(P.param_defaults(), loop_log=1, kp_log=0.0026, ki_log=2.9)
    assert M.loop_prediction(c, p)["verdict"] == "marginal"         # not "ok" any more: Ms above 1.5


def test_suggested_gains_meet_the_limits_at_both_rates():
    for osr in (128, 64):
        rate = P.adc_rate(osr)
        kp, ki, m = M.suggest_gains(280.0, rate)
        assert m["gm"] >= 3.0 and m["pm_deg"] >= 60.0 and m["ms"] <= 1.5, (osr, m)
        c = M.Constants(kz_nm_per_V=40.0, s_per_V=280.0)
        p = dict(P.param_defaults(), loop_log=1, kp_log=kp, ki_log=ki, adc_osr=osr)
        assert M.loop_prediction(c, p)["verdict"] == "ok"
    k128 = M.suggest_gains(280.0, P.adc_rate(128))
    k64 = M.suggest_gains(280.0, P.adc_rate(64))
    assert k64[1] > k128[1] and k64[2]["f_c_Hz"] > k128[2]["f_c_Hz"]  # the faster ADC allows more integral gain


def test_osr_64_gives_more_margin_at_the_same_gains():
    c = M.Constants(kz_nm_per_V=40.0, s_per_V=280.0)
    p = dict(P.param_defaults(), loop_log=1, kp_log=0.0026, ki_log=2.9)
    m128 = M.loop_prediction(c, dict(p, adc_osr=128))
    m64 = M.loop_prediction(c, dict(p, adc_osr=64))
    assert m64["gm"] > 1.6 * m128["gm"] and m64["ms"] < m128["ms"], (m128, m64)
    assert abs(P.adc_rate(64) / P.adc_rate(128) - 5298 / 2738) < 0.01      # datasheet Table 6
    assert M.detection_latency_s(3, adc_rate=P.adc_rate(64)) < M.detection_latency_s(3)
    r = M.resolution(c, dict(P.param_defaults(), adc_osr=64, scan_nx=64, line_time_s=0.1, scan_size_V=0.02))
    assert abs(r["samples_per_px"] - P.adc_rate(64) * 0.1 / 64) < 1e-9 and r["dither_ticks"] < 7


def test_adc_osr_in_the_simulator():
    from test_sim import Rig
    r = Rig(gap_nm=250.0)
    r.start()
    assert not r.cmd("param adc_osr 32").ok                            # not a setting of the LTC2440
    assert r.cmd("param adc_osr 64").ok                                # loop open: allowed
    assert r.cmd("zeroi", run=1.0).ok and r.core.zeroi_done
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling, 200), "no tunneling at OSR 64"
    r.run(0.5)
    assert not r.cmd("param adc_osr 128").ok                           # loop closed: refused
    r.cmd("?", run=0.2)
    assert abs(float(r.state.status["rate"]) - P.adc_rate(64)) < 1.0
    n0 = len(r.state.spectra)
    assert r.cmd("stream 1").ok
    assert r.run_until(lambda: len(r.state.spectra) > n0, 10)
    sp = r.state.spectra[-1]
    assert abs(len(sp["t"]) - P.adc_rate(64)) < 0.05 * P.adc_rate(64), len(sp["t"])
    assert r.cmd("fb 0").ok and r.cmd("param adc_osr 128").ok

"""Simulator and state tests, in virtual time (no threads, no sleeping)."""

import math
import tempfile
from pathlib import Path

import numpy as np

from stm import analysis as A
from stm import protocol as P
from stm import sim as S
from stm.link import dispatch
from stm.state import State


class Rig:
    """A SimCore wired to a State exactly like Link does it."""

    def __init__(self, gap_nm=250.0, kz=None, **state_kw):
        self.core = S.SimCore(gap_nm=gap_nm, kz_nm_per_V=kz)
        self.state = State(**state_kw)
        self.replies = []
        self.info = []

    def pump(self):
        for ln in self.core.drain().splitlines():
            msg = P.parse_line(ln)
            if isinstance(msg, P.Reply):
                self.replies.append(msg)
            elif isinstance(msg, P.Info):
                self.info.append(msg.text)
            elif msg is not None:
                dispatch(self.state, msg)

    def cmd(self, text, run=0.0):
        n = len(self.replies)
        self.core.feed(text)
        self.pump()
        rep = self.replies[-1] if len(self.replies) > n else None
        if run:
            self.run(run)
        return rep

    def run(self, seconds):
        # advance in chunks so the output buffer is consumed as we go
        left = seconds
        while left > 0:
            dt = min(left, 1.0)
            self.core.advance(dt)
            self.pump()
            left -= dt

    def run_until(self, cond, timeout=120.0):
        t = 0.0
        while t < timeout:
            self.run(0.25)
            t += 0.25
            if cond():
                return True
        return False

    def events(self, name):
        return [e for e in self.state.events if e[1] == name]

    def start(self, bias=0.2):
        assert self.cmd("p 1").ok
        assert self.cmd("bias %g" % bias, run=4.0).ok
        assert self.cmd("zeroi", run=0.2).ok

    def tunnel(self):
        self.start()
        assert self.cmd("approach").ok
        assert self.run_until(lambda: self.state.tunneling, 200), "no tunneling"
        self.run(1.0)


def test_commands_refused_when_off_or_unsafe():
    r = Rig()
    rep = r.cmd("step 1")
    assert not rep.ok and "power" in rep.text
    assert r.cmd("p 1").ok
    rep = r.cmd("dc Z 10")
    assert rep.ok
    rep = r.cmd("dc X 10")                       # Z = 10 V together with X = 10 V
    assert not rep.ok and "summer" in rep.text
    assert not r.cmd("bias 2.6").ok
    assert not r.cmd("approach").ok              # no zeroi / bias yet
    assert not r.cmd("fb 1").ok
    assert not r.cmd("nonsense").ok
    assert not r.cmd("param setpoint_pA -5").ok and r.cmd("param setpoint_pA 80").ok
    assert r.cmd("param setpoint_pA 100").ok


def test_param_listing_and_status():
    r = Rig()
    r.cmd("p 1")
    r.cmd("?")
    st = r.state.status
    assert st["state"] == "IDLE" and st["pwr"] == "1" and float(st["setpoint_pA"]) == 100.0
    assert set(P.PARAMS) <= set(st), set(P.PARAMS) - set(st)


def test_bias_settle_guard():
    r = Rig()
    r.cmd("p 1")
    r.cmd("bias 0.2", run=1.0)
    r.cmd("zeroi")
    rep = r.cmd("approach")
    assert not rep.ok and "settling" in rep.text
    r.run(3.0)
    assert r.cmd("approach").ok
    r.cmd("retract")


def test_approach_reaches_tunneling():
    r = Rig(gap_nm=700.0)                                         # beyond the look ramp: needs coarse steps
    r.tunnel()
    s = r.state
    assert s.sys_state == "TUNNELING" and s.tunneling
    assert len(s.steps) >= 1 and s.units_since_home == s.steps[-1][2]
    assert s.detected and s.detected["sat"] == 0
    # detection overshoot at the default 1 V/s ramp stays modest
    assert s.detected["i"] < 5 * 100.0, s.detected
    t, i, err, x, y, z = s.snapshot(50).T
    assert abs(np.mean(np.abs(i)) - 100.0) < 15.0                 # holds the setpoint
    assert not r.events("fault")
    # raw convention: loop sits somewhere inside +-Z_max
    assert abs(z[-1]) < 10.0
    # the approach reports its own step count and the overshoot after the detection
    end = r.events("approach_end")[-1][2]
    assert int(end["steps"]) == len(s.steps) >= 1
    pk = r.events("det_peak")[-1][2]
    assert pk["what"] == "approach" and float(pk["i"]) >= s.detected["i"] - 1e-6


def test_current_sign_follows_bias_polarity_and_isign():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    t, i, *_ = r.state.snapshot(50).T
    assert np.mean(i) > 0                                         # positive current for positive bias (measured)
    r.cmd("param isign -1")
    r.run(0.5)
    t, i, *_ = r.state.snapshot(20).T
    assert np.mean(i) < 0
    assert abs(r.state.snapshot(1)[0][5]) < 10                    # loop unaffected (uses |I|)
    assert r.state.sys_state == "TUNNELING"


def test_decay_is_exponential_and_loop_returns():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    assert r.cmd("decay 0.1 0.05").ok
    assert r.run_until(lambda: len(r.state.decays) == 1, 30)
    d = r.state.decays[0]
    assert d["end"]["returned"] == "1" and r.state.sys_state == "TUNNELING"
    k = A.split_decay(d["z"])
    fit = A.fit_decay(d["z"][:k + 1], d["i"][:k + 1], flags=d["flags"][:k + 1],
                      nm_per_V=S.K_Z_NM_PER_V)
    assert fit["ok"] and fit["verdict"] == "exponential", fit
    # simulated truth: DECAY_PER_NM = 22 per nm -> 9.55 decades per nm
    assert abs(fit["decades_per_nm"] - S.DECAY_PER_NM / np.log(10.0)) < 1.0, fit["decades_per_nm"]
    assert len(d["z"]) > 500                                      # one sample per ADC tick during decay


def test_decay_return_goes_past_start_through_piezo_hysteresis():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.core.hyst_V = 0.04                                          # tip lags 0.04 V behind the commanded Z after each reversal
    assert r.cmd("decay 0.3 0.5").ok
    assert r.run_until(lambda: len(r.state.decays) == 1, 30)
    d = r.state.decays[0]
    z0 = d["start"]["z0"]
    assert d["end"]["returned"] == "1" and r.state.sys_state == "TUNNELING"
    assert float(d["end"]["z"]) < z0 - 0.005, (d["end"], z0)      # loop closed past the start
    assert float(d["end"]["z"]) > z0 - 0.5 * 0.3
    r.run(2.0)
    t, i, *_ = r.state.snapshot(50).T
    assert abs(np.mean(np.abs(i)) - 100.0) < 20.0 and not r.events("fault")


def test_decay_return_without_current_stays_open_at_start():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    assert r.cmd("decay 0.1 0.5").ok
    r.core.G += 100.0                                             # the junction opens during the test (tip lost)
    assert r.run_until(lambda: len(r.state.decays) == 1, 30)
    d = r.state.decays[0]
    assert d["end"]["returned"] == "0" and r.state.sys_state == "IDLE"


def test_crash_test_and_hold_current_modes_are_gone():
    r = Rig()
    r.cmd("p 1")
    assert not r.cmd("param crashtest 1").ok and not r.cmd("param hold_current 1").ok
    assert "crashtest" not in P.PARAMS and "hold_current" not in P.PARAMS


def test_approach_that_saturates_ends_overrange_and_retracts():
    """Too fast for this junction: the first sample above the threshold is already saturated."""
    r = Rig(gap_nm=250.0, kz=200.0)
    r.start(bias=0.1)
    r.cmd("param approach_speed_Vps 20")
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.approach_end is not None, 120)
    assert r.state.approach_end == "overrange" and r.state.detected["sat"] == 1
    r.run(0.5)
    assert r.state.sys_state == "IDLE" and r.core.zcmd > 9.0       # retracted


def test_unload_returns_stepper_to_home_and_retracts():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("step 5").ok
    assert r.run_until(lambda: r.state.units_since_home == 5, 20)
    G_after = r.core.G
    assert r.cmd("unload").ok
    assert r.state.sys_state in ("UNLOAD", "IDLE")
    assert r.run_until(lambda: bool(r.events("unload_done")), 120)
    assert r.state.units_since_home == 0 and r.state.sys_state == "IDLE"
    assert r.core.G > 900.0 - 5 * 2 * S.STEP_SD_NM               # back at or behind the start
    assert abs(r.core.zcmd - 10.0) < 1e-6                         # piezo fully retracted
    assert G_after < 900.0 - 900.0 / 2


def test_retract_works_in_every_state():
    r = Rig(gap_nm=250.0)
    r.start()
    r.cmd("approach", run=1.0)
    assert r.state.sys_state == "APPROACH"
    assert r.cmd("retract").ok
    r.run(0.5)
    assert r.state.sys_state == "IDLE" and r.state.approach_end == "retract"
    assert r.cmd("retract").ok


def test_tip_protection_faults_when_current_explodes():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.core.G -= 0.3                                               # sudden approach of the surface by 0.3 nm
    r.run(1.0)
    assert r.state.sys_state in ("TUNNELING", "FAULT")
    r.core.G -= 5.0
    r.run(1.0)
    assert r.state.sys_state == "FAULT" and r.state.fault
    assert not r.cmd("step 1").ok
    r.cmd("retract")
    assert r.cmd("clear").ok
    r.run(0.5)
    assert r.state.sys_state == "IDLE"


def test_scan_builds_image_with_correct_sign_and_writes_files():
    with tempfile.TemporaryDirectory() as d:
        r = Rig(gap_nm=250.0, autosave=True, data_root=d)
        r.tunnel()
        for k, v in (("scan_nx", 24), ("scan_ny", 12), ("scan_size_V", 0.4), ("line_time_s", 0.5)):
            assert r.cmd(f"param {k} {v}").ok
        assert r.cmd("scan").ok
        r.run(0.2)
        assert r.state.sys_state == "SCANNING"
        assert r.run_until(lambda: r.state.scan.finished, 120)
        sc = r.state.scan
        assert not sc.partial and sc.lines_done == 12
        assert np.isfinite(sc.z).all() and np.isfinite(sc.i).all()
        # Z follows the surface height (positive Z = tip away = height up)
        k_lat = S.K_LAT_NM_PER_V
        xs = (np.arange(24) + 0.5) / 24 * 0.4 - 0.2
        ys = np.linspace(-0.2, 0.2, 12)
        h = np.array([[S.surface_height_nm(x * k_lat, y * k_lat) for x in xs] for y in ys])
        corr = np.corrcoef(h.ravel(), sc.z.ravel())[0, 1]
        assert corr > 0.9, corr
        assert r.state.sys_state == "TUNNELING"                    # still tunneling afterwards
        folder = r.state.last_scan_dir
        names = {p.name for p in Path(folder).iterdir()}
        assert {"z.npy", "i.npy", "scan.json", "pixels.csv", "preview.png"} <= names
        assert any(n.endswith("_z.gsf") for n in names)
        assert len((Path(folder) / "pixels.csv").read_text().splitlines()) == 1 + 2 * 24 * 12   # forward and backward
        # the backward pass is the same line: on this static surface it matches the forward pass
        assert np.isfinite(sc.z_b).all()
        assert np.corrcoef(sc.z.ravel(), sc.z_b.ravel())[0, 1] > 0.9


def test_scan_stop_gives_partial_image_and_refusals():
    with tempfile.TemporaryDirectory() as d:
        r = Rig(gap_nm=250.0, autosave=True, data_root=d)
        r.tunnel()
        r.cmd("param scan_nx 16"), r.cmd("param scan_ny 16"), r.cmd("param scan_size_V 0.3")
        r.cmd("param line_time_s 0.5")
        assert r.cmd("scan").ok
        assert not r.cmd("decay").ok and not r.cmd("step 1").ok and not r.cmd("unload").ok
        r.run(6.0)
        assert r.cmd("scan stop").ok
        r.run(0.5)
        sc = r.state.scan
        assert sc.finished and sc.partial and 0 < sc.lines_done < 16
        assert np.isnan(sc.z[-1]).all() and np.isfinite(sc.z[0]).any()
        assert r.state.sys_state == "TUNNELING"


def test_scan_refused_when_area_leaves_no_z_range():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    # area beyond the DAC range: refused by the planning check
    r.cmd("param scan_size_V 10")
    r.cmd("param scan_x0_V 8")
    rep = r.cmd("scan")
    assert not rep.ok and "refused" in rep.text and "range" in rep.text, rep.text
    # area inside the DAC range but with too little Z headroom at the edge: refused
    r.cmd("param scan_x0_V 0")
    r.core.zcmd = r.core.zint = 8.0            # loop sitting far out; a +-5 V scan leaves only 8 V of Z, it needs 9
    rep = r.cmd("scan")
    assert not rep.ok and "refused" in rep.text and "Z range" in rep.text, rep.text
    # the full +-10 V lateral range is accepted by the parameter, and refused only if Z does not fit
    assert r.cmd("param scan_size_V 20").ok
    rep = r.cmd("scan")
    assert not rep.ok


def test_zero_and_unload_cancel_running_sequences():
    r = Rig(gap_nm=250.0)
    r.start()
    r.cmd("approach", run=1.0)
    assert r.state.sys_state == "APPROACH"
    assert r.cmd("zero").ok
    r.run(0.5)
    assert r.state.sys_state == "IDLE" and r.state.approach_end == "zero"
    assert r.cmd("zeroi").ok                                     # not stuck in APPROACH
    # unload while a decay is running ends the decay instead of leaving it half done
    r2 = Rig(gap_nm=250.0)
    r2.tunnel()
    assert r2.cmd("decay 0.1 0.05").ok
    r2.run(0.3)
    assert r2.cmd("unload").ok
    r2.run(0.2)
    assert r2.state.decays and r2.state.decays[-1]["end"]["reason"] == "abort"
    assert r2.run_until(lambda: bool(r2.events("unload_done")), 120)


# ---------------------------------------------------------------------------------- approach, feedback window, trip
def test_approach_looks_first_without_stepping_when_the_surface_is_in_reach():
    r = Rig(gap_nm=100.0)
    r.core.surface = False
    r.start()
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling, 200)
    assert len(r.state.steps) == 0 and r.core.units == 0
    chk = r.events("approach_check")
    assert chk and chk[0][2]["result"] == "ramp"


def test_approach_regains_the_loop_after_retract_without_a_coarse_step():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    n_steps = len(r.state.steps)
    r.cmd("retract")
    r.run(1.0)
    assert r.state.sys_state == "IDLE" and abs(r.core.zcmd - 10.0) < 1e-6
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling, 200)
    assert len(r.state.steps) == n_steps                       # no extra step before the first look
    assert r.events("approach_check")[-1][2]["result"] == "ramp"


def test_approach_from_contact_retracts_and_ramps_without_a_step():
    r = Rig(gap_nm=250.0)
    r.core.surface = False
    r.start()
    r.core.G = -50.0                                           # tip pressed into the surface, TIA saturated
    r.run(0.5)
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling or r.state.approach_end is not None, 200)
    assert r.events("approach_check")[0][2]["result"] == "contact"
    assert r.state.tunneling and len(r.state.steps) == 0


def test_fb_window_is_wide():
    import math

    def setup(factor):
        r = Rig(gap_nm=250.0)
        r.core.surface = False
        r.start()
        # |I| = factor x setpoint at Z = 0: I = I_REF exp(-DECAY (gap - GAP_REF)) with bias 0.2 V (I_REF = setpoint)
        r.core.G = S.GAP_REF - math.log(factor) / S.DECAY_PER_NM
        r.run(1.0)
        return r

    assert setup(2.0).cmd("fb 1").ok                           # well inside the fb 1 window
    assert setup(0.6).cmd("fb 1").ok                           # just above the detection threshold (0.5 x setpoint)
    rep = setup(0.3).cmd("fb 1")
    assert not rep.ok and "nA" in rep.text
    assert not setup(12.0).cmd("fb 1").ok                      # above the trip level (10 x setpoint)


def test_trip_scales_with_the_setpoint():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.core.G -= 0.07                                           # current x about 5: below the trip (10 x setpoint)
    r.run(1.0)
    assert r.state.sys_state == "TUNNELING"
    assert r.cmd("param trip_factor 3").ok
    r.core.G -= 0.07
    r.run(1.0)
    assert r.state.sys_state == "FAULT"                        # a smaller factor trips earlier


def test_step_chunk_moves_several_units_per_energize():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("param step_chunk 5").ok
    assert r.cmd("step 10").ok
    assert r.run_until(lambda: r.state.units_since_home == 10, 30)
    assert [s[1] for s in r.state.steps] == [1, 2] and [s[2] for s in r.state.steps] == [5, 10]


def test_param_changes_are_announced():
    r = Rig()
    r.cmd("p 1")
    assert r.cmd("param setpoint_pA 80").ok
    ev = [e for e in r.state.param_events if e[1] == "setpoint_pA"]
    assert ev and ev[-1][2] == 80.0


# ---------------------------------------------------------------------------------- setpoint-step calibration and decay
def _calib_rig(drift=0.0, setpoint=1000.0):
    r = Rig(gap_nm=250.0)
    r.core.drift = 0.0
    r.tunnel()
    assert r.cmd("param kp 5e-7").ok                           # loop gain grows with the current: keep it stable
    assert r.cmd(f"param setpoint_pA {setpoint:g}").ok       # a higher setpoint: fast settling at the low half
    r.run(2.0)
    r.core.drift = drift
    r.run(1.0)
    r.cmd("?")
    return r


def _run_calib(r, **kw):
    from stm import calib

    def send(text):
        rep = r.cmd(text)
        assert rep.ok, (text, rep.text)
        return rep

    def wait(t):
        r.run_until(lambda: r.state.snapshot(1)[0][0] >= t, 60)

    return calib.run_setpoint_steps(r.state, send, wait, **kw)


def test_setpoint_step_calibration_in_the_simulator():
    r = _calib_rig()
    res = _run_calib(r, factor=10.0, period_s=0.6, cycles=6)
    assert res["ok"], res["verdict"]
    # the simulated junction has 2 kappa = 22 / nm and kz = 22 nm/V: s = 484 /V, kz is the low end of the range
    assert res["kz_lo"] * 0.9 <= S.K_Z_NM_PER_V <= res["kz_hi"], (res["kz_lo"], res["kz_hi"])
    assert abs(res["s_per_V"] - S.DECAY_PER_NM * S.K_Z_NM_PER_V) / (S.DECAY_PER_NM * S.K_Z_NM_PER_V) < 0.15
    # the setpoint and the trip factor are put back
    assert r.core.p["setpoint_pA"] == 1000.0 and r.core.p["trip_factor"] == 10.0
    assert r.state.sys_state == "TUNNELING" and r.state.calib is res


def test_setpoint_step_calibration_cancels_thermal_drift():
    drift_nm = 0.6                                              # gap drift away from the surface, nm/s
    r = _calib_rig(drift=drift_nm)
    res = _run_calib(r, factor=10.0, period_s=0.6, cycles=8)
    assert res["ok"], res["verdict"]
    assert abs(res["s_per_V"] - S.DECAY_PER_NM * S.K_Z_NM_PER_V) / (S.DECAY_PER_NM * S.K_Z_NM_PER_V) < 0.15
    # the loop follows the drift: Z moves toward the surface by drift / kz per second
    assert abs(res["drift_V_per_s"] - (-drift_nm / S.K_Z_NM_PER_V)) < 0.012, res["drift_V_per_s"]


def test_calibration_refuses_outside_tunneling_and_restores_on_error():
    from stm import calib
    r = Rig(gap_nm=250.0)
    r.start()
    try:
        _run_calib(r)
        assert False
    except calib.CalibError as exc:
        assert "TUNNELING" in str(exc)
    r2 = _calib_rig()
    sent = []

    def send(text):
        rep = r2.cmd(text)
        sent.append(text)
        if len(sent) == 6:                                      # fail in the middle of the run
            raise RuntimeError("link lost")
        return rep

    try:
        calib.run_setpoint_steps(r2.state, send, lambda t: r2.run_until(lambda: r2.state.snapshot(1)[0][0] >= t, 60),
                                 factor=10.0, period_s=0.5, cycles=4)
        assert False
    except RuntimeError:
        pass
    assert r2.core.p["setpoint_pA"] == 1000.0 and r2.core.p["trip_factor"] == 10.0   # restored by the finally block


def test_decay_two_leg_fit_on_a_drifting_simulated_junction():
    r = Rig(gap_nm=250.0)
    r.core.drift = 0.0
    r.tunnel()
    r.core.drift = -1.5                                         # toward the surface: the return leg keeps signal
    assert r.cmd("param ki 2e-4").ok                            # the loop gain grows with the current: keep the loop stable at 4 nA
    assert r.cmd("param kp 2e-7").ok
    assert r.cmd("param setpoint_pA 4000").ok
    r.run(2.0)
    assert r.cmd("decay 0.08 0.2").ok
    assert r.run_until(lambda: len(r.state.decays) == 1, 60)
    d = r.state.decays[0]
    from stm import analysis as A
    fit = A.fit_decay_two_legs(d["t"], d["z"], d["i"], flags=d["flags"])
    assert fit["ok"], fit["verdict"]
    s_true = S.DECAY_PER_NM * S.K_Z_NM_PER_V
    assert abs(fit["s_per_V"] - s_true) / s_true < 0.12, fit["s_per_V"]
    assert fit["drift_V_per_s"] < 0                              # gap drifting toward the surface


# ---------------------------------------------------------------------------------- step size test (stepcal)
def _stepcal_rig(baseline_zc):
    """Tunnel, retract, then place the surface so that the first contact is at baseline_zc (volts)."""
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.cmd("retract")
    r.run(1.0)
    r.core.surface = False
    r.core.drift = 0.0
    # contact (detection at 0.5 x setpoint) is at gap = GAP_REF + ln(2)/DECAY; gap = G + K * Z
    r.core.G = S.GAP_REF + math.log(2.0) / S.DECAY_PER_NM - S.K_Z_NM_PER_V * baseline_zc
    r.core.dir = +1
    r.core.dead = 0.0
    r.state.stepcal = []
    return r


def _stepcal_arrays(r):
    pts = r.state.stepcal
    return (np.array([p["k"] for p in pts]), np.array([np.nan if p["zc"] is None else p["zc"] for p in pts]),
            np.array([p["t"] for p in pts]))


def test_stepcal_in_the_simulator_measures_the_step():
    """Step size and backlash test: reverse until the surface leaves the range, forward until it is back, then a
    normal approach closes the loop. The fit finds kz and both backlashes (simulated dead zone 1.56 um = 7.8 units)."""
    from stm import analysis as A
    r = _stepcal_rig(8.0)
    r.cmd("param approach_speed_Vps 4")
    units0 = r.core.units
    assert r.cmd("stepcal 20").ok
    assert r.state.sys_state in ("CALIB", "IDLE")
    assert r.run_until(lambda: r.state.stepcal_end is not None, 900)
    assert r.state.stepcal_end == "done", r.state.stepcal_end
    assert r.run_until(lambda: r.state.tunneling, 200)                 # the approach afterwards closes the loop
    pts = r.state.stepcal
    rev = [p for p in pts if p["dir"] == "r"]
    fwd = [p for p in pts if p["dir"] == "f"]
    assert abs(rev[0]["zc"] - 8.0) < 0.15                              # baseline contact where it was put
    assert rev[-1]["zc"] is None and fwd and fwd[-1]["zc"] is not None
    res = A.analyze_step_test(pts, step_nm=200.0)
    assert res["ok"], res
    assert abs(res["step_V"] - 200.0 / S.K_Z_NM_PER_V) < 0.4, res["step_V"]
    assert abs(res["kz_nm_per_V"] - S.K_Z_NM_PER_V) / S.K_Z_NM_PER_V < 0.06, res
    assert 6.5 < res["backlash_rev_units"] < 9.0, res["backlash_rev_units"]
    assert res.get("backlash_fwd_units") is not None and 6.5 < res["backlash_fwd_units"] < 9.0, res
    assert r.core.units < units0 + 1                                    # back near where it started


def test_stepcal_in_the_simulator_with_a_step_larger_than_the_range():
    from stm import analysis as A
    r = _stepcal_rig(-5.0)
    r.cmd("param approach_speed_Vps 4")
    assert r.cmd("stepcal 25").ok
    assert r.run_until(lambda: r.state.stepcal_end is not None, 900)
    res = A.analyze_step_test(r.state.stepcal)
    assert r.state.stepcal_end == "done"
    assert not res["ok"] or res["n_linear"] < 2, res


def test_stepcal_abort_and_refusals():
    r = Rig(gap_nm=250.0)
    r.cmd("p 1")
    rep = r.cmd("stepcal 5")
    assert not rep.ok and "zeroi" in rep.text
    r = _stepcal_rig(8.0)
    assert r.cmd("stepcal 30").ok
    r.run(4.0)
    assert r.state.sys_state == "CALIB" and r.cmd("retract").ok
    r.run(0.5)
    assert r.state.stepcal_end == "abort" and r.state.sys_state == "IDLE"
    assert not r.cmd("stepcal 0").ok and not r.cmd("stepcal 99").ok
    assert r.cmd("zero").ok


# ---------------------------------------------------------------------------------- sequences: unload, refusals, cancels
def test_cancelled_unload_keeps_the_home_counter_consistent():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    r.cmd("step 6")
    assert r.run_until(lambda: r.core.units == 6, 30)
    assert r.cmd("unload").ok
    r.run(0.9)                                                   # a few reverse moves are done
    assert r.cmd("retract").ok
    r.run(1.0)
    assert 0 <= r.core.units < 6                                 # the finished reverse moves were subtracted
    assert r.core.move is None


def test_stepper_parameters_are_blocked_while_a_sequence_runs():
    r = _stepcal_rig(8.0)
    assert r.cmd("stepcal 20").ok
    r.run(1.0)
    for name, val in (("dir_invert", 0), ("step_mode", 1024), ("current_mA", 200)):
        rep = r.cmd(f"param {name} {val}")
        assert not rep.ok and "busy" in rep.text, (name, rep.text)
    assert r.cmd("param kp 1e-6").ok                             # other parameters stay changeable
    r.cmd("retract")


def test_trip_factor_lower_bound():
    r = Rig()
    r.cmd("p 1")
    rep = r.cmd("param trip_factor 0.5")
    assert not rep.ok and "1.5" in rep.text
    assert r.cmd("param trip_factor 0").ok and r.cmd("param trip_factor 1.5").ok and r.cmd("param trip_factor 10").ok


def test_fb_off_during_the_settle_phase_cancels_the_approach():
    r = Rig(gap_nm=250.0)
    r.start()
    assert r.cmd("approach").ok
    for _ in range(40000):
        if r.core.ap is not None and r.core.ap["phase"] == "settle":
            break
        r.core.advance(0.01)
        r.pump()
    assert r.core.ap is not None and r.core.ap["phase"] == "settle"
    assert r.cmd("fb 0").ok
    r.run(0.2)
    assert r.state.sys_state == "IDLE" and r.state.approach_end == "fb_off"      # no space in the reason


def test_zero_is_refused_while_the_stepper_moves():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("step 5").ok
    assert r.run_until(lambda: r.core.move is not None, 20)
    rep = r.cmd("zero")
    assert not rep.ok and "stepper busy" in rep.text
    assert r.cmd("retract").ok


# ---------------------------------------------------------------------------------- signed manual step
def test_negative_step_moves_backwards_and_counts_down():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("step 4").ok
    assert r.run_until(lambda: r.core.units == 4 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.cmd("step -3").ok
    assert r.run_until(lambda: r.core.units == 1 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.state.units_since_home == 1
    hist = [h[1] for h in r.state.unit_hist]
    assert hist[:4] == [1, 2, 3, 4] and hist[-3:] == [3, 2, 1], hist           # every move is in the staircase
    assert len(r.state.steps) == 4                                             # forward moves only
    assert r.cmd("step -3").ok                                                 # past home: the counter goes negative
    assert r.run_until(lambda: r.core.units == -2 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.state.units_since_home == -2
    assert not r.cmd("step 0").ok


def test_home_and_unload_reach_the_staircase_history():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("step 3").ok
    assert r.run_until(lambda: r.core.units == 3 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.cmd("home").ok
    r.run(0.2)
    assert r.state.unit_hist[-1][1] == 0
    assert r.cmd("step 2").ok
    assert r.run_until(lambda: r.core.units == 2 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.cmd("unload").ok
    assert r.run_until(lambda: r.state.sys_state == "IDLE" and r.core.units == 0, 120)
    assert r.state.unit_hist[-1][1] == 0 and r.state.units_since_home == 0


def test_finer_step_modes_scale_the_unit():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    g0 = r.core.G
    assert r.cmd("param step_mode 128").ok
    assert r.cmd("step 8").ok
    assert r.run_until(lambda: r.core.units == 8 and r.core.move is None and not r.core.pending_steps, 60)
    moved = g0 - r.core.G
    assert 200.0 < moved < 600.0, moved                          # 8 units of 50 nm (plus the dead zone, within noise)
    assert not r.cmd("param step_mode 300").ok


def test_quarter_and_eighth_step_modes_are_accepted():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("param step_mode 32").ok and r.cmd("param step_mode 64").ok
    assert not r.cmd("param hold_current 1").ok                 # not a parameter


# ---------------------------------------------------------------------------------- measured kz and Z polarity
def _tunnel_at_86(setpoint, kp, ki):
    r = Rig(gap_nm=250.0, kz=86.0)
    for k, v in (("setpoint_pA", setpoint), ("kp", kp), ("ki", ki)):
        assert r.cmd(f"param {k} {v}").ok
    r.start()
    assert r.cmd("approach").ok
    assert r.run_until(lambda: r.state.tunneling or r.state.approach_end not in (None, "tunneling"), 300)
    assert r.state.tunneling, r.state.approach_end
    r.run(1.0)
    r.cmd("?")
    return r


def test_measured_kz_decay_defaults_scan_and_calibration():
    r = _tunnel_at_86(2000.0, 8e-8, 8e-5)              # loop gain per sample about 0.3 at 2 nA with kz = 86 nm/V
    true_s = S.DECAY_PER_NM * 86.0
    # the default decay settings (0.02 V at 0.05 V/s) resolve the steep decay (one decade per 1.2 mV)
    assert r.cmd("decay").ok
    assert r.run_until(lambda: len(r.state.decays) > 0, 120)
    r.run(1.5)
    d = r.state.decays[-1]
    res = A.fit_decay_two_legs(d["t"], d["z"], d["i"], flags=d["flags"])
    assert res["ok"] and abs(res["s_per_V"] - true_s) / true_s < 0.1, res
    # the calibration sees the same decay constant
    assert r.cmd("fb 1").ok
    r.run(1.0)
    r.cmd("?")
    cal = _run_calib(r, factor=10.0, period_s=0.6, cycles=6)
    assert cal["ok"] and abs(cal["s_per_V"] - true_s) / true_s < 0.1, cal
    # a scan with the scaled gains stays in tunneling and the image is flat to a fraction of a nanometre
    for k, v in (("scan_nx", 16), ("scan_ny", 16), ("scan_size_V", 0.5), ("line_time_s", 0.5)):
        assert r.cmd(f"param {k} {v}").ok
    assert r.cmd("scan").ok
    assert r.run_until(lambda: r.state.scan is not None and r.state.scan.finished, 200)
    assert r.state.sys_state in ("TUNNELING", "SCANNING", "IDLE")
    z = np.array(r.state.scan.z, dtype=float)
    assert np.isfinite(z).all() and np.nanstd(z) * 86.0 < 0.5, np.nanstd(z) * 86.0


def test_default_gains_are_too_high_at_2nA_with_the_measured_kz():
    """Documents why kp and ki have to follow the setpoint: P gain = kp * I * 2kappa * kz (keep below about 0.5)."""
    r = Rig(gap_nm=250.0, kz=86.0)
    r.cmd("param setpoint_pA 2000")
    r.start()
    r.cmd("approach")
    r.run_until(lambda: r.state.tunneling or r.state.approach_end not in (None, "tunneling"), 300)
    assert not r.state.tunneling and r.state.sys_state == "FAULT"        # the defaults (kp 2e-6) oscillate and trip
    assert P.PARAMS["kp"][0] * 2000.0 * S.DECAY_PER_NM * 86.0 > 2.0
    assert P.PARAMS["kp"][0] * 100.0 * S.DECAY_PER_NM * 86.0 < 0.5      # but they are fine at 100 pA



def _iv_run(v0, cmd="iv -0.5 0.5 2"):
    r = Rig(gap_nm=250.0)
    r.core.iv_v0 = v0
    r.tunnel()
    r.run(4.0)                                                    # bias settled
    assert r.cmd(cmd).ok
    assert r.run_until(lambda: len(r.state.ivs) == 1, 40)
    return r, r.state.ivs[0]


def test_iv_sweep_is_tunnel_like_and_the_loop_returns():
    r, d = _iv_run(S.IV_V0)
    assert d["end"]["reason"] == "done" and d["end"]["returned"] == "1"
    assert r.state.sys_state == "TUNNELING" and r.core.fb
    assert [e["dir"] for e in d["legs"]] == ["up", "down", "end"]
    assert abs(r.core.bias_cmd - 0.2) < 1e-9                      # back at the old bias
    res = A.analyze_iv(d["t"], d["i"], d["legs"])
    assert res["ok"] and res["verdict"].startswith("tunnel"), res["verdict"]
    assert res["g_ratio"] > 1.8 and res["leg_mismatch"] < 0.05, (res["g_ratio"], res["leg_mismatch"])
    assert np.ptp(d["z"][res["mask"]]) == 0.0                     # Z frozen during the sweep


def test_iv_sweep_of_an_ohmic_junction_is_linear():
    r, d = _iv_run(None)
    res = A.analyze_iv(d["t"], d["i"], d["legs"])
    assert res["verdict"].startswith("ohmic") and abs(res["g_ratio"] - 1.0) < 0.1, res


def test_iv_sweep_aborts_and_retracts_when_the_gap_closes():
    r = Rig(gap_nm=250.0)
    r.tunnel()
    r.run(4.0)
    assert r.cmd("iv -0.5 0.5 2").ok
    r.run(1.5)
    r.core.G -= 2.0                                               # 2 nm closer at the frozen Z: about 20 decades
    assert r.run_until(lambda: len(r.state.ivs) == 1, 20)
    d = r.state.ivs[0]
    assert d["end"]["reason"] in ("sat", "trip") and d["end"]["returned"] == "0", d["end"]
    r.run(0.5)
    assert r.state.sys_state == "IDLE" and r.core.zcmd > 9.0       # retracted
    assert abs(r.core.bias_cmd - 0.2) < 1e-9


def test_iv_and_stream_refusals_and_stream_length():
    r = Rig(gap_nm=250.0)
    r.start()
    assert not r.cmd("iv").ok                                     # not tunneling
    assert r.cmd("stream 2").ok                                   # any powered state
    assert not r.cmd("stream 1").ok                               # one at a time
    assert r.run_until(lambda: len(r.state.spectra) == 1, 10)
    sp = r.state.spectra[0]
    assert abs(len(sp["t"]) - 2 * P.ADC_RATE_HZ) < 0.05 * 2 * P.ADC_RATE_HZ, len(sp["t"])
    assert sp["start"]["state"] == "IDLE" and sp["start"]["fb"] == 0
    assert not r.cmd("stream 40").ok
    r = Rig(gap_nm=250.0)
    r.tunnel()
    assert r.cmd("decay 0.02 0.01").ok
    assert not r.cmd("stream 2").ok                               # not during a decay
    r.run_until(lambda: len(r.state.decays) == 1, 30)
    assert r.cmd("stream 2").ok
    assert not r.cmd("decay").ok and not r.cmd("iv").ok           # and nothing streaming during a stream
    r.cmd("retract")
    assert r.state.spectra and r.state.spectra[-1]["end"]["reason"] == "abort"


def _log_loop_run(setpoint_pA, kz=86.0):
    r = Rig(gap_nm=250.0, kz=kz)
    s_true = S.DECAY_PER_NM * kz
    kp, ki = A.suggest_gains_log(s_true)
    for k, v in (("setpoint_pA", setpoint_pA), ("loop_log", 1), ("kp_log", kp), ("ki_log", ki)):
        assert r.cmd(f"param {k} {v}").ok
    r.start()
    r.cmd("approach")
    r.run_until(lambda: r.state.tunneling or r.state.approach_end not in (None, "tunneling"), 300)
    assert r.state.tunneling and not r.events("fault"), (r.state.approach_end, r.state.fault)
    r.run(3.0)
    t, i, *_ = r.state.snapshot(200).T
    assert abs(np.mean(np.abs(i)) - setpoint_pA) < 0.15 * setpoint_pA, np.mean(np.abs(i))
    assert r.state.sys_state == "TUNNELING"


def test_log_loop_with_one_gain_setting_works_from_100pA_to_5nA():
    """The linear loop needs kp/ki to follow the setpoint (the 2 nA test above); the log loop does not."""
    for sp in (100.0, 1000.0, 5000.0):
        _log_loop_run(sp)


def test_switching_between_the_loops_does_not_step_z():
    r = Rig(gap_nm=250.0, kz=86.0)
    r.cmd("param setpoint_pA 200")
    r.cmd("param kp 8e-7")
    r.cmd("param ki 8e-4")
    kp, ki = A.suggest_gains_log(S.DECAY_PER_NM * 86.0)
    r.cmd(f"param kp_log {kp}")
    r.cmd(f"param ki_log {ki}")
    r.cmd("param approach_speed_Vps 0.2")                       # s = 1400 /V here: a slow ramp keeps the overshoot small
    r.cmd("param dac_sd_div 8")                                 # and one DAC step would be a 54 % current step
    r.start()
    r.cmd("approach")
    r.run_until(lambda: r.state.tunneling, 300)
    assert r.state.tunneling
    r.run(2.0)
    z_before = r.core.zcmd
    assert r.cmd("param loop_log 1").ok
    r.run(0.05)
    assert abs(r.core.zcmd - z_before) < 0.01, (z_before, r.core.zcmd)       # no step in volts
    r.run(2.0)
    assert r.cmd("param loop_log 0").ok
    r.run(2.0)
    assert r.state.sys_state == "TUNNELING" and not r.events("fault")


def test_reversed_z_polarity_fails_safe():
    r = Rig(gap_nm=250.0, kz=86.0)
    assert r.cmd("p 1").ok
    assert r.cmd("param z_invert 0").ok                                   # the wrong polarity for this hardware
    assert r.cmd("bias 0.2", run=4.0).ok and r.cmd("zeroi", run=0.2).ok
    assert r.cmd("approach").ok
    r.run_until(lambda: r.state.tunneling or r.state.approach_end is not None, 600)
    assert not r.state.tunneling and r.state.sys_state in ("IDLE", "FAULT")
    assert r.state.approach_end in ("overrange", "contact", "fault"), r.state.approach_end
    assert not r.cmd("param z_invert 1").ok                               # refused while Z sits at the retract limit
    assert r.cmd("dc Z 0").ok
    r.run(1.0)
    assert r.cmd("param z_invert 1").ok and r.core.p["z_invert"] == 1.0   # back to the default polarity
    assert r.cmd("dc Z 5").ok
    r.run(1.0)
    assert not r.cmd("param z_invert 0").ok                               # refused with Z away from 0


def test_calibration_plot_shows_the_steps_without_drift_offset():
    """Regression: the plot showed raw Z (a drift ramp hiding the setpoint steps) and a huge offset in the lower panel."""
    from matplotlib.figure import Figure
    from stm import calib
    r = _calib_rig(drift=0.6)                                   # 0.6 nm/s drift: much larger than the steps
    res = _run_calib(r, factor=10.0, period_s=0.6, cycles=6)
    assert res["ok"]
    fig = Figure(figsize=(6, 4))
    calib.draw_result(fig, res)
    ax1, ax2 = fig.axes
    y1 = np.concatenate([ln.get_ydata() for ln in ax1.lines])
    y2 = np.concatenate([ln.get_ydata() for ln in ax2.lines])
    step_mV = 1e3 * math.log(10.0) / res["s_per_V"]             # Z shift per decade of current
    assert np.ptp(y1) < 3.0 * step_mV + 1.0, (np.ptp(y1), step_mV)   # a flat trace with steps, not a ramp
    assert np.abs(y2).max() < 100.0, np.abs(y2).max()             # relative values, not tens of volts
    assert ax1.get_ylabel().startswith("Z minus drift")


def test_step_chunk_can_be_one_long_move():
    r = Rig(gap_nm=900.0)
    r.cmd("p 1")
    assert r.cmd("param step_chunk 100").ok and not r.cmd("param step_chunk 501").ok
    assert r.cmd("step 100").ok
    assert r.run_until(lambda: r.core.units == 100 and r.core.move is None and not r.core.pending_steps, 60)
    assert r.core.n_moves == 1 and len(r.state.steps) == 1          # a single move, no pause in between

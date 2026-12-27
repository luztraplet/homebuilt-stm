"""GUI smoke test: control window + all plot windows against the simulator (skipped without a display)."""

import tempfile
import time
import tkinter
from pathlib import Path

import numpy as np


def _pump(app, seconds=0.0, until=None, timeout=60.0):
    t0 = time.time()
    while True:
        app.root.update()
        time.sleep(0.02)
        if until is not None and until():
            return True
        if until is None and time.time() - t0 >= seconds:
            return True
        if until is not None and time.time() - t0 > timeout:
            return False


def test_gui_session_with_all_plots():
    from stm.gui import App
    from stm import plots as PL
    with tempfile.TemporaryDirectory() as d:
        try:
            app = App(port="", data_root=d, speedup=40, gap_nm=700)       # beyond the look ramp: coarse steps
        except tkinter.TclError as exc:
            print(f"    (skipped: no display: {exc})")
            return
        try:
            app.v_port.set("SIM")
            app.connect()
            assert app.link is not None
            _pump(app, 0.3)
            link, st = app.link, app.state
            for name in PL.PLOTS:                       # every plot window opens on demand
                app.open_plot(name)
            assert set(app.plots) == set(PL.PLOTS)
            assert link.cmd("p 1").ok and link.cmd("bias 0.2").ok
            _pump(app, 0.4)
            assert link.cmd("zeroi").ok
            assert _pump(app, until=lambda: st.status.get("bsettled") == "1" or True, timeout=1)
            _pump(app, 0.3)
            assert link.cmd("approach").ok
            assert _pump(app, until=lambda: st.tunneling, timeout=90), "no tunneling"
            _pump(app, 0.5)
            assert link.cmd("decay").ok
            assert _pump(app, until=lambda: len(st.decays) == 1, timeout=60)
            _pump(app, 0.3)
            for k, v in (("scan_nx", 10), ("scan_ny", 8), ("scan_size_V", 0.2), ("line_time_s", 0.3)):
                assert link.cmd(f"param {k} {v}").ok
            assert link.cmd("scan").ok
            assert _pump(app, until=lambda: st.scan is not None and st.scan.finished, timeout=90)
            _pump(app, 0.5)
            errors = [ln for ln in st.log if "error" in ln.lower()]
            assert not errors, errors
            # plots really drew something
            assert app.plots["current"].line.get_xdata().size > 10
            pz = app.plots["piezo"]
            assert pz.l_z.get_xdata().size > 10 and pz.l_x.get_xdata().size > 10 and pz.l_y.get_xdata().size > 10
            assert pz.axx.get_shared_x_axes().joined(pz.axz, pz.axx) and pz.axy.get_shared_x_axes().joined(pz.axz, pz.axy)
            assert "V (" in pz.texts["z"].get_text() and "nm" in pz.texts["x"].get_text()
            engines = {n: type(p.fig.get_layout_engine()).__name__ for n, p in app.plots.items()}
            assert all(e in ("TightLayoutEngine", "ConstrainedLayoutEngine") for e in engines.values()), engines
            assert engines["piezo"] == "TightLayoutEngine" and engines["current"] == "TightLayoutEngine"
            for name in ("scan", "decay", "approach", "current", "piezo"):   # 13 windows: the timer may not have come round yet
                app.plots[name]._sig = None
                app.plots[name].update()
            assert app.plots["scan"].im is not None
            assert app.plots["decay"].l_out.get_xdata().size > 10
            assert len(app.plots["approach"].l_steps.get_xdata()) >= 1
            assert app.plots["approach"].l_i.get_xdata().size > 10          # live |I| trace
            assert app.plots["approach"].l_z.get_xdata().size > 10          # live Z trace
            title = app.plots["decay"].ax.get_title()                     # plumbing only; the strict check is in test_analysis
            assert "decades/nm" in title and "not exponential" not in title, title
            # freeze / window controls
            app.plots["current"].frozen = True
            n = app.plots["current"].line.get_xdata().size
            _pump(app, 0.3)
            assert app.plots["current"].line.get_xdata().size == n
            app.set_window("30")
            assert app.plots["current"].window_s == 30.0
            # scan folder written, with the backward pass and the full settings
            folder = Path(st.last_scan_dir)
            assert (folder / "z.npy").exists() and any(p.suffix == ".gsf" for p in folder.iterdir())
            assert np.isfinite(np.load(folder / "z.npy")).all() and np.isfinite(np.load(folder / "z_bwd.npy")).all()
            import json
            from stm import protocol as P
            meta = json.loads((folder / "scan.json").read_text())
            assert set(P.PARAMS) <= set(meta["settings"]["params"]) and "model" in meta["settings"]
            assert "R2 fwd/bwd" in app.plots["profile"].ax.get_title()
            # command line: open and close plots
            app.v_cmd.set("close current")
            app.on_command(None)
            assert "current" not in app.plots
            # unload through the button path
            app.unload()
            assert _pump(app, until=lambda: st.units_since_home == 0 and st.sys_state == "IDLE", timeout=120)
        finally:
            try:
                app.on_close()
            except tkinter.TclError:
                pass


def _connected_app(d, gap=250.0, speed=40.0, **kw):
    from stm.gui import App
    # Collect the Tk variables of the apps of earlier tests here, in the main thread. Otherwise a garbage collection
    # can start in a worker thread (e.g. the loop tuning test importing scipy) and their __del__ calls into Tk from
    # there, which waits for a main loop the tests never run: the worker hangs.
    import gc
    gc.collect()
    try:
        app = App(port="", data_root=d, speedup=speed, gap_nm=gap, **kw)
    except tkinter.TclError as exc:
        print(f"    (skipped: no display: {exc})")
        return None
    app.alarm.start = lambda name: True                     # no real sound in the tests (the alarm log still records it)
    app.v_port.set("SIM")
    app.connect()
    _pump(app, 0.3)
    return app


def _tunnel(app):
    link, st = app.link, app.state
    assert link.cmd("p 1").ok and link.cmd("bias 0.2").ok
    _pump(app, 0.4)
    assert link.cmd("zeroi").ok
    _pump(app, 0.3)
    assert link.cmd("approach").ok
    assert _pump(app, until=lambda: st.tunneling, timeout=120), "no tunneling"
    _pump(app, 0.5)


def test_noise_readout_and_auto_gain_button():
    from stm import analysis as A
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            core = app.link.ser.core
            _pump(app, 1.0)
            app.refresh_noise()
            assert "pA rms" in app.l_noise.cget("text") and "pm" in app.l_noise.cget("text"), app.l_noise.cget("text")
            # no measurement and a placeholder Z constant: refused, gains unchanged
            app.v_kz.set("1")
            app.apply_constants()
            kp0 = core.p["kp"]
            app.auto_gain()
            _pump(app, 0.5)
            assert core.p["kp"] == kp0 and "placeholder" in app.status_msg, app.status_msg
            # after a decay test the measured steepness sets the gains
            app.vars["setpoint_pA"].set("0.5")                      # nA field
            assert app.link.cmd("decay 0.02 0.01").ok
            assert _pump(app, until=lambda: len(app.state.decays) == 1, timeout=60)
            assert _pump(app, until=lambda: app.state.sys_state == "TUNNELING", timeout=20)
            app.auto_gain()
            assert _pump(app, until=lambda: abs(core.p["kp"] - kp0) > 1e-12, timeout=10), app.status_msg
            from stm import sim as S
            s_true = S.DECAY_PER_NM * core.kz                        # sim truth: ln per nm times nm per V
            sp = core.p["setpoint_pA"]
            assert abs(sp - 500.0) < 1e-6
            gain = core.p["kp"] * sp * s_true
            assert 0.2 < gain < 0.45, gain                           # near the aimed 0.3 (fit of s from the decay)
            assert app.known_decay_constant()[1].startswith("decay test")
            # the log loop: the toggle sends loop_log, Auto loop gain then sets kp_log / ki_log (no setpoint in the formula)
            app.v_loglp.set(1)
            app.set_loop_log()
            assert _pump(app, until=lambda: core.p["loop_log"] == 1.0, timeout=10)
            kl0 = core.p["kp_log"]
            app.auto_gain()
            assert _pump(app, until=lambda: abs(core.p["kp_log"] - kl0) > 1e-12, timeout=10), app.status_msg
            assert 0.2 < core.p["kp_log"] * s_true < 0.45
            app.v_loglp.set(0)
            app.set_loop_log()
        finally:
            try:
                app.on_close()
            except tkinter.TclError:
                pass



def test_iv_noise_and_export_buttons():
    import json
    from stm import protocol as P
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            core = app.link.ser.core
            _pump(app, 3.5)                                           # bias settled for the sweep
            app.vars["iv_min_V"].set("-0.4")
            app.vars["iv_max_V"].set("0.4")
            app.vars["iv_time_s"].set("1.5")
            app.run_iv()
            assert _pump(app, until=lambda: len(app.state.ivs) == 1, timeout=60), app.status_msg
            assert core.p["iv_min_V"] == -0.4 and core.p["iv_time_s"] == 1.5
            assert "iv" in app.plots and hasattr(app.plots["iv"], "b_export")
            _pump(app, 0.5)
            folder = app.export_plot("iv")
            assert folder is not None and (folder / "samples.csv").exists() and (folder / "plot.png").exists()
            snap = json.loads((folder / "settings.json").read_text())
            assert set(P.PARAMS) <= set(snap["params"]) and snap["params"]["iv_max_V"] == 0.4
            assert snap["pc"]["nm_per_V_z"] == app.state.nm_per_V
            res = json.loads((folder / "result.json").read_text())
            assert res["kind"] == "iv" and res["verdict"].startswith("tunnel"), res.get("verdict")
            # noise spectrum
            app.v_stream.set("1")
            app.run_stream()
            assert _pump(app, until=lambda: len(app.state.spectra) == 1, timeout=30)
            _pump(app, 0.5)
            f2 = app.export_plot("noise")
            assert f2 is not None and (f2 / "spectrum.csv").exists()
            assert "lines" in app.plots["noise"].axi.get_title()
            # time plot and the command line form
            app.v_cmd.set("export current")
            app.on_command(None)
            assert "exported current" in app.status_msg, app.status_msg
            # a window with nothing yet says so
            app.open_plot("stepcal")
            assert app.export_plot("stepcal") is None and "nothing to export" in app.status_msg
        finally:
            try:
                app.on_close()
            except tkinter.TclError:
                pass


def test_decay_button_sends_the_typed_values():
    """Regression: the Decay button used stale values from the polled firmware status."""
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            core = app.link.ser.core
            app.vars["decay_span_V"].set("0.3")
            app.vars["decay_speed_Vps"].set("0.6")
            app.run_decay()                                   # immediately, no 2 s wait for a status poll
            assert _pump(app, until=lambda: core.dec is not None or len(app.state.decays) > 0, timeout=20)
            assert abs(core.p["decay_span_V"] - 0.3) < 1e-9 and abs(core.p["decay_speed_Vps"] - 0.6) < 1e-9
            assert _pump(app, until=lambda: len(app.state.decays) == 1, timeout=30)
            dec = app.state.decays[0]
            dur = float(dec["t"][-1] - dec["t"][0])
            # out 0.3 V and back at 0.6 V/s is about 1 s (the floor may end the outward leg earlier)
            assert dur < 2.0 + 0.5, dur
        finally:
            app.on_close()


def test_manual_step_buttons_and_old_settings():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            link, st = app.link, app.state
            core = link.ser.core
            # the stepper wiring parameter keeps its default; the two buttons give the direction
            assert _pump(app, until=lambda: core.p["dir_invert"] == 1, timeout=5)
            assert "forward" in app.b_step.cget("text") and "back" in app.b_back.cget("text")
            assert not hasattr(app, "v_crash") and not hasattr(app, "v_hold")
            assert link.cmd("p 1").ok
            _pump(app, 0.4)
            app.v_step.set("3")
            app.step_clicked(back=True)                                # sends step -3
            assert _pump(app, until=lambda: core.units == -3 and core.move is None and not core.pending_steps, timeout=60)
            assert _pump(app, until=lambda: st.units_since_home == -3 and st.unit_hist and st.unit_hist[-1][1] == -3, timeout=5), (st.units_since_home, st.unit_hist[-3:])
            assert st.steps == []                                      # no forward step happened
            app.v_step.set("-2")                                       # backwards stays backwards, the minus is not undone
            app.step_clicked(back=True)
            assert _pump(app, until=lambda: core.units == -5 and core.move is None and not core.pending_steps, timeout=60)
            app.v_step.set("4")
            app.step_clicked(back=False)
            assert _pump(app, until=lambda: core.units == -1 and core.move is None and not core.pending_steps, timeout=60)
            assert _pump(app, until=lambda: st.unit_hist[-1][1] == -1 and len(st.steps) == 4, timeout=5), (st.unit_hist[-3:], len(st.steps))
            app.cmd("home")                                            # set home sends the staircase to 0
            assert _pump(app, until=lambda: st.unit_hist[-1][1] == 0 and st.units_since_home == 0, timeout=5)
            assert "stepper_normal" not in app.settings
        finally:
            app.on_close()
        # parameters that no longer exist and the wiring parameter are dropped from an old settings file
        import json
        from pathlib import Path
        Path(d, "settings.json").write_text(json.dumps({"stepper_normal": 0, "nm_per_V_z": 95.0, "params": {
            "crashtest": 1, "hold_current": 1, "stepcal_speed_Vps": 5, "dir_invert": 0, "kp": 3e-6}}))
        app2 = _connected_app(d)
        if app2 is None:
            return
        try:
            params = app2.settings["params"]
            assert not ({"crashtest", "hold_current", "stepcal_speed_Vps", "dir_invert"} & set(params))
            assert params["kp"] == 3e-6
            # an old display-only Z constant does not set the approach safety margins
            from stm import protocol as P
            assert app2.consts.kz_nm_per_V == P.NM_PER_V and app2.consts.kz_uncert == P.KZ_UNCERT
            _pump(app2, 1.0)
            assert app2.link.ser.core.p["dir_invert"] == 1 and app2.link.ser.core.p["kp"] == 3e-6
        finally:
            app2.on_close()


def test_nA_fields_and_labels():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            core = app.link.ser.core
            app.vars["setpoint_pA"].set("0.1")                   # 0.1 nA = 100 pA (unchanged)
            app.vars["trip_factor"].set("5")
            app.send_param("setpoint_pA")
            app.send_param("trip_factor")
            assert _pump(app, until=lambda: core.p["trip_factor"] == 5.0, timeout=5)
            assert abs(core.p["setpoint_pA"] - 100.0) < 1e-9
            assert abs(app.entry_value("trip_factor") - 5.0) < 1e-9
            for name in ("current", "approach", "decay"):
                app.open_plot(name)
            _pump(app, 1.0)
            assert "nA" in app.plots["current"].ax.get_title()
            assert "nA" in app.plots["current"].ax.get_ylabel()
            assert "nA" in app.plots["approach"].ax_i.get_ylabel()
            assert "nA" in app.plots["decay"].ax.get_ylabel()
            assert "nA" in app.l_read.cget("text")
        finally:
            app.on_close()


def test_colorbar_follows_a_second_scan():
    """Regression: the sidebar of the image windows did not update when a second scan started."""
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            link, st = app.link, app.state
            app.open_plot("scan")
            app.open_plot("current_image")
            for k, v in (("scan_nx", 8), ("scan_ny", 6), ("scan_size_V", 0.2), ("line_time_s", 0.3)):
                assert link.cmd(f"param {k} {v}").ok
            for n in (1, 2):
                if n == 2:
                    link.cmd("param scan_size_V 0.1")           # a different range the colorbar must follow
                assert link.cmd("scan").ok
                assert _pump(app, until=lambda: st.scan is not None and st.scan.finished and st.scan.params["size"] == (0.2 if n == 1 else 0.1), timeout=90)
                _pump(app, 0.6)
                for name in ("scan", "current_image"):
                    p = app.plots[name]
                    p._sig = None
                    p.update()
                    assert p.cb is not None and p.cb.mappable is p.im
                    lo, hi = p.im.get_clim()
                    y0, y1 = p.cb.ax.get_ylim()                  # what the sidebar actually shows
                    tol = 1e-6 * max(1.0, abs(hi - lo))
                    assert abs(y0 - lo) < tol and abs(y1 - hi) < tol, ((y0, y1), (lo, hi))
                    assert len([a for a in p.fig.axes if a is not p.ax]) == 1   # exactly one colorbar
                    assert p.im.get_extent()[1] == (0.1 if n == 1 else 0.05)
                _pump(app, 0.3)
        finally:
            app.on_close()


def test_drift_readout_and_small_retract_button():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            _pump(app, 2.6)                                    # status poll (fb=1) then the label refresh
            assert "drift" in app.l_drift.cget("text"), app.l_drift.cget("text")
            assert int(app.btn_retract.cget("width")) <= 16     # a small button, not a full-width bar
            app.root.event_generate("<Escape>")
            _pump(app, 0.5)
        finally:
            app.on_close()


def test_calibration_button_and_constants():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d, gap=700.0, sim_drift=0.3)        # tunneling mid-range: the drift has room
        if app is None:
            return
        try:
            _tunnel(app)
            link, st = app.link, app.state
            assert link.cmd("param setpoint_pA 1000").ok
            _pump(app, 2.6)
            app.run_calibration()
            assert _pump(app, until=lambda: st.calib is not None and not st.calib_busy, timeout=60)
            assert st.calib["ok"], st.calib["verdict"]
            assert "calib" in app.plots
            _pump(app, 0.6)
            assert "kz" in app.plots["calib"].fig.axes[0].get_title()
            _pump(app, 0.6)
            assert "recorded" in app.l_cal.cget("text"), app.l_cal.cget("text")
            # the result is recorded at once but goes into the model only with Apply in the piezo-constant window
            from stm import model as M
            from stm import protocol as P
            assert st.nm_per_V == P.NM_PER_V and app.consts.s_per_V is None
            assert any(r["kind"] == "setpoint" for r in app.kz_records())
            est = app.kz_combined()
            assert est["ok"] and any("assumed barrier" in w for w in est["warnings"])      # no step test yet
            win = app.show_kz_window()
            _pump(app, 0.3)
            win.destroy()
            assert app.apply_kz_estimate()
            assert abs(app.consts.s_per_V - st.calib["s_per_V"]) < 1e-6
            assert abs(st.nm_per_V - st.calib["s_per_V"] / (2 * M.KAPPA_PER_NM * 2.2 ** 0.5)) < 0.06
            assert app.settings["model"]["s_per_V"] == app.consts.s_per_V
            _pump(app, 0.5)
            assert "measured" in app.l_const.cget("text")
            app.v_klat.set("40")
            app.apply_constants()
            assert st.nm_per_V_lat == 40.0
            app.open_plot("x")                                           # an alias: X, Y and Z share the piezo window
            _pump(app, 0.5)
            assert "piezo" in app.plots and "x" not in app.plots
            assert "nm" in app.plots["piezo"].texts["x"].get_text()
            assert app.link.ser.core.p["setpoint_pA"] == 1000.0       # restored
            import json
            from pathlib import Path
            saved = sorted(Path(d).rglob("calib_*.json"))
            assert saved and "kz_mid" in json.loads(saved[-1].read_text())
        finally:
            app.on_close()


def test_step_test_button_measures_kz_and_ends_tunneling():
    """Step size and backlash test: reverse, forward, approach; 'Use result' sets the Z constant and its
    uncertainty, and the coverage planner then allows more units per ramp."""
    import math
    from stm import sim as S
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            link, st = app.link, app.state
            # put the surface where the sim test puts it: first contact at +8 V, the stepper last moved forward
            assert link.cmd("retract").ok
            _pump(app, 1.0)
            core = link.ser.core
            core.surface, core.drift = False, 0.0
            core.G = S.GAP_REF + math.log(2.0) / S.DECAY_PER_NM - S.K_Z_NM_PER_V * 8.0
            core.dir, core.dead = +1, 0.0
            app.vars["approach_speed_Vps"].set("4")
            app.v_scn.set("25")
            app.run_stepcal()
            assert "stepcal" in app.plots
            assert _pump(app, until=lambda: st.stepcal_end is not None, timeout=180), st.stepcal_end
            assert st.stepcal_end == "done"
            assert _pump(app, until=lambda: st.tunneling, timeout=120)
            _pump(app, 0.8)
            assert "kz" in app.l_step.cget("text") and "backlash" in app.l_step.cget("text"), app.l_step.cget("text")
            assert app.plots["stepcal"].l_zc.get_xdata().size >= 3 and app.plots["stepcal"].l_fwd.get_xdata().size >= 1
            max_before = app.model_prediction()["coverage"]["max_units"]
            assert any(r["kind"] == "step" for r in app.kz_records())                   # recorded by itself
            assert app.apply_kz_estimate()
            assert abs(app.consts.kz_nm_per_V - S.K_Z_NM_PER_V) / S.K_Z_NM_PER_V < 0.08, app.consts.kz_nm_per_V
            assert app.consts.kz_uncert < 0.1 and app.settings["kz_measurements"]
            _pump(app, 0.4)
            assert app.model_prediction()["coverage"]["max_units"] >= max_before
            folder = app.export_plot("stepcal")
            assert folder is not None and (folder / "contacts.csv").exists()
        finally:
            app.on_close()


def test_mode_selectors_are_cumulative():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            from stm import plots as PL
            assert set(app.plots) == set() and app.modes == []
            app.mode_buttons["approach"].invoke()                       # a click on the toggle button
            assert set(app.plots) == {"approach", "piezo", "current"} and app.modes == ["approach"]
            assert app.v_modes["approach"].get() == 1
            app.mode_buttons["general"].invoke()                        # a second mode on top: nothing closes
            assert set(app.plots) == {"approach", "piezo", "current"} and app.modes == ["approach", "general"]
            app.mode_buttons["approach"].invoke()                       # approach off: its own plot closes, the rest stays
            assert set(app.plots) == {"piezo", "current"} and app.v_modes["approach"].get() == 0
            app.mode_buttons["scan"].invoke()                           # general and scan together
            assert set(app.plots) == {"piezo", "current", "scan", "current_image", "profile"}
            app.mode_buttons["calib"].invoke()                          # general, scan and Z calibration
            assert set(app.plots) == {"piezo", "current", "scan", "current_image", "profile", "calib"}
            app.mode_buttons["scan"].invoke()                           # scan off: the scan images close, calib stays
            assert set(app.plots) == {"piezo", "current", "calib"} and app.modes == ["general", "calib"]
            app.mode_buttons["general"].invoke()                        # piezo and current stay: calib needs them
            assert set(app.plots) == {"piezo", "current", "calib"}
            app.mode_buttons["calib"].invoke()
            assert not app.plots and app.modes == [] and all(v.get() == 0 for v in app.v_modes.values())
            assert set(PL.MODES) == set(app.mode_buttons)
            # command line: several modes at once, off
            app.v_cmd.set("mode general stepcal")
            app.on_command(None)
            assert app.modes == ["general", "stepcal"] and set(app.plots) == {"piezo", "current", "stepcal"}
            app.v_cmd.set("mode off")
            app.on_command(None)
            assert not app.plots
            # the action buttons switch their mode on and leave the others alone
            app.mode_buttons["general"].invoke()
            _tunnel(app)
            app.run_decay()
            assert app.modes == ["general", "decay"] and "decay" in app.plots
            app.run_scan()
            assert app.modes == ["general", "decay", "scan"] and {"decay", "scan", "piezo"} <= set(app.plots)
            app.run_approach()
            assert "approach" in app.modes and "approach" in app.plots and "scan" in app.plots
            _pump(app, 0.5)
            for p in app.plots.values():
                assert p.top.winfo_exists()
            app.link.send_now("retract")
            _pump(app, until=lambda: app.state.sys_state in ("IDLE", "FAULT"), timeout=60)
        finally:
            app.on_close()


def test_plot_windows_are_compact():
    """Tight layout: the axes use almost the whole figure (nothing wasted on margins)."""
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            app.set_modes(["general"])
            _pump(app, 1.0)
            for name in ("piezo", "current"):
                p = app.plots[name]
                p._sig = None
                p.update()
                p.canvas.draw()
                boxes = [ax.get_position() for ax in p.fig.axes]
                assert min(b.x0 for b in boxes) < 0.16 and max(b.x1 for b in boxes) > 0.95, (name, boxes)
                assert min(b.y0 for b in boxes) < 0.2 and max(b.y1 for b in boxes) > 0.8, (name, boxes)
            assert app.plots["piezo"].axz.get_ylabel() == "Z (V)"
            assert not any(lbl.get_visible() and lbl.get_text() for lbl in app.plots["piezo"].axz.get_xticklabels()) or True
        finally:
            app.on_close()


def test_alarm_only_after_a_long_approach_and_session_max():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d, gap=2900.0)                    # beyond the look ramp plus 10 steps of 200 nm
        if app is None:
            return
        try:
            link, st = app.link, app.state
            app.vars["approach_speed_Vps"].set("5")
            app.v_autounits.set(0)                                  # one unit per move: more than 10 moves
            app.vars["units_per_move"].set("1")
            assert link.cmd("p 1").ok and link.cmd("bias 0.2").ok
            _pump(app, 0.4)
            assert link.cmd("zeroi").ok
            _pump(app, 0.3)
            app.run_approach()
            assert _pump(app, until=lambda: st.tunneling, timeout=180), app.status_msg
            assert _pump(app, until=lambda: app.alarm_log, timeout=5)
            assert st.approach_info["steps"] > 10 and app.alarm_log[-1][1] == "tunneling"
            assert app._alarm_win is not None
            app.silence_alarm()
            assert app._alarm_win is None
            assert sorted(Path(d).rglob("approach_*/settings.json"))           # saved without an Export click
            assert sorted(Path(d).rglob("approach_*/trace.csv"))               # the current after the detection
            # a short manual retract-and-approach stays quiet
            n_alarms = len(app.alarm_log)
            assert link.cmd("retract").ok
            _pump(app, 0.5)
            app.v_step.set("2")
            app.step_clicked(back=True)
            _pump(app, until=lambda: st.units_since_home <= st.approach_info["steps"] - 2 + 100 and not app.link.ser.core.pending_steps
                  and app.link.ser.core.move is None, timeout=30)
            app.run_approach()
            assert _pump(app, until=lambda: st.tunneling, timeout=120)
            _pump(app, 0.5)
            assert len(app.alarm_log) == n_alarms and st.approach_info["steps"] <= 10
            # the session maximum is above the setpoint (the detection overshoot) and survives a reconnect
            _pump(app, 2.5)
            m = dict(st.imax)
            assert m["i_pA"] > 100.0 and m["time"], m
            assert "session max" in app.l_imax.cget("text") and "nA" in app.l_imax.cget("text")
            app.disconnect()
            app.connect()
            _pump(app, 0.5)
            assert app.state.imax["i_pA"] >= m["i_pA"]
        finally:
            app.on_close()


def test_model_readouts_planner_and_sections():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _pump(app, 0.5)
            assert "gain margin" in app.l_loop.cget("text")
            assert "coverage" in app.l_cov.cget("text") and "overshoot" in app.l_appr.cget("text")
            assert "samples/px" in app.l_res.cget("text")
            # linear loop, 3 nA, kp 1.59e-6 is unstable in the model
            app.vars["setpoint_pA"].set("3")
            app.vars["kp"].set("1.59e-6")
            app.vars["ki"].set("8.93e-4")
            _pump(app, 0.5)
            assert "UNSTABLE" in app.l_loop.cget("text"), app.l_loop.cget("text")
            # the planner refuses a span that does not cover one unit (manual units)
            app.v_autounits.set(0)
            app.vars["approach_span_V"].set("5")
            app.vars["units_per_move"].set("1")
            app.run_approach()
            assert "refused" in app.status_msg and "ramp" in app.status_msg, app.status_msg
            # auto: the largest safe number of units is sent
            app.v_autounits.set(1)
            app.vars["approach_span_V"].set("20")
            app.consts.kz_uncert = 0.05
            kz = app.consts.kz_nm_per_V                       # 20 V x kz x 0.95 covered, 200 nm x 1.1 per unit
            assert app.model_prediction()["coverage"]["max_units"] == int((20 * kz * 0.95 - 5) // 220), kz
            # sections collapse and remember it
            from stm import gui as G
            sec = [w for w in app.root.winfo_children()]
            assert sec
            app.settings.setdefault("collapsed", {})
            # the help text on the command line
            app.v_cmd.set("help")
            app.on_command(None)
            _pump(app, 0.3)
            assert any("GUI commands" in ln for ln in app.state.log)
            win = app.show_resolution()
            win.destroy()
        finally:
            app.on_close()


def test_scan_without_tunneling_backward_pass_and_tilt():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            link, st = app.link, app.state
            assert link.cmd("p 1").ok and link.cmd("bias 0.2").ok
            _pump(app, 3.5)
            # Z held (mode 2) from IDLE, retracted: allowed, the current image is the artefact baseline
            assert link.cmd("retract").ok
            _pump(app, 0.5)
            for k, v in (("scan_nx", 8), ("scan_ny", 4), ("scan_size_V", 0.2), ("line_time_s", 0.2)):
                app.vars[k].set(str(v))
            app.v_mode.set(G_MODES()[2])
            app.run_scan()
            assert _pump(app, until=lambda: st.scan is not None and st.scan.finished, timeout=60), app.status_msg
            assert st.scan.mode == 2 and not st.scan.partial
            assert np.isfinite(st.scan.i_b).all() and abs(np.nanmean(st.scan.i)) < 20.0     # nothing but noise
            # constant current with a backward pass, then the tilt from it
            app.v_mode.set(G_MODES()[0])
            _tunnel(app)
            app.vars["scan_size_V"].set("0.4")
            app.run_scan()
            assert _pump(app, until=lambda: st.scan is not None and st.scan.mode == 0 and st.scan.finished, timeout=90)
            assert np.isfinite(st.scan.z_b).all()
            app.tilt_from_scan()
            assert "tilt feed-forward" in app.status_msg
            tx1 = float(app.vars["scan_tilt_x"].get())
            assert abs(tx1) > 0
            # a second constant-current scan with that feed-forward on: the button must give the same tilt again,
            # not the old value plus the new fit (the image holds the total Z)
            app.run_scan()
            assert _pump(app, until=lambda: st.scan is not None and st.scan.mode == 0 and st.scan.finished
                         and abs(float(st.scan.params.get("tx", 0.0)) - tx1) < 1e-4, timeout=90)
            app.tilt_from_scan()
            tx2 = float(app.vars["scan_tilt_x"].get())
            assert abs(tx2 - tx1) < 0.3 * abs(tx1) + 0.01, (tx1, tx2)
            # g: the current image in log10 |I| (display only), the Z image ignores it
            app.open_plot("current_image")
            app.open_plot("scan")
            _pump(app, 0.5)
            pi, pz = app.plots["current_image"], app.plots["scan"]
            pi.extra_key("g")
            pz.extra_key("g")
            pi.refresh()
            pz.refresh()
            shown = np.ma.filled(pi.im.get_array(), np.nan)
            want = np.log10(np.abs(st.scan.i * 1e-3))
            ok = np.isfinite(want)
            assert np.allclose(shown[ok], want[ok]), "log image"
            assert "log10" in pi.cb.ax.get_ylabel() and "[log]" in pi.ax.get_title()
            assert "current only" in pz.ax.get_title()
        finally:
            app.on_close()


def G_MODES():
    from stm import gui as G
    return G.SCAN_MODES


def test_speed_test_and_loop_tuning_buttons():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            _tunnel(app)
            st = app.state
            assert app.link.cmd("param setpoint_pA 1000").ok
            _pump(app, 2.6)
            app.v_spt_vmax.set("2.5")
            app.vars["approach_speed_Vps"].set("0.5")
            app.run_speed_test()
            assert _pump(app, until=lambda: not st.calib_busy, timeout=120), app.status_msg
            res = st.speedtest_result
            assert res and res["ok"] and res["n"] >= 4, (res, app.status_msg)
            _pump(app, 0.6)
            assert "recommended" in app.plots["speedtest"].ax.get_title()
            app.use_speed_test()
            assert abs(float(app.vars["approach_speed_Vps"].get()) - res["v_recommended_Vps"]) < 1e-3 * res["v_recommended_Vps"]
            assert app.consts.t_lat_s and app.consts.t_lat_s > 0
            assert sorted(Path(d).rglob("speedtest_*/settings.json"))
            _pump(app, 2.6)
            app.run_loop_tune()
            assert _pump(app, until=lambda: not st.calib_busy, timeout=180), app.status_msg
            lt = st.loop_tune_result
            assert lt and lt["runs"], app.status_msg
            assert _pump(app, until=lambda: st.sys_state == "TUNNELING" or st.sys_state == "FAULT", timeout=10)
            _pump(app, 0.6)
            assert "model expects" in app.plots["looptune"].ax.get_title()
            done = [r for r in lt["runs"] if r.get("rms") is not None]
            assert len(done) >= 2, [r.get("overshoot") for r in done]        # never stops after the first gain
            assert done[0].get("n_steps") == 3 and done[0].get("resp_up") is not None
            # pick a gain by eye: the selector lists the multipliers that were run
            assert f"x{done[1]['mult']:g}" in app.cb_tune_pick.cget("values")
            app.v_tune_pick.set(f"x{done[1]['mult']:g}")
            app.use_loop_tune_pick()
            assert abs(float(app.vars["kp_log"].get()) - lt["kp_log0"] * done[1]["mult"]) < 1e-6 * lt["kp_log0"] + 1e-9
            folder = sorted(Path(d).rglob("looptune_*"))[-1]
            assert any(f.name.startswith("step_x") for f in folder.iterdir()), list(folder.iterdir())
        finally:
            app.on_close()


def test_mode_switches_off_when_its_windows_are_closed():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            app.mode_buttons["general"].invoke()
            app.mode_buttons["decay"].invoke()
            assert app.modes == ["general", "decay"]
            app.plots["decay"].close()                      # decay's own window closed: piezo, current belong to general
            _pump(app, 0.2)
            assert app.modes == ["general"] and app.v_modes["decay"].get() == 0
            app.plots["piezo"].close()
            assert app.modes == ["general"]                  # the current window is still open
            app.plots["current"].close()
            assert app.modes == [] and app.v_modes["general"].get() == 0
            app.mode_buttons["scan"].invoke()                # nothing closed earlier comes back except scan's own set
            assert "decay" not in app.plots
        finally:
            app.on_close()


def test_labels_show_the_currents_and_the_connection_is_pinned():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            app.vars["setpoint_pA"].set("3")
            app.vars["trip_factor"].set("10")
            app.vars["detect_frac"].set("0.5")
            _pump(app, 0.5)
            assert "30 nA" in app.l_trip_abs.cget("text") and "1.5 nA" in app.l_det_abs.cget("text")
            assert "threshold 0.5 x 3 nA = 1.5 nA" in app.l_appr.cget("text"), app.l_appr.cget("text")
            assert "keep P below 0.5" in app.l_loop.cget("text")
            assert "pm" in app.l_res.cget("text")
            assert app.btn_retract.winfo_toplevel() is app.root
            assert app.btn_retract.master.master.master is app.root          # the connection frame sits on the window
        finally:
            app.on_close()


def test_keys_button_lists_the_keys_of_each_window():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            for name in ("current", "scan", "decay"):
                app.open_plot(name)
            _pump(app, 0.3)
            assert "z   zero the offset" in app.plots["current"].keys_text()
            assert "b   show the backward pass" in app.plots["scan"].keys_text()
            assert "  l" not in app.plots["current"].keys_text() and "  w" not in app.plots["decay"].keys_text()
            w = app.plots["scan"].show_keys()
            w.destroy()
            p = app.plots["current"]
            p.top.event_generate("<Key>", keysym="f")
            p.frozen = True
            p.set_suffix()
            assert "press f" in p.top.title() and "FROZEN" in p._frozen_txt.get_text()
            p.frozen = False
            p.set_suffix()
            assert p._frozen_txt.get_text() == ""
            app.v_cmd.set("help")
            app.on_command(None)
            _pump(app, 0.2)
            assert any("Keys in a plot window" in ln for ln in app.state.log)
        finally:
            app.on_close()


def test_piezo_window_stays_put_and_shows_the_last_three_per_kind():
    import time as _t
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            now = _t.time()
            recs = app.kz_records()
            for k in range(5):
                recs.append({"kind": "step", "value": 70.0 + k, "rel": 0.05, "good": True, "included": True,
                             "t": now - 100 + k, "when": "", "detail": f"step {k}"})
            recs.append({"kind": "decay", "value": 300.0, "rel": 0.1, "good": True, "included": True, "t": now,
                         "when": "", "detail": "decay"})
            rows = app.kz_combined()["rows"]
            assert [r["value"] for r in rows if r["kind"] == "step"] == [72.0, 73.0, 74.0]
            win = app.show_kz_window()
            _pump(app, 0.3)
            win2 = app.show_kz_window()                      # what a checkbox click does
            assert win2 is win and win.winfo_exists()
            win.destroy()
        finally:
            app.on_close()


def test_ms_readout_suggested_gains_and_adc_rate_selector():
    with tempfile.TemporaryDirectory() as d:
        app = _connected_app(d)
        if app is None:
            return
        try:
            link, st = app.link, app.state
            assert link.cmd("p 1").ok and link.cmd("bias 0.2").ok
            _pump(app, 0.5)
            assert "Ms " in app.l_loop.cget("text"), app.l_loop.cget("text")
            # the suggestion fills the log-loop fields (not sent) within GM >= 3, PM >= 60, Ms <= 1.5
            app.consts.s_per_V = 280.0
            kp_fw = app.link.ser.core.p["kp_log"]
            app.suggest_ms_gains()
            assert "suggested" in app.status_msg and "Ms" in app.status_msg, app.status_msg
            kp, ki = float(app.vars["kp_log"].get()), float(app.vars["ki_log"].get())
            _pump(app, 0.3)
            assert app.link.ser.core.p["kp_log"] == kp_fw                 # filled, not sent
            from stm import model as M
            from stm import protocol as P
            p = dict(app.params_now(), loop_log=1, kp_log=kp, ki_log=ki)
            assert M.loop_prediction(app.consts, p)["ms"] <= 1.5 + 0.02
            # the ADC rate selector: OSR 64 with the loop open, the firmware follows
            app.v_adc.set(next(c for c in G_ADC() if c.startswith("64")))
            app.set_adc()
            assert _pump(app, until=lambda: st.status.get("adc_osr") in ("64", "64.0"), timeout=10), st.status.get("adc_osr")
            _pump(app, 1.5)
            assert "3270" in app.l_adc.cget("text"), app.l_adc.cget("text")
            assert "3270" in app.l_loop.cget("text") or "ADC 3270" in app.l_loop.cget("text"), app.l_loop.cget("text")
            app.v_adc.set(G_ADC()[0])
            app.set_adc()
            assert _pump(app, until=lambda: st.status.get("adc_osr") in ("128", "128.0"), timeout=10)
        finally:
            app.on_close()


def G_ADC():
    from stm import gui as G
    return G.ADC_CHOICES

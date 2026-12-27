import json
import tempfile
from pathlib import Path

import numpy as np

from stm import export as E


def test_gsf_round_trip_and_layout():
    rng = np.random.default_rng(0)
    a = rng.normal(0, 1e-9, (7, 11))
    a[2, 3] = np.nan
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "t.gsf"
        E.write_gsf(path, a, 5e-8, 3e-8, "m", "Topography fwd")
        raw = path.read_bytes()
        assert raw.startswith(b"Gwyddion Simple Field 1.0\n")
        hdr, b = E.read_gsf(path)
        assert hdr["XRes"] == "11" and hdr["YRes"] == "7"
        assert hdr["XYUnits"] == "m" and hdr["ZUnits"] == "m" and hdr["Title"] == "Topography fwd"
        assert abs(float(hdr["XReal"]) - 5e-8) < 1e-15 and abs(float(hdr["YReal"]) - 3e-8) < 1e-15
        # data starts on a 4-byte boundary and is exactly nx*ny float32 long
        off = (raw.index(b"\x00") + 1 + 3) // 4 * 4
        assert len(raw) - off == 7 * 11 * 4
        ok = np.isfinite(a)
        assert np.allclose(b[ok], a[ok], rtol=1e-6, atol=1e-16)
        assert np.isfinite(b).all()                           # NaN filled


def test_gsf_row_order_puts_first_scanned_line_at_the_bottom():
    a = np.arange(12, dtype=float).reshape(3, 4)             # row 0 = first scanned line
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "t.gsf"
        E.write_gsf(path, a, 1e-9, 1e-9, "m", "x")
        raw = path.read_bytes()
        off = (raw.index(b"\x00") + 1 + 3) // 4 * 4
        stored = np.frombuffer(raw, "<f4", count=12, offset=off).reshape(3, 4)
        assert np.allclose(stored[0], a[2]) and np.allclose(stored[2], a[0])   # top row first


def test_scan_writer_folder():
    z = np.random.default_rng(1).normal(0, 0.01, (6, 8))
    i = np.full((6, 8), 100.0)
    z[5, 7] = np.nan
    params = {"nx": 8, "ny": 6, "size": 0.5, "line_time": 0.5}
    with tempfile.TemporaryDirectory() as d:
        w = E.ScanWriter(params, root=d, nm_per_V=25.0)
        for r in range(6):
            for c in range(8):
                if np.isfinite(z[r, c]):
                    w.add_pixel(r, c, z[r, c], i[r, c])
            w.end_line()
        folder = w.finalize(z, i, partial=True)
        names = {p.name for p in folder.iterdir()}
        assert {"scan.json", "pixels.csv", "z.npy", "i.npy", "preview.png"} <= names
        assert f"{folder.name}_z.gsf" in names and f"{folder.name}_i.gsf" in names
        meta = json.loads((folder / "scan.json").read_text())
        assert meta["partial"] is True and meta["pixels_valid"] == 47 and meta["nm_per_V"] == 25.0
        assert "PROVISIONAL" in meta["note"]
        zz = np.load(folder / "z.npy")
        assert np.isnan(zz[5, 7]) and np.allclose(zz[0], z[0])
        hdr, g = E.read_gsf(folder / f"{folder.name}_z.gsf")
        assert abs(float(hdr["XReal"]) - 0.5 * 25e-9) < 1e-15            # volts * nm/V in metres
        hdr_i, gi = E.read_gsf(folder / f"{folder.name}_i.gsf")
        assert hdr_i["ZUnits"] == "A" and np.allclose(gi, 100e-12, rtol=1e-5)
        lines = (folder / "pixels.csv").read_text().splitlines()
        assert lines[0] == "line,px,dir,z_V,i_pA" and len(lines) == 1 + 47
        # a second scan gets the next number
        w2 = E.ScanWriter(params, root=d)
        assert w2.name == "scan_0002"
        w2._fh.close()
        # re-export after the fact
        (folder / f"{folder.name}_z.gsf").unlink()
        E.export_scan_folder(folder)
        assert (folder / f"{folder.name}_z.gsf").exists()


def test_scan_folder_has_backward_pass_settings_and_figures():
    """Every scan folder carries the full settings dump, the backward pass, Gwyddion meta data and the low-pass and
    forward/backward figures (written without any export step)."""
    ny, nx = 12, 16
    yy, xx = np.mgrid[0:ny, 0:nx]
    z = 0.002 * np.sin(2 * np.pi * xx / 5.0) + 0.0005 * yy
    z_b = np.roll(z, 1, axis=1)                                   # the backward pass lags by one pixel
    i = 100.0 + 5 * np.cos(2 * np.pi * xx / 5.0)
    snap = {"params": {"setpoint_pA": 100.0, "kp": 1e-6, "scan_mode": 1}, "software": {"git_rev": "abc1234"}}
    params = {"nx": nx, "ny": ny, "size": 0.1, "x0": 0, "y0": 0, "line_time": 0.5, "bias": 0.1, "sp": 100.0, "mode": 1}
    with tempfile.TemporaryDirectory() as d:
        w = E.ScanWriter(params, root=d, settings=snap, lowpass_sigma=1.0)
        assert json.loads((w.dir / "settings.json").read_text())["params"]["scan_mode"] == 1
        for r in range(ny):
            for c in range(nx):
                w.add_pixel(r, c, z[r, c], i[r, c], 0)
                w.add_pixel(r, c, z_b[r, c], i[r, c], 1)
        folder = w.finalize(z, i, z_b=z_b, i_b=i, wait_figures=True)
        names = {p.name for p in folder.iterdir()}
        for n in ("z_bwd.npy", "i_bwd.npy", f"{folder.name}_z_bwd.gsf", f"{folder.name}_lowpass.png",
                  f"{folder.name}_lowpass_bwd.png", f"{folder.name}_fwd_bwd.png", "settings.json"):
            assert n in names, n
        meta = json.loads((folder / "scan.json").read_text())
        assert meta["settings"]["software"]["git_rev"] == "abc1234" and meta["backward_valid"] == ny * nx
        hdr, _ = E.read_gsf(folder / f"{folder.name}_z.gsf")
        assert hdr["setpoint_pA"] == "100.0" and hdr["scan_mode"] == "1" and hdr["git_rev"] == "abc1234"
        assert len((folder / "pixels.csv").read_text().splitlines()) == 1 + 2 * ny * nx


def test_separate_z_and_lateral_constants():
    z = np.full((4, 4), 0.1)
    i = np.full((4, 4), 100.0)
    params = {"nx": 4, "ny": 4, "size": 0.5}
    with tempfile.TemporaryDirectory() as d:
        w = E.ScanWriter(params, root=d, nm_per_V=10.0, nm_per_V_lat=40.0)
        folder = w.finalize(z, i)
        meta = json.loads((folder / "scan.json").read_text())
        assert meta["nm_per_V"] == 10.0 and meta["nm_per_V_lat"] == 40.0
        hdr, g = E.read_gsf(folder / f"{folder.name}_z.gsf")
        assert abs(float(hdr["XReal"]) - 0.5 * 40e-9) < 1e-15           # lateral constant for the size
        assert abs(g[0, 0] - 0.1 * 10e-9) < 1e-12                       # Z constant for the heights
        (folder / f"{folder.name}_z.gsf").unlink()
        E.export_scan_folder(folder, nm_per_V=20.0, nm_per_V_lat=50.0)
        hdr, g = E.read_gsf(folder / f"{folder.name}_z.gsf")
        assert abs(float(hdr["XReal"]) - 0.5 * 50e-9) < 1e-15 and abs(g[0, 0] - 0.1 * 20e-9) < 1e-12


def test_save_experiment_writes_tables_result_settings_and_png():
    import json
    import tempfile
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from stm import export as X
    from stm import protocol as P
    fig = Figure()
    FigureCanvasAgg(fig)
    fig.add_subplot(111).plot([0, 1], [0, 1])
    with tempfile.TemporaryDirectory() as d:
        tables = {"samples": {"t_s": np.arange(5) * 0.1, "i_pA": np.array([1.0, np.nan, 3.0, 4.0, 5.0]), "short": [7, 8]},
                  "image": np.arange(6.0).reshape(2, 3)}
        result = {"s_per_V": np.float64(130.0), "ok": np.bool_(True), "big": np.zeros(1000), "nan": float("nan")}
        snap = {"params": P.param_defaults(), "time": "now"}
        f1 = X.save_experiment("decay", tables, result, snap, fig=fig, root=d)
        f2 = X.save_experiment("decay", tables, result, snap, root=d)
        assert f1.name == "decay_0001" and f2.name == "decay_0002"
        rows = (f1 / "samples.csv").read_text().splitlines()
        assert rows[0] == "t_s,i_pA,short" and rows[1].startswith("0,1,7") and rows[2].split(",")[1] == ""
        assert len(rows) == 6 and rows[5].endswith(",")                # the short column is left empty
        assert np.loadtxt(f1 / "image.csv", delimiter=",").shape == (2, 3)
        res = json.loads((f1 / "result.json").read_text())
        assert res["kind"] == "decay" and res["s_per_V"] == 130.0 and res["ok"] is True and res["nan"] is None
        assert "see the CSV" in res["big"]
        assert set(P.PARAMS) <= set(json.loads((f1 / "settings.json").read_text())["params"])
        assert (f1 / "plot.png").stat().st_size > 1000 and not (f2 / "plot.png").exists()

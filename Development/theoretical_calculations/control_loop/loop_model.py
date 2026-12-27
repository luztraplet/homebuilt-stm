"""
Plots of the control model (Software/stm/model.py): loop Bode plots for a linear and a logarithmic loop, approach
overshoot against ramp speed with the three limits, and the coverage planner.

    python Development/theoretical_calculations/control_loop/loop_model.py [s_per_V] [kz_nm_per_V]
"""

import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "Software"))
from stm import model as M          # noqa: E402
from stm import protocol as P       # noqa: E402

OUT = Path(__file__).resolve().parent


def main(s_per_V=460.0, kz=30.0):
    c = M.Constants(kz_nm_per_V=kz, s_per_V=s_per_V)
    p = P.param_defaults()

    # ---- Bode plots
    fig, (am, ap) = plt.subplots(2, 1, figsize=(7.5, 6.5), sharex=True)
    cases = []
    for sp in (100.0, 1000.0, 3000.0):
        cases.append((f"linear kp 1.59e-6, ki 8.93e-4, {sp / 1000:g} nA", dict(loop_log=0, kp=1.59e-6, ki=8.93e-4, setpoint_pA=sp)))
    kp, ki = M.suggest_log_gains(s_per_V)
    cases.append((f"log kp {kp:.2g}, ki {ki:.2g} (any current)", dict(loop_log=1, kp_log=kp, ki_log=ki)))
    for label, upd in cases:
        q = dict(p, **upd)
        gp, gi = M.loop_gains_per_sample(q, s_per_V)
        f, L = M.loop_response(gp, gi)
        m = M.loop_margins(gp, gi)
        am.loglog(f, np.abs(L), label=f"{label}: GM {m['gm']:.2g}, PM {m['pm_deg']:.0f} deg")
        ap.semilogx(f, np.degrees(np.unwrap(np.angle(L))))
    am.axhline(1, color="k", lw=0.8)
    ap.axhline(-180, color="k", lw=0.8)
    am.set_ylabel("|L|")
    ap.set_ylabel("phase (deg)")
    ap.set_xlabel("frequency (Hz)")
    am.legend(fontsize=7)
    am.set_title(f"Z loop, s = {s_per_V:.0f}/V ({M.decades_per_V(s_per_V):.0f} decades/V)", fontsize=10)
    for a in (am, ap):
        a.grid(alpha=0.3, which="both")
    fig.tight_layout()
    fig.savefig(OUT / "loop_bode.png", dpi=130)

    # ---- sensitivity |S| = |1/(1+L)|: how much the loop amplifies gap noise, OSR 128 and OSR 64
    fig, ax = plt.subplots(figsize=(7.5, 4.5))
    s_tune = 280.0                                          # decay constant during the loop tuning on HOPG
    for osr, ls in ((128, "-"), (64, "--")):
        rate = P.adc_rate(osr)
        sugg = M.suggest_gains(s_tune, rate)
        cases = [("today kp_log 0.0026, ki_log 2.9", 0.0026, 2.9)]
        if sugg is not None:
            cases.append((f"suggested kp_log {sugg[0]:.2g}, ki_log {sugg[1]:.2g}", sugg[0], sugg[1]))
        for label, kp, ki in cases:
            gp, gi = kp * s_tune, ki * s_tune / rate
            f, L = M.loop_response(gp, gi, adc_rate=rate)
            m = M.loop_margins(gp, gi, adc_rate=rate)
            ax.loglog(f, np.abs(1 / (1 + L)), ls,
                      label=f"OSR {osr}, {label}: Ms {m['ms']:.2f} at {m['f_ms_Hz']:.0f} Hz, GM {m['gm']:.1f}")
    ax.axhline(1, color="k", lw=0.8)
    ax.axhline(M.MS_MAX, color="tab:red", ls=":", lw=0.8, label="Ms limit 1.5")
    ax.set_xlabel("frequency (Hz)")
    ax.set_ylabel("|S| = |1 / (1 + L)|")
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=7)
    ax.set_title(f"Disturbance sensitivity of the Z loop, s = {s_tune:.0f}/V", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / "loop_sensitivity.png", dpi=130)

    # ---- approach overshoot
    fig, ax = plt.subplots(figsize=(7.5, 4.5))
    v = np.linspace(0, 10, 200)
    t_lat = M.detection_latency_s(3)
    for n in (3, 2, 1):
        tl = M.detection_latency_s(n)
        ax.plot(v, [M.overshoot_ln(x, s_per_V, tl) for x in v], label=f"detect_n {n}: latency {tl * 1e3:.1f} ms")
    ax.plot(v, [M.overshoot_ln(x, s_per_V, t_lat, backoff_V=1.5 * t_lat) for x in v], "--",
            label="detect_n 3 with back-off 1.5 V/s x latency")
    lim = M.approach_limits(3000, 0.5, 10, 0.1)
    for k, col in (("trip", "tab:red"), ("sat", "tab:orange"), ("contact", "k")):
        ax.axhline(lim[f"{k}_margin_ln"], color=col, ls=":", label=f"{k} margin (sp 3 nA, detect 0.5, trip 10, 0.1 V)")
    ax.set_xlabel("approach ramp speed (V/s)")
    ax.set_ylabel("overshoot ln(peak / threshold)")
    ax.set_ylim(0, 12)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    ax.set_title(f"Approach overshoot, s = {s_per_V:.0f}/V", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / "approach_overshoot.png", dpi=130)

    # ---- coverage planner
    fig, ax = plt.subplots(figsize=(7.5, 4.0))
    unc = np.linspace(0.0, 0.5, 51)
    for mode, lab in ((512, "200 nm units"), (256, "100 nm units")):
        ax.step(unc * 100, [M.coverage_plan(M.Constants(kz_nm_per_V=kz, kz_uncert=u), 20.0, mode, 1)["max_units"] *
                            M.step_nm_per_unit(mode) for u in unc], where="post", label=lab)
    ax.set_xlabel("uncertainty of kz (%)")
    ax.set_ylabel("distance per 20 V ramp (nm)")
    ax.grid(alpha=0.3)
    ax.legend()
    ax.set_title(f"Coarse distance per ramp the planner allows (kz {kz:g} nm/V)", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT / "coverage_planner.png", dpi=130)
    print(f"wrote {OUT / 'loop_bode.png'}, approach_overshoot.png, coverage_planner.png")


if __name__ == "__main__":
    args = [float(a) for a in sys.argv[1:3]]
    main(*args)

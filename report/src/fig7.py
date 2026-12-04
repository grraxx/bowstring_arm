"""Fig. 7: speed, pushes, feedback bandwidth and computation (console runs)."""
import numpy as np
import matplotlib.pyplot as plt

from figstyle import GRID, INK, INK2, INK3, MM, RED, VIOLET, W2, flabel, save
from runs import npz, rid, run, state, summary, sweep


def panel_speed(ax):
    vals, ids = sweep("E_speed")
    v = 1.875 * 2 * np.pi * 0.55 / np.array(vals, float)     # peak speed of a quintic lap
    mean = np.array([summary(i)["err_mean"] for i in ids]) * 1e3
    mx = np.array([summary(i)["err_max"] for i in ids]) * 1e3
    ax.plot(v, mx, "-o", color=INK3, ms=3, lw=0.9, mec="white", mew=0.5)
    ax.plot(v, mean, "-o", color=VIOLET, ms=3, lw=0.9, mec="white", mew=0.5)
    ax.text(v[0] + 0.03, mx[0], "Max", color=INK2, ha="left", va="center")
    ax.text(v[0] + 0.03, mean[0], "Mean", color=VIOLET, ha="left", va="center")
    ax.set_xlim(0, 1.6)
    ax.set_ylim(0, 12)
    ax.set_xlabel("Peak payload speed ($L$ s$^{-1}$)")
    ax.set_ylabel("Position error ($10^{-3}L$)")


def panel_push(ax):
    """Same push (0.8, +x at 2 s, -y at 4 s, twist at 6 s), PID against PD."""
    for name, col in (("E_kick", VIOLET), ("E_kick_PD", INK3)):
        vals, ids = sweep(name)
        d = npz(ids[vals.index(0.8)])
        ax.plot(d["t"], d["err"] * 1e3, color=col, lw=0.8)
    for t0, lab in ((2.0, "+$x$"), (4.0, "$-y$"), (6.0, "Twist")):
        ax.axvline(t0, color=GRID, lw=0.8, zorder=0)
        ax.text(t0 + 0.08, 33, lab, ha="left", va="top", color=INK2)
    ax.text(3.0, 14, "PID", ha="left", color=VIOLET)
    ax.text(2.95, 2.0, "PD", ha="left", color=INK2)
    ax.set_xlim(0, 8)
    ax.set_ylim(0, 34)
    ax.set_xlabel("Time (s), push 0.8 for 0.05 s")
    ax.set_ylabel("Position error ($10^{-3}L$)")


def panel_push_size(ax):
    out = {}
    for name in ("E_kick", "E_kick_PD"):
        vals, ids = sweep(name)
        pk, res = [], []
        for i in ids:
            d = npz(i)
            t, e = d["t"], d["err"]
            pk.append(e[(t > 2.0) & (t < 4.0)].max() * 1e3)
            res.append(e[(t > 3.9) & (t < 4.0)].mean() * 1e3)
        out[name] = (np.array(vals), np.array(pk), np.array(res))
    v, pk, _ = out["E_kick"]
    ax.plot(v, pk, "-", color=GRID, lw=2.2)
    ax.text(1.6, 92, "Peak (PID and PD)", color=INK2, ha="right")
    ax.plot(v, out["E_kick"][2], "-o", color=VIOLET, ms=3, lw=0.9, mec="white", mew=0.5)
    ax.plot(v, out["E_kick_PD"][2], "-o", color=INK3, ms=3, lw=0.9, mec="white", mew=0.5)
    ax.text(2.05, out["E_kick"][2][-1], "PID", color=VIOLET, ha="left", va="center")
    ax.text(2.05, out["E_kick_PD"][2][-1] + 3, "PD", color=INK2, ha="left", va="center")
    ax.text(0.1, 58, "Error 2 s after\nthe push", color=INK, ha="left", va="center",
            linespacing=1.1)
    ax.set_xlim(0, 2.35)
    ax.set_ylim(0, 112)
    ax.set_xlabel("Push force ($EI_0/L^{2}$), 0.05 s")
    ax.set_ylabel("Position error ($10^{-3}L$)")


def panel_bandwidth(ax):
    vals, ids = sweep("E_wn")
    mean = []
    for v, i in zip(vals, ids):
        st = state(i)
        mean.append(st["summary"]["err_mean"] * 1e3 if st["state"] == "done" else np.nan)
    mean = np.array(mean)
    ok = np.isfinite(mean)
    ax.plot(np.array(vals)[ok], mean[ok], "-o", color=VIOLET, ms=3, lw=0.9, mec="white", mew=0.5)
    ax.plot([vals[0]], [190], "x", color=RED, ms=5, mew=1.0)
    ax.text(vals[0] + 0.3, 190, "Lost at 11.8 s", color=RED, ha="left", va="center")
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 200)
    ax.set_xlabel("Feedback bandwidth $\\omega_n$ in $x, y$ (rad s$^{-1}$)")
    ax.set_ylabel("Mean error ($10^{-3}L$)")
    ax.text(10.8, 185, "PD, robot 10%\nstiffer than model", ha="right", va="top", color=INK2,
            linespacing=1.15)


def panel_ctrl_time(ax):
    for name, col, lab in (("A_figure8", VIOLET, "Fixed angle"), ("A_circle_free", INK3,
                                                                   "Free angle")):
        c = run(name)["ctrl_ms"]
        bins = np.linspace(0, 12, 61)
        ax.hist(c, bins=bins, color=col, alpha=0.75, histtype="stepfilled", lw=0)
        ax.text(np.percentile(c, 50) + (0.5 if name == "A_figure8" else 1.2), 300 if name ==
                "A_figure8" else 120, lab, color=col if col == VIOLET else INK2, ha="left")
    ax.axvline(10, color=RED, lw=0.8)
    ax.text(9.8, 520, "10 ms budget", color=RED, ha="right", va="top")
    ax.set_xlim(0, 12)
    ax.set_xlabel("Controller time per step (ms)")
    ax.set_ylabel("Steps")


def panel_realtime(ax):
    rows = [("Model, BDF-α", "A_figure8"), ("Model, RK4", "D_model_rk4"),
            ("SOFA beams", "D_sofa_beams"), ("SOFA Cosserat", "D_sofa_cosserat")]
    for i, (lab, n) in enumerate(rows):
        s = summary(rid(n))
        f = s["simulated"] / s["wall_s"]
        y = len(rows) - 1 - i
        ax.barh(y, f, height=0.6, color=VIOLET if f >= 1 else INK3)
        ax.text(f * 1.08, y, f"{f:.2f}×", ha="left", va="center", color=INK)
    ax.axvline(1, color=RED, lw=0.8)
    ax.text(1.06, 4.05, "Real time", color=RED, ha="left", va="center")
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows][::-1])
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.set_xscale("log")
    ax.set_xlim(0.05, 6)
    ax.set_ylim(-0.5, 4.3)
    ax.set_xlabel("Simulated time / wall time")


def main():
    fig = plt.figure(figsize=(W2, 112 * MM))
    W, H = fig.get_size_inches() / MM

    def at(x, y, w, h):
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    panel_speed(at(12, 5, 46, 38))
    panel_push(at(73, 5, 46, 38))
    panel_push_size(at(134, 5, 46, 38))
    panel_bandwidth(at(12, 62, 46, 38))
    panel_ctrl_time(at(73, 62, 46, 38))
    panel_realtime(at(148, 62, 32, 38))
    for s, x, y in (("a", 0, 1), ("b", 62, 1), ("c", 122, 1), ("d", 0, 58), ("e", 62, 58),
                    ("f", 122, 58)):
        flabel(fig, s, x, y)
    save(fig, "fig7_limits")


if __name__ == "__main__":
    main()

"""Fig. 5: tasks run through the web console on the model plant (baseline set-up: tip IMU +
tendon encoders, PID, implicit plant)."""
import numpy as np
import matplotlib.pyplot as plt

from figstyle import (GRID, INK, INK2, INK3, MM, PAIR, REF, VIOLET, W2, flabel, save)
from armdraw import draw, draw_payload
from runs import result, rid, run, summary

TASKS = [("A_figure8", "Figure-eight"), ("A_rectangle", "Waiter (rounded rectangle)"),
         ("A_wrist", "Wrist (turn in place)"), ("A_text", "Writing, payload aimed")]


def arm_panel(ax, name, title, n_ghost=5, lim=None):
    r = result(rid(name))
    fr = r["frames"]
    ref = np.array(r["ref_path"])
    X = run(name)["X"]
    idx = np.linspace(0, len(fr) - 1, n_ghost).round().astype(int)
    for j, i in enumerate(idx):
        f = fr[i]
        P, line = np.array(f["disks"]), np.array(f["line"])
        last = j == len(idx) - 1
        draw(ax, P, line, alpha=1.0 if last else 0.22, lw_rod=1.2 if last else 0.9,
             lw_t=0.5, tendons=last, payload=True, base=last, z=3 if last else 1)
    ax.plot(ref[:, 0], ref[:, 1], color=REF, lw=0.9, ls=(0, (2, 1.2)), zorder=7)
    ax.plot(X[:, 0], X[:, 1], color=VIOLET, lw=0.6, zorder=8)
    s = summary(rid(name))
    ax.text(0.0, 0.0, f"Error: mean {s['err_mean'] * 1e3:.1f}, max {s['err_max'] * 1e3:.1f}"
            " ($10^{-3}L$)", transform=ax.transAxes, ha="left", va="bottom", color=INK)
    ax.set_title(title, loc="left", pad=2, x=0.07)
    ax.set_aspect("equal")
    if lim:
        ax.set_xlim(*lim[0])
        ax.set_ylim(*lim[1])
    ax.set_axis_off()


def wrist_panel(ax):
    name = "A_wrist"
    r = result(rid(name))
    fr = r["frames"]
    for j, i in enumerate(np.linspace(0, len(fr) // 2, 5).round().astype(int)):
        f = fr[i]
        P, line = np.array(f["disks"]), np.array(f["line"])
        last = j == 4
        draw(ax, P, line, alpha=1.0 if last else 0.25, lw_rod=1.2 if last else 0.9, lw_t=0.5,
             tendons=last, base=last, z=3 if last else 1)
    X = run(name)["X"]
    c = X[0, :2]
    th = np.linspace(np.radians(20), np.radians(135), 50)
    ax.plot(c[0] + 0.55 * np.cos(th), c[1] + 0.55 * np.sin(th), color=REF, lw=0.8,
            ls=(0, (2, 1.2)))
    ax.annotate("", xy=(c[0] + 0.55 * np.cos(th[-1]), c[1] + 0.55 * np.sin(th[-1])),
                xytext=(c[0] + 0.55 * np.cos(th[-3]), c[1] + 0.55 * np.sin(th[-3])),
                arrowprops=dict(arrowstyle="-|>", color=REF, lw=0.8, mutation_scale=6))
    ax.text(-0.2, 2.45, "$\\psi$: 20° to 135° and back,\nposition held; angle error\n"
            f"max {summary(rid(name))['psi_err_max_deg']:.2f}°", ha="left", va="top", color=INK,
            linespacing=1.15)
    s = summary(rid(name))
    ax.text(0.0, 0.0, f"Error: mean {s['err_mean'] * 1e3:.1f}, max {s['err_max'] * 1e3:.1f}"
            f" ($10^{{-3}}L$)", transform=ax.transAxes, ha="left", va="bottom", color=INK)
    ax.set_xlim(-0.25, 2.3)
    ax.set_ylim(-0.95, 2.5)
    ax.set_title("Wrist (turn in place)", loc="left", pad=2, x=0.07)
    ax.set_aspect("equal")
    ax.set_axis_off()


def series_panel(ax_t, ax_e):
    d = run("A_figure8")
    t = d["t"]
    for k in range(3):
        for s, ls in ((0, "-"), (1, (0, (2, 1.2)))):
            ax_t.plot(t, d["T"][:, k, s], color=PAIR[k], lw=0.8, ls=ls)
    ax_t.set_ylabel("Tension ($EI_0/L^{2}$)")
    ax_t.set_xlim(0, 16)
    ax_t.set_ylim(0, 8.5)
    ax_t.tick_params(labelbottom=False)
    for k, x in enumerate((0.0, 2.7, 5.4)):
        ax_t.plot([x, x + 0.6], [9.4, 9.4], color=PAIR[k], lw=1.4, clip_on=False,
                  solid_capstyle="butt")
        ax_t.text(x + 0.75, 9.4, f"Pair {k + 1}", color=INK, ha="left", va="center")
    ax_t.text(8.3, 9.4, "Solid $T^{+}$, dashed $T^{-}$", color=INK2, ha="left", va="center")
    ax_e.plot(t, d["err"] * 1e3, color=VIOLET, lw=0.8)
    ax_e.set_ylabel("Error ($10^{-3}L$)")
    ax_e.set_xlabel("Time (s)")
    ax_e.set_xlim(0, 16)
    ax_e.set_ylim(0, 4)


def summary_panel(ax):
    rows = [("A_figure8", "Figure-eight"), ("A_rectangle", "Waiter"), ("A_wrist", "Wrist"),
            ("A_text", "Writing (47.8 s)"), ("A_line", "Line"),
            ("A_circle_free", "Circle, free angle"), ("A_hold_kicks", "Hold, three pushes")]
    for i, (n, lab) in enumerate(rows):
        s = summary(rid(n))
        y = len(rows) - 1 - i
        ax.plot([s["err_mean"] * 1e3, s["err_max"] * 1e3], [y, y], color=INK3, lw=0.8)
        ax.plot(s["err_mean"] * 1e3, y, "o", color=VIOLET, ms=4, mec="white", mew=0.6)
        ax.plot(s["err_max"] * 1e3, y, "|", color=INK, ms=5, mew=0.8)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([lab for _, lab in rows][::-1])
    ax.set_xscale("log")
    ax.set_xlim(0.3, 20)
    ax.set_xlabel("Position error ($10^{-3}L$)")
    ax.text(0.33, len(rows) - 0.35, "Dot: mean; bar: max", ha="left", va="bottom", color=INK2)
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.grid(True, axis="x", color=GRID, lw=0.4)
    ax.set_axisbelow(True)


def main():
    fig = plt.figure(figsize=(W2, 132 * MM))
    W, H = fig.get_size_inches() / MM

    def at(x, y, w, h):
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    arm_panel(at(0, 4, 44, 56), "A_figure8", "Figure-eight", lim=((-0.25, 2.3), (-0.95, 2.5)))
    arm_panel(at(45, 4, 44, 56), "A_rectangle", "Waiter", lim=((-0.25, 2.3), (-0.95, 2.5)))
    wrist_panel(at(90, 4, 44, 56))
    arm_panel(at(136, 4, 44, 56), "A_text", "Writing, payload aimed",
              lim=((-0.25, 2.3), (-0.95, 2.5)))
    series_panel(at(14, 76, 70, 27), at(14, 105, 70, 18))
    summary_panel(at(124, 72, 54, 50))
    for s, x, y in (("a", 0, 1), ("b", 45, 1), ("c", 90, 1), ("d", 136, 1), ("e", 0, 68),
                    ("f", 96, 68)):
        flabel(fig, s, x, y)
    save(fig, "fig5_tasks")


if __name__ == "__main__":
    main()

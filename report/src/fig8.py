"""Fig. 8: margins against the failure modes, recomputed along the console runs (margins.py)."""
import numpy as np
import matplotlib.pyplot as plt

from figstyle import GRID, INK, INK2, INK3, MM, PAIR, RED, VIOLET, W2, flabel, save
from pathlib import Path

M = np.load(Path(__file__).resolve().parent / "margins.npz")
TASKS = [("A_figure8", "Figure-eight"), ("A_rectangle", "Waiter"), ("A_wrist", "Wrist"),
         ("A_text", "Writing"), ("A_line", "Line"), ("A_circle_free", "Circle, free angle"),
         ("A_hold_kicks", "Hold, pushes")]


def g(name, key):
    return M[f"{name}__{key}"]


def panel_stability(ax_k, ax_m):
    t, k, m = g("A_figure8", "t"), g("A_figure8", "kmin"), g("A_figure8", "margin")
    ax_k.plot(t, k, color=INK, lw=0.9)
    ax_k.fill_between(t, k, 0, where=k < 0, color=RED, alpha=0.25, lw=0)
    ax_k.axhline(0, color=INK3, lw=0.5)
    ax_k.axhline(-2.5, color=VIOLET, lw=0.8, ls=(0, (2, 1.2)))
    ax_k.text(15.8, -2.35, "$-m\\omega_n^{2}$: loop limit", color=VIOLET, ha="right", va="bottom")
    ax_k.text(0.3, -0.75, "Open-loop unstable", color=RED, ha="left", va="center")
    ax_k.set_ylabel("$\\lambda_{\\min}(\\mathbf{K}_X)$")
    ax_k.set_xlim(0, 16)
    ax_k.set_ylim(-2.8, 0.6)
    ax_k.tick_params(labelbottom=False)
    ax_m.plot(t, m, color=INK, lw=0.9)
    ax_m.axhline(0, color=INK3, lw=0.5)
    ax_m.set_ylabel("$\\lambda_{\\min}(\\mathbf{H}_{II})$")
    ax_m.set_xlabel("Time (s), figure-eight")
    ax_m.set_xlim(0, 16)
    ax_m.set_ylim(0, 10)
    ax_m.text(0.3, 1.2, "Arm shape stable throughout (no snap)", color=INK2, ha="left")


def panel_unstable_share(ax):
    for i, (n, lab) in enumerate(TASKS):
        f = np.mean(g(n, "kmin") < 0) * 100
        y = len(TASKS) - 1 - i
        ax.barh(y, f, height=0.6, color=RED, alpha=0.8)
        ax.text(f + 2, y, f"{f:.0f}%", ha="left", va="center", color=INK)
    ax.set_yticks(range(len(TASKS)))
    ax.set_yticklabels([t[1] for t in TASKS][::-1])
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.set_xlim(0, 115)
    ax.set_xticks([0, 50, 100])
    ax.set_xlabel("Time open-loop unstable (%)")


def panel_strain(ax):
    for i, (n, lab) in enumerate(TASKS):
        kap = g(n, "kappa").max(0)
        y = len(TASKS) - 1 - i
        ax.plot([kap.min(), kap.max()], [y, y], color=GRID, lw=0.8, zorder=0)
        for s in range(3):
            ax.plot(kap[s], y, "o", color=PAIR[s], ms=4, mec="white", mew=0.5)
    kmax = max(g(n, "kappa").max() for n, _ in TASKS)
    ax.axvline(kmax, color=INK2, lw=0.6, ls=(0, (2, 1.2)))
    ax.text(kmax - 0.08, 6.45, f"Design $\\kappa L$ = {kmax:.1f}", ha="right", va="center",
            color=INK)
    ax.text(0.0, 7.45, "Segment", ha="left", va="center", color=INK)
    for s, x in enumerate((1.35, 2.05, 2.75)):
        ax.plot(x, 7.45, "o", color=PAIR[s], ms=4, mec="white", mew=0.5, clip_on=False)
        ax.text(x + 0.14, 7.45, f"{s + 1}", ha="left", va="center", color=INK)
    ax.set_yticks(range(len(TASKS)))
    ax.set_yticklabels([t[1] for t in TASKS][::-1])
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.set_xlim(0, 4.6)
    ax.set_ylim(-0.6, 6.8)
    ax.set_xlabel("Peak curvature $\\kappa L$ (strain $\\varepsilon=\\kappa h/2$)")


def panel_friction(ax):
    wr = np.array([np.degrees(g(n, "wrap").max()) for n, _ in TASKS])
    ax.axvspan(wr.min(), wr.max(), color=GRID, alpha=0.8, lw=0)
    ax.text(0.5 * (wr.min() + wr.max()), 47, "Peak wrap\nin the tasks", ha="center", va="top",
            color=INK2, linespacing=1.1)
    phi = np.linspace(0, 180, 200)
    for mu, col in ((0.2, INK), (0.1, INK2), (0.05, INK3), (0.01, VIOLET)):
        loss = (1 - np.exp(-mu * np.radians(phi))) * 100
        ax.plot(phi, loss, color=col, lw=0.9)
        ax.text(181, loss[-1], f"$\\mu$ = {mu:g}", ha="left", va="center",
                color=col if col != INK3 else INK2)
    ax.set_xlim(0, 180)
    ax.set_ylim(0, 50)
    ax.set_xticks([0, 45, 90, 135, 180])
    ax.set_xlabel("Tendon wrap angle at the holes (°)")
    ax.set_ylabel("Tension lost to friction (%)")


def panel_geometry(ax):
    for i, (n, lab) in enumerate(TASKS):
        y = len(TASKS) - 1 - i
        b = np.degrees(g(n, "bend").max())
        ax.plot(b, y, "o", color=INK, ms=4, mec="white", mew=0.5)
    ax.axvline(173, color=RED, lw=0.8)
    ax.text(169, 3.0, "Holes coincide (about 173°)", color=RED, ha="right", va="center",
            rotation=90)
    ax.set_yticks(range(len(TASKS)))
    ax.set_yticklabels([])
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.set_xlim(80, 180)
    ax.set_xticks([90, 135, 180])
    ax.set_ylim(-0.6, 6.9)
    ax.set_xlabel("Largest bend (°)")


def main():
    fig = plt.figure(figsize=(W2, 126 * MM))
    W, H = fig.get_size_inches() / MM

    def at(x, y, w, h):
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    panel_stability(at(14, 6, 64, 22), at(14, 30, 64, 18))
    panel_unstable_share(at(118, 6, 58, 42))
    panel_strain(at(26, 70, 46, 44))
    panel_geometry(at(76, 70, 26, 44))
    panel_friction(at(122, 70, 42, 44))
    for s, x, y in (("a", 0, 2), ("b", 92, 2), ("c", 0, 64), ("d", 74, 64), ("e", 108, 64)):
        flabel(fig, s, x, y)
    save(fig, "fig8_margins")


if __name__ == "__main__":
    main()

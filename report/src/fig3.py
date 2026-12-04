"""Fig. 3: the model as computed; where the payload can be held, and why feedback is needed
(open-loop instability, folds)."""
import numpy as np
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
from matplotlib.lines import Line2D

from figstyle import (GRID, INK, INK2, INK3, MM, PAIR, RED, REF, ROOT, VIOLET, W2, flabel, save)
from fig1 import ax_mm

DATA = ROOT / "data"


def box(ax, x, y, w, h, title, body, fc="#f4f3f0", ec=INK3):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2",
                                fc=fc, ec=ec, lw=0.6, zorder=1))
    ax.text(x + 1.6, y + h - 1.6, title, ha="left", va="top", fontweight="bold", color=INK)
    ax.text(x + 1.6, y + h - 5.6, body, ha="left", va="top", color=INK, linespacing=1.55)


def link(ax, a, b, text=None, rad=0.0):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=7, color=INK2, lw=0.7,
                                 shrinkA=0, shrinkB=0, connectionstyle=f"arc3,rad={rad}"))
    if text:
        ax.text(0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]) + 1.0, text, ha="center", va="bottom",
                color=INK2)


def panel_flow(ax):
    """Units: mm in the panel."""
    ax.set_xlim(0, 180)
    ax.set_ylim(0, 58)
    H = 37
    y0 = 10.5
    box(ax, 0, y0, 34, H, "1  One segment",
        "Base load\n$\\mathbf{L}_i=(n_x, n_y, M_0)$\nin the frame of disk $i-1$;\n"
        "no load between disks,\nso $\\mathbf{n}$ is constant")
    box(ax, 38, y0, 42, H, "2  Elastica, integrated",
        "$x'=\\cos\\theta,\\;\\; y'=\\sin\\theta$\n$\\theta'=M/B_i$\n"
        "$M'=n_x\\sin\\theta-n_y\\cos\\theta$\nRK4 with variational\nequations, $0\\leq s\\leq 1$")
    box(ax, 84, y0, 40, H, "3  Chain of segments",
        "$\\mathbf{P}_i=\\mathbf{P}_{i-1}\\oplus\\mathbf{r}_i(\\mathbf{L}_i)$\n"
        "$\\mathbf{g}_i=\\partial V_i/\\partial\\mathbf{r}_i=(n_x, n_y, M(1))$\n"
        "$U=\\sum_i V_i+\\sum_{k,\\pm}T_k^{\\pm}\\lambda_k^{\\pm}$\n"
        "Unknowns $\\mathbf{L}\\in\\mathbb{R}^{3n}$\n$\\mathbf{G}_j(\\mathbf{L};\\mathbf{T})=\\mathbf{0},\\; j<n$")
    # three outputs
    bx, bw = 128, 52
    ax.add_patch(FancyBboxPatch((bx, 39.5), bw, 17.5, boxstyle="round,pad=0,rounding_size=1.2",
                                fc="white", ec=INK3, lw=0.6))
    ax.text(bx + 1.6, 55.4, "Wrench, stiffness  $(\\mathbf{X},\\mathbf{T})\\to\\mathbf{w}$", va="top",
            fontweight="bold")
    ax.text(bx + 1.6, 50.2, "$\\mathbf{P}_n(\\mathbf{L})=\\mathbf{X}$, "
            "$\\mathbf{w}=-\\partial U/\\partial\\mathbf{X}$\n"
            "$\\mathbf{K}_X=\\mathbf{H}_{XX}-\\mathbf{H}_{XI}\\mathbf{H}_{II}^{-1}\\mathbf{H}_{IX}$",
            va="top", linespacing=1.55)
    ax.add_patch(FancyBboxPatch((bx, 20.5), bw, 17.5, boxstyle="round,pad=0,rounding_size=1.2",
                                fc="white", ec=INK3, lw=0.6))
    ax.text(bx + 1.6, 36.4, "Inverse map  $(\\mathbf{X},\\mathbf{w})\\to\\mathbf{D}$", va="top",
            fontweight="bold")
    ax.text(bx + 1.6, 31.2, "Add $-\\partial U/\\partial\\mathbf{X}=\\mathbf{w}$; unknowns\n"
            "$(\\mathbf{L},\\mathbf{D})$: 12 equations, 12 unknowns", va="top", linespacing=1.55)
    ax.add_patch(FancyBboxPatch((bx, 1.5), bw, 17.5, boxstyle="round,pad=0,rounding_size=1.2",
                                fc="white", ec=INK3, lw=0.6))
    ax.text(bx + 1.6, 17.4, "Stability checks", va="top", fontweight="bold")
    ax.text(bx + 1.6, 12.2, "Arm: $\\lambda_{\\min}(\\mathbf{H}_{II})>0$, segments stable\n"
            "Payload held open loop: $\\mathbf{K}_X\\succ 0$", va="top", linespacing=1.55)
    link(ax, (34, y0 + H / 2), (38, y0 + H / 2))
    link(ax, (80, y0 + H / 2), (84, y0 + H / 2))
    for yy in (48.3, 29.3, 10.3):
        link(ax, (124, y0 + H / 2), (128, yy))
    ax.text(59, 4.6, "$\\mathbf{r}_i$, $\\mathbf{g}_i$ and their derivatives in one pass "
            "(compiled C, 56 µs per chain evaluation)", ha="center", va="center", color=INK2)
    ax.set_axis_off()


def panel_workspace(ax):
    """Cells (0.1 L) reached by the tension scan (|D| <= 8, arm stable): blue if some posture
    holds the payload without feedback, red if every posture there is open-loop unstable."""
    sc = np.load(DATA / "sensitivity_scan.npz")          # scripts/sensitivity_scan.py
    idx = np.flatnonzero(sc["ok"] & sc["seg_ok"])
    kmin = np.linalg.eigvalsh(sc["KX"][idx])[:, 0]
    xy = sc["P"][idx, -1, :2]
    h = 0.1
    ij = np.floor(xy / h).astype(int)
    best = {}
    for key, e in zip(map(tuple, ij), kmin):
        best[key] = max(best.get(key, -np.inf), e)
    for (i, j), e in best.items():
        ax.add_patch(plt.Rectangle((i * h, j * h), h, h, fc="#c9d7ee" if e > 0 else RED,
                                   ec="none", alpha=1.0 if e > 0 else 0.85, rasterized=True))
    t = np.linspace(0, 1, 400)
    ax.plot(1.45 + 0.55 * np.cos(2 * np.pi * t), 1.5 + 0.55 * np.sin(2 * np.pi * t), color=INK,
            lw=0.6, ls=(0, (2, 1.2)))
    ax.plot(1.6 + 0.45 * np.sin(2 * np.pi * t), 1.5 + 0.225 * np.sin(4 * np.pi * t), color=INK,
            lw=0.6)
    ax.plot([0], [0], "s", color=INK, ms=3)
    ax.text(0.1, -0.22, "Base", ha="left", va="top", color=INK)
    ax.text(-2.95, 2.88, "Held without feedback", ha="left", va="center")
    ax.text(-2.95, 2.55, "Needs feedback", ha="left", va="center", color=RED)
    ax.text(1.45, 0.78, "Circle", ha="center", va="center", color=INK)
    ax.text(2.12, 2.3, "Figure-\neight", ha="left", va="center", color=INK, linespacing=1.1)
    ax.set_aspect("equal")
    ax.set_xlim(-3.05, 3.1)
    ax.set_ylim(-3.05, 3.1)
    ax.set_xlabel("Payload $x$ ($L$)")
    ax.set_ylabel("Payload $y$ ($L$)")
    ax.set_xticks([-3, -2, -1, 0, 1, 2, 3])
    ax.set_yticks([-3, -2, -1, 0, 1, 2, 3])


def panel_fold(ax):
    a = np.load(DATA / "maps" / "scurve_angle.npz")
    p, mg = a["p"], a["margin"]
    mu = a["shape"][:, a["shape"].shape[1] // 2, 1]
    keep = mg > -5
    st = mg > 0
    # stable and unstable pieces of the computed branch, and its mirror (stable part)
    for mask, col, ls in ((keep & st, INK, "-"), (keep & ~st, RED, (0, (2, 1.2)))):
        q = np.where(mask, mu, np.nan)
        ax.plot(p, q, color=col, lw=1.0, ls=ls)
        if col == INK:
            ax.plot(-p, -q, color=INK, lw=1.0, alpha=0.45)
    i = np.where(np.diff(np.sign(mg)) != 0)[0][0]
    pf, muf = p[i], mu[i]
    order = np.argsort(p[st])
    mu_dest = -np.interp(-pf, p[st][order], mu[st][order])
    ax.plot(pf, muf, "o", color=INK, ms=3.5, zorder=5)
    ax.annotate("", xy=(pf, mu_dest), xytext=(pf, muf),
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=0.7, mutation_scale=6))
    ax.text(pf - 0.04, 0.5 * (muf + mu_dest), "Snap", ha="right", va="center", color=INK)
    ax.axvspan(pf, -pf, color=GRID, alpha=0.6, lw=0)
    ax.text(0, 0.63, "Bistable", ha="center", va="center", color=INK2)
    ax.text(-1.12, -0.5, "Bowed down", ha="left", color=INK)
    ax.text(1.12, 0.48, "Bowed up\n(mirror)", ha="right", color=INK2)
    ax.text(-0.12, 0.08, "Unstable", ha="left", color=RED)
    ax.set_xlim(-1.2, 1.2)
    ax.set_ylim(-0.75, 0.75)
    ax.set_xlabel("Payload angle $\\psi$ (rad), position held")
    ax.set_ylabel("Mid-arm deflection ($L$)")


def panel_loop(ax):
    o = np.load(DATA / "runs" / "loop_circle_open.npz")
    c = np.load(DATA / "runs" / "loop_circle_closed.npz")
    d = np.load(DATA / "runs" / "demo_circle.npz")
    un = d["kx"] < 0
    t = d["t"]
    edges = np.flatnonzero(np.diff(un.astype(int)))
    starts = [t[0]] if un[0] else []
    for e in edges:
        (starts if not un[e] else starts).append(t[e + 1]) if not un[e] else None
    # shade the open-loop-unstable spans
    inside, t0 = False, None
    for ti, u in zip(t, un):
        if u and not inside:
            inside, t0 = True, ti
        if not u and inside:
            ax.axvspan(t0, ti, color=RED, alpha=0.12, lw=0)
            inside = False
    if inside:
        ax.axvspan(t0, t[-1], color=RED, alpha=0.12, lw=0)
    ax.semilogy(o["t"], o["err"], color=INK3, lw=0.9)
    ax.semilogy(c["t"], c["err"], color=VIOLET, lw=0.9)
    ax.text(0.4, 0.3, "Open loop:\ndiverges at 8.7 s", ha="left", va="center",
            color=INK2)
    ax.text(15.8, 2.2e-3, "Closed loop,\ntip IMU only", ha="right", va="bottom", color=VIOLET)
    ax.text(5.9, 4e-5, "$\\mathbf{K}_X$ not positive\ndefinite", ha="center", va="bottom",
            color=RED)
    ax.set_xlim(0, 16)
    ax.set_ylim(1e-5, 2)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position error ($L$)")


def main():
    fig = plt.figure(figsize=(W2, 128 * MM))
    panel_flow(ax_mm(fig, 0, 3, 180, 58))
    W, Hf = fig.get_size_inches() / MM

    def ax_at(x, y, w, h):
        a = fig.add_axes([x / W, 1 - (y + h) / Hf, w / W, h / Hf])
        return a
    panel_workspace(ax_at(12, 70, 46, 46))
    panel_fold(ax_at(76, 70, 42, 46))
    panel_loop(ax_at(134, 70, 44, 46))
    for s, x, y in (("a", 0, 1), ("b", 0, 66), ("c", 64, 66), ("d", 122, 66)):
        flabel(fig, s, x, y)
    save(fig, "fig3_model")


if __name__ == "__main__":
    main()

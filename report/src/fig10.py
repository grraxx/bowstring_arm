"""Fig. 10: more segments. Rest shapes computed by the chain model for n = 3, 4, 5 (same total
length, drawn at scale 3/n), and the measured cost of one chain evaluation against n."""
import time

import numpy as np
import matplotlib.pyplot as plt

from figstyle import GRID, INK, INK2, INK3, MM, PAIR, VIOLET, W2, flabel, save
from armdraw import ChainArm, centreline, draw

SETS = {   # first: a plain curl (drawn light); second: alternating pulls (an S-shape)
    3: [(0.0, 0.0, 2.1), (1.0, -1.5, 2.0)],
    4: [(0.0, 0.0, 0.0, 1.6), (2.5, -3.5, 3.0, -1.0)],
    5: [(0.0, 0.0, 0.0, 0.0, 1.3), (1.5, -2.5, 2.5, -2.0, 0.8)],
}
OFFS = {3: (0.15, 0.20, 0.25), 4: (0.12, 0.16, 0.20, 0.24), 5: (0.10, 0.13, 0.16, 0.19, 0.22)}
COL = PAIR + ["#6250d6", "#eda100"]


def shapes_panel(ax, n):
    s = 3.0 / n
    for j, D in enumerate(SETS[n]):
        arm = ChainArm(n=n, offsets=OFFS[n], scheme="minimal", Tmin=0.1)
        T = arm.tension_map(None, np.asarray(D, float))[0]
        r = arm.rest(T)
        if not r["converged"]:
            print("no rest", n, D)
            continue
        P = r["P"].copy()
        P[:, :2] *= s
        line = centreline(arm, r["L"]) * s
        draw(ax, P, line, offsets=tuple(np.array(OFFS[n]) * s), lw_rod=1.2, lw_t=0.5,
             alpha=0.25 if j == 0 else 1.0, payload=True, base=(j == 1), colors=COL,
             disk_r=(max(OFFS[n]) + 0.05) * s, tendons=(j == 1), z=3 + 5 * j)
    ax.set_title(f"{n} segments", loc="left", pad=2, x=0.08)
    ax.text(0.08, 0.0, f"Inverse map: {3 * n + 3} equations,\n{4 * n} unknowns, {n - 3} spare",
            transform=ax.transAxes, ha="left", va="bottom", color=INK2, linespacing=1.15)
    ax.set_aspect("equal")
    ax.set_xlim(-0.4, 3.2)
    ax.set_ylim(-1.5, 2.9)
    ax.set_axis_off()


def cost_panel(ax):
    ns, us = [], []
    for n in range(2, 7):
        offs = tuple(np.linspace(0.12, 0.25, n))
        arm = ChainArm(n=n, offsets=offs, scheme="minimal", Tmin=0.1)
        D = np.zeros(n)
        D[-1] = 1.5
        T = arm.tension_map(None, D)[0]
        L = np.tile([-0.5, 0.0, 0.3], (n, 1)).astype(float)
        arm.evaluate(L, T)
        reps = 3000
        t0 = time.perf_counter()
        for _ in range(reps):
            arm.evaluate(L, T)
        us.append((time.perf_counter() - t0) / reps * 1e6)
        ns.append(n)
    ax.plot(ns, us, "-o", color=VIOLET, ms=3.5, lw=0.9, mec="white", mew=0.5)
    for n, u in zip(ns, us):
        ax.text(n, u + 6, f"{u:.0f}", ha="center", va="bottom", color=INK)
    ax.set_xticks(ns)
    ax.set_xlim(1.5, 6.5)
    ax.set_ylim(0, max(us) * 1.35)
    ax.set_xlabel("Segments $n$")
    ax.set_ylabel("One chain evaluation (µs)")
    print("evaluate us:", dict(zip(ns, np.round(us, 1))))


def main():
    fig = plt.figure(figsize=(W2, 66 * MM))
    W, H = fig.get_size_inches() / MM

    def at(x, y, w, h):
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    for i, n in enumerate((3, 4, 5)):
        shapes_panel(at(2 + 43 * i, 5, 42, 56), n)
    cost_panel(at(146, 8, 32, 44))
    for s, x, y in (("a", 0, 1), ("b", 134, 1)):
        flabel(fig, s, x, y)
    save(fig, "fig10_segments")


if __name__ == "__main__":
    main()

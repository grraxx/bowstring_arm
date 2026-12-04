"""Drawing the arm from the chain model (computed shapes, not sketches)."""
import sys
from pathlib import Path

import numpy as np
from matplotlib.patches import Polygon

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from bowstring.chain import ChainArm  # noqa: E402

from figstyle import DISK, INK2, PAIR, ROD  # noqa: E402

OFFSETS = (0.15, 0.20, 0.25)


def arm(n=3, offsets=OFFSETS):
    return ChainArm(n=n, offsets=offsets, scheme="minimal", Tmin=0.1)


def rest(D, n=3, offsets=OFFSETS):
    a = arm(n, offsets)
    T = a.tension_map(None, np.asarray(D, float))[0]
    r = a.rest(T)
    assert r["converged"], D
    return a, r, T


def normal(psi):
    return np.array([-np.sin(psi), np.cos(psi)])


def holes(P, d, s):
    return np.array([[p[0], p[1]] + s * d * normal(p[2]) for p in P])


def draw(ax, P, line, offsets=OFFSETS, lw_rod=1.6, lw_t=0.7, disk_r=None, payload=True,
         tendons=True, alpha=1.0, rod_color=ROD, base=True, colors=PAIR, z=3):
    """P: disk poses (n+1, 3); line: backbone centre line (N, 2)."""
    n = len(P) - 1
    R = (max(offsets) + 0.06) if disk_r is None else disk_r
    if tendons:
        for k in range(n):
            for s in (1, -1):
                h = holes(P[:k + 2], offsets[k], s)
                ax.plot(h[:, 0], h[:, 1], color=colors[k % len(colors)], lw=lw_t, alpha=alpha,
                        solid_capstyle="round", zorder=z)
    ax.plot(line[:, 0], line[:, 1], color=rod_color, lw=lw_rod, alpha=alpha,
            solid_capstyle="round", zorder=z + 1)
    for j, p in enumerate(P):
        nv = normal(p[2])
        a, b = p[:2] - R * nv, p[:2] + R * nv
        ax.plot([a[0], b[0]], [a[1], b[1]], color=DISK, lw=2.2 if j else 3.0, alpha=alpha,
                solid_capstyle="butt", zorder=z + 2)
    if payload:
        draw_payload(ax, P[-1], alpha=alpha, z=z + 3)
    if base:
        draw_base(ax, z=z)


def draw_base(ax, z=3, h=0.42):
    """Base clamp: a wall behind disk 0 (the arm leaves it along +x)."""
    ax.add_patch(Polygon([[-0.11, -h], [-0.04, -h], [-0.04, h], [-0.11, h]],
                         closed=True, fc="#d9d8d4", ec=INK2, lw=0.5, zorder=z))
    for yy in np.linspace(-h + 0.02, h - 0.08, 8):
        ax.plot([-0.11, -0.17], [yy + 0.06, yy], color=INK2, lw=0.4, zorder=z)


def draw_payload(ax, X, size=(0.16, 0.26), alpha=1.0, z=6, fc="#cfcdc7"):
    """Payload block fixed to the last disk, extending along the tangent."""
    t = np.array([np.cos(X[2]), np.sin(X[2])])
    nv = normal(X[2])
    L, W = size
    c = X[:2] + 0.5 * L * t
    pts = [c + a * 0.5 * L * t + b * 0.5 * W * nv for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    ax.add_patch(Polygon(pts, closed=True, fc=fc, ec=INK2, lw=0.6, alpha=alpha, zorder=z))


def centreline(a, L):
    segs = a.shape(L)
    return np.vstack(segs)

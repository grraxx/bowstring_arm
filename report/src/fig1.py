"""Fig. 1: the bowstring arm and its use case (arm shapes computed by the chain model).
Fig. 2 (fig2.py) reuses panel_section, panel_tendon and panel_disk from here."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle, FancyBboxPatch, Arc

from figstyle import (DISK, INK, INK2, INK3, MM, PAIR, REF, ROD, W2, flabel, save)
from armdraw import OFFSETS, centreline, draw, draw_payload, holes, normal, rest


def ax_mm(fig, x, y, w, h):
    """Axes at (x, y) mm from the top-left of the figure, size w x h mm."""
    W, H = fig.get_size_inches() / MM
    ax = fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    ax.set_axis_off()
    return ax


def arrow(ax, a, b, color=INK, lw=0.7, ms=6, style="-|>", z=10, **kw):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=ms, color=color, lw=lw,
                                 zorder=z, shrinkA=0, shrinkB=0, **kw))


def panel_space(ax):
    """a: in-orbit use: reaching through an access port into a crowded bay."""
    a, r, T = rest((0.0, 0.0, 2.1))
    P, line = r["P"], centreline(a, r["L"])
    # servicer
    ax.add_patch(Rectangle((-2.3, -1.25), 2.19, 2.5, fc="#efeeea", ec=INK2, lw=0.6, zorder=1))
    ax.add_patch(Rectangle((-1.55, 1.25), 0.25, 0.25, fc="#efeeea", ec=INK2, lw=0.5, zorder=1))
    for i in range(3):        # solar array, edge-on panels
        ax.add_patch(Rectangle((-1.95 + 0.0 * i, 1.5 + 0.42 * i), 1.05, 0.34, fc="#dfe6ef",
                               ec=INK2, lw=0.5, zorder=1))
    ax.text(-1.2, -0.85, "Servicer", ha="center", va="center", color=INK)
    ax.add_patch(Rectangle((-1.9, -0.45), 1.55, 0.8, fc="white", ec=INK3, lw=0.5, ls=(0, (2, 1.5)),
                           zorder=2))
    ax.text(-1.12, -0.05, "6 tendon motors,\nelectronics,\nshielding", ha="center", va="center",
            color=INK2, linespacing=1.15)
    # client: wall with an access port (placed where segment 1 passes, clear of disk 1), a tank
    # and the target
    wall_x, x_end = 0.36, 3.07
    port_lo, port_hi = -0.38, 0.45
    ax.add_patch(Rectangle((wall_x, -1.3), 0.12, port_lo + 1.3, fc="#d9d8d4", ec=INK2, lw=0.5,
                           zorder=1))
    ax.add_patch(Rectangle((wall_x, port_hi), 0.12, 2.85 - port_hi, fc="#d9d8d4", ec=INK2,
                           lw=0.5, zorder=1))
    ax.add_patch(Rectangle((wall_x, 2.85), x_end - wall_x, 0.12, fc="#d9d8d4", ec=INK2, lw=0.5,
                           zorder=1))
    ax.add_patch(Rectangle((wall_x, -1.42), x_end - wall_x, 0.12, fc="#d9d8d4", ec=INK2, lw=0.5,
                           zorder=1))
    ax.add_patch(Circle((2.42, 0.78), 0.6, fc="#efeeea", ec=INK2, lw=0.6, zorder=1))
    ax.text(2.42, 0.78, "Tank", ha="center", va="center", color=INK)
    ax.add_patch(Rectangle((1.82, 1.66), 1.2, 0.22, fc="#efeeea", ec=INK2, lw=0.5, zorder=1))
    ax.text(2.45, 1.77, "Harness tray", ha="center", va="center", color=INK, fontsize=8)
    ax.add_patch(Rectangle((1.02, 2.56), 0.62, 0.29, fc="#f6e7a6", ec=INK2, lw=0.5, zorder=1))
    ax.text(1.33, 2.705, "Target", ha="center", va="center", color=INK)
    ax.text(2.55, 2.45, "Client\nspacecraft bay", ha="center", va="center", color=INK)
    ax.annotate("Access port", xy=(wall_x + 0.06, port_lo), xytext=(0.95, -0.95), color=INK,
                ha="left", va="center",
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5, shrinkA=1, shrinkB=1))
    draw(ax, P, line, lw_rod=1.4, lw_t=0.6, base=False)
    ax.set_xlim(-2.4, 3.2)
    ax.set_ylim(-1.5, 3.05)
    ax.set_aspect("equal")


def panel_anatomy(ax):
    """b: the arm, from the chain model at D = (1.0, -1.5, 2.0)."""
    a, r, T = rest((1.0, -1.5, 2.0))
    P, line = r["P"], centreline(a, r["L"])
    draw(ax, P, line)
    # disk labels, placed along each disk's normal beyond its end
    for j, side in enumerate((-1, -1, -1, 1)):
        nv = normal(P[j, 2])
        q = P[j, :2] + side * 0.5 * nv
        if j == 0:
            q = P[0, :2] + np.array([-0.08, 0.58])
        if j == 3:
            q = P[3, :2] + 0.62 * nv + 0.22 * np.array([np.cos(P[3, 2]), np.sin(P[3, 2])])
        ax.text(q[0], q[1], f"Disk {j}", ha="center", va="center", color=INK)
    # segment labels on the outer side of each segment
    segs = a.shape(r["L"])
    for i, side in enumerate((-1, 1, 1)):
        dist = (0.58, 0.58, 0.78)[i]
        m = segs[i][len(segs[i]) // 2]
        k = len(segs[i]) // 2
        tvec = segs[i][k + 1] - segs[i][k - 1]
        nv = np.array([-tvec[1], tvec[0]]) / np.linalg.norm(tvec)
        q = m + side * dist * nv
        ax.text(q[0], q[1], f"Segment {i + 1}", ha="center", va="center", color=INK)
    # tendon pair key (direct labels with a swatch)
    for k in range(3):
        y = 0.25 - 0.22 * k
        ax.plot([2.45, 2.62], [y, y], color=PAIR[k], lw=1.4, solid_capstyle="butt")
        ax.text(2.68, y, f"Pair {k + 1}: anchored at disk {k + 1}", ha="left", va="center",
                color=INK)
    # payload pose
    X = P[-1]
    t = np.array([np.cos(X[2]), np.sin(X[2])])
    c = X[:2] + 0.08 * t
    arrow(ax, c, c + 0.4 * t, color=INK, lw=0.7)
    ax.text(c[0] + 0.45 * t[0] + 0.04, c[1] + 0.45 * t[1], r"$\psi$", ha="left", va="center")
    ax.text(X[0] + 0.35, X[1] - 0.02, "Payload ($m$, $I$),\npose $\\mathbf{X}=(x, y, \\psi)$",
            ha="left", va="center", color=INK, linespacing=1.2)
    # hole offsets on disk 0
    for k, d in enumerate(OFFSETS):
        ax.plot([-0.3 - 0.07 * k, -0.3 - 0.07 * k], [0, d], color=PAIR[k], lw=0.7)
    ax.plot([-0.48, -0.26], [0, 0], color=INK3, lw=0.4)
    ax.text(-0.53, 0.12, "Hole\noffsets $d_k$", ha="right", va="center", color=INK,
            linespacing=1.1)
    # axes
    o = np.array([-1.1, -0.78])
    arrow(ax, o, o + [0.4, 0], lw=0.6)
    arrow(ax, o, o + [0, 0.4], lw=0.6)
    ax.text(o[0] + 0.43, o[1], "$x$", ha="left", va="center")
    ax.text(o[0], o[1] + 0.44, "$y$", ha="center", va="bottom")
    # section mark for panel c
    m = segs[1][len(segs[1]) // 2 - 6]
    ax.plot([m[0] - 0.33, m[0] + 0.33], [m[1] + 0.06, m[1] - 0.06], color=INK2, lw=0.5,
            ls=(0, (3, 1.5)))
    ax.text(m[0] + 0.36, m[1] - 0.1, "A", ha="left", va="center", color=INK, fontweight="bold")
    ax.set_xlim(-1.25, 4.6)
    ax.set_ylim(-0.88, 2.75)
    ax.set_aspect("equal")


def panel_section(ax):
    """Section A-A: two strips stacked out of plane with a gap; each tendon split into two
    strands that run in two rows, above and below the strips (not to scale)."""
    h, b, g, zr = 0.10, 0.50, 0.30, 0.85      # drawing units
    ax.add_patch(FancyBboxPatch((-1.25, -1.07), 2.5, 2.14,
                                boxstyle="round,pad=0,rounding_size=0.12",
                                fc="#f4f3f0", ec=INK3, lw=0.5, ls=(0, (2, 1.5)), zorder=1))
    for y0 in (g / 2, -g / 2 - b):
        ax.add_patch(Rectangle((-h / 2, y0), h, b, fc="#3a3a38", ec="none", zorder=3))
    ax.plot([-1.45, 1.45], [0, 0], color=INK3, lw=0.4, ls=(0, (4, 2)), zorder=2)
    ax.text(1.47, 0.0, "Plane of\nmotion", ha="left", va="center", color=INK2, linespacing=1.1)
    for z in (zr, -zr):
        for k, d in enumerate(OFFSETS):
            for s_ in (1, -1):
                ax.add_patch(Circle((s_ * d * 3.3, z), 0.05, fc="white", ec=PAIR[k], lw=0.9,
                                    zorder=4))
        ax.add_patch(Circle((0.0, z), 0.05, fc=PAIR[2], ec=PAIR[2], lw=0.9, zorder=4))
    ax.text(1.47, zr, "Upper row", ha="left", va="center", color=INK)
    ax.text(1.47, -zr, "Lower row", ha="left", va="center", color=INK)
    ax.annotate("", xy=(1.08, 0), xytext=(1.08, zr),
                arrowprops=dict(arrowstyle="<->", lw=0.5, color=INK2, shrinkA=0, shrinkB=0))
    ax.text(1.03, zr / 2, "$z_r$", ha="right", va="center", color=INK)
    ax.annotate("", xy=(-0.33, g / 2), xytext=(-0.33, -g / 2),
                arrowprops=dict(arrowstyle="<->", lw=0.5, color=INK2, shrinkA=0, shrinkB=0))
    ax.text(-0.38, 0.0, "$g$", ha="right", va="center", color=INK)
    ax.annotate("", xy=(0.24, g / 2), xytext=(0.24, g / 2 + b),
                arrowprops=dict(arrowstyle="<->", lw=0.5, color=INK2, shrinkA=0, shrinkB=0))
    ax.text(0.29, g / 2 + b / 2, "$b$", ha="left", va="center", color=INK)
    ax.annotate("Strip, thickness $h$", xy=(-0.05, 0.55), xytext=(-1.2, 1.22), ha="left",
                va="center", color=INK,
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5, shrinkA=1, shrinkB=1))
    ax.annotate("A chord crossing\nthe backbone's line\npasses above and\nbelow the strips",
                xy=(0.03, -zr - 0.04), xytext=(0.6, -1.17), ha="left", va="top", color=INK,
                linespacing=1.15,
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.5, shrinkA=1, shrinkB=2))
    ax.text(-1.25, -1.17, "Disk (dashed),\nholes at\n($\\pm d_k$, $\\pm z_r$)", ha="left",
            va="top", color=INK, linespacing=1.15)
    ax.text(-1.25, -2.2, r"$B = 2E\,bh^{3}/12$ (in-plane bending)", ha="left", va="center",
            color=INK)
    ax.set_xlim(-1.5, 2.55)
    ax.set_ylim(-2.35, 1.35)
    ax.set_aspect("equal")


def _arc(R, a0, a1, n=60):
    t = np.linspace(a0, a1, n)
    return np.column_stack([R * np.sin(t), R * (1 - np.cos(t))])


def panel_tendon(ax):
    """d: guided tendon (pure couple) versus bowstring chord (force along a turning chord)."""
    R, phi, d = 1.25, 0.95, 0.18
    for ox, kind in ((0.0, "guided"), (2.15, "bow")):
        c = _arc(R, 0, phi) + [ox, 0]
        ax.plot(c[:, 0], c[:, 1], color=ROD, lw=1.4, solid_capstyle="round", zorder=3)
        # end disks
        for s in (0.0, phi):
            p = np.array([R * np.sin(s), R * (1 - np.cos(s))]) + [ox, 0]
            nv = np.array([-np.sin(s), np.cos(s)])
            ax.plot(*np.array([p - 0.3 * nv, p + 0.3 * nv]).T, color=DISK, lw=2.2,
                    solid_capstyle="butt", zorder=4)
        # tendon on the inside (+ side)
        if kind == "guided":
            t = _arc(R - d, 0, phi) + [ox, d]
            ax.plot(t[:, 0], t[:, 1], color=PAIR[0], lw=0.9, zorder=2)
            for s in np.linspace(0.12, phi - 0.12, 5):
                p = np.array([R * np.sin(s), R * (1 - np.cos(s))]) + [ox, 0]
                nv = np.array([-np.sin(s), np.cos(s)])
                ax.plot(*np.array([p - 0.05 * nv, p + 0.24 * nv]).T, color=INK3, lw=0.6, zorder=1)
        else:
            p0 = np.array([ox, d])
            p1 = np.array([R * np.sin(phi), R * (1 - np.cos(phi))]) + [ox, 0] \
                + d * np.array([-np.sin(phi), np.cos(phi)])
            ax.plot(*np.array([p0, p1]).T, color=PAIR[0], lw=0.9, zorder=2)
            u = (p0 - p1) / np.linalg.norm(p0 - p1)
            arrow(ax, p1, p1 + 0.42 * u, color=PAIR[0], lw=0.9)
            arrow(ax, p0, p0 - 0.42 * u, color=PAIR[0], lw=0.9)
            ax.text(p1[0] + 0.48 * u[0] + 0.05, p1[1] + 0.42 * u[1] - 0.08, r"$T\mathbf{u}$",
                    ha="left", va="top", color=INK)
    ax.text(0.55, -0.35, "Guided", ha="center", va="top", color=INK, fontweight="bold")
    ax.text(0.55, -0.62, r"$M = d\,(T^{+}-T^{-})$", ha="center", va="top", color=INK)
    ax.text(0.55, -0.9, "Pure couple", ha="center", va="top", color=INK2)
    ax.text(2.7, -0.35, "Bowstring", ha="center", va="top", color=INK, fontweight="bold")
    ax.text(2.7, -0.62, r"$\mathbf{f} = T\,\mathbf{u}(\mathbf{P}_{j-1},\mathbf{P}_{j})$",
            ha="center", va="top", color=INK)
    ax.text(2.7, -0.9, r"$\mathbf{u}$ turns with the bend;" "\n" r"$T^{+}$ and $T^{-}$ both act",
            ha="center", va="top", color=INK2, linespacing=1.2)
    ax.set_xlim(-0.25, 3.6)
    ax.set_ylim(-1.55, 1.15)
    ax.set_aspect("equal")


def panel_disk(ax):
    """e: free body of an intermediate disk j."""
    psi = 0.35
    nv, tv = normal(psi), np.array([np.cos(psi), np.sin(psi)])
    p = np.array([0.0, 0.0])
    ax.plot(*np.array([p - 0.42 * nv, p + 0.42 * nv]).T, color=DISK, lw=3.0,
            solid_capstyle="butt", zorder=4)
    # segments in and out (short stubs)
    for sgn in (-1, 1):
        q = p + sgn * 0.5 * tv + (0.06 if sgn > 0 else 0.03) * nv * sgn
        ax.plot([p[0], q[0]], [p[1], q[1]], color=ROD, lw=1.4, zorder=3)
    arrow(ax, p - 0.55 * tv, p - 0.95 * tv - 0.12 * nv, color=INK, lw=0.8)
    ax.text(-1.05, -0.52, r"$-\mathbf{g}_{i}$" "\n(segment $i$ end)", ha="center", va="top",
            color=INK, linespacing=1.15)
    arrow(ax, p + 0.55 * tv, p + 0.95 * tv + 0.1 * nv, color=INK, lw=0.8)
    ax.text(0.9, 0.5, r"$\mathbf{L}_{i+1}$" "\n(base load of\nsegment $i{+}1$)", ha="left",
            va="bottom", color=INK, linespacing=1.15)
    # a passing tendon: two chords at the + hole; an anchored one: one chord at the - hole
    hp, hm = p + 0.25 * nv, p - 0.25 * nv
    u_in = -tv + 0.18 * nv
    u_out = tv + 0.05 * nv
    arrow(ax, hp, hp + 0.55 * u_in / np.linalg.norm(u_in), color=PAIR[2], lw=0.9)
    arrow(ax, hp, hp + 0.55 * u_out / np.linalg.norm(u_out), color=PAIR[2], lw=0.9)
    arrow(ax, hm, hm + 0.55 * (-tv - 0.1 * nv) / np.linalg.norm(-tv - 0.1 * nv), color=PAIR[1],
          lw=0.9)
    ax.text(-0.3, 0.6, "Passing tendon:\ntwo chords", ha="right", va="bottom", color=INK,
            linespacing=1.15)
    ax.text(0.05, -0.6, "Anchored tendon:\none chord", ha="left", va="top", color=INK,
            linespacing=1.15)
    ax.text(0.2, -1.5,
            r"$\mathbf{G}_j=\sum_i \mathbf{J}_{ij}^{\mathsf{T}}\mathbf{g}_i"
            r"+\sum_{k,\pm} T_k^{\pm}\,\partial\lambda_k^{\pm}/\partial \mathbf{P}_j=\mathbf{0}$",
            ha="center", va="center", color=INK)
    ax.set_xlim(-1.75, 2.15)
    ax.set_ylim(-1.75, 1.3)
    ax.set_aspect("equal")


def main():
    fig = plt.figure(figsize=(W2, 76 * MM))
    panel_space(ax_mm(fig, 0, 4, 78, 66))
    panel_anatomy(ax_mm(fig, 80, 4, 100, 72))
    for s_, x, y in (("a", 0, 1), ("b", 80, 1)):
        flabel(fig, s_, x, y)
    save(fig, "fig1_arm")


if __name__ == "__main__":
    main()

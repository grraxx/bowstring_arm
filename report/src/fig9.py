"""Fig. 9: the sample design in three dimensions (an illustration, not a simulation).

a, Construction from the base to just past disk 1, seen almost along the plane of motion (an
   elevated view mixes the rows: the holes span +-50 mm in plane but the rows only +-20 mm out
   of it): two carbon-fibre strips with a gap, spacer disks with 2 x 6 holes, and each tendon
   as two strands in rows above and below the strips; a roll bearing at the base.
b, Use: the roll joint turns the plane of motion about the base axis, so the planar workspace
   sweeps a solid of revolution and the catcher is placed in cylindrical coordinates
   (x, rho, phi) on the straight path of an object drifting towards the servicer.

Arm shapes are computed by the chain model; dimensions are those of the sample design
(L = 0.2 m, strips 10 mm wide with a 4 mm gap, tendon rows at +-20 mm). A small painter's
algorithm (orthographic projection, depth-sorted polygons and line pieces) draws it as a flat
vector illustration (fills in at most three tones, dark outlines) with Arial labels.
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb
from matplotlib.patches import Circle, Polygon

from armdraw import OFFSETS, centreline, rest
from figstyle import (INK, INK2, INK3, MM, PAIR, RED, ROOT, VIOLET, W2, flabel, save)

L = 200.0                        # mm, segment length of the sample design
G2, BW = 2.0, 10.0               # half gap and strip width (out of plane), mm
ZR = 20.0                        # tendon rows at +-ZR out of plane, mm
DN, DZ = 62.0, 28.0              # disk half sizes: in plane, out of plane, mm
STRIP, DISKC, BASEC = "#3b3b39", "#c9c7c1", "#dcdad5"
LIGHT = np.array([-0.35, -0.6, 0.72])
LIGHT /= np.linalg.norm(LIGHT)


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


class Scene:
    """Orthographic view from azimuth/elevation (degrees); z is up."""

    def __init__(self, azim, elev):
        a, e = np.radians([azim, elev])
        self.c = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        self.r = unit(np.cross([0, 0, 1], self.c))
        self.u = np.cross(self.c, self.r)
        self.items = []
        self.layer = 0          # items sort by (layer, depth); layers order nested parts

    def p2(self, P):
        P = np.atleast_2d(np.asarray(P, float))
        return np.c_[P @ self.r, P @ self.u]

    def depth(self, P):
        return float(np.mean(np.atleast_2d(P) @ self.c))

    def poly(self, P, fc, ec=None, lw=0.3, alpha=1.0, shade=True, bias=0.0):
        """shade: flat vector tones, lightest for faces turned up, darker for faces turned
        sideways (three steps); False keeps the fill as given."""
        P = np.asarray(P, float)
        col = np.array(to_rgb(fc))
        if shade:
            n = np.cross(P[1] - P[0], P[2] - P[0])
            if np.linalg.norm(n) > 0:
                n = unit(n)
                k = 1.0 if abs(n[2]) > 0.7 else (0.93 if abs(n @ self.r) < 0.6 else 0.85)
                col = 1 - (1 - col) * (2 - k) if k < 1 else col
                col = np.clip(col * (0.5 + 0.5 * k), 0, 1)
        self.items.append((self.layer, self.depth(P) + bias, "poly",
                           dict(xy=self.p2(P), fc=col, ec=ec or "none", lw=lw, alpha=alpha)))

    def poly2d(self, xy, depth, fc, ec=None, lw=0.3):
        self.items.append((self.layer, depth, "poly", dict(xy=np.asarray(xy), fc=to_rgb(fc),
                                                           ec=ec or "none", lw=lw, alpha=1.0)))

    def line(self, P, color, lw=0.7, pieces=6, bias=0.0, ls="-", alpha=1.0):
        P = np.asarray(P, float)
        for a, b in zip(P[:-1], P[1:]):
            t = np.linspace(0, 1, pieces + 1)[:, None]
            Q = a + t * (b - a)
            for q0, q1 in zip(Q[:-1], Q[1:]):
                self.items.append((self.layer, self.depth([q0, q1]) + bias, "line",
                                   dict(xy=self.p2([q0, q1]), color=color, lw=lw, ls=ls,
                                        alpha=alpha)))

    def dot(self, p, r, fc, ec=None, lw=0.4, bias=0.0, alpha=1.0):
        self.items.append((self.layer, self.depth(p) + bias, "dot",
                           dict(xy=self.p2(p)[0], r=r, fc=fc, ec=ec or "none", lw=lw,
                                alpha=alpha)))

    def draw(self, ax, z0=2.0):
        for i, (_, _, kind, s) in enumerate(sorted(self.items, key=lambda it: it[:2])):
            z = z0 + 1e-4 * i
            if kind == "poly":
                ax.add_patch(Polygon(s["xy"], closed=True, fc=s["fc"], ec=s["ec"], lw=s["lw"],
                                     alpha=s["alpha"], zorder=z, joinstyle="round"))
            elif kind == "line":
                ax.plot(*s["xy"].T, color=s["color"], lw=s["lw"], ls=s["ls"], alpha=s["alpha"],
                        zorder=z, solid_capstyle="round")
            else:
                ax.add_patch(Circle(s["xy"], s["r"], fc=s["fc"], ec=s["ec"], lw=s["lw"],
                                    alpha=s["alpha"], zorder=z))


def plane_basis(phi):
    """Plane of motion turned by phi about the x axis: in-plane y and out-of-plane n."""
    return (np.array([1.0, 0, 0]), np.array([0, np.cos(phi), np.sin(phi)]),
            np.array([0, -np.sin(phi), np.cos(phi)]))


def build_arm(S, D, phi, catcher=False, detail=True):
    """Add the arm (strips, disks, holes, two tendon rows, payload) to scene S; returns
    the payload pose in 3D (point, tangent) and the plane basis."""
    a, r, _ = rest(D)
    ex, ey, en = plane_basis(phi)
    to3 = lambda x, y, z=0.0: x * ex + y * ey + z * en          # noqa: E731
    P = r["P"].copy()
    P[:, :2] *= L
    line = centreline(a, r["L"]) * L
    line = line[::max(1, len(line) // 60)]
    if not np.allclose(line[-1], P[-1, :2]):
        line = np.vstack([line, P[-1, :2]])
    for z0, z1 in ((G2, G2 + BW), (-G2 - BW, -G2)):                  # the two strips
        for p, q in zip(line[:-1], line[1:]):
            S.poly([to3(*p, z0), to3(*q, z0), to3(*q, z1), to3(*p, z1)], STRIP, lw=0.0)
    for j, p in enumerate(P):                                        # disks
        nv = np.array([-np.sin(p[2]), np.cos(p[2])])
        dn = DN * (1.1 if j == 0 else 1.0)
        c = [to3(*(p[:2] + s * dn * nv), t * DZ) for s, t in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        S.poly(c, DISKC, ec=INK2, lw=0.35, bias=0.5)
        if detail:
            for k, d in enumerate(OFFSETS):
                if j <= k + 1:
                    for s in (1, -1):
                        for z in (ZR, -ZR):
                            S.dot(to3(*(p[:2] + s * d * L * nv), z), 0.9 if detail else 0.5,
                                  INK2, bias=0.6)
    for k, d in enumerate(OFFSETS):                                  # tendons, two rows
        for s in (1, -1):
            h = [p[:2] + s * d * L * np.array([-np.sin(p[2]), np.cos(p[2])]) for p in P[:k + 2]]
            for z in (ZR, -ZR):
                S.line([to3(*q, z) for q in h], PAIR[k], lw=0.75 if detail else 0.55)
    X = P[-1]                                                        # payload / catcher
    t = np.array([np.cos(X[2]), np.sin(X[2])])
    nv = np.array([-np.sin(X[2]), np.cos(X[2])])
    ln, wd, hz = (40.0, 44.0, 44.0) if catcher else (30.0, 40.0, 36.0)
    corners = {}
    for i in (0, 1):
        for jn in (-1, 1):
            for kz in (-1, 1):
                corners[i, jn, kz] = to3(*(X[:2] + i * ln * t + jn * wd / 2 * nv), kz * hz / 2)
    faces = [[(0, -1, -1), (0, 1, -1), (0, 1, 1), (0, -1, 1)],
             [(1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)],
             [(0, -1, -1), (1, -1, -1), (1, -1, 1), (0, -1, 1)],
             [(0, 1, -1), (1, 1, -1), (1, 1, 1), (0, 1, 1)],
             [(0, -1, 1), (1, -1, 1), (1, 1, 1), (0, 1, 1)],
             [(0, -1, -1), (1, -1, -1), (1, 1, -1), (0, 1, -1)]]
    for f in faces:
        S.poly([corners[c] for c in f], "#d8c9a3" if catcher else "#cfcdc7", ec=INK2, lw=0.35,
               bias=0.8)
    tip = to3(*(X[:2] + ln * t))
    return dict(P=P, to3=to3, tip=tip, tdir=t[0] * ex + t[1] * ey, line=line)


def roll_bearing(S, x0=-34.0, x1=0.0, R=34.0, n=24):
    th = np.linspace(0, 2 * np.pi, n + 1)
    ring = lambda x: np.c_[np.full(n + 1, x), R * np.cos(th), R * np.sin(th)]   # noqa: E731
    a, b = ring(x0), ring(x1)
    for i in range(n):
        S.poly([a[i], a[i + 1], b[i + 1], b[i]], BASEC, lw=0.0)
    S.poly(b[:-1], BASEC, ec=INK2, lw=0.35)


def closeup(S, D, cut=0.3):
    """Base, segment 1, disk 1 and the first part of segment 2 (cut cleanly at `cut` of its
    length) in the plane phi = 0, as a flat vector illustration. Parts are drawn in layers
    along the arm (disk 0, segment 1, disk 1, segment 2) so that holes, strips and strands
    occlude correctly; within a layer, by depth."""
    a, r, _ = rest(D)
    to3 = lambda x, y, z=0.0: np.array([x, y, z])                      # noqa: E731
    P = r["P"].copy()
    P[:, :2] *= L
    segs = [sg * L for sg in a.shape(r["L"])]
    n2 = max(2, int(cut * len(segs[1])))
    pieces = [segs[0], np.vstack([segs[0][-1:], segs[1][1:n2]])]
    ink, edge = INK, 0.5
    nvs = [np.array([-np.sin(p[2]), np.cos(p[2])]) for p in P]
    th = np.linspace(0, 2 * np.pi, 17)
    for j in (0, 1):                                                   # disks with holes
        S.layer = 1 + 2 * j
        p, nv = P[j], nvs[j]
        dn = DN * (1.1 if j == 0 else 1.0)
        S.poly([to3(*(p[:2] + s_ * dn * nv), t * DZ) for s_, t in ((-1, -1), (1, -1), (1, 1),
                                                                    (-1, 1))],
               DISKC, ec=ink, lw=edge, shade=False, bias=-1e4)
        for k, d in enumerate(OFFSETS):
            for s_ in (1, -1):
                for z in (ZR, -ZR):
                    c = p[:2] + s_ * d * L * nv
                    ring = [to3(*(c + 3.2 * np.cos(t) * nv), z + 3.2 * np.sin(t)) for t in th]
                    if j == 1 and k == 0:                              # pair 1 ends here
                        S.poly(ring, PAIR[0], ec=ink, lw=0.35, shade=False)
                    else:
                        S.poly(ring, "white", ec=INK2, lw=0.35, shade=False)
    for i, pc in enumerate(pieces):                                    # strips and strands
        S.layer = 2 + 2 * i
        for z0, z1 in ((G2, G2 + BW), (-G2 - BW, -G2)):
            pts = [to3(*q, z0) for q in pc] + [to3(*q, z1) for q in pc[::-1]]
            S.poly(pts, STRIP, ec=ink, lw=edge, shade=False)
        for k, d in enumerate(OFFSETS):
            if i == 1 and k == 0:
                continue
            for s_ in (1, -1):
                h0 = P[i, :2] + s_ * d * L * nvs[i]
                h1 = P[i + 1, :2] + s_ * d * L * nvs[i + 1]
                if i == 1:
                    h1 = h0 + cut * (h1 - h0)
                for z in (ZR, -ZR):
                    S.line([to3(*h0, z), to3(*h1, z)], PAIR[k], lw=1.0, pieces=8)
    S.layer = 0
    return dict(P=P, to3=to3, line=np.vstack(pieces))


def convex_hull(xy):
    pts = sorted(map(tuple, np.round(xy, 6)))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])  # noqa
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def panel_construction(ax):
    S = Scene(azim=-38, elev=4)
    arm = closeup(S, (0.35, 0.25, 0.6))
    S.layer = -2
    W, Wz = 85.0, 62.0                                                 # servicer face
    S.poly([[-34, -W, -Wz], [-34, W, -Wz], [-34, W, Wz], [-34, -W, Wz]], "#efeeea", ec=INK3,
           lw=0.5, shade=False)
    S.layer = -1
    th = np.linspace(0, 2 * np.pi, 61)                                 # roll bearing
    Rb = 44.0
    ring = lambda x: np.c_[np.full(len(th), x), Rb * np.cos(th), Rb * np.sin(th)]   # noqa
    hull = convex_hull(np.vstack([S.p2(ring(-34.0)), S.p2(ring(0.0))]))
    S.poly2d(hull, 0.0, BASEC, ec=INK, lw=0.5)
    S.layer = 0
    S.draw(ax)
    p2 = lambda p: S.p2(p)[0]                                          # noqa: E731
    P, to3 = arm["P"], arm["to3"]
    lab = dict(ha="center", va="center", color=INK, linespacing=1.15)
    arrow = dict(arrowstyle="-", color=INK2, lw=0.5, shrinkA=1.5, shrinkB=1)

    def note(text, anchor, xy, **kw):
        ax.annotate(text, xy=p2(anchor), xytext=xy, arrowprops=arrow, **{**lab, **kw},
                    zorder=60)

    nv1 = np.array([-np.sin(P[1, 2]), np.cos(P[1, 2])])
    f = 0.55
    hu = (1 - f) * (P[0, :2] - 0.25 * L * np.array([0, 1.0])) + f * (P[1, :2] - 0.25 * L * nv1)
    mid = arm["line"][len(arm["line"]) // 3]
    up, lo = p2(to3(*hu, ZR)), p2(to3(*hu, -ZR))
    note("Upper row, +20 mm", to3(*hu, ZR), (95, 62))
    note("Lower row, −20 mm", to3(*hu, -ZR), (60, -66))
    note("CFRP strips, 4 mm gap", to3(*arm["line"][-4], -G2 - BW), (195, -66))
    note("Spacer disk,\n2 × 6 holes", to3(*(P[1, :2] + DN * nv1), DZ), (265, 58))
    note("Pair 1\nanchor", to3(*(P[1, :2] - 0.15 * L * nv1), -ZR), (300, -38))
    note("Roll bearing", [-17, 0, -Rb], (-150, -58))
    note("Servicer\n(6 tendon motors)", [-34, -60, 55], (-160, 52))
    o = np.array([-205.0, -18.0])                                      # axis triad
    for v_, t_ in (([1, 0, 0], "$x$ (pivot axis)"), ([0, 0, 1], "$z$ (out of plane)")):
        d = S.p2(np.array(v_, float))[0]
        d = d / max(np.linalg.norm(d), 1e-9) * 24
        ax.annotate("", xy=o + d, xytext=o, zorder=60,
                    arrowprops=dict(arrowstyle="-|>", color=INK, lw=0.6, mutation_scale=6,
                                    shrinkA=0, shrinkB=0))
        ax.text(*(o + d + np.array([4, 0])), t_, ha="left", va="center", color=INK,
                zorder=60)
    ax.set_aspect("equal")
    ax.set_xlim(-215, 330)
    ax.set_ylim(-78, 76)
    ax.set_axis_off()


def workspace_cells():
    sc = np.load(ROOT / "data" / "sensitivity_scan.npz")
    idx = np.flatnonzero(sc["ok"] & sc["seg_ok"])
    kmin = np.linalg.eigvalsh(sc["KX"][idx])[:, 0]
    xy = sc["P"][idx, -1, :2]
    ij = np.floor(xy / 0.1).astype(int)
    best = {}
    for key, e in zip(map(tuple, ij), kmin):
        best[key] = max(best.get(key, -np.inf), e)
    return best


def panel_catch(ax):
    S = Scene(azim=-62, elev=20)
    phi = np.radians(48)
    ex, ey, en = plane_basis(phi)
    ey0 = np.array([0, 1.0, 0])
    R = 600.0
    # reference half-plane (phi = 0) and the arm's half-plane, with the planar map in it
    S.poly([np.zeros(3), R * ex, R * ex + R * ey, R * ey], "#f4f7fc", ec=INK3, lw=0.4,
           shade=False, alpha=0.7, bias=-1500)
    for (i, j), e in workspace_cells().items():
        x0, y0 = i * 0.1 * L, j * 0.1 * L
        if x0 < 20 or y0 < 0:
            continue
        c = [x0 * ex + y0 * ey, (x0 + 20) * ex + y0 * ey, (x0 + 20) * ex + (y0 + 20) * ey,
             x0 * ex + (y0 + 20) * ey]
        S.poly(c, "#c9d7ee" if e > 0 else RED, shade=False, alpha=1.0 if e > 0 else 0.6,
               bias=-1000)
    Wd = 150.0                                                        # servicer and bearing
    box = np.array([[-220, -Wd, -Wd], [-40, -Wd, -Wd], [-40, Wd, -Wd], [-220, Wd, -Wd],
                    [-220, -Wd, Wd], [-40, -Wd, Wd], [-40, Wd, Wd], [-220, Wd, Wd]])
    for f in ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (0, 3, 7, 4)):
        S.poly(box[list(f)], "#ecebe7", ec=INK3, lw=0.4, bias=-200)
    roll_bearing(S, x0=-40, x1=0, R=40)
    arm = build_arm(S, (0.6, 0.4, 1.6), phi=phi, catcher=True, detail=False)
    S.line([[-40, 0, 0], [700, 0, 0]], INK2, lw=0.55, ls=(0, (6, 2, 1, 2)), pieces=1,
           bias=-2500)
    Q = arm["tip"]                                    # the thrown object, caught at Q
    v = unit([-0.45, -0.62, -0.64])
    S.line([Q - 400 * v, Q], INK, lw=0.6, ls=(0, (3, 2)), pieces=1, bias=900)
    S.line([Q, Q + 36 * v], VIOLET, lw=1.8, pieces=1, bias=950)
    for s_, al in ((360, 0.3), (250, 0.55), (140, 1.0)):
        S.dot(Q - s_ * v, 13.0, "#8a8781", ec=INK2, lw=0.4, alpha=al, bias=1000)
    S.draw(ax)
    p2 = lambda p: S.p2(p)[0]                                        # noqa: E731
    # cylindrical coordinates of Q: x along the axis, rho from it, phi from the reference
    F = np.array([Q[0], 0, 0])
    rho = np.hypot(Q[1], Q[2])
    ang = np.arctan2(Q[2], Q[1])
    ax.plot(*np.array([p2(F), p2(Q)]).T, color=INK, lw=0.6, zorder=50)
    ax.plot(*np.array([p2([0, 0, 0]), p2(F)]).T, color=INK, lw=1.4, zorder=50,
            solid_capstyle="butt")
    ax.plot(*np.array([p2(F), p2(F + 0.95 * rho * ey0)]).T, color=INK2, lw=0.6,
            ls=(0, (2, 1.5)), zorder=50)
    arc = np.array([p2(F + 0.6 * rho * (np.cos(a) * ey0 + np.sin(a) * np.array([0, 0, 1.0])))
                    for a in np.linspace(0, ang, 30)])
    ax.plot(*arc.T, color=INK, lw=0.6, zorder=50)
    ax.annotate("", xy=arc[-1], xytext=arc[-4], zorder=51,
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=0.6, mutation_scale=6))
    mid = arc[len(arc) // 3]
    box = dict(fc="white", ec="none", pad=0.6, alpha=0.9)
    ax.text(mid[0] + 8, mid[1], "$\\varphi$", ha="left", va="center", color=INK, zorder=52,
            bbox=box)
    m = 0.45 * p2(F) + 0.55 * p2(Q)
    ax.text(m[0] + 9, m[1], "$\\rho$", ha="left", va="center", color=INK, zorder=52, bbox=box)
    m = 0.5 * (p2([0, 0, 0]) + p2(F))
    ax.text(m[0] + 10, m[1] - 12, "$x$", ha="center", va="top", color=INK, zorder=52,
            bbox=box)
    lab = dict(ha="center", va="center", color=INK, linespacing=1.15)
    arrow = dict(arrowstyle="-", color=INK2, lw=0.5, shrinkA=1.5, shrinkB=1)

    def note(text, anchor, xy, **kw):
        ax.annotate(text, xy=p2(anchor), xytext=xy, arrowprops=arrow, **{**lab, **kw},
                    zorder=60)

    q = p2(Q)
    note("Thrown object", Q - 250 * v + 13 * np.array([0, 0, 1.0]), (q[0] - 40, q[1] + 290))
    note("Catch,\nthen brake", Q + 20 * v, (q[0] + 190, q[1] - 10))
    note("Arm, 3 × 200 mm", arm["to3"](*arm["line"][len(arm["line"]) // 2], DZ),
         (q[0] - 330, q[1] - 40))
    note("Pivot axis", [640, 0, 0], (p2([640, 0, 0])[0] + 10, p2([640, 0, 0])[1] - 60))
    note("Plane of motion", 0.12 * R * ex + 0.97 * R * ey,
         (p2(R * ey)[0] - 120, p2(R * ey)[1] + 20))
    note("$\\varphi$ = 0", F + 0.95 * rho * ey0, (p2(F + rho * ey0)[0] + 150,
                                                   p2(F + rho * ey0)[1] - 10))
    note("Servicer", [-130, -Wd, 60], (p2([-220, -Wd, Wd])[0] + 10, p2([-220, -Wd, Wd])[1] + 50))
    lx, ly = p2([-220, -Wd, -Wd])
    for i, (col, al, text) in enumerate((("#c9d7ee", 1.0, "Held without feedback"),
                                         (RED, 0.75, "Needs feedback"))):
        y = ly - 75 - 48 * i
        ax.add_patch(plt.Rectangle((lx - 10, y - 14), 28, 28, fc=col, ec="none", alpha=al,
                                   zorder=60))
        ax.text(lx + 30, y, text, va="center", color=INK, zorder=60)
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.autoscale_view()


def main():
    fig = plt.figure(figsize=(W2, 176 * MM))
    W, H = fig.get_size_inches() / MM
    ax_a = fig.add_axes([0 / W, 1 - 66 / H, 180 / W, 62 / H])
    ax_b = fig.add_axes([0 / W, 1 - 174 / H, 180 / W, 104 / H])
    panel_construction(ax_a)
    panel_catch(ax_b)
    flabel(fig, "a", 0, 1)
    flabel(fig, "b", 0, 69)
    save(fig, "fig9_3d")


if __name__ == "__main__":
    main()

"""Failure-mode margins along the console runs, recomputed with the chain model at every stored
arm frame (25 per second): the arm's stability margin lambda_min(H_II), the smallest eigenvalue
of the payload stiffness K_X, the largest curvature in each segment (strain demand), the largest
segment bend, the shortest tendon chord, and each tendon's total wrap angle at the disk holes
(sum of the turns between consecutive chords, plus the turn from the base axis into the first
chord), which sets the capstan friction loss exp(-mu * wrap).

    python report/src/margins.py        -> report/src/margins.npz
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE))
from bowstring.chain import ChainArm  # noqa: E402
from bowstring.segment import integrate  # noqa: E402
from runs import result, rid, run  # noqa: E402

TASKS = ["A_figure8", "A_rectangle", "A_wrist", "A_text", "A_line", "A_circle_free",
         "A_hold_kicks"]


def wraps(P, offsets):
    """Total wrap angle of each tendon (n, 2) at its holes."""
    n = len(offsets)
    out = np.zeros((n, 2))
    for k in range(n):
        for si, s in enumerate((1.0, -1.0)):
            h = np.array([[p[0] - s * offsets[k] * math.sin(p[2]),
                           p[1] + s * offsets[k] * math.cos(p[2])] for p in P[:k + 2]])
            dirs = [np.array([1.0, 0.0])] + [(h[j + 1] - h[j]) / np.linalg.norm(h[j + 1] - h[j])
                                             for j in range(k + 1)]
            out[k, si] = sum(math.acos(np.clip(dirs[j] @ dirs[j + 1], -1, 1))
                             for j in range(len(dirs) - 1))
    return out


def chords(P, offsets):
    n = len(offsets)
    c = np.inf
    for k in range(n):
        for s in (1.0, -1.0):
            h = np.array([[p[0] - s * offsets[k] * math.sin(p[2]),
                           p[1] + s * offsets[k] * math.cos(p[2])] for p in P[:k + 2]])
            c = min(c, float(np.min(np.linalg.norm(np.diff(h, axis=0), axis=1))))
    return c


def analyse(name):
    r = result(rid(name))
    cfg = r["config"]
    offs = (cfg["robot.d1"], cfg["robot.d2"], cfg["robot.d3"])
    arm = ChainArm(scheme="minimal", Tmin=cfg["ctrl.Tmin"], offsets=offs,
                   stiffness=(cfg["robot.B1"], cfg["robot.B2"], cfg["robot.B3"]))
    d = run(name)
    out = {k: [] for k in ("t", "margin", "kmin", "kappa", "bend", "chord", "wrap", "T")}
    L = None
    for f in r["frames"]:
        k = f["k"]
        P = np.array(f["disks"])
        X, T = d["X"][k], d["T"][k]
        if L is None:
            L = arm.loads_from_poses(P, T)
        fw = arm.forward(X, T, L, report="light")
        if not fw["converged"]:
            L = arm.loads_from_poses(P, T)
            fw = arm.forward(X, T, L, report="light")
            if not fw["converged"]:
                continue
        L = fw["L"]
        kap = []
        for i in range(3):
            th = integrate(np.asarray(L).reshape(3, 3)[i] / arm.B[i], record=True)[4]
            kap.append(np.max(np.abs(np.diff(th))) * (len(th) - 1))
        Pm = fw["P"]
        out["t"].append(d["t"][k])
        out["margin"].append(fw["margin"])
        out["kmin"].append(np.linalg.eigvalsh(fw["K_X"])[0])
        out["kappa"].append(kap)
        out["bend"].append(np.max(np.abs(np.diff(Pm[:, 2]))))
        out["chord"].append(chords(Pm, offs))
        out["wrap"].append(wraps(Pm, offs))
        out["T"].append(T)
    return {k: np.array(v) for k, v in out.items()}


def main():
    res = {}
    for name in TASKS:
        a = analyse(name)
        for k, v in a.items():
            res[f"{name}__{k}"] = v
        print(f"{name:16s} frames {len(a['t'])}  margin min {a['margin'].min():.3f}  "
              f"kmin min {a['kmin'].min():.3f} (neg {np.mean(a['kmin'] < 0) * 100:.0f}%)  "
              f"kappa max {a['kappa'].max(0).round(2)}  bend max {np.degrees(a['bend'].max()):.0f}°"
              f"  chord min {a['chord'].min():.3f}  wrap max {np.degrees(a['wrap'].max()):.0f}°")
    np.savez(HERE / "margins.npz", **res)


if __name__ == "__main__":
    main()

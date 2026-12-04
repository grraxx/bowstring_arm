"""The non-dimensional arm made physical for one sample design: carbon-fibre backbone strips and
Kevlar 49 tendons, segment length L = 0.2 m.

The strip thickness is set by the strain limit (fatigue strength at about 1e7 cycles / 1.5) at a
design curvature 1.25 times the largest curvature met in the console tasks (margins.npz). The
property values are representative handbook/datasheet values, not qualified allowables.

Writes report/src/sample_design.json: the design, its scales, and the robot's performance from
the console runs (manifest.json) in both non-dimensional and physical units.
"""
import json
import math
from pathlib import Path

import numpy as np

from runs import MAN, npz, state, sweep

HERE = Path(__file__).resolve().parent
M = np.load(HERE / "margins.npz")
KAPPA_TASK = max(float(M[k].max()) for k in M.files if k.endswith("__kappa"))   # per L

L = 0.2                      # m, segment length
B_STRIP = 0.010              # m, width of each of the two strips (out of plane)
N_STRIPS = 2
KAPPA_D = 1.25 * KAPPA_TASK / L          # 1/m, design curvature
SF = 1.5                     # on the fatigue strength
Q_SUN = 0.5 * 1361.0         # W/m^2 absorbed by a bare face (absorptance 0.5)
G_LAMBDA = 5.0               # pose error per unit tendon-length error (sensitivity scan: 4-6)
M_SIM, I_SIM = 0.1, 0.009    # simulated payload mass and inertia (EI0 s^2/L^3, EI0 s^2/L)
OFFSETS = (0.15, 0.20, 0.25)

# Unidirectional CFRP (T700 fibre, cyanate-ester matrix): E (Pa), rho (kg/m3), fatigue
# strength at ~1e7 cycles (Pa), expansion (1/K) and conductivity through the thickness (W/m K)
CFRP = dict(E=135e9, rho=1550.0, sf=1000e6, alpha=0.3e-6, k=0.7)
# Kevlar 49 tendon: E (Pa), strength (Pa), diameter (m)
KEVLAR = dict(E=112e9, su=3000e6, d=0.3e-3)
G_CFRP = 5e9                 # Pa, in-plane shear modulus of the UD strip (torsion)
GAP, Z_ROW = 4e-3, 20e-3     # m: gap between the strips; tendon rows at +-Z_ROW out of plane
LAM_DRUM = 0.6               # m, drum-to-anchor length of a strand (torsion estimate)
BEND = 60.0                  # deg, segment bend used for the torsion estimate

# From the scans, not the console runs (README): holdable area with minimal co-contraction,
# and the area where every configuration is open-loop unstable (Fig. 3b).
AREA_HELD, AREA_FEEDBACK = 13.5, 3.9     # L^2


def main():
    c = CFRP
    eps = c["sf"] / c["E"] / SF
    h = 2 * eps / KAPPA_D
    EI = N_STRIPS * c["E"] * B_STRIP * h ** 3 / 12
    F0 = EI / L ** 2
    mu = c["rho"] * N_STRIPS * B_STRIP * h
    m_eq = M_SIM * EI / L ** 3
    m_arm = mu * 3 * L
    f1 = 1.875 ** 2 * math.sqrt(EI / (mu * (3 * L) ** 4)) / (2 * math.pi)
    tip_th = c["alpha"] * Q_SUN / c["k"] * (3 * L) ** 2 / 2
    eps_task = KAPPA_TASK / L * h / 2

    S = lambda n: state(MAN["runs"][n])["summary"]                     # noqa: E731
    tasks = [k for k in MAN["runs"] if k.startswith("A_")]
    mean = [S(k)["err_mean"] for k in tasks]
    T_task = max(S(k)["T_max"] for k in tasks)
    psi_max = max(S(k)["psi_err_max_deg"] for k in tasks)
    f8 = S("A_figure8")
    sofa = S("D_sofa_beams")["err_mean"]
    stiff = (S("C_PD_mis")["err_mean"], S("C_PID_mis")["err_mean"])
    laps, ids = sweep("E_speed")
    fast = int(np.argmin(laps))
    v_peak = 1.875 * 2 * np.pi * 0.55 / laps[fast]                       # quintic lap
    e_fast = state(ids[fast])["summary"]["err_mean"]
    pushes, ids = sweep("E_kick")
    pk = []
    for p, i in zip(pushes, ids):
        d = npz(i)
        pk.append(d["err"][(d["t"] > 2.0) & (d["t"] < 4.0)].max())
    lin = [(p, e) for p, e in zip(pushes, pk) if p <= 1.2]
    slope = sum(p * e for p, e in lin) / sum(p * p for p, _ in lin)    # L per unit push

    T_N = T_task * F0
    A = math.pi * KEVLAR["d"] ** 2 / 4
    stress = T_N / 2 / A                       # each of the two strands carries half
    stretch = stress / KEVLAR["E"]
    pose_EA = G_LAMBDA * 0.1 * stretch * 2 * L                       # EA known to +-10%
    d_strength = math.sqrt(4 * 3 * T_N / 2 / KEVLAR["su"] / math.pi)
    # Twist alpha of a disk moves a hole at +-Z_ROW by -+Z_ROW alpha in the plane, so the two
    # strands of a tendon change length by -+Z_ROW alpha (u.nu); with both strands on one drum
    # the difference stretches them: k = 2 (EA/lambda) Z_ROW^2 (u.nu)^2 per tendon, with
    # u.nu = sin(bend/2) for a chord across a segment bent by BEND.
    EA = KEVLAR["E"] * A
    k_tendon = 2 * EA / LAM_DRUM * Z_ROW ** 2 * math.sin(math.radians(BEND / 2)) ** 2
    k_strips = N_STRIPS * G_CFRP * B_STRIP * h ** 3 / 3 / L
    # Catching an object as heavy as the catcher at the fastest speed tested, braked with a
    # force of one force unit: time and distance (estimate, not simulated).
    v_c = v_peak * L
    t_brake = 2 * m_eq * v_c / F0
    d_brake = v_c * t_brake / 2

    mm = lambda x: x * L * 1e3                                        # noqa: E731
    out = {
        "L_m": L, "h_mm": h * 1e3, "eps_allow": eps, "eps_task": eps_task, "EI": EI, "F0": F0,
        "m_eq": m_eq, "I_eq": I_SIM * EI / L, "m_arm": m_arm, "f1": f1, "tip_th_mm": tip_th * 1e3,
        "kappa_task_L": KAPPA_TASK, "kappa_d_L": KAPPA_D * L, "T_task": T_task, "T_N": T_N,
        "tendon_load_pct": 100 * stress / KEVLAR["su"], "tendon_stretch_pct": 100 * stretch,
        "tendon_d_strength_mm": d_strength * 1e3, "pose_EA_mm": pose_EA * 1e3,
        "err_tasks": (min(mean), max(mean)), "err_f8": (f8["err_mean"], f8["err_max"]),
        "err_sofa": sofa, "err_stiff": stiff, "psi_max_deg": psi_max, "v_peak": v_peak,
        "err_fast": e_fast, "push_slope": slope, "k_tendon": k_tendon, "k_strips": k_strips,
        "t_brake": t_brake, "d_brake": d_brake, "v_catch": v_c,
    }
    f = lambda x, p=2: f"{x:.{p}f}"                                    # noqa: E731
    rows = [
        ("Design", None, None),
        ("Arm length", "3 L", f"{3 * L:.1f} m"),
        ("Hole offsets d~k~", ", ".join(f"{d:.2f}" for d in OFFSETS) + " L",
         ", ".join(f"{d * L * 1e3:.0f}" for d in OFFSETS) + " mm"),
        ("Backbone", "Two strips, B~i~ = 1",
         f"Unidirectional CFRP, two strips 10 mm × {h * 1e3:.2f} mm"),
        ("Bending stiffness EI₀", "1", f"{EI * 1e3:.1f} × 10^−3^ N m²"),
        ("Tendons", "Inextensible, one per side", "Kevlar 49, 0.3 mm; two strands per tendon, "
         f"in rows at ±{Z_ROW * 1e3:.0f} mm, on one drum"),
        ("Scales", None, None),
        ("Force unit EI₀/L²", "1", f"{F0:.3f} N"),
        ("Payload mass *m* (dynamics in seconds as simulated)", "0.1", f"{m_eq * 1e3:.0f} g"),
        ("Payload rotational inertia *I*", "0.009", f"{out['I_eq'] * 1e4:.1f} × 10^−4^ kg m²"),
        ("Arm mass", "Neglected", f"{m_arm * 1e3:.1f} g ({m_arm / m_eq:.2f} of the payload)"),
        ("Performance from the console runs", None, None),
        ("Area where the payload can be held", f"{AREA_HELD:.1f} L²",
         f"{AREA_HELD * L ** 2:.2f} m²"),
        ("of which open-loop unstable everywhere", f"{AREA_FEEDBACK:.1f} L²",
         f"{AREA_FEEDBACK * L ** 2:.2f} m²"),
        ("Mean tracking error, seven tasks", f"{f(1e3 * min(mean))}–{f(1e3 * max(mean), 1)} × 10^−3^ L",
         f"{mm(min(mean)):.2f}–{mm(max(mean)):.2f} mm"),
        ("Figure-eight error, mean / maximum", f"{f(1e3 * f8['err_mean'])} / {f(1e3 * f8['err_max'])} × 10^−3^ L",
         f"{mm(f8['err_mean']):.2f} / {mm(f8['err_max']):.2f} mm"),
        ("Figure-eight on SOFA beams, mean", f"{f(1e3 * sofa, 1)} × 10^−3^ L", f"{mm(sofa):.2f} mm"),
        ("Figure-eight, robot 10% stiffer than model, mean (PD, PID)",
         f"{1e3 * stiff[0]:.0f}, {1e3 * stiff[1]:.0f} × 10^−3^ L",
         f"{mm(stiff[0]):.1f}, {mm(stiff[1]):.1f} mm"),
        ("Payload angle error, maximum", f"{psi_max:.2f}°", f"{psi_max:.2f}°"),
        ("Fastest lap: peak speed, mean error", f"{v_peak:.2f} L s^−1^, {f(1e3 * e_fast, 1)} × 10^−3^ L",
         f"{v_peak * L:.2f} m s^−1^, {mm(e_fast):.1f} mm"),
        ("Largest tendon tension in the tasks", f"{T_task:.1f}", f"{T_N:.2f} N"),
        ("Peak error per 0.05 s push, linear up to 1.2 (0.39 N)", f"{slope:.3f} L per unit",
         f"{slope * L * 1e3 / F0:.0f} mm per N"),
        ("Braking a caught object as heavy as the catcher from the fastest speed (estimate)",
         "–", f"{t_brake:.2f} s over {d_brake * 1e3:.0f} mm at {F0:.2f} N"),
        ("Margins", None, None),
        ("Backbone strain at the largest task curvature (κL = 4.1)", "*κh*/2",
         f"{100 * eps_task:.2f}% (allowable {100 * eps:.2f}%)"),
        ("Strand load at the largest tension", "–",
         f"{100 * stress / KEVLAR['su']:.1f}% of strength"),
        ("Strand stretch at the largest tension", "0 (assumed)", f"{100 * stretch:.3f}%"),
        ("Pose error if tendon stiffness is known to ±10%", "–", f"{pose_EA * 1e3:.2f} mm"),
        ("Tip drift, one face in sunlight", f"{f(1e3 * tip_th / L)} × 10^−3^ L",
         f"{tip_th * 1e3:.2f} mm"),
        ("First bending frequency, arm without payload", "–", f"{f1:.1f} Hz"),
        (f"Twist stiffness from the two tendon rows, segment bent {BEND:.0f}° (estimate)", "–",
         f"{k_tendon:.1f} N m rad^−1^ per tendon (strips alone {k_strips:.3f})"),
    ]
    out["rows"] = rows
    (HERE / "sample_design.json").write_text(json.dumps(out, indent=1, ensure_ascii=False))
    for g, a, b in rows:
        print(f"{g:60s} {a or '':30s} {b or ''}")


if __name__ == "__main__":
    main()

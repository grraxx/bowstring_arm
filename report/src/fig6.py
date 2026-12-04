"""Fig. 6: one task (figure-eight, 16 s), many model-controller set-ups, all run through the web
console. Mean (dot) and maximum (bar end) position error measured with the plant's true state."""
import numpy as np
import matplotlib.pyplot as plt

from figstyle import GRID, INK, INK2, INK3, MM, RED, VIOLET, W2, flabel, save
from runs import npz, rid, run, state, summary, sweep


def dotwhisker(ax, rows, xlim=(0.5, 2000), highlight=()):
    """rows: (label, run name or None for a group header)."""
    n = len(rows)
    for i, (lab, name) in enumerate(rows):
        y = n - 1 - i
        if name is None:
            ax.text(xlim[0] * 1.05, y, lab, ha="left", va="center", fontweight="bold", color=INK)
            continue
        st = state(rid(name))
        s = st.get("summary") or {}
        col = VIOLET if name in highlight else INK2
        mean, mx = s["err_mean"] * 1e3, s["err_max"] * 1e3
        ax.plot([mean, mx], [y, y], color=INK3, lw=0.8)
        ax.plot(mean, y, "o", color=col, ms=4, mec="white", mew=0.6, zorder=3)
        ax.plot(mx, y, "|", color=INK, ms=5, mew=0.8)
        if st.get("state") == "failed":
            ax.text(mean / 1.4, y, f"lost at {s['simulated']:.1f} s", ha="right", va="center",
                    color=RED)
    labels = ["" if name is None else lab for lab, name in rows]
    ax.set_yticks(range(n))
    ax.set_yticklabels(labels[::-1])
    ax.set_ylim(-0.6, n - 0.4)
    ax.set_xscale("log")
    ax.set_xlim(*xlim)
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.grid(True, axis="x", color=GRID, lw=0.4)
    ax.set_axisbelow(True)
    ax.set_xlabel("Position error ($10^{-3}L$)")


def panel_sensing(ax):
    rows = [("Navigation-grade IMU", None),
            ("Perfect state", "B_perfect"),
            ("IMU + encoders", "A_figure8"),
            ("Encoders only", "B_enc_only"),
            ("IMU only", "B_imu_only"),
            ("Tactical-grade IMU", None),
            ("IMU + encoders ", "G_tactical_enc"),
            ("IMU only ", "G_tactical_imu"),
            ("Consumer MEMS IMU", None),
            ("IMU + encoders  ", "G_mems_enc"),
            ("IMU only  ", "G_mems_imu")]
    dotwhisker(ax, rows, highlight=("A_figure8",))


def panel_plants(ax):
    rows = [("Model plant", None),
            ("Implicit BDF-α", "A_figure8"),
            ("Explicit RK4", "D_model_rk4"),
            ("SOFA beams, 160 per segment", None),
            ("Perfect state", "D_sofa_beams_perfect"),
            ("IMU + encoders, PID", "D_sofa_beams"),
            ("IMU + encoders, PD", "D_sofa_beams_PD"),
            ("IMU only, PID", "D_sofa_beams_imu"),
            ("SOFA Cosserat, 20 per segment", None),
            ("Perfect state ", "D_sofa_cosserat_perfect"),
            ("IMU + encoders, PID ", "D_sofa_cosserat")]
    dotwhisker(ax, rows, highlight=("A_figure8", "D_sofa_beams"))


def panel_controllers(ax):
    rows = [("Model matches robot", None),
            ("PID (baseline)", "A_figure8"),
            ("PD", "C_PD_match"),
            ("PID, static feedforward", "C_PIDqs_match"),
            ("Robot 10% stiffer than model", None),
            ("PID", "C_PID_mis"),
            ("PD", "C_PD_mis"),
            ("PID, static feedforward ", "C_PIDqs_mis"),
            ("PID, perfect state", "C_PID_mis_perfect"),
            ("PD, perfect state", "C_PD_mis_perfect")]
    dotwhisker(ax, rows, xlim=(0.5, 300), highlight=("A_figure8",))


def panel_split(ax):
    """Where the error sits: estimate bias |X - X^| and control error |X^ - X*|."""
    cases = [("PD, perfect state", "C_PD_mis_perfect"), ("PID, perfect state", "C_PID_mis_perfect"),
             ("PD, IMU + encoders", "C_PD_mis"), ("PID, IMU + encoders", "C_PID_mis")]
    h = 0.36
    for i, (lab, name) in enumerate(cases):
        d = run(name)
        est = np.hypot(*(d["X"][:, :2] - d["X_est"][:, :2]).T).mean() * 1e3
        ctl = np.hypot(*(d["X_est"][:, :2] - d["X_ref"][:, :2]).T).mean() * 1e3
        y = len(cases) - 1 - i
        ax.barh(y + h / 2, ctl, height=h * 0.92, color=INK3)
        ax.barh(y - h / 2, est, height=h * 0.92, color=VIOLET)
        for v, yy in ((ctl, y + h / 2), (est, y - h / 2)):
            ax.text(v + 1.2, yy, f"{v:.0f}", ha="left", va="center", color=INK)
    ax.set_yticks(range(len(cases)))
    ax.set_yticklabels([c[0] for c in cases][::-1])
    ax.tick_params(axis="y", length=0)
    ax.spines["left"].set_visible(False)
    ax.set_xlim(0, 90)
    ax.set_xlabel("Mean error ($10^{-3}L$), robot 10% stiffer")
    ax.text(88, 4.35, "Control error $|\\hat{\\mathbf{X}}-\\mathbf{X}^{*}|$", ha="right", va="center",
            color=INK2)
    ax.text(88, 3.98, "Estimate bias $|\\mathbf{X}-\\hat{\\mathbf{X}}|$", ha="right", va="center",
            color=VIOLET)
    ax.set_ylim(-0.6, 4.6)


def panel_sweep(ax, names, xlabel, xscale=1.0, mark=1.0):
    for name, col, lab in zip(names, (VIOLET, INK3), ("PID", "PD")):
        vals, ids = sweep(name)
        x = np.array(vals) / xscale
        y = np.array([summary(i)["err_mean"] for i in ids]) * 1e3
        ax.plot(x, y, "-o", color=col, ms=3, lw=0.9, mec="white", mew=0.5)
        ax.text(x[-1] + 0.02 * (x[-1] - x[0]), y[-1], lab, color=col, ha="left", va="center")
    ax.axvline(mark, color=GRID, lw=0.8, zorder=0)
    ax.set_xlabel(xlabel)
    ax.set_ylabel("Mean error ($10^{-3}L$)")
    ax.set_ylim(0, None)


def main():
    fig = plt.figure(figsize=(W2, 172 * MM))
    W, H = fig.get_size_inches() / MM

    def at(x, y, w, h):
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])
    panel_sensing(at(30, 4, 56, 56))
    panel_plants(at(124, 4, 56, 56))
    panel_controllers(at(38, 72, 48, 48))
    panel_split(at(124, 72, 54, 42))
    panel_sweep(at(14, 132, 66, 28), ["E_B1_PID", "E_B1_PD"],
                "Robot $B_1$ / model $B_1$")
    panel_sweep(at(108, 132, 64, 28), ["E_mass_PID", "E_mass_PD"],
                "Robot payload mass / model mass", xscale=0.1)
    for s, x, y in (("a", 0, 1), ("b", 92, 1), ("c", 0, 68), ("d", 92, 68), ("e", 0, 127),
                    ("f", 92, 127)):
        flabel(fig, s, x, y)
    save(fig, "fig6_setups")


if __name__ == "__main__":
    main()

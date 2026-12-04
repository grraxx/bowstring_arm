"""Fig. 4: the closed loop, with the equation each block computes."""
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

from figstyle import INK, INK2, INK3, MM, VIOLET, W2, save

FC = "#f4f3f0"


def box(ax, x, y, w, h, title, body, fc=FC, ec=INK3, lw=0.6):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.2",
                                fc=fc, ec=ec, lw=lw, zorder=1))
    ax.text(x + 1.5, y + h - 1.5, title, ha="left", va="top", fontweight="bold", color=INK)
    ax.text(x + 1.5, y + h - 5.4, body, ha="left", va="top", color=INK, linespacing=1.6)


def arrow(ax, pts, text=None, tx=None, ty=None, ha="center", color=INK2):
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=0.7, solid_capstyle="butt")
    ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle="-|>", mutation_scale=7, color=color,
                                 lw=0.7, shrinkA=0, shrinkB=0))
    if text:
        ax.text(tx, ty, text, ha=ha, va="bottom", color=INK2)


def main():
    fig = plt.figure(figsize=(W2, 98 * MM))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 180)
    ax.set_ylim(0, 98)
    ax.set_axis_off()

    top, H = 54, 38
    box(ax, 0, top, 27, H, "Reference",
        "$\\mathbf{X}^{*}(t)$, $\\dot{\\mathbf{X}}^{*}$, $\\ddot{\\mathbf{X}}^{*}$\n"
        "Trajectory,\npath follower\nor live input;\nquintic timing,\njerk limits")
    box(ax, 31, top, 37, H, "Feedforward (inverse map)",
        "$\\mathbf{F}(\\mathbf{L},\\mathbf{D};\\mathbf{X}^{*},\\mathbf{w}_{\\mathrm{ff}})=\\mathbf{0}$\n"
        "$\\mathbf{w}_{\\mathrm{ff}}=\\mathbf{M}\\ddot{\\mathbf{X}}^{*}$\n"
        "Newton, warm start; accept if\n$\\lambda_{\\min}(\\mathbf{H}_{II})>0$, "
        "$T\\geq T_{\\min}$\nElse next candidate\n(brake, hold)")
    box(ax, 72, top, 45, H, "Feedback as a linear correction",
        "$\\mathbf{e}=\\mathbf{X}^{*}-\\hat{\\mathbf{X}}$\n"
        "$\\mathbf{w}_{\\mathrm{fb}}=\\mathbf{M}(\\mathbf{K}_d\\dot{\\mathbf{e}}+\\mathbf{K}_p\\mathbf{e}"
        "+\\mathbf{K}_i\\int\\mathbf{e}\\;dt)$\n"
        "$\\mathbf{J}\\,[\\delta\\mathbf{L};\\delta\\mathbf{D}]=\\mathbf{b}(\\mathbf{w}_{\\mathrm{fb}})$, "
        "$\\mathbf{J}=\\partial\\mathbf{F}/\\partial(\\mathbf{L},\\mathbf{D})$\n"
        "$\\delta\\mathbf{x}=\\sum_i \\frac{\\sigma_i}{\\sigma_i^{2}+\\mu^{2}}"
        "(\\mathbf{u}_i^{\\mathsf{T}}\\mathbf{b})\\,\\mathbf{v}_i$\n"
        "$|\\delta D_k|\\leq\\Delta D_{\\max}$; no new solve,\nso no jump between branches")
    box(ax, 121, top, 27, H, "Tension map",
        "$\\mathbf{D}=\\mathbf{D}_{\\mathrm{ff}}+\\delta\\mathbf{D}$\n"
        "$T_k^{\\pm}=T_{\\min}$\n$\\;+\\frac{1}{2}(\\sqrt{D_k^{2}+\\varepsilon^{2}}\\pm D_k)$\n"
        "Slack side at $T_{\\min}$;\nno upper limit")
    box(ax, 152, top, 28, H, "Plant",
        "$\\mathbf{M}\\ddot{\\mathbf{X}}=\\mathbf{w}(\\mathbf{X},\\mathbf{T})$\n"
        "$\\;-\\mathbf{c}\\dot{\\mathbf{X}}+\\mathbf{w}_{\\mathrm{ext}}$\n"
        "Arm quasi-static;\nBDF-$\\alpha$ at 1 kHz,\nor SOFA beams\nor Cosserat")

    bot, Hb = 4, 34
    box(ax, 112, bot, 68, Hb, "Sensors (1 kHz)",
        "Tip IMU: $\\mathbf{f}=\\mathbf{R}^{\\mathsf{T}}(\\psi)\\,\\ddot{\\mathbf{p}}+\\mathbf{b}_a"
        "+\\boldsymbol{\\eta}_a$\n"
        "$\\qquad\\quad\\;\\,\\omega=\\dot{\\psi}+b_g+\\eta_g$\n"
        "Motor encoders: $\\boldsymbol{\\lambda}_{\\mathrm{meas}}=\\boldsymbol{\\lambda}"
        "+\\boldsymbol{\\eta}_{\\lambda}$ (6 tendons)\n"
        "Grades: navigation, tactical,\nconsumer MEMS")
    box(ax, 40, bot, 68, Hb, "Estimator (100 Hz)",
        "Strapdown, trapezoidal: $\\hat{\\psi}$, $\\hat{\\mathbf{V}}$, $\\hat{\\mathbf{X}}$\n"
        "Length fix: $\\delta\\mathbf{X}=(\\mathbf{J}_\\lambda^{\\mathsf{T}}\\mathbf{J}_\\lambda)^{-1}"
        "\\mathbf{J}_\\lambda^{\\mathsf{T}}(\\boldsymbol{\\lambda}_{\\mathrm{meas}}"
        "-\\boldsymbol{\\lambda}(\\hat{\\mathbf{X}}))$\n"
        "$\\hat{\\mathbf{X}}\\leftarrow\\hat{\\mathbf{X}}+2\\zeta\\omega_c\\Delta t\\,\\delta\\mathbf{X}$\n"
        "$\\hat{\\mathbf{V}}\\leftarrow\\hat{\\mathbf{V}}+\\omega_c^{2}\\Delta t\\,\\delta\\mathbf{X}$\n"
        "Interior disks at equilibrium\nfor the commanded $\\mathbf{T}$")
    box(ax, 0, bot, 36, Hb, "Error dynamics",
        "$\\mathbf{M}\\ddot{\\mathbf{e}}+\\mathbf{M}\\mathbf{K}_d\\dot{\\mathbf{e}}$\n"
        "$\\;+(\\mathbf{M}\\mathbf{K}_p+\\mathbf{K}_X)\\,\\mathbf{e}=\\mathbf{0}$\n"
        "Stable if $\\mathbf{M}\\mathbf{K}_p+\\mathbf{K}_X\\succ 0$:\n"
        "$m\\omega_n^{2}=2.5$ against\n$\\lambda_{\\min}(\\mathbf{K}_X)=-1.04$",
        fc="white", ec=VIOLET, lw=0.8)

    ym = top + H / 2
    arrow(ax, [(27, ym), (31, ym)])
    arrow(ax, [(68, ym), (72, ym)])
    arrow(ax, [(117, ym), (121, ym)])
    arrow(ax, [(148, ym), (152, ym)])
    # plant -> sensors (down), sensors -> estimator (left), estimator -> feedback (up)
    arrow(ax, [(166, top), (166, bot + Hb)])
    ax.text(168, (top + bot + Hb) / 2, "$\\mathbf{X}$, $\\ddot{\\mathbf{X}}$, "
            "$\\boldsymbol{\\lambda}$", ha="left", va="center", color=INK2)
    arrow(ax, [(112, bot + Hb / 2), (108, bot + Hb / 2)])
    arrow(ax, [(94.5, bot + Hb), (94.5, top)])
    ax.text(96.5, (top + bot + Hb) / 2, "$\\hat{\\mathbf{X}}$, $\\hat{\\mathbf{V}}$", ha="left",
            va="center", color=INK2)
    # rates
    ax.text(0, 94.5, "Control step every 10 ms (100 Hz); plant and sensors every 1 ms",
            ha="left", va="bottom", color=INK2)
    save(fig, "fig4_control")


if __name__ == "__main__":
    main()

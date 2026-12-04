"""Shared figure style for the report, following the Nature Reviews artwork guide
(natrev-artworkguide_PS.pdf): Arial 8 pt for all text, bold only for headings and panel labels,
italic single-letter variables, upright multi-letter ones, units with superscripts, maximum
180 mm x 215 mm, few colours used for grouping, vector PDF for every figure.

Colour roles (fixed across all figures; validated with the dataviz palette checker):
  tendon pairs 1, 2, 3     blue, orange, aqua
  highlighted set-up       violet; others grey
  open-loop unstable       red (a status colour, only for that meaning)
"""
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "report" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

for f in ("arial.ttf", "arialbd.ttf", "ariali.ttf", "arialbi.ttf"):
    p = Path("/mnt/c/Windows/Fonts") / f
    if p.exists():
        font_manager.fontManager.addfont(str(p))

MM = 1 / 25.4
W2, W1 = 180 * MM, 88 * MM          # double and single column widths

PAIR = ["#2a78d6", "#eb6834", "#1baf7a"]     # tendon pairs 1, 2, 3
VIOLET, YELLOW, GREEN = "#6250d6", "#eda100", "#008300"
RED = "#e34948"                              # open-loop unstable / failure
INK, INK2, INK3 = "#111111", "#52514e", "#8c8b87"
GRID = "#e4e3df"
ROD = "#1f1f1f"
DISK = "#6f6e6a"
REF = "#9a9994"

mpl.rcParams.update({
    "font.family": "Arial",
    "font.size": 8,
    "axes.titlesize": 8,
    "axes.labelsize": 8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "legend.fontsize": 8,
    "axes.titleweight": "bold",
    "axes.linewidth": 0.5,
    "axes.edgecolor": INK2,
    "axes.labelcolor": INK,
    "xtick.color": INK2,
    "ytick.color": INK2,
    "xtick.major.width": 0.5,
    "ytick.major.width": 0.5,
    "xtick.major.size": 2.5,
    "ytick.major.size": 2.5,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "lines.linewidth": 1.0,
    "legend.frameon": False,
    "mathtext.fontset": "custom",
    "mathtext.rm": "Arial",
    "mathtext.it": "Arial:italic",
    "mathtext.bf": "Arial:bold",
    "mathtext.sf": "Arial",
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "savefig.dpi": 600,
    "figure.dpi": 150,
})


def label(ax, s, x=-0.02, y=1.0, fig=None):
    """Bold lower-case panel label at the top left of an axes (in axes fraction)."""
    ax.text(x, y, s, transform=ax.transAxes, fontsize=8, fontweight="bold", va="bottom",
            ha="right", color=INK)


def flabel(fig, s, x, y):
    """Panel label in figure coordinates (mm from the top left)."""
    w, h = fig.get_size_inches() / MM
    fig.text(x / w, 1 - y / h, s, fontsize=8, fontweight="bold", va="top", ha="left", color=INK)


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf")
    fig.savefig(OUT / f"{name}.png", dpi=600)
    plt.close(fig)
    print("saved", name)


def clean(ax, grid=False):
    if grid:
        ax.grid(True, color=GRID, lw=0.4)
        ax.set_axisbelow(True)
    return ax

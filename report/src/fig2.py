"""Fig. 2: how a bowstring tendon loads the arm: section A-A of the stacked-strip backbone, a
guided tendon against a bowstring chord, and the free body of an intermediate disk."""
import matplotlib.pyplot as plt

from figstyle import MM, W2, flabel, save
from fig1 import ax_mm, panel_disk, panel_section, panel_tendon


def main():
    fig = plt.figure(figsize=(W2, 62 * MM))
    panel_section(ax_mm(fig, 0, 4, 62, 56))
    panel_tendon(ax_mm(fig, 64, 4, 58, 50))
    panel_disk(ax_mm(fig, 124, 4, 56, 50))
    for s, x, y in (("a", 0, 1), ("b", 64, 1), ("c", 124, 1)):
        flabel(fig, s, x, y)
    save(fig, "fig2_mechanism")


if __name__ == "__main__":
    main()

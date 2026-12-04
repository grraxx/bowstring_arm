"""Extended Data Fig. 1: the web console (headless Chromium captures of the Replay and Compare
views). The captures were taken with the console running (console/run.sh) by

    chrome --headless=new --hide-scrollbars --force-device-scale-factor=2 --window-size=1600,980 \
        --virtual-time-budget=15000 --screenshot=report/figures/console.png \
        "http://localhost:8765/#run=<A_figure8 run id>&t=9"
    (and #tick=<B_perfect,A_figure8,B_enc_only,B_imu_only ids>&tab=compare -> console_compare.png)

with run ids from report/src/manifest.json."""
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

from figstyle import MM, OUT, W2, flabel, save


def main():
    a = mpimg.imread(OUT / "console.png")
    b = mpimg.imread(OUT / "console_compare.png")
    w = 176.0
    h = w * a.shape[0] / a.shape[1]
    fig = plt.figure(figsize=(W2, (2 * h + 10) * MM))
    W, H = fig.get_size_inches() / MM
    for img, y in ((a, 4), (b, 8 + h)):
        ax = fig.add_axes([4 / W, 1 - (y + h) / H, w / W, h / H])
        ax.imshow(img, interpolation="lanczos")
        ax.set_axis_off()
    flabel(fig, "a", 0, 3)
    flabel(fig, "b", 0, 7 + h)
    fig.savefig(OUT / "ed1_console.png", dpi=450)
    fig.savefig(OUT / "ed1_console.pdf", dpi=450)
    plt.close(fig)
    print("saved ed1_console")


if __name__ == "__main__":
    main()

"""Plot an existing full recording and its independently measured errors."""
import csv
import os
from pathlib import Path

from measure import COUNTS, DEFAULT_OUTPUT, T

# Keep Matplotlib's font cache local, including on machines without a display.
os.environ.setdefault("MPLCONFIGDIR", str(DEFAULT_OUTPUT / ".mpl-cache"))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

BG, WHITE, MUTED, GRID = "#080e17", "#f0f5ff", "#9eb0c8", "#263447"
ICE, GOLD, LILAC = "#56dce6", "#ffba71", "#b8a2ff"
MONO = "DejaVu Sans Mono"
OUT = DEFAULT_OUTPUT


def rows(filename):
    with (OUT / filename).open() as stream:
        return [{k: float(v) if v else None for k, v in row.items()}
                for row in csv.DictReader(stream)]


def label(fig, x, y, text, size=11, color=MUTED, mono=False, **kw):
    fig.text(x, y, text, fontsize=size, color=color,
             family=MONO if mono else "DejaVu Sans", va="center", **kw)


def line(fig, x, y, end, color=GRID, width=0.8, **kw):
    fig.add_artist(Line2D([x, end], [y, y], transform=fig.transFigure,
                          color=color, lw=width, **kw))


def sheet(index, title):
    fig = plt.figure(figsize=(14, 8), facecolor=BG)
    label(fig, .052, .941, "PERIHELION   /   01     +     IDEALIZED BINARY", 10, ICE, True)
    label(fig, .95, .941, f"VELOCITY VERLET     /     {index:02} OF 02", 10, MUTED,
          True, ha="right")
    line(fig, .052, .9, .95)
    label(fig, .052, .831, title, 26, WHITE)
    line(fig, .052, .092, .95)
    return fig


def save(fig, name):
    path = OUT / name
    fig.savefig(path, dpi=160, facecolor=BG)
    plt.close(fig)
    print(path)


def orbit():
    n = COUNTS[0]
    state = rows(f"trajectory_{n}.csv")
    diag = rows(f"diagnostics_{n}.csv")
    if len(state) != n+1 or len(diag) != n+1:
        raise ValueError("Plot requires a full recording and diagnostics")
    fig = sheet(1, "Two bodies orbit a common center")
    ax = fig.add_axes([.044, .133, .49, .63], facecolor=BG)
    ax.set_aspect("equal")
    ax.set(xlim=(-93000, 93000), ylim=(-93000, 93000))
    ax.set_axis_off()
    ax.axhline(0, color=GRID, lw=.9)
    ax.axvline(0, color=GRID, lw=.9)
    for radius in (40000, 60000):
        ax.add_patch(plt.Circle((0, 0), radius, fill=False, lw=.7,
                                linestyle=(0, (2, 6)), color=GRID))
    # Every trace is projected from the same x,y coordinates in kilometers.
    k = 150
    for i, factor, color, size in [(1, -.2, GOLD, 13), (2, .8, ICE, 8)]:
        x = [r[f"r{i}_x_m"]/1000 for r in state]
        y = [r[f"r{i}_y_m"]/1000 for r in state]
        ref_x = [factor*r["ref_qx_m"]/1000 for r in diag]
        ref_y = [factor*r["ref_qy_m"]/1000 for r in diag]
        for width, alpha in [(12, .035), (6, .08), (2.5, 1)]:
            ax.plot(x, y, color=color, lw=width, alpha=alpha)
        ax.plot(ref_x, ref_y, color=WHITE, lw=1, dashes=(5, 6))
        ax.plot([0, x[k]], [0, y[k]], color=color, alpha=.45, lw=.9)
        for scale, alpha in [(3.3, .04), (2, .13), (1, 1)]:
            ax.plot(x[k], y[k], "o", ms=size*scale, color=color, alpha=alpha, mew=0)
        ax.annotate("", (x[k+97], y[k+97]), (x[k+76], y[k+76]),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=1.6, mutation_scale=15))
    ax.plot(0, 0, "+", color=WHITE, ms=11, mew=1.4)
    ax.annotate("Center of mass", (0, 0), (25000, -30000), color=WHITE, fontsize=10,
                arrowprops=dict(arrowstyle="-", color=MUTED, shrinkB=7, lw=.8))
    ax.plot([-87000, -67000], [-80500]*2, color=MUTED, lw=1.4, marker="|", ms=6)
    ax.text(-87000, -76300, "20,000 km", color=MUTED, fontfamily=MONO, fontsize=9)

    x = .555
    label(fig, x, .713, "ONE REVOLUTION", 10, MUTED, True)
    label(fig, x, .645, f"{T/86400:.4f} days", 26, WHITE)
    label(fig, x, .584, "100,000 km separation   /   4 : 1 mass ratio", 12)
    line(fig, x, .537, .95)
    for i, (name, value, color) in enumerate([
        ("Heavier body", "20,000 km radius", GOLD),
        ("Lighter body", "80,000 km radius", ICE),
        ("Exact circles", "Analytic reference", WHITE),
    ]):
        y = .483 - i*.061
        line(fig, x, y, x+.035, color, 2, ls="--" if i == 2 else "-")
        label(fig, x+.05, y, name, 12, color)
        label(fig, .95, y, value, 10.5, MUTED, True, ha="right")
    line(fig, x, .312, .95)
    label(fig, x, .262, "The paths overlap at this scale.", 14, WHITE)
    label(fig, x, .205, "After one period the separation vector misses", 11.5)
    label(fig, x, .166, f"its target by {diag[-1]['position_error_m']/1000:.3f} km.", 11.5)
    label(fig, .052, .049, "Inertial x–y view   /   Markers enlarged at 15% of the period", 10)
    label(fig, .95, .049, f"{n:,} STEPS   /   h = {T/n:.3f} s", 10, MUTED, True, ha="right")
    save(fig, "orbits.png")


def error_plot():
    fig = sheet(2, "How far off is the computed orbit?")
    ax = fig.add_axes([.095, .2, .62, .5], facecolor=BG)
    ax.set(xlim=(0, 100), ylim=(0, 10))
    ax.set_xticks([0, 25, 50, 75, 100], ["0%", "25%", "50%", "75%", "100%"])
    ax.set_yticks(range(0, 11, 2))
    ax.tick_params(colors=MUTED, length=0, pad=10, labelsize=10)
    ax.grid(color=GRID, lw=.75)
    for spine in ax.spines.values():
        spine.set_visible(False)
    label(fig, .095, .748, "Separation vector error (km)", 12, WHITE)
    label(fig, .405, .126, "Fraction of one period", 11, MUTED, ha="center")
    label(fig, .773, .748, "AFTER ONE PERIOD", 10, MUTED, True)
    summary = rows("summary.csv")
    for i, (n, color) in enumerate(zip(COUNTS, [GOLD, ICE, LILAC])):
        data = rows(f"diagnostics_{n}.csv")
        x = [100*r["step"]/n for r in data]
        y = [r["position_error_m"]/1000 for r in data]
        ax.plot(x, y, lw=2.3, color=color)
        ax.plot(100, y[-1], "o", color=color, ms=6, clip_on=False)
        y_label = .657-i*.155
        line(fig, .773, y_label, .8, color, 2)
        label(fig, .814, y_label, f"{n:,} steps", 11, color, True)
        label(fig, .773, y_label-.06, f"{y[-1]:.3f} km", 18, WHITE)
        if i == 0:
            k = y.index(max(y))
            ax.plot(x[k], y[k], "o", color=BG, mec=color, mew=1.5, ms=6)
            ax.annotate(f"Peak  {y[k]:.3f} km   /   {x[k]:.1f}%", (x[k], y[k]),
                        (44, 9.18), color=WHITE, fontsize=11, ha="left",
                        arrowprops=dict(arrowstyle="-", color=MUTED, shrinkB=6))
    line(fig, .773, .226, .95)
    label(fig, .773, .177, "Observed order", 10)
    label(fig, .95, .177, f"{summary[-1]['order']:.6f}", 11, ICE, True, ha="right")
    label(fig, .052, .049, "Error is the distance between simulated and exact separation vectors at the same time.", 10)
    label(fig, .95, .049, "1,000 → 4,000 STEPS", 10, MUTED, True, ha="right")
    save(fig, "position-error.png")


if __name__ == "__main__":
    orbit()
    error_plot()

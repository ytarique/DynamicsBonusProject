"""Shared colours and matplotlib styling for plots and the animation."""
import matplotlib as mpl

BLUE = "#257de0"     # cylinder 1 (and 4) / primary series
ORANGE = "#f47230"   # cylinders 2 and 3 / whole engine
AQUA = "#00b894"     # rod centre of mass G
TEXT = "#191919"
TEXT2 = "#666666"
GRID = "#e6e6e6"
REF = "#8a8a8a"      # reference / approximation lines (dashed)
METAL = "#4a4f57"    # mechanism drawing
METAL_LIGHT = "#c9ccd1"


def apply():
    mpl.rcParams.update({
        "figure.facecolor": "white",
        "axes.facecolor": "white",
        "axes.edgecolor": GRID,
        "axes.labelcolor": TEXT2,
        "axes.titlecolor": TEXT,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.labelsize": 9.5,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "xtick.color": TEXT2,
        "ytick.color": TEXT2,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "legend.frameon": False,
        "legend.fontsize": 9,
        "lines.linewidth": 2.0,
        "font.family": "DejaVu Sans",
        "text.color": TEXT,
        "savefig.dpi": 150,
        "savefig.bbox": "tight",
    })


def crank_angle_axis(ax, label=True):
    """x-axis in crank degrees with TDC/BDC marked."""
    ax.set_xlim(0, 360)
    ax.set_xticks([0, 90, 180, 270, 360])
    if label:
        ax.set_xticklabels(["0°\nTDC", "90°", "180°\nBDC", "270°", "360°\nTDC"])
        ax.set_xlabel("Crank angle θ (cylinder 1)")
    else:
        ax.set_xticklabels([])

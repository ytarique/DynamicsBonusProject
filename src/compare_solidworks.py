"""
Validate the Python model against SolidWorks Motion Analysis.
Run:  python compare_solidworks.py

SolidWorks study: Motion Analysis, rotary motor on the crankshaft at a
constant 60 RPM (counter-clockwise seen from the flywheel end), 1 s = one
revolution, 360 frames/s (1 degree per frame), starting at theta = 0
(cylinder 1 at TDC). Exported plots, in ../data/solidworks/:
    LinearDisplacement.csv  wrist pin, cylinder 1, Y component  [mm]
    LinearVelocity.csv      wrist pin, cylinder 1, Y component  [mm/s]
    LinearAcceleration.csv  wrist pin, cylinder 1, Y component  [mm/s^2]
    AngularVelocity.csv     rod body, cylinder 1, Z component   [deg/s]

Finding: SolidWorks' exported velocity is exactly the backward difference of
consecutive frame positions, and its acceleration the backward difference of
consecutive velocities. So they lag the exact values by 1/2 frame and
1 frame. The comparison is shown both raw and with that lag accounted for.
The first 3 frames are a start-up artefact of the differencing and are
excluded from the error statistics.
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import plot_style as S
from kinematics import slider_crank

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "solidworks"
OUT = ROOT / "results"
SW_RPM = 60.0
SKIP = 3          # start-up frames excluded from statistics
S.apply()


def load(name):
    d = np.loadtxt(DATA / name, delimiter=",", skiprows=2)
    return d[:, 0], d[:, 1]


t, y_sw = load("LinearDisplacement.csv")
_, v_sw = load("LinearVelocity.csv")
_, a_sw = load("LinearAcceleration.csv")
_, w_sw = load("AngularVelocity.csv")
y_sw, v_sw, a_sw = y_sw * 1e-3, v_sw * 1e-3, a_sw * 1e-3      # -> m, m/s, m/s^2
w_sw = np.radians(w_sw)                                      # -> rad/s

omega = SW_RPM * 2 * np.pi / 60
theta = omega * t
dt = t[1] - t[0]
exact = slider_crank(theta, omega)
half = slider_crank(theta - omega * dt / 2, omega)   # where a backward difference "lives"
full = slider_crank(theta - omega * dt, omega)

rows = [  # label, unit, scale, solidworks, exact, lag-matched
    ("Wrist pin position y_B", "mm", 1e3, y_sw, exact["yB"], exact["yB"]),
    ("Wrist pin velocity v_B", "mm/s", 1e3, v_sw, exact["vB_y"], half["vB_y"]),
    ("Wrist pin acceleration a_B", "mm/s²", 1e3, a_sw, exact["aB_y"], full["aB_y"]),
    ("Rod angular velocity ω_AB", "rad/s", 1.0, w_sw, exact["w_AB"], half["w_AB"]),
]

lines = [f"SolidWorks Motion vs Python model, {SW_RPM:.0f} rpm, one revolution, "
         f"{len(t)} frames ({np.degrees(omega*dt):.0f} deg/frame)", ""]
lines.append(f"{'quantity':30s}{'peak':>12s}{'raw max diff':>16s}{'lag-matched max diff':>24s}")
for label, unit, sc, sw, ex, lag in rows:
    peak = np.max(np.abs(ex)) * sc
    raw = np.max(np.abs(sw - ex)[SKIP:]) * sc
    matched = np.max(np.abs(sw - lag)[SKIP:]) * sc
    lines.append(f"{label:30s}{peak:9.4g} {unit:<6s}{raw:9.3g} ({raw/peak*100:5.2f}%)"
                 f"{matched:12.3g} ({matched/peak*100:.4f}%)")
summary = "\n".join(lines)
print(summary)
(OUT / "solidworks_validation.txt").write_text(summary + "\n")

# ------------------------------------------------------------------ figure
deg = np.degrees(theta)
fine = np.linspace(0, 2 * np.pi, 1441)
k = slider_crank(fine, omega)
curves = [k["yB"], k["vB_y"], k["aB_y"], k["w_AB"]]
fig, axs = plt.subplots(4, 1, figsize=(8, 9.6), sharex=True)
fig.suptitle(f"Validation: Python model vs SolidWorks Motion Analysis ({SW_RPM:.0f} rpm)",
             x=0.02, ha="left", fontsize=12, fontweight="bold", color=S.TEXT)
mark = slice(0, None, 10)          # one marker every 10 degrees
for ax, (label, unit, sc, sw, ex, lag), c in zip(axs, rows, curves):
    ax.plot(np.degrees(fine), c * sc, color=S.BLUE, label="Python model (exact)")
    ax.plot(deg[mark], sw[mark] * sc, "o", color=S.ORANGE, ms=6, mec="white", mew=1.2,
            label="SolidWorks Motion (every 10th frame)")
    ax.set_ylabel(f"{label.split()[-1]} ({unit})")
    ax.set_title(label, fontsize=10, pad=4)
axs[0].legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.45))
S.crank_angle_axis(axs[-1])
fig.tight_layout(rect=(0, 0.06, 1, 1))
fig.text(0.02, 0.012,
         "Position agrees to 1e-12 mm. SolidWorks reports velocity and acceleration as backward differences "
         "of its frames,\nso they lag by ½ and 1 frame; with that lag matched, every quantity agrees to "
         "better than 0.01% (see solidworks_validation.txt).",
         fontsize=8.5, color=S.TEXT2, ha="left", va="bottom")
fig.savefig(OUT / "07_solidworks_validation.png")
plt.close(fig)
print(f"\nSaved {OUT / '07_solidworks_validation.png'}")

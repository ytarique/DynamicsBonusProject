"""
Generate every results figure and CSV.  Run:  python make_plots.py
Outputs go to ../results/.
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import engine_params as P
import plot_style as S
from kinematics import slider_crank, piston_approximations, engine

OUT = Path(__file__).resolve().parent.parent / "results"
OUT.mkdir(exist_ok=True)
S.apply()

deg = np.linspace(0, 360, 3601)
th = np.radians(deg)
k1 = slider_crank(th)                 # cylinder 1
approx = piston_approximations(th)
eng = engine(th)
subtitle = f"{P.rpm:.0f} rpm, r = {P.r*1e3:.0f} mm, l = {P.l*1e3:.1f} mm"


def note(ax, x, y, text, dx=10, dy=0, ha="left", va="center", color=S.TEXT):
    ax.annotate(text, (x, y), xytext=(x + dx, y + dy), ha=ha, va=va,
                fontsize=8.5, color=color,
                arrowprops=dict(arrowstyle="-", color=S.TEXT2, lw=0.8))


# ------------------------------------------------ 1. piston kinematics
fig, axs = plt.subplots(3, 1, figsize=(8, 8.2), sharex=True)
fig.suptitle(f"Piston motion, cylinder 1  ({subtitle})", x=0.02, ha="left",
             fontsize=12, fontweight="bold", color=S.TEXT)

ax = axs[0]
ax.plot(deg, k1["yB"] * 1e3, color=S.BLUE, label="Exact (connecting rod l = 201.2 mm)")
ax.plot(deg, approx["y_sine"] * 1e3, color=S.REF, ls="--", lw=1.5, label="Infinitely long rod (pure sine)")
ax.set_ylabel("Wrist pin height y_B (mm)")
ax.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.22))

ax = axs[1]
ax.plot(deg, k1["vB_y"], color=S.BLUE)
ax.plot(deg, approx["v_sine"], color=S.REF, ls="--", lw=1.5)
i = np.argmin(k1["vB_y"])
ax.plot(deg[i], k1["vB_y"][i], "o", color=S.BLUE, ms=6, mec="white", mew=1.5)
note(ax, deg[i], k1["vB_y"][i], f"peak {abs(k1['vB_y'][i]):.2f} m/s at {deg[i]:.1f}°\n(not 90°: the rod's tilt shifts it)",
     dx=20, dy=22, va="bottom")
ax.set_ylabel("Velocity v_B (m/s)")

ax = axs[2]
ax.plot(deg, k1["aB_y"] / 1e3, color=S.BLUE)
ax.plot(deg, approx["a_sine"] / 1e3, color=S.REF, ls="--", lw=1.5)
for d in (0, 180):
    j = int(d * 10)
    ax.plot(deg[j], k1["aB_y"][j] / 1e3, "o", color=S.BLUE, ms=6, mec="white", mew=1.5)
ax.text(10, -6.15, f"TDC: {k1['aB_y'][0]:,.0f} m/s² = −rω²(1 + r/l)", fontsize=8.5, va="center")
note(ax, 180, k1["aB_y"][1800] / 1e3, f"BDC: +{k1['aB_y'][1800]:,.0f} m/s²\n= rω²(1 − r/l)", dx=12, dy=-4.6, va="center")
ax.set_ylim(-6.7, 5.2)
ax.set_ylabel("Acceleration a_B (km/s²)")
S.crank_angle_axis(ax)
fig.tight_layout()
fig.savefig(OUT / "01_piston_kinematics.png")
plt.close(fig)

# ------------------------------------------------ 2. cylinder phasing
fig, axs = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
fig.suptitle("All four cylinders: pins 1 & 4 and 2 & 3 are 180° apart", x=0.02,
             ha="left", fontsize=12, fontweight="bold", color=S.TEXT)
groups = [("Cylinders 1 & 4", 0, S.BLUE), ("Cylinders 2 & 3", 1, S.ORANGE)]
for name, idx, col in groups:
    k = eng["cyl"][idx]
    axs[0].plot(deg, k["yB"] * 1e3, color=col, label=name)
    axs[1].plot(deg, k["aB_y"] / 1e3, color=col, label=name)
axs[0].set_ylabel("Wrist pin height y_B (mm)")
axs[0].legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.2))
axs[1].set_ylabel("Acceleration a_B (km/s²)")
axs[1].axhline(0, color=S.TEXT2, lw=0.8)
S.crank_angle_axis(axs[1])
fig.tight_layout(rect=(0, 0.07, 1, 1))
fig.text(0.02, 0.015,
         f"TDC peaks ({k1['aB_y'][0]/1e3:.1f} km/s²) are bigger than BDC peaks (+{k1['aB_y'][1800]/1e3:.1f} km/s²), "
         "so the two pairs never cancel exactly.\nThe leftover is the second-order shaking force (figure 05).",
         fontsize=9, color=S.TEXT2, ha="left", va="bottom")
fig.savefig(OUT / "02_cylinder_phasing.png")
plt.close(fig)

# ------------------------------------------------ 3. connecting rod
fig, axs = plt.subplots(3, 1, figsize=(8, 7.6), sharex=True)
fig.suptitle(f"Connecting rod (general plane motion), cylinder 1  ({subtitle})",
             x=0.02, ha="left", fontsize=12, fontweight="bold", color=S.TEXT)
axs[0].plot(deg, np.degrees(k1["phi"]), color=S.BLUE)
axs[0].set_ylabel("Rod angle φ (°)")
axs[0].set_ylim(-15, 18)
axs[0].text(90, 15.2, f"max {np.degrees(k1['phi']).max():.1f}° = asin(r/l) at θ = 90°",
            fontsize=8.5, ha="center")
axs[1].plot(deg, k1["w_AB"], color=S.BLUE)
axs[1].set_ylabel("Angular velocity ω_AB (rad/s)")
axs[2].plot(deg, k1["alpha_AB"] / 1e3, color=S.BLUE)
axs[2].set_ylabel("Angular accel. α_AB (krad/s²)")
for ax in axs:
    ax.axhline(0, color=S.TEXT2, lw=0.8)
S.crank_angle_axis(axs[2])
fig.tight_layout()
fig.savefig(OUT / "03_connecting_rod.png")
plt.close(fig)

# ------------------------------------------------ 4. paths of the points
snap = np.radians(55)
ks = slider_crank(snap)
fig, ax = plt.subplots(figsize=(6.2, 8.4))
ax.set_title(f"Paths of the points of interest\ncylinder 1, front view, mechanism shown at θ = {np.degrees(snap):.0f}°", pad=12)
ax.plot(k1["rA"][0] * 1e3, k1["rA"][1] * 1e3, color=S.BLUE, label="A  crank pin: circle (rotation)")
ax.plot(k1["rG"][0] * 1e3, k1["rG"][1] * 1e3, color=S.AQUA, label="G  rod centre of mass: oval (general plane motion)")
ax.plot(k1["rB"][0] * 1e3, k1["rB"][1] * 1e3, color=S.ORANGE, lw=5, solid_capstyle="round",
        label="B  wrist pin: straight line (translation)")

# mechanism snapshot
O = np.zeros(2)
A, G, B = (ks[n].ravel() * 1e3 for n in ("rA", "rG", "rB"))
half_w = P.bore / 2 * 1e3
ax.add_patch(plt.Rectangle((-half_w, B[1] - 27.0), 2 * half_w, 98.95, fc=S.METAL_LIGHT,
                           ec=S.METAL, lw=1, alpha=0.5, zorder=1))
ax.plot([O[0], A[0]], [O[1], A[1]], color=S.METAL, lw=7, solid_capstyle="round", zorder=2)
ax.plot([A[0], B[0]], [A[1], B[1]], color=S.METAL, lw=5, solid_capstyle="round", zorder=2)
for p, col in ((O, S.TEXT2), (A, S.BLUE), (G, S.AQUA), (B, S.ORANGE)):
    ax.plot(*p, "o", color=col, ms=9, mec="white", mew=2, zorder=5)


def frame(ax, p, e1, e2, labels, L=26):
    for e, lab in zip((e1, e2), labels):
        ax.annotate("", p + L * e, p, arrowprops=dict(arrowstyle="-|>", color=S.TEXT, lw=1.3), zorder=6)
        ax.text(*(p + (L + 8) * e), lab, fontsize=9, ha="center", va="center", color=S.TEXT, zorder=6)


ex, ey = np.array([1.0, 0]), np.array([0, 1.0])
er = A / np.linalg.norm(A)
et = np.array([-er[1], er[0]])
t_rod = (B - A) / np.linalg.norm(B - A)
n_rod = np.array([-t_rod[1], t_rod[0]])
frame(ax, O, ex, ey, ("X", "Y"))
frame(ax, A, er, et, ("e_r", "e_θ"))
frame(ax, G, t_rod, n_rod, ("e_t", "e_n"))
frame(ax, B, ex, ey, ("x_B", "y_B"))
for p, lab, off in ((O, "O", (-12, -12)), (A, "A", (-12, 6)), (G, "G", (-14, 4)), (B, "B", (-14, 4))):
    ax.text(p[0] + off[0], p[1] + off[1], lab, fontsize=12, fontweight="bold", color=S.TEXT, zorder=7)
arc = np.linspace(np.pi / 2, np.pi / 2 + snap, 40)       # from +Y to OA
ax.plot(15 * np.cos(arc), 15 * np.sin(arc), color=S.TEXT2, lw=1.2, zorder=4)
mid = np.pi / 2 + snap / 2
ax.text(21 * np.cos(mid), 21 * np.sin(mid), "θ", fontsize=11, color=S.TEXT, ha="center", va="center", zorder=7)
ax.set_aspect("equal")
ax.set_xlim(-95, 95)
ax.set_ylim(-60, 330)
ax.set_xlabel("x (mm)")
ax.set_ylabel("y (mm)")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), fontsize=8.5)
fig.tight_layout()
fig.savefig(OUT / "04_point_paths.png")
plt.close(fig)

# ------------------------------------------------ 5. shaking force
F1 = P.m_piston_group * k1["aB"][1] + P.m_rod * k1["aG"][1]
fig, ax = plt.subplots(figsize=(8, 4.8))
ax.set_title(f"Vertical shaking force  Σ m·a_y  ({P.rpm:.0f} rpm)", pad=28)
ax.plot(deg, F1 / 1e3, color=S.BLUE, label="Cylinder 1 only (piston + rod)")
ax.plot(deg, eng["F"][1] / 1e3, color=S.ORANGE, label="Whole engine (4 cylinders)")
ax.plot(deg, eng["F2_approx"] / 1e3, color=S.REF, ls="--", lw=1.5,
        label="2nd-order formula  −4 m r ω² (r/l) cos 2θ")
ax.axhline(0, color=S.TEXT2, lw=0.8)
ax.set_ylabel("Force (kN)")
ax.set_ylim(-14.5, 13.5)
ax.legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.12), fontsize=8.3)
ax.text(8, 12.2, f"One cylinder: {F1.min()/1e3:.1f} to +{F1.max()/1e3:.1f} kN, once per revolution",
        fontsize=8.5)
ax.text(100, -8.6, f"Whole engine: {eng['F'][1].min()/1e3:.1f} to +{eng['F'][1].max()/1e3:.1f} kN, "
        "twice per revolution\nfirst-order terms cancel, second-order terms add",
        fontsize=8.5, va="center")
S.crank_angle_axis(ax)
fig.tight_layout()
fig.savefig(OUT / "05_shaking_force.png")
plt.close(fig)

# ------------------------------------------------ 6. inertia torque
fig, ax = plt.subplots(figsize=(8, 4.6))
ax.set_title(f"Inertia torque the crank must supply at constant speed ({P.rpm:.0f} rpm)", pad=24)
ax.plot(deg, eng["T_cyl"][0], color=S.BLUE, label="Cylinder 1 only (piston + rod)")
ax.plot(deg, eng["T"], color=S.ORANGE, label="Whole engine (4 cylinders)")
ax.axhline(0, color=S.TEXT2, lw=0.8)
ax.set_ylabel("Torque (N·m)")
ax.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.1))
j = np.argmax(eng["T"])
note(ax, deg[j], eng["T"][j], f"±{np.abs(eng['T']).max():.0f} N·m: even orders add,\nodd orders cancel", dx=35, dy=-60)
S.crank_angle_axis(ax)
fig.tight_layout()
fig.savefig(OUT / "06_inertia_torque.png")
plt.close(fig)

# ------------------------------------------------ CSV exports
cols = {
    "theta_deg": deg,
    "yB_mm": k1["yB"] * 1e3, "vB_m_s": k1["vB_y"], "aB_m_s2": k1["aB_y"],
    "phi_deg": np.degrees(k1["phi"]), "w_AB_rad_s": k1["w_AB"], "alpha_AB_rad_s2": k1["alpha_AB"],
    "xG_mm": k1["rG"][0] * 1e3, "yG_mm": k1["rG"][1] * 1e3,
    "vGx_m_s": k1["vG"][0], "vGy_m_s": k1["vG"][1],
    "aGx_m_s2": k1["aG"][0], "aGy_m_s2": k1["aG"][1],
    "engine_Fy_N": eng["F"][1], "engine_T_Nm": eng["T"],
}
step = slice(None, None, 10)   # 1-degree spacing
np.savetxt(OUT / "cylinder1_kinematics.csv",
           np.column_stack([v[step] + 0.0 for v in cols.values()]),   # +0.0 turns -0 into 0
           delimiter=",", header=",".join(cols), comments="", fmt="%.6g")
print(f"Saved figures and CSV to {OUT}")

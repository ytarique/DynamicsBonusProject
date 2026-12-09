"""
Animate one crank revolution.  Run:  python animate.py
Saves ../results/engine_animation.gif

Left : front view of cylinder 1 (looking from the flywheel end, along -z),
       with the frames at O (fixed), A (rotates with the crank),
       G (rotates with the rod) and B (translates with the piston).
Right: side view of all four cylinders, and piston height vs crank angle.
"""
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Rectangle

import engine_params as P
import plot_style as S
from kinematics import slider_crank

OUT = Path(__file__).resolve().parent.parent / "results"
OUT.mkdir(exist_ok=True)
S.apply()

N_FRAMES = 90                     # 4 degrees per frame
FPS = 25
PISTON_BELOW_PIN, PISTON_ABOVE_PIN = 27.0, 71.95   # mm, from Part1
HALF_BORE = P.bore / 2 * 1e3
GROUP_COLOR = [S.BLUE, S.ORANGE, S.ORANGE, S.BLUE]  # cylinders 1-4

thetas = np.linspace(0, 2 * np.pi, N_FRAMES, endpoint=False)
mm = 1e3

fig = plt.figure(figsize=(11, 6.4))
gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.45], height_ratios=[1.25, 1],
                      left=0.02, right=0.98, top=0.9, bottom=0.1, wspace=0.08, hspace=0.35)
ax_f = fig.add_subplot(gs[:, 0])
ax_s = fig.add_subplot(gs[0, 1])
ax_p = fig.add_subplot(gs[1, 1])
fig.suptitle(f"Inline-4 slider-crank  ·  {P.rpm:.0f} rpm (shown slowed down)  ·  r = {P.r*mm:.0f} mm, l = {P.l*mm:.1f} mm",
             x=0.04, ha="left", fontsize=12, fontweight="bold", color=S.TEXT)

# ------------------------------------------------------------ front view
ax_f.set_title("Cylinder 1, front view: frames at O, A, G, B", fontsize=10)
ax_f.set_aspect("equal")
ax_f.set_xlim(-100, 100)
ax_f.set_ylim(-62, 324)
ax_f.grid(False)
for sp in ax_f.spines.values():
    sp.set_visible(False)
ax_f.set_xticks([])
ax_f.set_yticks([])
# static parts: cylinder walls and the crank-pin circle
for x in (-HALF_BORE - 3, HALF_BORE + 3):
    ax_f.plot([x, x], [175, 330], color=S.METAL, lw=3)
ax_f.add_patch(Circle((0, 0), P.r * mm, fill=False, ec=S.GRID, lw=1.5, ls="--"))
ax_f.add_patch(Circle((0, 0), 18, fc=S.METAL_LIGHT, ec=S.METAL, lw=1.5, zorder=2))

web, = ax_f.plot([], [], color=S.METAL, lw=12, solid_capstyle="round", zorder=3)
pin_A = Circle((0, 0), 13, fc=S.METAL_LIGHT, ec=S.METAL, lw=1.5, zorder=4)
ax_f.add_patch(pin_A)
rod, = ax_f.plot([], [], color=S.METAL, lw=8, solid_capstyle="round", zorder=5)
piston = Rectangle((-HALF_BORE, 0), 2 * HALF_BORE, PISTON_BELOW_PIN + PISTON_ABOVE_PIN,
                   fc=S.METAL_LIGHT, ec=S.METAL, lw=1.5, zorder=4)
ax_f.add_patch(piston)
rings = [ax_f.plot([], [], color=S.METAL, lw=1)[0] for _ in range(3)]
dots = {n: ax_f.plot([], [], "o", ms=9, color=c, mec="white", mew=2, zorder=8)[0]
        for n, c in (("O", S.TEXT2), ("A", S.BLUE), ("G", S.AQUA), ("B", S.ORANGE))}
labels = {n: ax_f.text(0, 0, n, fontsize=12, fontweight="bold", color=S.TEXT, zorder=9)
          for n in "OAGB"}
ARROW_L = 34
# frame arrows take the colour of their point: O grey, A blue, G aqua, B orange
ARROW_COLORS = [S.TEXT2, S.TEXT2, S.BLUE, S.BLUE, S.AQUA, S.AQUA, S.ORANGE, S.ORANGE]
arrows = []
for c in ARROW_COLORS:
    a = ax_f.annotate("", (0, 0), (0, 0), zorder=10,
                      arrowprops=dict(arrowstyle="-|>", color=c, lw=2.2, mutation_scale=13))
    arrows.append(a)
readout = fig.text(0.03, 0.015, "", fontsize=9.5, color=S.TEXT, family="DejaVu Sans Mono", va="bottom")

# ------------------------------------------------------------ side view
ax_s.set_title("Side view: all four cylinders", fontsize=10)
ax_s.set_aspect("equal")
ax_s.set_xlim(-40, 445)
ax_s.set_ylim(-75, 335)
ax_s.grid(False)
for sp in ax_s.spines.values():
    sp.set_visible(False)
ax_s.set_yticks([])
ax_s.set_xticks(P.cyl_z * mm)
ax_s.set_xticklabels([f"Cyl {i+1}" for i in range(4)])
ax_s.tick_params(axis="x", length=0, labelsize=9.5)
ax_s.plot([-30, 440], [0, 0], color=S.METAL, lw=10, solid_capstyle="round", zorder=1)   # crankshaft
side = []
for i, z in enumerate(P.cyl_z * mm):
    for x in (z - HALF_BORE - 3, z + HALF_BORE + 3):
        ax_s.plot([x, x], [175, 330], color=S.METAL, lw=2)
    r_line, = ax_s.plot([], [], color=S.METAL, lw=6, solid_capstyle="round", zorder=3)
    p_rect = Rectangle((z - HALF_BORE, 0), 2 * HALF_BORE, PISTON_BELOW_PIN + PISTON_ABOVE_PIN,
                       fc=GROUP_COLOR[i], ec=S.METAL, lw=1.2, alpha=0.85, zorder=4)
    ax_s.add_patch(p_rect)
    throw = Rectangle((z - 23, 0), 46, 0, fc=S.METAL_LIGHT, ec=S.METAL, lw=1, zorder=2)
    ax_s.add_patch(throw)
    side.append((z, r_line, p_rect, throw))

# ------------------------------------------------------------ piston plot
deg = np.linspace(0, 360, 721)
k_all = [slider_crank(np.radians(deg) + ph) for ph in P.cyl_phase]
ax_p.plot(deg, k_all[0]["yB"] * mm, color=S.BLUE, label="Cylinders 1 & 4")
ax_p.plot(deg, k_all[1]["yB"] * mm, color=S.ORANGE, label="Cylinders 2 & 3")
S.crank_angle_axis(ax_p)
ax_p.set_ylabel("Wrist pin y_B (mm)")
ax_p.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.28))
cursor = ax_p.axvline(0, color=S.TEXT2, lw=1)
mk = [ax_p.plot([], [], "o", color=c, ms=7, mec="white", mew=1.5)[0] for c in (S.BLUE, S.ORANGE)]


def set_arrow(a, p, d):
    a.xy = tuple(p + ARROW_L * d)
    a.set_position(tuple(p))


def update(i):
    th = thetas[i]
    k = slider_crank(th)
    O = np.zeros(2)
    A, G, B = (k[n].ravel() * mm for n in ("rA", "rG", "rB"))

    web.set_data([O[0], A[0]], [O[1], A[1]])
    pin_A.center = A
    rod.set_data([A[0], B[0]], [A[1], B[1]])
    piston.set_xy((-HALF_BORE, B[1] - PISTON_BELOW_PIN))
    for j, ring in enumerate(rings):
        y = B[1] + PISTON_ABOVE_PIN - 8 - 6 * j
        ring.set_data([-HALF_BORE, HALF_BORE], [y, y])
    for n, p in (("O", O), ("A", A), ("G", G), ("B", B)):
        dots[n].set_data([p[0]], [p[1]])
    # keep labels on the outside of the mechanism as it swings left/right
    left = A[0] < 0
    offsets = {"O": (12, -26) if left else (-26, -26),
               "A": (-26, 6) if left else (14, 6),
               "G": (-26, -6) if left else (14, -6),
               "B": (-26, -26)}
    for n, p in (("O", O), ("A", A), ("G", G), ("B", B)):
        labels[n].set_position((p[0] + offsets[n][0], p[1] + offsets[n][1]))

    ex, ey = np.array([1.0, 0.0]), np.array([0.0, 1.0])
    er = A / np.linalg.norm(A)
    et = np.array([-er[1], er[0]])
    t = (B - A) / np.linalg.norm(B - A)
    n_ = np.array([-t[1], t[0]])
    for a, (p, d) in zip(arrows, [(O, ex), (O, ey), (A, er), (A, et),
                                  (G, t), (G, n_), (B, ex), (B, ey)]):
        set_arrow(a, p, d)

    v = round(float(k["vB_y"]), 2) + 0.0          # avoid printing -0.00
    readout.set_text(f"θ = {np.degrees(th):3.0f}°   v_B = {v:6.2f} m/s   "
                     f"a_B = {float(k['aB_y']):6.0f} m/s²   ω_AB = {float(k['w_AB']):6.1f} rad/s")

    for (z, r_line, p_rect, throw), ph in zip(side, P.cyl_phase):
        kk = slider_crank(th + ph)
        yA, yB = kk["rA"][1] * mm, kk["yB"] * mm
        r_line.set_data([z, z], [yA, yB])
        p_rect.set_xy((z - HALF_BORE, yB - PISTON_BELOW_PIN))
        throw.set_y(min(0.0, yA))
        throw.set_height(abs(yA))

    d = np.degrees(th)
    cursor.set_xdata([d, d])
    mk[0].set_data([d], [k["yB"] * mm])
    mk[1].set_data([d], [slider_crank(th + np.pi)["yB"] * mm])
    return []


anim = FuncAnimation(fig, update, frames=N_FRAMES, blit=False)
anim.save(OUT / "engine_animation.gif", writer=PillowWriter(fps=FPS), dpi=80)
print(f"Saved {OUT / 'engine_animation.gif'}")

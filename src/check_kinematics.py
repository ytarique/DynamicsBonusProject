"""
Self-checks for the kinematics/kinetics model. Run:  python check_kinematics.py

1. Model positions match the SolidWorks assembly at theta = 0.
2. Stroke equals 2r.
3. Closed form agrees with the vector (transport-equation) method.
4. Velocities/accelerations agree with finite differences of position.
5. Inertia torque agrees with the rate of change of kinetic energy, and
   integrates to zero over one revolution (no net work at constant speed).
6. First-order shaking forces cancel between the four cylinders, and the
   mirror-symmetric crank leaves no rocking (pitch/yaw) moments.
"""
import sys
import numpy as np

import engine_params as P
from kinematics import slider_crank, vector_method, engine, kinetic_energy

results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")


# 1. CAD positions (mm) read from the assembly STEP export at theta = 0
cad = {
    "wrist pin, cyl 1 & 4": (0.0, 245.20),
    "wrist pin, cyl 2 & 3": (np.pi, 157.20),
    "rod G, cyl 1": (0.0, 89.03),
    "rod G, cyl 2": (np.pi, 1.03),
}
for name, (ph, y_cad) in cad.items():
    k = slider_crank(ph)
    y = (k["yB"] if "pin" in name else k["rG"][1]) * 1e3
    check(f"CAD match, {name}", abs(y - y_cad) < 0.05, f"model {y:.2f} mm vs CAD {y_cad:.2f} mm")

# 2. Stroke
th = np.linspace(0, 2 * np.pi, 20001)
k = slider_crank(th)
stroke = (k["yB"].max() - k["yB"].min()) * 1e3
check("stroke = 2r", abs(stroke - 2 * P.r * 1e3) < 1e-6, f"{stroke:.4f} mm")

# 3. Vector method vs closed form
err = 0.0
for t in np.radians([0, 17, 45, 90, 133, 180, 241, 300, 359]):
    vB, aB, w, al = vector_method(t)
    kc = slider_crank(t)
    err = max(err, abs(vB[1] - kc["vB_y"]), abs(aB[1] - kc["aB_y"]),
              abs(w - kc["w_AB"]), abs(al - kc["alpha_AB"]), abs(vB[0]), abs(aB[0]))
check("vector method = closed form", err < 1e-9, f"max difference {err:.2e}")

# 4. Finite differences in time (theta = omega t)
dt = 1e-7
t = np.linspace(0, 2 * np.pi / P.omega, 721)[:-1]
f = lambda tt: slider_crank(P.omega * tt)
k0, kp, km = f(t), f(t + dt), f(t - dt)
fd_v = (kp["yB"] - km["yB"]) / (2 * dt)
fd_w = (kp["phi"] - km["phi"]) / (2 * dt)
fd_a = (kp["vB_y"] - km["vB_y"]) / (2 * dt)
fd_aG = (kp["vG"] - km["vG"]) / (2 * dt)
rel = lambda a, b: np.max(np.abs(a - b)) / np.max(np.abs(b))
check("v_B = d(y_B)/dt", rel(fd_v, k0["vB_y"]) < 1e-6, f"rel. error {rel(fd_v, k0['vB_y']):.1e}")
check("a_B = d(v_B)/dt", rel(fd_a, k0["aB_y"]) < 1e-6, f"rel. error {rel(fd_a, k0['aB_y']):.1e}")
check("w_AB = -d(phi)/dt", rel(-fd_w, k0["w_AB"]) < 1e-6, f"rel. error {rel(-fd_w, k0['w_AB']):.1e}")
check("a_G = d(v_G)/dt", rel(fd_aG, k0["aG"]) < 1e-6, f"rel. error {rel(fd_aG, k0['aG']):.1e}")

# 5. Inertia torque vs energy
e = engine(P.omega * t)
dE = (kinetic_energy(P.omega * (t + dt)) - kinetic_energy(P.omega * (t - dt))) / (2 * dt)
check("T * omega = dE/dt", rel(dE / P.omega, e["T"]) < 1e-5, f"rel. error {rel(dE / P.omega, e['T']):.1e}")
# t covers one full revolution without repeating the end point, so the
# periodic integral is just the mean value times 2*pi
work = np.mean(e["T"]) * 2 * np.pi
check("no net work per revolution", abs(work) < 1e-6, f"integral of T d(theta) = {work:.1e} J")

# 6. Balance: first-order forces cancel, net horizontal force is zero
th = np.linspace(0, 2 * np.pi, 3601)
e = engine(th)
first = sum(np.cos(th + ph) for ph in P.cyl_phase)
check("first-order terms cancel", np.max(np.abs(first)) < 1e-12, f"max |sum cos(theta_i)| = {np.max(np.abs(first)):.1e}")
check("net horizontal force = 0", np.max(np.abs(e["F"][0])) < 1e-9, f"max |F_x| = {np.max(np.abs(e['F'][0])):.1e} N")
M = max(np.max(np.abs(e["M_pitch"])), np.max(np.abs(e["M_yaw"])))
check("no rocking moments (mirror-symmetric crank)", M < 1e-9, f"max |M_pitch|, |M_yaw| = {M:.1e} N m")
diff = np.max(np.abs(e["F"][1] - e["F2_approx"])) / np.max(np.abs(e["F2_approx"]))
check("vertical force ~ 2nd-order formula", diff < 0.05,
      f"peak {np.max(e['F'][1]):.0f} N exact vs {np.max(e['F2_approx']):.0f} N formula ({diff*100:.1f}% from 4th+ order terms)")

print(f"\n{sum(results)}/{len(results)} checks passed")
sys.exit(0 if all(results) else 1)

"""
Engine parameters for the inline-4 (I4) slider-crank model.

Every number here was measured from the SolidWorks model (STEP exports of
Part1-Part6 and the assembly Assem1). See cad_properties.py to regenerate them.

Coordinate frame (the SolidWorks assembly frame):
    origin O  : on the crankshaft main axis
    +z        : along the crankshaft, toward the flywheel flange
    +y        : up the cylinders (cylinder axis)
    +x        : completes the right-handed set
Crank angle theta is measured from +y, positive counter-clockwise about +z.
At theta = 0, cylinders 1 and 4 are at top dead centre (TDC) and 2 and 3 are at
bottom dead centre (BDC) -- exactly the position the assembly was saved in.
"""
import numpy as np

# ---------------------------------------------------------------- geometry [m]
r = 0.044          # crank radius = crank-pin offset from the main axis (stroke 88 mm)
l = 0.2012         # connecting rod length, big-end centre to small-end centre
bore = 0.085       # piston diameter

# Cylinder positions along the crankshaft and their crank-pin phase.
# Flat-plane I4: pins 1 & 4 share one side, pins 2 & 3 the opposite side.
cyl_z = np.array([0.0305, 0.1445, 0.2585, 0.3725])   # m
cyl_phase = np.array([0.0, np.pi, np.pi, 0.0])       # rad, added to theta

# --------------------------------------------------- operating point
rpm = 3000.0
omega = rpm * 2 * np.pi / 60       # rad/s, constant crank speed (alpha_crank = 0)

# ---------------------------------------------------------------- materials
# STEP files carry no material, so densities are assumed [kg/m^3].
RHO_STEEL = 7850.0
RHO_ALUMINIUM = 2700.0
RHO_CAST_IRON = 7200.0

# ------------------------------------------------------- per-part CAD data
# volume [mm^3], centroid along the part's own y-axis [mm],
# Izz about the part's own centroid divided by density [mm^5]
#   Part1 piston, Part2 ring, Part3 wrist pin: origin at piston/pin features
#   Part4 rod cap, Part5 rod body: origin at the big-end (crank-pin) centre,
#                                  +y toward the small end
PARTS = {
    "piston":   dict(V=136153.46,  y=55.965,  Izz=1.971785e8, rho=RHO_ALUMINIUM),
    "ring":     dict(V=3323.18,    y=2.150,   Izz=2.801989e6, rho=RHO_CAST_IRON),
    "pin":      dict(V=73168.17,   y=0.000,   Izz=4.576323e7, rho=RHO_STEEL),
    "rod_cap":  dict(V=80848.16,   y=-30.600, Izz=7.017740e7, rho=RHO_STEEL),
    "rod_body": dict(V=129312.32,  y=92.312,  Izz=7.206835e8, rho=RHO_STEEL),
    "crank":    dict(V=3213088.60, y=0.000,   Izz=6.525875e9, rho=RHO_STEEL),
}
RINGS_PER_PISTON = 3


def mass(part):
    """Mass in kg from CAD volume [mm^3] and density [kg/m^3]."""
    p = PARTS[part]
    return p["V"] * 1e-9 * p["rho"]


def inertia_own(part):
    """Moment of inertia about the part's own centroid, z-axis [kg m^2]."""
    p = PARTS[part]
    return p["Izz"] * p["rho"] * 1e-15   # mm^5 * kg/m^3 -> kg m^2


# --------------------------------------------- derived rigid-body properties
# Piston group: piston + rings + wrist pin. It only translates, so only its
# mass matters.
m_piston_group = mass("piston") + RINGS_PER_PISTON * mass("ring") + mass("pin")

# Connecting rod = rod body + bolted cap, treated as one rigid body.
m_rod = mass("rod_body") + mass("rod_cap")
# Centre of mass G, measured from the big end A along the rod [m]
a_G = (mass("rod_body") * PARTS["rod_body"]["y"]
       + mass("rod_cap") * PARTS["rod_cap"]["y"]) / m_rod * 1e-3
# Moment of inertia about G (parallel-axis theorem on each piece)
I_G_rod = sum(
    inertia_own(k) + mass(k) * (PARTS[k]["y"] * 1e-3 - a_G) ** 2
    for k in ("rod_body", "rod_cap")
)

# Crankshaft: its centre of mass sits on the main axis (0.02 mm off), so it
# needs no shaking-force term; only its inertia about the axis matters.
m_crank = mass("crank")
I_crank = inertia_own("crank")

# Equivalent reciprocating mass (two-mass rod split). Because G lies on the
# line AB, putting m_rod*a_G/l at B and the rest at A reproduces the rod's
# centre-of-mass acceleration exactly, so this is exact for forces.
m_rec = m_piston_group + m_rod * a_G / l


def summary():
    rows = [
        ("crank radius r", f"{r*1e3:.1f} mm"),
        ("rod length l", f"{l*1e3:.1f} mm"),
        ("l / r", f"{l/r:.2f}"),
        ("bore x stroke", f"{bore*1e3:.0f} x {2*r*1e3:.0f} mm"),
        ("displacement", f"{4*np.pi/4*bore**2*2*r*1e6:.0f} cc (4 cyl)"),
        ("piston group mass", f"{m_piston_group:.3f} kg"),
        ("rod mass", f"{m_rod:.3f} kg"),
        ("rod G from big end", f"{a_G*1e3:.1f} mm"),
        ("rod I_G", f"{I_G_rod:.4e} kg m^2"),
        ("reciprocating mass", f"{m_rec:.3f} kg per cylinder"),
        ("crank mass", f"{m_crank:.2f} kg"),
        ("crank I about axis", f"{I_crank:.4e} kg m^2"),
        ("crank speed", f"{rpm:.0f} rpm = {omega:.1f} rad/s"),
    ]
    w = max(len(a) for a, _ in rows)
    return "\n".join(f"{a:<{w}}  {b}" for a, b in rows)


if __name__ == "__main__":
    print(summary())

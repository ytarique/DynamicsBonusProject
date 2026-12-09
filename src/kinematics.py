"""
Kinematics and kinetics of the I4 slider-crank.

Points of interest on each cylinder (see engine_params.py for the frame):
    O  main-bearing axis   - fixed, the inertial frame
    A  crank pin           - pure rotation about O
    G  rod centre of mass  - general plane motion
    B  wrist pin           - pure translation along the cylinder axis

Two independent derivations are implemented:
  * slider_crank()  - closed form, differentiating the loop-closure equation
  * vector_method() - rigid-body velocity/acceleration transport, as in class:
        v_B = v_A + w_AB x r_B/A
        a_B = a_A + alpha_AB x r_B/A + w_AB x (w_AB x r_B/A)
    with the constraint that B stays on the cylinder axis (x_B = 0).
check_kinematics.py verifies the two agree.
"""
import numpy as np

import engine_params as P


def slider_crank(theta, omega=P.omega, r=P.r, l=P.l, a_G=P.a_G):
    """Closed-form kinematics of one cylinder.

    theta : crank angle(s) in rad (scalar or array), measured from +y, CCW +.
    omega : constant crank speed in rad/s.
    Returns a dict of arrays. Vectors are stacked as [x, y] (shape (2, N)).
    """
    theta = np.asarray(theta, dtype=float)
    s, c = np.sin(theta), np.cos(theta)

    # Loop closure: B stays on x = 0, so the rod tilts by phi with
    #   l sin(phi) = r sin(theta)
    phi = np.arcsin(r / l * s)
    sp, cp = np.sin(phi), np.cos(phi)
    # Differentiate the constraint once and twice (crank alpha = 0)
    phi_d = r * omega * c / (l * cp)
    phi_dd = (l * sp * phi_d**2 - r * omega**2 * s) / (l * cp)

    # A: crank pin, rotating about O at constant omega
    rA = np.array([-r * s, r * c])
    vA = omega * np.array([-r * c, -r * s])          # = omega k x r_A
    aA = -omega**2 * rA                              # centripetal only

    # B: wrist pin, y_B = r cos(theta) + l cos(phi)
    yB = r * c + l * cp
    vB = -r * omega * s - l * sp * phi_d
    aB = -r * omega**2 * c - l * cp * phi_d**2 - l * sp * phi_dd
    zero = np.zeros_like(theta)
    rB, vB_vec, aB_vec = (np.array([zero, q]) for q in (yB, vB, aB))

    # G: on the rod line, a distance a_G from A, so r_G = (1-k) r_A + k r_B
    k = a_G / l
    rG = (1 - k) * rA + k * rB
    vG = (1 - k) * vA + k * vB_vec
    aG = (1 - k) * aA + k * aB_vec

    # Rod angular velocity/acceleration about +z (CCW +). The rod direction
    # from A to B is (sin phi, cos phi), i.e. +y rotated by -phi.
    w_AB = -phi_d
    alpha_AB = -phi_dd

    return dict(theta=theta, phi=phi, w_AB=w_AB, alpha_AB=alpha_AB,
                rA=rA, vA=vA, aA=aA, rG=rG, vG=vG, aG=aG,
                rB=rB, vB=vB_vec, aB=aB_vec, yB=yB, vB_y=vB, aB_y=aB)


def vector_method(theta, omega=P.omega, r=P.r, l=P.l):
    """Same kinematics at one crank angle, using the relative-motion
    (transport) equations from class. Returns (v_B, a_B, w_AB, alpha_AB)."""
    k = np.array([0.0, 0.0, 1.0])
    w_crank = omega * k
    rA = r * np.array([-np.sin(theta), np.cos(theta), 0.0])
    vA = np.cross(w_crank, rA)
    aA = np.cross(w_crank, np.cross(w_crank, rA))        # alpha_crank = 0

    # Position analysis: B on x = 0 and |B - A| = l
    rB = np.array([0.0, rA[1] + np.sqrt(l**2 - rA[0]**2), 0.0])
    rBA = rB - rA

    # v_B = v_A + w_AB k x r_B/A, with v_Bx = 0.  (k x r_B/A)_x = -r_B/A,y
    w_AB = vA[0] / rBA[1]
    vB = vA + np.cross(w_AB * k, rBA)

    # a_B = a_A + alpha_AB k x r_B/A - w_AB^2 r_B/A, with a_Bx = 0
    alpha_AB = (aA[0] - w_AB**2 * rBA[0]) / rBA[1]
    aB = aA + np.cross(alpha_AB * k, rBA) + np.cross(w_AB * k, np.cross(w_AB * k, rBA))
    return vB, aB, w_AB, alpha_AB


def piston_approximations(theta, omega=P.omega, r=P.r, l=P.l):
    """Common approximations, for comparison with the exact result."""
    theta = np.asarray(theta, dtype=float)
    return dict(
        # infinitely long rod -> pure simple harmonic motion
        y_sine=l + r * np.cos(theta),
        v_sine=-r * omega * np.sin(theta),
        a_sine=-r * omega**2 * np.cos(theta),
        # two-term (first + second order) acceleration
        a_two_term=-r * omega**2 * (np.cos(theta) + r / l * np.cos(2 * theta)),
    )


def engine(theta, omega=P.omega):
    """All four cylinders plus whole-engine kinetics.

    Shaking force: Newton's 2nd law for the moving parts, F = sum(m a_G).
    The engine block must supply this force; the mounts feel its reaction.
    The crankshaft's centre of mass is on its axis, so it adds nothing.

    Inertia torque: with omega constant, the crank must supply power equal to
    the rate of change of kinetic energy of the pistons and rods:
        T * omega = d/dt sum(1/2 m v_B^2 + 1/2 m_rod v_G^2 + 1/2 I_G w_AB^2)
    (gas pressure, friction and gravity are ignored).
    """
    theta = np.asarray(theta, dtype=float)
    cyl = [slider_crank(theta + ph, omega) for ph in P.cyl_phase]

    F = np.zeros((2, theta.size))
    T = np.zeros(theta.size)
    T_cyl = []
    # Rocking moments about the engine's mid-length: each cylinder's force
    # acts at its own z, so even if the forces sum to zero they could still
    # rock the engine (pitch from vertical forces, yaw from horizontal ones).
    z_mid = P.cyl_z.mean()
    M_pitch = np.zeros(theta.size)
    M_yaw = np.zeros(theta.size)
    for k, z in zip(cyl, P.cyl_z):
        F_i = P.m_piston_group * k["aB"] + P.m_rod * k["aG"]
        F += F_i
        M_pitch += F_i[1] * (z - z_mid)
        M_yaw += F_i[0] * (z - z_mid)
        power = (P.m_piston_group * k["vB_y"] * k["aB_y"]
                 + P.m_rod * np.sum(k["vG"] * k["aG"], axis=0)
                 + P.I_G_rod * k["w_AB"] * k["alpha_AB"])
        T_cyl.append(power / omega)
        T += power / omega

    # Second-order shaking force predicted by the two-term expansion:
    # sum of m_rec * a_B with a_B ~ -r w^2 (cos th + r/l cos 2th); the cos th
    # terms cancel, the cos 2th terms of all four cylinders are identical.
    F2_approx = -4 * P.m_rec * P.r * omega**2 * (P.r / P.l) * np.cos(2 * theta)

    return dict(theta=theta, cyl=cyl, F=F, F2_approx=F2_approx, T=T, T_cyl=T_cyl,
                M_pitch=M_pitch, M_yaw=M_yaw)


def kinetic_energy(theta, omega=P.omega):
    """Total kinetic energy of crank + 4 rods + 4 piston groups [J]."""
    E = 0.5 * P.I_crank * omega**2 * np.ones(np.size(theta))
    for ph in P.cyl_phase:
        k = slider_crank(np.asarray(theta) + ph, omega)
        E = E + (0.5 * P.m_piston_group * k["vB_y"]**2
                 + 0.5 * P.m_rod * np.sum(k["vG"]**2, axis=0)
                 + 0.5 * P.I_G_rod * k["w_AB"]**2)
    return E

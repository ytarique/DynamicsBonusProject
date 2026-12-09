# Inline-4 Engine: Slider-Crank Dynamics

![Animation of the inline-4 slider-crank](results/engine_animation.gif)

Kinematic and kinetic analysis of the rotating assembly of a 2.0 L inline-four engine: a crankshaft driving four connecting rods and four pistons. Each cylinder is a **slider-crank**, the textbook rigid-body mechanism that turns rotation into reciprocation. I take the CAD model in SolidWorks, attach reference frames to four points of interest, derive their position, velocity and acceleration with the rigid-body transport equations, extend the analysis to forces, torque and engine balance, animate the result in Python, and validate everything against a SolidWorks Motion Analysis.

**Author:** Yazaan Tarique · **Course:** Dynamics · **Project:** Quiz 2 project option

---

## Contents

1. [The system](#1-the-system)
2. [CAD model](#2-cad-model)
3. [Frames and points of interest](#3-frames-and-points-of-interest)
4. [Kinematics derivation](#4-kinematics-derivation)
5. [Kinetics: forces, torque and balance](#5-kinetics-forces-torque-and-balance)
6. [Results](#6-results)
7. [Simulation](#7-simulation)
8. [Validation](#8-validation)
9. [Repository structure](#9-repository-structure)
10. [How to run](#10-how-to-run)
11. [Assumptions and limitations](#11-assumptions-and-limitations)
12. [References and credits](#12-references-and-credits)
13. [AI acknowledgment](#13-ai-acknowledgment)

---

## 1. The system

![SolidWorks assembly](cad/images/assembly.png)

*The SolidWorks assembly at θ = 0. The flywheel flange is on the left; cylinder 1 is on the right, next to the front snout (the red marker is the Motion Study's rotary motor). Cylinders 1 and 4 are at top dead centre (TDC), 2 and 3 at bottom dead centre (BDC).*

**Why this system.** A single cylinder already contains all three types of plane rigid-body motion at once, which makes it ideal for this project:

| Body | Type of motion |
|---|---|
| Crankshaft | Rotation about a fixed axis |
| Connecting rod | General plane motion (rotation + translation) |
| Piston | Pure translation |

It has a single degree of freedom, so every quantity is a function of one crank angle θ, yet the motion is far from trivial: the piston does not move sinusoidally. With four cylinders on one crank, a second question appears: **do the pistons' inertia forces cancel?** (Mostly, but not completely; see [Section 5](#5-kinetics-forces-torque-and-balance).)

### Key dimensions (measured from the CAD)

| Quantity | Symbol | Value |
|---|---|---|
| Crank radius (crank-pin offset) | r | 44.0 mm |
| Connecting-rod length (centre to centre) | l | 201.2 mm |
| Rod ratio | l / r | 4.57 |
| Bore × stroke | | 85 × 88 mm |
| Displacement | | 1997 cc (4 cylinders) |
| Cylinder spacing | | 114 mm |
| Crank-pin layout | | Flat-plane: pins 1 & 4 at 0°, pins 2 & 3 at 180° |

### Degrees of freedom

Each cylinder moves in its own plane, so the planar version of the DOF count from class applies (3 DOF per rigid body, minus constraints):

| | Count |
|---|---|
| Moving rigid bodies: 1 crankshaft + 4 rods + 4 piston groups | 9 × 3 = 27 |
| Main bearing (revolute, crank to ground) | −2 |
| Per cylinder: crank-pin revolute (2) + wrist-pin revolute (2) + piston slider (2) | −4 × 6 = −24 |
| **Degrees of freedom** | **27 − 26 = 1** |

The single generalized coordinate is the crank angle θ. All constraints are holonomic (they restrict positions, not just velocities).

---

## 2. CAD model

**Source:** ["Four Cylinder Engine on Solidworks"](https://grabcad.com/library/four-cylinder-engine-on-solidworks-1) by Sanisha Prakash, GrabCAD Community Library (uploaded February 16, 2022), used under the GrabCAD Community terms. The original download contains the six parts and the assembly `Assem1.SLDASM`. The part files are renamed Part1–Part6 in this repo; the GrabCAD file names map as follows: Part1 = `1.Piston`, Part2 = `2.Piston ring`, Part3 = `6.Piston Pin`, Part4 = `5.Connecting rod cap`, Part5 = `4.Connecting rod`, Part6 = `3.crank shaft`.

The assembly was opened and run in SolidWorks 2025 (Student Edition). It contains 6 unique parts and 29 component instances:

| Part | Description | Qty | Material (assumed) | Mass each |
|---|---|---|---|---|
| Part1 | Piston (Ø85 mm, three ring grooves) | 4 | Aluminium, 2700 kg/m³ | 0.368 kg |
| Part2 | Piston ring | 12 | Cast iron, 7200 kg/m³ | 0.024 kg |
| Part3 | Wrist (gudgeon) pin, Ø33.8 × 82 mm, solid | 4 | Steel, 7850 kg/m³ | 0.574 kg |
| Part4 | Connecting-rod cap | 4 | Steel, 7850 kg/m³ | 0.635 kg |
| Part5 | Connecting-rod body | 4 | Steel, 7850 kg/m³ | 1.015 kg |
| Part6 | Crankshaft: 4 throws, 5 main journals, counterweights, flywheel flange | 1 | Steel, 7850 kg/m³ | 25.22 kg |

STEP files carry no material, so densities are assumed; volumes, centres of mass and inertias come from the CAD geometry ([`src/cad_properties.py`](src/cad_properties.py) re-measures them from the STEP files).

The assembly's mates implement the kinematic joints of the mechanism: a revolute joint between the crankshaft and ground about the z-axis, a revolute joint at each crank pin and each wrist pin, and a slider keeping each piston on its cylinder axis. The mechanism was verified by running the SolidWorks Motion study ([Section 7.2](#72-solidworks-motion-analysis)): the crankshaft turns in place and all four pistons follow.

**Files:** native SolidWorks files in [`cad/solidworks/`](cad/solidworks/), neutral STEP exports (each part plus the full assembly) in [`cad/step/`](cad/step/).

---

## 3. Frames and points of interest

### Global (inertial) frame

The analysis uses the SolidWorks assembly frame directly, so CAD, code and simulation share one set of coordinates:

- **Origin O** on the crankshaft's main axis
- **+z** along the crankshaft, toward the flywheel flange
- **+y** up the cylinder bores
- **+x** completes the right-handed set
- **Crank angle θ** measured from +y, positive counter-clockwise about +z (as seen looking from the flywheel end). The crank turns at constant ω.

The cylinders are phased by the crank layout: θ₁ = θ₄ = θ and θ₂ = θ₃ = θ + 180°.

### Points of interest

Four points are tracked on each cylinder. Each one was chosen because it represents a different kind of motion, so together they cover every case in the course's kinematics chapter:

| Point | Location | Motion | Attached frame | Why this point |
|---|---|---|---|---|
| **O** | Main-bearing axis | Fixed | Inertial frame {X, Y} | The reference for everything else; the only point with zero velocity and acceleration. |
| **A** | Crank-pin centre | Rotation about O | Rotating frame {e_r, e_θ}, turning with the crank at ω | Joins the rotating crank to the rod. Its motion is a pure circle, so it isolates the centripetal term −ω² r_A. It is also the reference point for the rod's relative motion. |
| **G** | Connecting-rod centre of mass | General plane motion | Body frame {e_t, e_n}, along and normal to the rod, turning at ω_AB | Newton's 2nd law applies at the centre of mass, so a_G is what the rod's inertia force needs. G also shows the most complex path (an oval). |
| **B** | Wrist-pin centre | Translation along y | Translating frame {x_B, y_B}, parallel to the global frame | The output of the mechanism: the piston motion. Its constraint (x_B = 0) is what closes the kinematic loop. |

![Paths of O, A, G and B](results/04_point_paths.png)

*A traces a circle, B a straight line, and G an oval in between: the rod's motion is a blend of A's rotation and B's translation. The four frames are drawn at θ = 55°.*

---

## 4. Kinematics derivation

The rotating crank has angular velocity ω k̂ and zero angular acceleration (constant speed). The rod's unknown angular velocity and acceleration are ω_AB k̂ and α_AB k̂. Let φ be the rod's tilt from the cylinder axis.

### 4.1 Position: loop closure

```math
\mathbf r_A = r\,(-\sin\theta,\ \cos\theta), \qquad \mathbf r_B = (0,\ y_B), \qquad |\mathbf r_B - \mathbf r_A| = l
```

Because B must stay on the cylinder axis (x_B = 0), the rod tilts by

```math
l\sin\varphi = r\sin\theta \quad\Longrightarrow\quad y_B = r\cos\theta + l\cos\varphi = r\cos\theta + \sqrt{l^2 - r^2\sin^2\theta}
```

### 4.2 Velocity: rigid-body transport equation

The crank pin rotates about the fixed point O:

```math
\mathbf v_A = \omega\hat{\mathbf k}\times\mathbf r_A = -r\omega\,(\cos\theta,\ \sin\theta)
```

A and B are two points on the same rigid rod, with r_B/A = l (sin φ, cos φ):

```math
\mathbf v_B = \mathbf v_A + \omega_{AB}\hat{\mathbf k}\times\mathbf r_{B/A}
```

The x-component must vanish (the piston cannot leave its bore). That one equation gives the rod's angular velocity, and the y-component gives the piston velocity:

```math
\omega_{AB} = -\frac{r\omega\cos\theta}{l\cos\varphi}, \qquad v_B = -r\omega\sin\theta + \omega_{AB}\,l\sin\varphi
```

### 4.3 Acceleration

With constant ω, the crank pin only has centripetal acceleration:

```math
\mathbf a_A = \omega\hat{\mathbf k}\times(\omega\hat{\mathbf k}\times\mathbf r_A) = -\omega^2\,\mathbf r_A
```

The transport equation for acceleration between A and B on the rod:

```math
\mathbf a_B = \mathbf a_A + \alpha_{AB}\hat{\mathbf k}\times\mathbf r_{B/A} + \omega_{AB}\hat{\mathbf k}\times(\omega_{AB}\hat{\mathbf k}\times\mathbf r_{B/A})
```

Again the x-component must vanish, which gives α_AB; the y-component gives the piston acceleration:

```math
\alpha_{AB} = \frac{r\omega^2\sin\theta - \omega_{AB}^2\,l\sin\varphi}{l\cos\varphi}, \qquad
a_B = -r\omega^2\cos\theta + \alpha_{AB}\,l\sin\varphi - \omega_{AB}^2\,l\cos\varphi
```

The three terms are the crank pin's centripetal acceleration, the rod's angular acceleration (tangential term) and the rod's own centripetal term.

### 4.4 Rod centre of mass

G lies on the line AB, a distance a_G = 45.0 mm from A, so with κ = a_G / l = 0.224:

```math
\mathbf r_G = (1-\kappa)\,\mathbf r_A + \kappa\,\mathbf r_B, \qquad
\mathbf v_G = (1-\kappa)\,\mathbf v_A + \kappa\,\mathbf v_B, \qquad
\mathbf a_G = (1-\kappa)\,\mathbf a_A + \kappa\,\mathbf a_B
```

### 4.5 Two independent derivations

[`src/kinematics.py`](src/kinematics.py) implements the analysis twice:

- **`vector_method()`** solves the transport equations above with explicit cross products, exactly as in class.
- **`slider_crank()`** differentiates the loop-closure equation l sin φ = r sin θ directly.

The two agree to 5 × 10⁻¹² (see [Section 8.2](#82-self-checks)).

### 4.6 What the connecting rod changes

Expanding y_B in powers of r/l gives the familiar approximation

```math
a_B \approx -r\omega^2\left(\cos\theta + \frac{r}{l}\cos 2\theta\right)
```

With an infinitely long rod only the first term survives and the piston moves in pure simple harmonic motion. The finite rod adds a **second-order** (2θ) term. That term makes the TDC peak larger than the BDC peak, rω²(1 + r/l) against rω²(1 − r/l), and moves the peak piston speed away from θ = 90°.

---

## 5. Kinetics: forces, torque and balance

This section goes beyond the kinematics requirement, using the kinematics above with the CAD mass properties.

### 5.1 Mass properties

| Body | Mass | Centre of mass | Moment of inertia (z) |
|---|---|---|---|
| Piston group (piston + 3 rings + pin) | 1.014 kg | on B | translates only |
| Connecting rod (body + cap) | 1.650 kg | 45.0 mm from A along AB | I_G = 1.211 × 10⁻² kg·m² |
| Crankshaft | 25.22 kg | on the axis (0.02 mm off) | I_O = 5.123 × 10⁻² kg·m² |

The rod's I_G was found with the parallel-axis theorem, combining the rod body and cap about their common centre of mass.

### 5.2 Shaking force and engine balance

Newton's 2nd law for the moving parts says the engine block must supply a net force

```math
\mathbf F = \sum m_i\,\mathbf a_{G,i} = \sum_{\text{cylinders}}\left(m_{\text{piston}}\,\mathbf a_B + m_{\text{rod}}\,\mathbf a_G\right)
```

and the mounts feel its reaction. The crankshaft contributes nothing because its centre of mass sits on its axis.

Splitting each rod into a mass at B, m_rod κ = 0.369 kg, and the rest at A gives a reciprocating mass of **m_rec = 1.383 kg** per cylinder. Because G lies on AB, this split reproduces the rod's centre-of-mass acceleration exactly, so it is exact for forces. With the crank-pin phases 0°, 180°, 180°, 0°:

- **First order cancels:** Σ cos θᵢ = cos θ − cos θ − cos θ + cos θ = 0. The crank-pin accelerations a_A also sum to zero.
- **Second order adds:** Σ cos 2θᵢ = 4 cos 2θ, because adding 180° to θ adds 360° to 2θ. So

```math
F_y \approx -4\,m_{\text{rec}}\,r\omega^2\,\frac{r}{l}\cos 2\theta
```

- **No rocking moments:** the crank is mirror-symmetric (z₁ + z₄ = z₂ + z₃), so the cylinders' forces produce no net pitch or yaw moment.
- **No horizontal force:** the rods' sideways forces cancel in pairs.

An inline-4 is therefore balanced at first order but leaves a vertical shaking force at **twice crank speed**. This is why some inline-4s use a pair of balance shafts.

### 5.3 Inertia torque, from work and energy

At constant ω, the crank must supply the power that changes the kinetic energy of the rods and pistons (gas pressure, friction and gravity ignored):

```math
T\,\omega = \frac{dE}{dt}, \qquad
E = \tfrac12 I_O\omega^2 + \sum\left(\tfrac12 m_{\text{piston}} v_B^2 + \tfrac12 m_{\text{rod}} |\mathbf v_G|^2 + \tfrac12 I_G\,\omega_{AB}^2\right)
```

```math
T = \frac{1}{\omega}\sum\left(m_{\text{piston}}\,v_B a_B + m_{\text{rod}}\,\mathbf v_G\cdot\mathbf a_G + I_G\,\omega_{AB}\,\alpha_{AB}\right)
```

Shifting a cylinder by 180° flips the sign of every odd harmonic, so odd-order torques cancel between the pairs and even-order torques add.

### 5.4 Rod angular momentum

The rod's angular momentum about its centre of mass is H_G = I_G ω_AB, and the Newton–Euler moment equation ΣM_G = I_G α_AB gives the moment the bearings at A and B must apply to make the rod swing.

---

## 6. Results

All results are at **3000 rpm (ω = 314.2 rad/s)**. Positions do not depend on speed; velocities scale with ω, and accelerations, forces and torques with ω².

| Quantity | Value |
|---|---|
| Mean piston speed | 8.8 m/s |
| Peak piston speed | 14.15 m/s at θ = 78.2° (not 90°) |
| Piston acceleration at TDC | −5292 m/s² (≈ 539 g) |
| Piston acceleration at BDC | +3393 m/s² |
| Maximum rod tilt φ | ±12.6° = asin(r/l) |
| Peak rod angular velocity ω_AB | 68.7 rad/s (at TDC and BDC) |
| Peak rod angular acceleration α_AB | 22,119 rad/s² (at θ = 90° and 270°) |
| Peak rod angular momentum H_G | 0.832 kg·m²/s |
| Peak moment about G, I_G α_AB | 268 N·m |
| Peak rod centre-of-mass acceleration | 4555 m/s² (at TDC) |
| Shaking force, one cylinder | −12.9 to +10.3 kN, once per revolution |
| Shaking force, whole engine | −5.25 to +5.38 kN, twice per revolution (100 Hz) |
| Second-order formula | ±5.25 kN (within 2.5% of the exact result) |
| Rocking moments | 0 |
| Inertia torque, one cylinder | ±160 N·m |
| Inertia torque, whole engine | ±525 N·m |

### Piston motion

![Piston kinematics](results/01_piston_kinematics.png)

The exact motion (blue) against an infinitely long rod (grey). The finite rod makes the piston spend longer near BDC than near TDC: the acceleration is −5292 m/s² at TDC but only +3393 m/s² at BDC, and the speed peaks at 78.2° rather than 90°.

### All four cylinders

![Cylinder phasing](results/02_cylinder_phasing.png)

Cylinders 1 & 4 and 2 & 3 move in exact opposition. Their accelerations are not mirror images, though (TDC peaks are larger than BDC peaks), and that mismatch is the source of the second-order shaking force.

### Connecting rod

![Connecting rod](results/03_connecting_rod.png)

The rod tilts up to ±12.6°. It swings fastest as the crank passes TDC and BDC (ω_AB = ∓68.7 rad/s) and accelerates hardest at 90° and 270°.

### Shaking force

![Shaking force](results/05_shaking_force.png)

One cylinder alone would shake the engine with up to 12.9 kN once per revolution. Across four cylinders the first-order part cancels, leaving 5.3 kN at twice crank speed, which matches the second-order formula within 2.5%. The small difference is the fourth- and higher-order terms.

### Inertia torque

![Inertia torque](results/06_inertia_torque.png)

The torque needed just to keep the reciprocating parts moving at constant speed. One cylinder's curve is lopsided (it contains odd harmonics); the engine total is a clean second-order wave of ±525 N·m, because the odd harmonics cancel between the pairs.

The full kinematics of cylinder 1 at 1° steps (positions, velocities and accelerations of A, G and B, plus the engine force and torque) are exported to [`results/cylinder1_kinematics.csv`](results/cylinder1_kinematics.csv).

---

## 7. Simulation

### 7.1 Python animation

[`src/animate.py`](src/animate.py) animates one revolution (top of this page) from the derived equations:

- **Left:** front view of cylinder 1 looking from the flywheel end, with the four frames drawn live: fixed at O (grey), rotating with the crank at A (blue), rotating with the rod at G (green) and translating with the piston at B (orange). The readout shows θ, v_B, a_B and ω_AB.
- **Top right:** side view of all four cylinders, showing the 1 & 4 / 2 & 3 phasing.
- **Bottom right:** piston height against crank angle, with a cursor at the current angle.

### 7.2 SolidWorks Motion Analysis

The CAD assembly was simulated independently in SolidWorks Motion:

| Setting | Value |
|---|---|
| Study type | Motion Analysis |
| Driver | Rotary motor on the crankshaft main journal, constant 60 RPM, counter-clockwise seen from the flywheel end |
| Duration | 1 s (exactly one revolution) |
| Frame rate | 360 frames/s (1° per frame) |
| Gravity, contact, springs | None (matching the Python model) |
| Starting position | θ = 0 (cylinder 1 at TDC) |
| Outputs | Wrist pin of cylinder 1: Y displacement, velocity, acceleration. Rod body of cylinder 1: Z angular velocity. |

60 RPM was used so that time maps directly to crank angle (θ = 360° × t) with only 360 frames. The exported CSVs are in [`data/solidworks/`](data/solidworks/).

---

## 8. Validation

### 8.1 Against SolidWorks Motion

![Validation against SolidWorks](results/07_solidworks_validation.png)

[`src/compare_solidworks.py`](src/compare_solidworks.py) runs the Python model at the same 60 rpm and compares it frame by frame:

| Quantity | Peak | Raw max difference | Lag-matched max difference |
|---|---|---|---|
| Wrist pin position y_B | 245.2 mm | 1 × 10⁻¹² mm (0.00%) | same |
| Wrist pin velocity v_B | 283 mm/s | 2.94 mm/s (1.04%) | 0.0044 mm/s (0.0016%) |
| Wrist pin acceleration a_B | 2117 mm/s² | 38.2 mm/s² (1.80%) | 0.081 mm/s² (0.0038%) |
| Rod angular velocity ω_AB | 1.374 rad/s | 0.012 rad/s (0.89%) | 1.7 × 10⁻⁵ rad/s (0.0012%) |

The positions agree to machine precision. The raw velocity and acceleration differences of 1–2% are not a modelling error. SolidWorks' exported velocity is the **backward difference** of consecutive frame positions, and its acceleration the backward difference of consecutive velocities (confirmed to 10⁻¹⁰ in the data), so they lag the exact values by ½ frame (0.5°) and 1 frame (1°). Evaluating the Python model at those lagged angles, every quantity agrees to better than 0.01%. The first three frames are excluded from the statistics: the differencing has no earlier frame to work from there, which produces one obvious outlier (a_B = −1373 mm/s² at 2°).

The sign of the rod's angular velocity (−78.7 deg/s at TDC) also confirms that the SolidWorks motor turns in the same direction as the model.

### 8.2 Self-checks

[`src/check_kinematics.py`](src/check_kinematics.py) runs 16 automated checks:

| # | Check | Result |
|---|---|---|
| 1–4 | Model positions match the SolidWorks assembly at θ = 0 (wrist pins at 245.20 / 157.20 mm, rod centres of mass at 89.03 / 1.03 mm) | exact to 0.01 mm |
| 5 | Stroke equals 2r | 88.0000 mm |
| 6 | Vector (transport) method equals closed form | 5 × 10⁻¹² |
| 7–10 | v_B, a_B, ω_AB and a_G equal finite differences of position | < 3 × 10⁻¹⁰ relative |
| 11 | Inertia torque × ω equals dE/dt | 7 × 10⁻¹⁰ relative |
| 12 | No net work per revolution (∮T dθ = 0) | 0 |
| 13 | First-order terms cancel across the four cylinders | 2 × 10⁻¹⁵ |
| 14 | Net horizontal force is zero | 1 × 10⁻¹¹ N |
| 15 | No rocking moments | 5 × 10⁻¹³ N·m |
| 16 | Vertical force matches the second-order formula | within 2.5% |

---

## 9. Repository structure

```
DynamicsBonusProject/
├── README.md                      this report
├── requirements.txt
├── cad/
│   ├── solidworks/                native SolidWorks assembly (Assem1.SLDASM) + Part1–Part6
│   ├── step/                      STEP exports: Part1–Part6.step, I4_Engine.step (assembly)
│   └── images/                    screenshots
├── data/
│   └── solidworks/                Motion Analysis exports (CSV)
├── src/
│   ├── engine_params.py           geometry and mass properties from the CAD
│   ├── kinematics.py              slider-crank kinematics (two methods) + kinetics
│   ├── check_kinematics.py        16 self-checks
│   ├── make_plots.py              figures 01–06 and the kinematics CSV
│   ├── animate.py                 the animated GIF
│   ├── compare_solidworks.py      validation against SolidWorks (figure 07)
│   ├── plot_style.py              shared colours and plot style
│   └── cad_properties.py          optional: re-measure part properties from STEP
└── results/
    ├── 01_piston_kinematics.png … 07_solidworks_validation.png
    ├── engine_animation.gif
    ├── cylinder1_kinematics.csv
    └── solidworks_validation.txt
```

---

## 10. How to run

Requires Python 3.10+.

```bash
pip install -r requirements.txt
cd src
python check_kinematics.py      # 16 checks, should print "16/16 checks passed"
python make_plots.py            # figures 01–06 + results/cylinder1_kinematics.csv
python animate.py               # results/engine_animation.gif
python compare_solidworks.py    # figure 07 + results/solidworks_validation.txt
```

Optional, to re-measure the part properties from the STEP files:

```bash
pip install cadquery-ocp
python cad_properties.py ../cad/step
```

To change the operating speed, edit `rpm` in [`src/engine_params.py`](src/engine_params.py) and re-run.

---

## 11. Assumptions and limitations

- **Rigid bodies, ideal joints.** No elastic deformation, no clearances in the pins or bearings.
- **Constant crank speed.** α_crank = 0, as if the flywheel were infinitely heavy. In a real engine ω fluctuates slightly within each revolution.
- **Planar motion.** Each cylinder moves in its own x–y plane; the crank axis is z.
- **Inertia loads only.** Forces and torques include only the inertia of the moving parts. Gas pressure, friction and gravity are ignored. Gravity is negligible here: about 10 N per piston group against inertia forces in the kilonewtons.
- **Assumed materials.** STEP files carry no material, so densities are assumed (Section 2). The CAD wrist pin is solid, while real pins are usually hollow, so the reciprocating mass and every force are somewhat higher than in a production engine.
- **No block or cylinder head** in the CAD; the cylinder bores are implied by the piston's slider constraint.

---

## 12. References and credits

- J. H. Williams Jr., *Fundamentals of Applied Dynamics*, Wiley, 1996. Sections used: 3-3 to 3-5 (plane kinematics of rigid bodies, rotating and intermediate frames), 4-3 (torque and angular momentum), 5-4.2 (degrees of freedom and holonomic constraints), 6-2.3 (Newton–Euler equations), 6-3 (inertia properties and the parallel-axes theorem).
- S. Prakash, "Four Cylinder Engine on Solidworks," GrabCAD Community Library, 2022. https://grabcad.com/library/four-cylinder-engine-on-solidworks-1
- Tools: SolidWorks 2025 (Student Edition) with SOLIDWORKS Motion; Python with NumPy and Matplotlib; cadquery-ocp (optional) for reading STEP files.

---

## 13. AI acknowledgment

AI tools were used throughout this project, as the assignment encourages.

**Tool:** Claude (Claude Opus 5.5) by Anthropic, used through the Claude app in December 2026, with access to my uploaded CAD files and data and to a Python workspace.

### My role

I set the direction and made the high-level decisions: the system (a piston engine, focused on piston motion and crankshaft rotation), the CAD model (the four-cylinder GrabCAD assembly), the scope (all four cylinders, which led to the engine-balance analysis), and the validation approach (an independent SolidWorks Motion Analysis, which I set up and ran). I directed Claude through each stage of the work and reviewed its output.

### How I prompted the AI

1. **Planning:** gave Claude the full assignment and my chosen system, and asked for a plan covering the points of interest, the analysis and the deliverables.
2. **CAD:** provided the CAD files and had Claude extract the geometry, mass properties and cylinder phasing needed for the analysis.
3. **Code:** directed Claude to write the Python kinematics and kinetics model, the plots and the animation, built on the extracted CAD data.
4. **Validation:** supplied my SolidWorks Motion Analysis exports and had Claude compare them with the Python model.
5. **Report:** had Claude draft this README against the assignment guidelines, then edited it and added the author, course and CAD source details.

### What the AI produced

- The extraction of dimensions and mass properties from the STEP files.
- The Python code in [`src/`](src/), including the self-checks.
- The comparison between the Python model and my SolidWorks results.
- The first draft of this README.

I reviewed the derivation, code and results against the methods taught in the course, and I am responsible for the content of this report, including any errors.

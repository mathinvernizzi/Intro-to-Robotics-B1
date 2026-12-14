# US-Cut 6 — 6-DOF ultrasonic-knife cutting arm

Final project for **Introduction to Robotics (ME4609301 + tutorial ME4607301)**, NTUST,
Prof. Shuhao Liang (梁書豪).

**Team:** _<name — student ID>_, _<name — student ID>_

US-Cut 6 is a 6-DOF articulated arm with a spherical wrist. It holds an ultrasonic knife
tilted 30° and makes straight 200 mm cuts at 20 mm/s anywhere in a 250 × 300 mm cut area. We
designed it from scratch with the course methods: Craig's *Introduction to Robotics* and the
modified DH convention. The links are designed in SolidWorks, and the robot is simulated under
physics in **Isaac Sim 6.0.1**.

![US-Cut 6 v1 in Isaac Sim](results/isaac_v1_links.jpg)

> **AI disclosure.** The code in this repository (analysis scripts, SolidWorks macro generator,
> URDF generator, Isaac Sim scripts) and this README were developed with an AI assistant
> (Claude, by Anthropic). We set the task, the requirements and the design choices, checked
> every result against independent methods (`calc/verify.py`, the Isaac Sim comparison) and
> are responsible for the content. The course example scripts (`class_scripts/`) are not
> part of this repository.

---

## Status (2026-12-14)

| Part | Content | Status |
|---|---|---|
| 1 | Task definition, requirements R1–R9 | ✅ done |
| 2 | Kinematics: DH table, FK, closed-form IK, workspace (L2–L5) | ✅ done |
| 3 | Differential kinematics: Jacobian, singularities, manipulability (L6) | ✅ done |
| 4 | Statics and dynamics: Newton-Euler, actuator sizing (L7, L10) | ✅ done |
| 5 | Trajectory of the cut task (L8) | ✅ done |
| 6 | Control: PD, gravity compensation, accuracy budget (L9) | ✅ done, gravity compensation confirmed in Isaac Sim |
| 7 | CAD: link design in SolidWorks, mass properties into the model | ✅ links done · ⏳ assembly with mates pending |
| 8 | Isaac Sim: URDF → USD, cut under physics, torques vs Newton-Euler | ✅ done |
| 9 | Verification matrix (L10) | ✅ 9/9 pass after the R1 revision (below) |
| 10 | Final report and presentation | ⏳ to do |

## Requirements and verification (Lesson 10)

![verification matrix](results/verification.png)

| Req. | Requirement | Measured | Target | Status | Lesson | Script |
|---|---|---|---|---|---|---|
| R1 | Workspace: whole 250×300 mm cut area reachable with the 30° knife tilt | 100 % covered | 100 % | **PASS** | L5, L10 | `workspace.py` |
| R2 | No singularity along the task (\|c₃\|, \|s₅\| ≥ sin 15°; wrist ≥ 5 cm off J1) | min factor ratio 1.93 | ≥ 1 | **PASS** | L6 | `manipulability.py` |
| R3 | Static: 1 kg payload + 20 N anywhere, ×1.5 ≤ reducer limit for average torque | min margin ×1.20 (J3) | ≥ 1 | **PASS** | L7, L10 | `actuators.py` |
| R4 | Cut path: peak ≤ repeated-peak limit, average ≤ average-torque limit | max load ratio 0.14 | ≤ 1 | **PASS** | L7, L10 | `actuators.py` |
| R5 | Cut speed 20 mm/s within 5 % | max deviation 0.00 % | ≤ 5 % | **PASS** | L8 | `trajectory.py` |
| R6 | Joint speeds ≤ 3 rad/s | max 0.64 rad/s | ≤ 3 | **PASS** | L8 | `manipulability.py` |
| R7 | Joint limits never closer than 5° | min margin 30.5° | ≥ 5° | **PASS** | L4, L5 | `manipulability.py` |
| R8 | Tip accuracy during the cut ≤ 0.5 mm (gravity comp. + integral) | 0.418 mm (PD only: 1.29 mm) | ≤ 0.5 mm | **PASS** | L7, L9 | `gravity_comp.py` |
| R9 | Model validity: Isaac Sim torques = hand-derived Newton-Euler | RMS difference 0.08 % | ≤ 1 % | **PASS** | L7 | `compare_torques.py` |

**Design revision (R1).** The first task spec had a 300 × 300 mm cut area, 0.30–0.60 m in front
of the base. The verification matrix found only 95.3 % of it reachable: with the knife tilted 30°,
the wrist centre for the far corner is 0.667–0.687 m from the shoulder, more than
a₂ + d₄ = 0.650 m. The design study in `workspace.py` compared three fixes on that original area:

| Option | Coverage | Effect on the other requirements |
|---|---|---|
| none (a₂ = 0.350 m, area 0.30–0.60 m) | 95.3 % | — |
| a₂ = 0.370 / 0.380 / 0.400 m | 97.6 / 98.8 / 100 % | at 0.40 m: R8 fails (0.506 mm, longer lever on the reducer flex), J2 margin ×1.50 → ×1.38; link 2 must be redesigned |
| move the area 20 / 40 / 50 mm closer | 97.6 / 99.4 / 100 % | at 50 mm: all pass; changes the workcell layout and the cut line |
| **reduce the far edge to 0.58 / 0.56 / 0.55 m** | 97.6 / 99.4 / **100 %** | **chosen**: all pass, robot and cut line unchanged |

We reduced the cut area to **250 × 300 mm (x₀ 0.30–0.55 m)**. The robot, the CAD, the URDF and the
cut at x₀ = 0.45 m stay as they are, so the Isaac Sim results remain valid.

**Reducer data (R3, R4, R8).** The first sizing used catalogue-order torques and stiffnesses from
the partner's report, which left J3 at ×1.08 and the accuracy budget at 2 % margin. The reducers are
now Harmonic Drive CSF, ratio 100, with the manufacturer's rating table and torsional-stiffness curve
([CSF/CSG catalogue](https://www.harmonicdrive.net/_hd/content/documents/csf-csg.pdf)), checked with
the catalogue's own selection rules (see Actuator sizing). With the real data J3 has ×1.20 margin
and the accuracy budget 16 %. If more margin is wanted at J3, the CSG-20 (same size, higher
torque: limit for average torque 64 N·m instead of 49) gives ×1.57.

## Robot (modified DH, Craig 3.4)

| i | α(i-1) | a(i-1) [m] | d(i) [m] | θ limits |
|---|---|---|---|---|
| 1 | 0° | 0 | 0 | ±170° |
| 2 | −90° | 0 | 0 | −150° … +10° |
| 3 | 0° | 0.350 | 0 | −90° … +180° |
| 4 | −90° | 0 | 0.300 | ±180° |
| 5 | +90° | 0 | 0 | ±120° |
| 6 | −90° | 0 | 0 | ±360° |

{0} is 0.300 m above {B}. The knife tip is 0.2945 m along z₆. The URDF link frames are exactly
Craig's frames {i}, so Isaac's joint angles equal θᵢ with no offsets.

## Course lessons → scripts

| Lesson | Topic | Where it is used | Script |
|---|---|---|---|
| L2 | Rotations, Euler angles | knife orientation (30° tilt), YZY wrist Euler angles for IK | `calc/kinematics.py` |
| L3 | Homogeneous transforms | frame chain {B}→{0}→…→{6}→{T} | `calc/kinematics.py` |
| L4 | Forward kinematics, modified DH | `mdh()` building block (same as the class script), FK | `calc/kinematics.py` |
| L5 | Inverse kinematics, workspace | closed-form Pieper IK (8 branches), workspace sampling with limits, cut-area coverage, damped-least-squares IK cross-check | `calc/kinematics.py`, `calc/workspace.py` |
| L6 | Jacobian, singularities, manipulability | J by velocity propagation, det J, σ(J), Yoshikawa w along the cut | `calc/jacobian.py`, `calc/manipulability.py` |
| L7 | Statics and dynamics | Jᵀ F, recursive Newton-Euler, M(q), G(q), torque check | `calc/dynamics.py`, `calc/actuators.py`, `calc/compare_torques.py` |
| L8 | Trajectories | straight-line cut at constant speed + cubic approach, q(t) by IK | `calc/trajectory.py` |
| L9 | Control | PD tracking error, gravity compensation, integral action | `calc/gravity_comp.py`, `sim/run_cut_gui.py` |
| L10 | Design process | requirements, design study, actuator sizing, verification matrix | `calc/workspace.py`, `calc/actuators.py`, `calc/verification.py` |

## Results

### Workspace (L5)

![workspace and cut-area coverage](results/workspace.png)

- Maximum reach 0.944 m. Cut-area coverage 100 % of the 250 × 300 mm area with the 30° tilt
  (95.3 % of the original 300 × 300 mm area, see R1).
- The damped-least-squares IK (λ = 0.05, from the class script) converges to the closed-form
  solution to about 1e-8°.

### Jacobian along the cut (L6)

![singular values and manipulability along the cut](results/jacobian_along_cut.png)

- σ_min(J_v) = 0.321 m/rad, condition number ≤ 2.0, Yoshikawa w = 0.107–0.112 along the cut.
- Distance to the three singularities of det J = a₂d₄c₃(a₂c₂ − d₄s₂₃)(−s₅):
  |c₃| ≥ 0.50, shoulder factor ≥ 0.175 m, |s₅| ≥ 0.87.

### Actuator sizing (L7, L10)

![static and dynamic torques vs allowable](results/actuators.png)

Harmonic Drive CSF reducers, ratio 100: CSF-25 / 32 / 20 / 17 / 17 / 11 (ratings from the
manufacturer's catalogue). Sizing follows the catalogue's selection rules:

- **R3, holding:** the worst static case over 6000 random poses + a q₂/q₃ grid (1 kg payload, 20 N
  in the worst direction) × 1.5 must stay under the *limit for average torque*, because the arm
  may hold that load for a long time.
- **R4, cut path:** the peak must stay under the *limit for repeated peak torque*, and the average
  load torque T_av = (Σ|n|t|T|³ / Σ|n|t)^⅓ under the *limit for average torque*.

| Joint | Reducer | 1.5 × static worst [N·m] | Limit for avg. torque [N·m] | Margin | Limit for rep. peak [N·m] | Path peak [N·m] |
|---|---|---|---|---|---|---|
| J1 | CSF-25-100 | 29.0 | 108 | ×3.72 | 157 | 9.1 |
| J2 | CSF-32-100 | 91.4 | 216 | ×2.36 | 333 | 24.0 |
| J3 | CSF-20-100 | 40.7 | 49 | **×1.20** | 82 | 10.8 |
| J4 | CSF-17-100 | 15.3 | 39 | ×2.56 | 54 | 3.7 |
| J5 | CSF-17-100 | 15.2 | 39 | ×2.56 | 54 | 2.7 |
| J6 | CSF-11-100 | 0.7 | 8.9 | ×12.1 | 11 | 0 |

### Control and accuracy (L9)

![accuracy budget](results/accuracy.png)

| Controller (20 N cut force) | Servo error | + reducers (cut force) | + gravity wind-up | + links | Total | ≤ 0.5 mm |
|---|---|---|---|---|---|---|
| PD only | 0.875 mm | 0.288 | 0.040 | 0.086 | 1.290 mm | ✗ |
| PD + gravity compensation | 0.511 mm | 0.288 | 0.040 | 0.086 | 0.927 mm | ✗ |
| PD + gravity comp. + integral | 0.003 mm | 0.288 | 0.040 | 0.086 | **0.418 mm** | ✓ |

Reducer deflection uses each CSF reducer's catalogue stiffness curve (three slopes K₁, K₂, K₃
over the torque range) at the torque it already carries. The reducers also wind up 0.32 mm under the
arm's own weight; that sag is almost constant along the cut (an offset removed when the tool is
touched off on the workpiece), and only its 0.04 mm change along the path counts as error.

The servo-error model e = K_p⁻¹(τ_needed − τ_ff) was checked against two Isaac Sim runs of the cut
(no contact, so no cut force in the sim):

| Controller | Model: tip error during the cut | Isaac Sim: tip error during the cut |
|---|---|---|
| PD only (`sim_log.csv`) | 0.652 mm mean | 0.659 mm mean |
| PD + gravity compensation (`sim_log_gc.csv`) | 0.003 mm max | 0.005 mm max (0.002 mm mean) |

Sending G(q) from our Newton-Euler code as a feed-forward torque removes 99.7 % of the servo
error in the simulation, as the model predicts. In that run Isaac's joint torques still match
Newton-Euler within 0.04 % RMS. To run it: `USCUT_GRAVITY_COMP = True` in the Script Editor
before the `exec` line.

### Isaac Sim vs Newton-Euler (L7)

![torque comparison](results/torque_comparison.png)

| Check | Result |
|---|---|
| Masses/COMs in Isaac vs `cad/link_massprops.json` | identical |
| Torques, Isaac vs Newton-Euler, RMS difference | 0.014 N·m on τ₂ (RMS τ₂ = 20.4 N·m) |
| Largest single torque difference | 0.07 N·m |
| Tool-tip FK at rest | 0.0005 mm |
| Tip error from drive sag during the cut (PD only) | 0.66 mm mean |

### Checks of the hand derivations (`calc/verify.py`, 9/9 pass)

| Check | Result |
|---|---|
| IK → FK round trip, all 8 solutions, 200 random poses | max error 6e-16 m |
| IK recovers the original q | 200/200 |
| Jacobian (velocity propagation) vs finite-difference FK | max error 5e-7 |
| Partner's det J = a₂d₄c₃(a₂c₂ − d₄s₂₃)(−s₅) | **confirmed** (rel. error 4e-15) |
| RNE gravity torque vs ∂U/∂q (Lagrange) | max error 5e-9 N·m |
| ½q̇ᵀMq̇ vs Σ(½mv² + ½ωᵀIω) | rel. error 1e-7 |
| M(q) symmetric, positive definite | yes |
| RNE with tip force vs JᵀF (Craig 5.105) | max error 9e-15 N·m |
| URDF chain FK vs DH FK (tool tip) | max error < 1e-6 |

## Link design (v1, SolidWorks)

![links posed by the DH forward kinematics](results/cad_v1_assembly.png)

Each link is modelled in its own Craig frame {i}, so the CAD, the URDF meshes and the mass
properties need no offsets. The design uses:

- Aluminium 6061 hubs on the joint axes.
- A Ø70×4 upper-arm tube and a Ø56×3 forearm tube.
- Fork (clevis) joints at J2, J3 and J5.
- Thin-wall harmonic-drive housings.
- An ISO 9409-1-50 flange, with the knife held in a split sleeve.

| Link | Al structure [kg] | + actuator / tool [kg] | Total [kg] |
|---|---|---|---|
| 1 shoulder turret | 2.81 | J2 HD-32 2.40 | 5.21 |
| 2 upper arm | 3.38 | J3 HD-20 1.10 | 4.48 |
| 3 forearm | 1.19 | J4 HD-17 0.75 | 1.94 |
| 4 wrist roll | 0.53 | J5 HD-17 0.70 | 1.22 |
| 5 wrist pitch | 0.46 | J6 HD-11 0.30 | 0.76 |
| 6 flange + knife | 0.08 | knife + grip 0.36 | 0.44 |
| **moving total** | | | **14.07** |

```
cad/sw_links.py     link geometry (primitives in the DH frames) -> cad/sw/build_links.bas (VBA)
SolidWorks          Tools > Macro > New, paste build_links.bas, run main
                    -> cad/sw/*.SLDPRT, *.STEP + mass properties in cad/sw/build_log.txt
cad/import_sw.py    checks each part's bounding box, moves the STL back into the link frame,
                    adds actuator point masses + knife (parallel-axis theorem, Craig 6.25)
                    -> cad/link_massprops.json, model/meshes/*.stl
```

## Pipeline

```
calc/params.py ─┬─> kinematics.py  jacobian.py  dynamics.py  verify.py
 (single source │
  of numbers)   ├─> trajectory.py ──> results/trajectory.csv
                ├─> workspace.py  manipulability.py  actuators.py  gravity_comp.py
                │        └──────────────> verification.py ──> results/verification.*
                ├─> model/gen_urdf.py ──> model/uscut6_v1.urdf (same inertias, CAD meshes)
                └─> sim/run_cut_gui.py (Isaac Sim) ──> results/sim_log.csv
                         └──> calc/compare_torques.py
```

Changing a number in `params.py` and re-running the steps below updates everything, so the hand
calculations and the simulation model cannot drift apart.

## How to run

Python 3 with numpy and matplotlib:

```bash
cd calc
python verify.py          # 9/9 checks must pass
python trajectory.py      # cut task -> results/trajectory.csv
python plots.py           # joint_trajectory.png, torques_rne.png, stick_figure.png
python workspace.py       # L5: workspace, cut-area coverage, design study, DLS IK
python manipulability.py  # L6: singular values, w, singularity distances along the cut
python actuators.py       # L7/L10: static + dynamic torques vs reducer ratings
python gravity_comp.py    # L9: tracking error, gravity compensation, accuracy budget
python verification.py    # L10: requirements -> verification matrix (reads the JSONs above)
cd ../model
python gen_urdf.py        # model/uscut6_v1.urdf
```

Isaac Sim 6.0.1, inside the open app: **Window → Script Editor**, then run

```python
exec(open(r"C:\Users\matul\Documents\ROBOTICS_PROJECT\uscut6-robot\sim\run_cut_gui.py").read())
```

The script converts the URDF to USD (`model/usd/`, regenerated each run). It plays the
trajectory under physics with position drives and writes `results/sim_log.csv` (joint angles,
measured torques, tool-tip pose). Then run `python calc/compare_torques.py`.

To add gravity compensation (Newton-Euler G(q) sent as joint effort), run
`USCUT_GRAVITY_COMP = True` in the Script Editor first. That run writes
`results/sim_log_gc.csv`.

## Assumptions to confirm

1. Motors are outside the scope of this project: each joint is simulated as an ideal drive whose
   torque is capped at its reducer's repeated-peak limit (Harmonic Drive CSF, ratio 100:
   157 / 333 / 82 / 54 / 54 / 11 N·m), which is also the URDF effort limit. The actuator masses
   in the dynamics are the partner's estimates.
2. The knife tip trails the motion by 30°, and the blade lies in the cut plane.
3. The workpiece surface is at z₀ = −0.10 m. The cut area is x₀ 0.30–0.55 m, y₀ ±0.15 m.
4. The cut force is a 20 N step opposing the motion, at the tip, during the cut only.
5. In the sim the workpiece is visual only (no contact), so the torque check is free motion.

## Progress log

- **2026-11-30** — v0 prototype: parameter file, FK/IK/Jacobian/Newton-Euler with 9 passing
  checks, cut trajectory + inverse-dynamics torques, URDF from the DH table, Isaac Sim script.
- **2026-11-30** — Ported the sim to the Isaac Sim 6.0.1 URDF importer. First physics run:
  torques match Newton-Euler (RMS diff 0.013 N·m on τ₂). Found 0.71 mm drive sag during the cut.
- **2026-12-01** — v1 links designed in SolidWorks from code. Mass properties + meshes imported,
  URDF `uscut6_v1.urdf` with CAD meshes, 14.1 kg moving. Isaac still matches (0.014 N·m RMS).
- **2026-12-06** — Lesson 5/6/9/10 analyses: workspace + design study, manipulability along the
  cut, actuator sizing, gravity compensation and accuracy budget (validated against the Isaac
  run), requirements R1–R9 and the verification matrix. Added the gravity-compensation option
  to the Isaac script. Found that R1 (cut-area coverage) needs a design revision.
- **2026-12-14** — R1 revision: compared a longer upper arm, moving the cut area and reducing
  it. Reduced the cut area to 250 × 300 mm (x₀ 0.30–0.55 m); the verification matrix now passes 9/9.
- **2026-12-14** — Replaced the catalogue-order reducer data with Harmonic Drive CSF datasheet values
  and selection rules, and used the stiffness curve in the accuracy budget: J3 margin ×1.08 → ×1.20,
  accuracy 0.490 → 0.418 mm.
- **2026-12-14** — Ran the cut in Isaac Sim with gravity compensation: tip error during the cut
  0.005 mm max (0.66 mm with PD only), matching the model's 0.003 mm.
- **2026-12-14** — Motors left out of scope: the simulated joint drives are capped at the reducers'
  repeated-peak torques (URDF effort limits updated). The Isaac runs never exceed 24 N·m, so they
  stay valid.

## Next steps

1. SolidWorks assembly with mates; workpiece with contact in Isaac (to apply the cut force in the sim).
2. Demo video, final report and presentation.

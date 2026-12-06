"""
US-Cut 6 -- single source of truth for every number the robot uses.

Everything else (FK, IK, Jacobian, dynamics, URDF generator, sim script)
imports from here, so the hand calculations and the Isaac Sim model can
never drift apart.

Notation: Craig, "Introduction to Robotics", modified DH (Sec. 3.4).
    T_{i-1}^{i} = RotX(alpha_{i-1}) * TransX(a_{i-1}) * RotZ(theta_i) * TransZ(d_i)

STATUS: v1. Geometry is the partner's draft DH table. Link mass properties
come from the SolidWorks parts (cad/sw_links.py -> SolidWorks -> cad/import_sw.py)
plus catalogue actuator masses; if that file is missing, placeholder cylinders
are used.
"""
import numpy as np

DEG = np.pi / 180.0

# ---------------------------------------------------------------- geometry
A2 = 0.350          # a_2  [m]  upper arm length (row i=3, column a_{i-1})
D4 = 0.300          # d_4  [m]  forearm length   (row i=4)
BASE_H = 0.300      # {0} is BASE_H above {B}
Z_TCP = 0.2945      # knife tip is Z_TCP along z_6 from {6}

# Modified DH table, one row per joint i = 1..6:  (alpha_{i-1}, a_{i-1}, d_i)
DH = np.array([
    #  alpha_{i-1}   a_{i-1}  d_i
    [   0.0 * DEG,   0.0,     0.0 ],   # 1
    [ -90.0 * DEG,   0.0,     0.0 ],   # 2
    [   0.0 * DEG,   A2,      0.0 ],   # 3
    [ -90.0 * DEG,   0.0,     D4  ],   # 4
    [  90.0 * DEG,   0.0,     0.0 ],   # 5
    [ -90.0 * DEG,   0.0,     0.0 ],   # 6
])

# Joint limits [rad]
Q_MIN = np.array([-170, -150,  -90, -180, -120, -360]) * DEG
Q_MAX = np.array([ 170,   10,  180,  180,  120,  360]) * DEG

# A "home" pose that is inside the limits and away from singularities
Q_HOME = np.array([0, -60, 60, 0, 60, 0]) * DEG

N = 6
G = 9.81            # gravity, acting along -z_0 (z_0 points up)

# ---------------------------------------------------------- mass properties
# Each link body is modelled as a uniform solid cylinder between two points
# expressed in that link's own frame {i}. Same cylinders are written into
# the URDF, so Isaac Sim and the Newton-Euler code use identical inertia.
#   (start_xyz, end_xyz, radius, mass)
LINK_BODIES = [
    ((0, 0, -0.07),  (0, 0, 0.07),    0.070, 3.50),  # 1 shoulder housing
    ((0, 0, 0.0),    (A2, 0, 0),      0.040, 3.50),  # 2 upper arm (+ J3 motor)
    ((0, 0, 0.0),    (0, D4, 0),      0.035, 2.50),  # 3 forearm
    ((0, 0, -0.08),  (0, 0, 0.02),    0.035, 1.00),  # 4 wrist roll
    ((0, 0, -0.03),  (0, 0, 0.03),    0.030, 0.70),  # 5 wrist pitch
    ((0, 0, 0.0),    (0, 0, Z_TCP),   0.020, 0.56),  # 6 flange + knife + grip
]

# Fixed pedestal (not moving, only for the URDF / visuals)
BASE_BODY = ((0, 0, 0.0), (0, 0, BASE_H - 0.07), 0.090, 8.0)


def _cylinder_inertia(p0, p1, r, m):
    """COM and inertia tensor (about COM, axes of the link frame)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    axis = p1 - p0
    L = np.linalg.norm(axis)
    com = 0.5 * (p0 + p1)
    Ia = 0.5 * m * r**2                       # about the cylinder axis
    It = m * (3 * r**2 + L**2) / 12.0         # transverse
    u = axis / L
    I = It * np.eye(3) + (Ia - It) * np.outer(u, u)
    return com, I


MASS = np.array([b[3] for b in LINK_BODIES])
COM = np.zeros((N, 3))          # ^iP_{Ci}
INERTIA = np.zeros((N, 3, 3))   # ^{Ci}I_i  (aligned with {i})
for _i, (_p0, _p1, _r, _m) in enumerate(LINK_BODIES):
    COM[_i], INERTIA[_i] = _cylinder_inertia(_p0, _p1, _r, _m)

# v1: mass properties from the SolidWorks links (cad/import_sw.py) override the
# placeholder cylinders above. The cylinders are still used as URDF collisions.
import json as _json
import os as _os
_MP = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "cad", "link_massprops.json")
MASS_SOURCE = "placeholder cylinders"
BASE_MASSPROPS = None
if _os.path.exists(_MP):
    with open(_MP) as _fh:
        _d = _json.load(_fh)
    for _i in range(N):
        _l = _d[f"link{_i + 1}"]
        MASS[_i] = _l["mass"]
        COM[_i] = _l["com"]
        INERTIA[_i] = np.array(_l["inertia"])
    BASE_MASSPROPS = _d["base"]
    MASS_SOURCE = "SolidWorks CAD (cad/link_massprops.json)"

# ------------------------------------------------------------------- task
# 200 mm straight cut at 20 mm/s, knife tilted 30 deg, inside the
# 300 x 300 mm cut area that is 0.30-0.60 m in front of the base.
CUT_LENGTH = 0.200      # m
CUT_SPEED = 0.020       # m/s
CUT_TILT = 30.0 * DEG   # tool axis tilted from vertical, leaning along cut
CUT_X = 0.45            # m, centre line of the cut (in {0})
CUT_Z = -0.10           # m, workpiece surface height in {0}  (TUNE)
CUT_FORCE = 20.0        # N, design tip force (opposes the cut direction)

# Drive gains used in Isaac Sim (position drives). Stiff on purpose so the
# tracking error is small and the measured torque ~= the inverse-dynamics one.
DRIVE_KP = np.array([2.0e4, 2.0e4, 1.5e4, 5.0e3, 5.0e3, 2.0e3])   # N*m/rad
DRIVE_KD = np.array([4.0e2, 4.0e2, 3.0e2, 1.0e2, 1.0e2, 4.0e1])   # N*m*s/rad
DRIVE_MAX_EFFORT = np.array([200, 200, 120, 40, 40, 20])         # N*m

JOINT_NAMES = [f"joint{i}" for i in range(1, N + 1)]

# ------------------------------------------------------------ requirements
# Lesson 10: task -> measurable requirements -> metrics (calc/verification.py)
PAYLOAD = 1.0             # kg design payload at the tool tip
SAFETY_FACTOR = 1.5       # applied to the worst-case static torque
TIP_ACCURACY = 0.5e-3     # m, allowed tip path error during the cut
SING_MIN_C3 = np.sin(15 * DEG)      # elbow: |cos q3| >= sin 15 deg
SING_MIN_S5 = np.sin(15 * DEG)      # wrist: |sin q5| >= sin 15 deg
SING_MIN_SHOULDER = 0.05            # m: wrist centre >= 5 cm off the J1 axis
JOINT_LIMIT_MARGIN = 5 * DEG        # stay this far from every joint limit
QD_MAX = 3.0                        # rad/s joint speed limit (URDF)
CUT_AREA = (0.30, 0.60, -0.15, 0.15)  # x_min, x_max, y_min, y_max in {0} [m]

# Harmonic-drive actuators (partner's report, catalogue-order values -- CONFIRM
# with the supplier): size, allowable torque [N*m], joint stiffness [N*m/rad]
REDUCERS = ["HD-25", "HD-32", "HD-20", "HD-17", "HD-17", "HD-11"]
TAU_ALLOW = np.array([72.0, 137.0, 44.0, 24.0, 24.0, 5.0])
K_JOINT = np.array([25835.0, 45456.0, 13477.0, 6729.0, 6729.0, 2015.0])
DT_SIM = 1.0 / 240.0      # trajectory / Isaac physics step [s]

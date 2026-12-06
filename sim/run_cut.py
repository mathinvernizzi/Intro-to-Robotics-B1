"""
Isaac Sim: load US-Cut 6, play the cut trajectory under PHYSICS with joint
position drives, and log the measured joint torques.

Run with Isaac Sim's own Python (Windows, from the Isaac Sim folder):
    python.bat C:\\Users\\matul\\Documents\\ROBOTICS_PROJECT\\uscut6-robot\\sim\\run_cut.py
    python.bat ...\\run_cut.py --headless          (no window, faster)
    python.bat ...\\run_cut.py --usd model\\uscut6_v0.usd   (skip URDF import)

Inputs : results/trajectory.csv     (from calc/trajectory.py)
         model/uscut6_v1.urdf        (from model/gen_urdf.py)
Output : results/sim_log.csv        (compare with calc/compare_torques.py)

STATUS: ported to the Isaac Sim 6.0.1 importer (URDFImporter -> USD). The GUI
version (run_cut_gui.py) is the one that has been run and validated.
"""
import argparse
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--urdf", default=os.path.join(ROOT, "model", "uscut6_v1.urdf"))
ap.add_argument("--usd", default=None, help="use an already-imported USD instead of the URDF")
ap.add_argument("--traj", default=os.path.join(ROOT, "results", "trajectory.csv"))
ap.add_argument("--out", default=os.path.join(ROOT, "results", "sim_log.csv"))
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402  (must come before other omni imports)
app = SimulationApp({"headless": args.headless})

import sys  # noqa: E402
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import UsdPhysics, PhysxSchema  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import VisualCuboid  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402

sys.path.insert(0, os.path.join(ROOT, "calc"))
from params import (JOINT_NAMES, DRIVE_KP, DRIVE_KD, DRIVE_MAX_EFFORT,  # noqa: E402
                    CUT_X, CUT_Z, BASE_H)

DT = 1.0 / 240.0


def import_urdf_to_usd(path):
    """Isaac Sim 6.x importer: URDF -> .usda on disk (model/usd/...). Returns the USD path."""
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    cfg = URDFImporterConfig(urdf_path=path, usd_path=os.path.join(ROOT, "model", "usd"),
                             merge_fixed_joints=False, fix_base=True, allow_self_collision=False,
                             joint_drive_type="force", joint_target_type="position")
    usd = URDFImporter(cfg).import_urdf()
    print("[run_cut] URDF converted to", usd)
    return usd


def find_articulation_root(stage):
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    raise RuntimeError("no ArticulationRootAPI prim found on the stage")


def zero_link_damping(stage):
    """PhysX gives links a small default linear/angular damping; zero it so the
    measured torques are comparable with the ideal Newton-Euler model."""
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            api.CreateLinearDampingAttr(0.0)
            api.CreateAngularDampingAttr(0.0)


# ---------------------------------------------------------------- scene
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1.0 / 60.0)
world.scene.add_default_ground_plane()

usd_path = os.path.abspath(args.usd) if args.usd else import_urdf_to_usd(os.path.abspath(args.urdf))
add_reference_to_stage(usd_path, "/World/uscut6")

stage = omni.usd.get_context().get_stage()
root = find_articulation_root(stage)
print("[run_cut] articulation root:", root)
zero_link_damping(stage)

# workpiece as a VISUAL box only (no contact) -> free-motion torque check.
top = BASE_H + CUT_Z
world.scene.add(VisualCuboid(prim_path="/World/workpiece", name="workpiece",
                             position=np.array([CUT_X, 0.0, top / 2]),
                             scale=np.array([0.30, 0.30, top]),
                             color=np.array([0.6, 0.7, 0.9])))

robot = world.scene.add(SingleArticulation(prim_path=root, name="uscut6"))
world.reset()

# map our joint order (joint1..6) to Isaac's DOF order
dof = list(robot.dof_names)
print("[run_cut] dof names:", dof)
idx = np.array([dof.index(n) for n in JOINT_NAMES])


def to_isaac(x):
    y = np.zeros(len(dof))
    y[idx] = x
    return y


ctrl = robot.get_articulation_controller()
ctrl.set_gains(kps=to_isaac(DRIVE_KP), kds=to_isaac(DRIVE_KD))
try:
    ctrl.set_max_efforts(to_isaac(DRIVE_MAX_EFFORT))
except Exception as e:  # noqa: BLE001
    print("[run_cut] set_max_efforts failed:", e)

# ---------------------------------------------------------------- trajectory
d = np.genfromtxt(args.traj, delimiter=",", names=True)
Q = np.column_stack([d[f"q{i}"] for i in range(1, 7)])
QD = np.column_stack([d[f"qd{i}"] for i in range(1, 7)])
n = len(Q)

robot.set_joint_positions(to_isaac(Q[0]))
robot.set_joint_velocities(np.zeros(len(dof)))
for _ in range(240):                       # settle 1 s at the start pose
    robot.apply_action(ArticulationAction(joint_positions=to_isaac(Q[0])))
    world.step(render=not args.headless)

log = np.zeros((n, 1 + 18))
for k in range(n):
    robot.apply_action(ArticulationAction(joint_positions=to_isaac(Q[k]),
                                          joint_velocities=to_isaac(QD[k])))
    world.step(render=not args.headless)
    q_meas = robot.get_joint_positions()[idx]
    tau_meas = robot.get_measured_joint_efforts()[idx]
    log[k] = np.hstack([k * DT, Q[k], q_meas, tau_meas])
    if k % 480 == 0:
        print(f"[run_cut] t={k*DT:5.2f}s  |q err|max={np.abs(q_meas-Q[k]).max():.2e} rad")

hdr = (["t"] + [f"q_cmd{i}" for i in range(1, 7)] + [f"q_meas{i}" for i in range(1, 7)]
       + [f"tau_meas{i}" for i in range(1, 7)])
np.savetxt(args.out, log, delimiter=",", header=",".join(hdr), comments="", fmt="%.8f")
print("[run_cut] wrote", args.out)

if not args.headless:                      # keep the window open to look around
    while app.is_running():
        world.step(render=True)
app.close()

"""
Same as run_cut.py, but runs INSIDE an already-open Isaac Sim window.

In Isaac Sim: Window > Script Editor, paste this one line and press Ctrl+Enter:

    exec(open(r"C:\\Users\\matul\\Documents\\ROBOTICS_PROJECT\\uscut6-robot\\sim\\run_cut_gui.py").read())

It opens a NEW stage (save your current scene first), imports the URDF,
plays the cut under physics with position drives, and writes
results/sim_log.csv when done. Progress is printed to the Console.
"""
import asyncio
import importlib
import os
import sys

import numpy as np
import omni.kit.app
import omni.usd
from pxr import UsdPhysics, PhysxSchema
from isaacsim.core.api import World
from isaacsim.core.api.objects import VisualCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction

ROOT = globals().get("USCUT_ROOT", r"C:\Users\matul\Documents\ROBOTICS_PROJECT\uscut6-robot")
sys.path.insert(0, os.path.join(ROOT, "calc"))
import params  # noqa: E402
importlib.reload(params)

DT = 1.0 / 240.0
URDF = os.path.join(ROOT, "model", "uscut6_v1.urdf")
TRAJ = os.path.join(ROOT, "results", "trajectory.csv")
# Lesson 9 option: set USCUT_GRAVITY_COMP = True before exec(...) to add the
# Newton-Euler gravity torque G(q_d) as a joint effort on top of the position drives.
GRAVITY_COMP = bool(globals().get("USCUT_GRAVITY_COMP", False))
OUT = os.path.join(ROOT, "results", "sim_log_gc.csv" if GRAVITY_COMP else "sim_log.csv")


LOGFILE = os.path.join(ROOT, "results", "sim_console.txt")


def _log(*a):
    msg = "[uscut6] " + " ".join(str(x) for x in a)
    print(msg)
    with open(LOGFILE, "a", encoding="utf-8") as fh:
        fh.write(msg + "\n")


def _import_urdf_to_usd(path):
    """Isaac Sim 6.x importer: URDF -> .usda on disk. Returns the USD path."""
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    cfg = URDFImporterConfig(
        urdf_path=path,
        usd_path=os.path.join(ROOT, "model", "usd"),
        merge_fixed_joints=False,      # keep the tcp frame
        fix_base=True,
        allow_self_collision=False,
        joint_drive_type="force",
        joint_target_type="position",
    )
    usd = URDFImporter(cfg).import_urdf()
    _log("URDF converted to", usd)
    return usd


def _find_root(stage):
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    raise RuntimeError("no ArticulationRootAPI prim found")


def _zero_link_damping(stage):
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            api.CreateLinearDampingAttr(0.0)
            api.CreateAngularDampingAttr(0.0)


async def _main():
    app = omni.kit.app.get_app()
    if World.instance() is not None:
        World.instance().clear_instance()
    usd_path = _import_urdf_to_usd(URDF)
    await omni.usd.get_context().new_stage_async()
    await app.next_update_async()

    world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1.0 / 60.0)
    await world.initialize_simulation_context_async()
    world.scene.add_default_ground_plane()
    from isaacsim.core.utils.stage import add_reference_to_stage
    add_reference_to_stage(usd_path, "/World/uscut6")
    await app.next_update_async()

    stage = omni.usd.get_context().get_stage()
    root = _find_root(stage)
    _log("articulation root:", root)
    _zero_link_damping(stage)
    tcp_path = None
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.MassAPI):
            m = UsdPhysics.MassAPI(prim)
            _log("mass", prim.GetPath(), m.GetMassAttr().Get(), "com", m.GetCenterOfMassAttr().Get(),
                 "diagI", m.GetDiagonalInertiaAttr().Get())
        if prim.GetName() == "tcp" and tcp_path is None:
            tcp_path = str(prim.GetPath())
    _log("tcp prim:", tcp_path)

    top = params.BASE_H + params.CUT_Z
    world.scene.add(VisualCuboid(prim_path="/World/workpiece", name="workpiece",
                                 position=np.array([params.CUT_X, 0.0, top / 2]),
                                 scale=np.array([0.30, 0.30, top]),
                                 color=np.array([0.6, 0.7, 0.9])))
    robot = world.scene.add(SingleArticulation(prim_path=root, name="uscut6"))
    from isaacsim.core.prims import SingleXFormPrim
    tcp = SingleXFormPrim(tcp_path) if tcp_path else None
    await world.reset_async()

    dof = list(robot.dof_names)
    _log("dof names:", dof)
    idx = np.array([dof.index(n) for n in params.JOINT_NAMES])

    def to_isaac(x):
        y = np.zeros(len(dof))
        y[idx] = x
        return y

    ctrl = robot.get_articulation_controller()
    ctrl.set_gains(kps=to_isaac(params.DRIVE_KP), kds=to_isaac(params.DRIVE_KD))
    try:
        ctrl.set_max_efforts(to_isaac(params.DRIVE_MAX_EFFORT))
    except Exception as e:  # noqa: BLE001
        _log("set_max_efforts failed:", e)

    d = np.genfromtxt(TRAJ, delimiter=",", names=True)
    Q = np.column_stack([d[f"q{i}"] for i in range(1, 7)])
    QD = np.column_stack([d[f"qd{i}"] for i in range(1, 7)])
    if GRAVITY_COMP:
        import dynamics
        importlib.reload(dynamics)
        GQ = np.array([dynamics.gravity(q) for q in Q])
        _log("gravity compensation ON (feed-forward G(q_d) from calc/dynamics.py)")
    else:
        GQ = np.zeros_like(Q)
    n = len(Q)
    robot.set_joint_positions(to_isaac(Q[0]))
    robot.set_joint_velocities(np.zeros(len(dof)))

    SETTLE = 240
    log = np.full((n, 26), np.nan)

    def efforts():
        try:
            return robot.get_measured_joint_efforts()
        except Exception:  # noqa: BLE001
            return robot._articulation_view.get_measured_joint_efforts()[0]
    st = {"k": -SETTLE}

    def on_step(step_size):
        k = st["k"]
        # state now = result of the command sent one step ago (k-1)
        if 1 <= k <= n:
            q_meas = robot.get_joint_positions()[idx]
            tau = np.asarray(efforts())[idx]
            if tcp is not None:
                p, o = tcp.get_world_pose()
            else:
                p, o = np.full(3, np.nan), np.full(4, np.nan)
            log[k - 1] = np.hstack([(k - 1) * DT, Q[k - 1], q_meas, tau, p, o])
            if (k - 1) % 480 == 0:
                _log(f"t={(k-1)*DT:5.2f}s |q err|max={np.abs(q_meas - Q[k-1]).max():.2e} rad")
        if k < 0:
            robot.apply_action(ArticulationAction(joint_positions=to_isaac(Q[0]),
                                                  joint_efforts=to_isaac(GQ[0])))
        elif k < n:
            robot.apply_action(ArticulationAction(joint_positions=to_isaac(Q[k]),
                                                  joint_velocities=to_isaac(QD[k]),
                                                  joint_efforts=to_isaac(GQ[k])))
        st["k"] = k + 1

    world.add_physics_callback("uscut6_cut", on_step)
    _log(f"playing {n} steps ({n*DT:.1f} s) after {SETTLE} settle steps ...")
    await world.play_async()
    while st["k"] <= n:
        await app.next_update_async()
    world.pause()
    world.remove_physics_callback("uscut6_cut")

    hdr = (["t"] + [f"q_cmd{i}" for i in range(1, 7)] + [f"q_meas{i}" for i in range(1, 7)]
           + [f"tau_meas{i}" for i in range(1, 7)]
           + ["tcp_x", "tcp_y", "tcp_z", "tcp_qw", "tcp_qx", "tcp_qy", "tcp_qz"])
    np.savetxt(OUT, log, delimiter=",", header=",".join(hdr), comments="", fmt="%.8f")
    _log("DONE, wrote", OUT)


def _report(task):
    if task.exception() is not None:
        import traceback
        traceback.print_exception(task.exception())
        _log("FAILED:", "".join(traceback.format_exception(task.exception())))


import builtins  # noqa: E402
_prev = getattr(builtins, "_uscut6_task", None)
if _prev is not None and not _prev.done():
    print("[uscut6] a run is already in progress -- not starting another")
else:
    open(LOGFILE, "w").close()
    _log("run started")
    _task = asyncio.ensure_future(_main())
    _task.add_done_callback(_report)
    builtins._uscut6_task = _task

"""
Cut task -> joint trajectory -> inverse-dynamics torques.

Segments
  0  home -> approach pose (30 mm above cut start)   joint-space cubic
  1  plunge 30 mm                                     Cartesian, smooth
  2  cut 200 mm at 20 mm/s                            Cartesian, constant speed
  3  retract 30 mm                                    Cartesian, smooth
  4  hold

Writes results/trajectory.csv (read by sim/run_cut.py) and prints a summary.
Run:  python trajectory.py
"""
import os
import numpy as np
from params import (N, Q_HOME, CUT_LENGTH, CUT_SPEED, CUT_TILT, CUT_X, CUT_Z,
                    CUT_FORCE, Q_MIN, Q_MAX, DEG)
from kinematics import homog, fk, fk_all, ik
from jacobian import singularity_measures
from dynamics import rne

DT = 1.0 / 240.0          # same as the Isaac Sim physics step
APPROACH = 0.030          # m
T_MOVE, T_PLUNGE, T_RAMP, T_RETRACT, T_HOLD = 3.0, 1.5, 0.5, 1.5, 1.0
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")


def tool_rotation(tilt=CUT_TILT):
    """Cut runs along +y0. Tool z (flange -> tip) points down, tilted by
    `tilt` so the tip trails the motion. Blade plane = y0-z0 plane.
    ASSUMPTION -- check against the partner's report / the knife maker."""
    s, c = np.sin(tilt), np.cos(tilt)
    zT = np.array([0, -s, -c])
    yT = np.array([1.0, 0, 0])
    xT = np.cross(yT, zT)
    return np.column_stack([xT, yT, zT])


def smooth(tau):                     # 0..1 -> 0..1, zero vel & acc at ends
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


def cut_profile():
    """s(t) for the cut: cosine velocity ramps, then constant CUT_SPEED."""
    T_const = (CUT_LENGTH - CUT_SPEED * T_RAMP) / CUT_SPEED   # ramps cover v*T_RAMP total
    T = 2 * T_RAMP + T_const
    t = np.arange(0, T + DT / 2, DT)
    v = np.full_like(t, CUT_SPEED)
    up = t < T_RAMP
    dn = t > T - T_RAMP
    v[up] = CUT_SPEED * 0.5 * (1 - np.cos(np.pi * t[up] / T_RAMP))
    v[dn] = CUT_SPEED * 0.5 * (1 - np.cos(np.pi * (T - t[dn]) / T_RAMP))
    s = np.concatenate([[0], np.cumsum(0.5 * (v[1:] + v[:-1]) * DT)])
    return s * CUT_LENGTH / s[-1]


def build():
    R = tool_rotation()
    p_start = np.array([CUT_X, -CUT_LENGTH / 2, CUT_Z])
    up = np.array([0, 0, APPROACH])

    poses, seg = [], []
    # Cartesian part: plunge, cut, retract
    for tau in np.arange(0, 1 + 1e-9, DT / T_PLUNGE):
        poses.append(p_start + up * (1 - smooth(tau))); seg.append(1)
    for s in cut_profile()[1:]:
        poses.append(p_start + np.array([0, s, 0])); seg.append(2)
    p_end = poses[-1]
    for tau in np.arange(DT / T_RETRACT, 1 + 1e-9, DT / T_RETRACT):
        poses.append(p_end + up * smooth(tau)); seg.append(3)

    # IK along the Cartesian path (closest solution to previous q)
    q_app = ik(homog(R, poses[0]), Q_HOME)
    if q_app is None:
        raise RuntimeError("approach pose unreachable / outside limits -- tune CUT_X, CUT_Z")
    qs = []
    q_prev = q_app
    for p in poses:
        q = ik(homog(R, p), q_prev)
        if q is None:
            raise RuntimeError(f"IK failed at {p}")
        qs.append(q); q_prev = q

    # Joint-space cubic home -> approach (zero end velocities)
    t0 = np.arange(0, T_MOVE, DT)
    a = 3 / T_MOVE**2 * (q_app - Q_HOME)
    b = -2 / T_MOVE**3 * (q_app - Q_HOME)
    q_move = [Q_HOME + a * t**2 + b * t**3 for t in t0]

    q_hold = [qs[-1]] * int(T_HOLD / DT)
    Q = np.array(q_move + qs + q_hold)
    S = np.array([0] * len(q_move) + seg + [4] * len(q_hold))
    t = np.arange(len(Q)) * DT
    Qd = np.gradient(Q, DT, axis=0)
    Qdd = np.gradient(Qd, DT, axis=0)

    tau_free = np.array([rne(q, qd, qdd) for q, qd, qdd in zip(Q, Qd, Qdd)])
    tau_cut = tau_free.copy()
    for k in np.where(S == 2)[0]:
        R06 = fk_all(Q[k])[-1][:3, :3]
        f0 = np.array([0, CUT_FORCE, 0])          # knife pushes workpiece along +y0
        tau_cut[k] = rne(Q[k], Qd[k], Qdd[k], f_tip=R06.T @ f0)
    return t, Q, Qd, Qdd, tau_free, tau_cut, S


def main():
    t, Q, Qd, Qdd, tf, tc, S = build()
    os.makedirs(OUT, exist_ok=True)
    hdr = (["t", "seg"] + [f"q{i}" for i in range(1, 7)] + [f"qd{i}" for i in range(1, 7)]
           + [f"qdd{i}" for i in range(1, 7)] + [f"tau{i}" for i in range(1, 7)]
           + [f"tau_cut{i}" for i in range(1, 7)])
    data = np.column_stack([t, S, Q, Qd, Qdd, tf, tc])
    np.savetxt(os.path.join(OUT, "trajectory.csv"), data, delimiter=",",
               header=",".join(hdr), comments="", fmt="%.8f")

    # --- summary
    print(f"samples: {len(t)}   duration: {t[-1]:.2f} s   dt = {1/DT:.0f} Hz")
    cut = S == 2
    tip = np.array([fk(q)[:3, 3] for q in Q[cut]])
    v_tip = np.linalg.norm(np.gradient(tip, DT, axis=0), axis=1)
    print(f"cut: tip travel {np.linalg.norm(tip[-1]-tip[0])*1e3:.1f} mm, "
          f"steady speed {np.median(v_tip)*1e3:.1f} mm/s")
    print("joint range used [deg]:")
    for i in range(N):
        print(f"  q{i+1}: {Q[:,i].min()/DEG:8.1f} .. {Q[:,i].max()/DEG:8.1f}   "
              f"(limits {Q_MIN[i]/DEG:.0f} .. {Q_MAX[i]/DEG:.0f})")
    sm = np.array([list(singularity_measures(q).values()) for q in Q])
    names = list(singularity_measures(Q[0]).keys())
    print("closest approach to singularities (min |factor|):")
    for j, n in enumerate(names):
        print(f"  {n:28s} {np.abs(sm[:, j]).min():.3f}")
    print("peak |tau| [N*m]          free motion   cutting (+20 N)")
    for i in range(N):
        print(f"  tau{i+1}: {np.abs(tf[:,i]).max():22.2f} {np.abs(tc[:,i]).max():16.2f}")
    print("peak |tau| during the cut only:",
          np.round(np.abs(tc[cut]).max(axis=0), 2))


if __name__ == "__main__":
    main()

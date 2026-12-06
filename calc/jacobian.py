"""
Jacobian, singularities and static forces (Craig ch. 5).
"""
import numpy as np
from params import N, A2, D4, Z_TCP
from kinematics import link_transforms, fk_all


def jacobian(q, point="tcp", frame=0):
    """
    6x6 Jacobian by outward velocity propagation (Craig eqs. 5.45-5.47):
        ^{i+1}w = ^{i+1}_iR ^iw + thd_{i+1} z
        ^{i+1}v = ^{i+1}_iR ( ^iv + ^iw x ^iP_{i+1} )
    Column k = velocities produced by thd = e_k.
    point: "tcp" (knife tip) or "wrist" (origin of {6}, the wrist centre).
    frame: 0 -> ^0J, 6 -> ^6J.   Rows: [v; w].
    """
    Ts = link_transforms(q)
    J6 = np.zeros((6, N))
    for k in range(N):
        w = np.zeros(3)
        v = np.zeros(3)
        for i in range(N):
            R = Ts[i][:3, :3]            # ^{i-1}_i R
            P = Ts[i][:3, 3]             # ^{i-1}P_i
            Rt = R.T                     # ^i_{i-1} R
            v = Rt @ (v + np.cross(w, P))
            w = Rt @ w + (1.0 if i == k else 0.0) * np.array([0, 0, 1.0])
        if point == "tcp":
            v = v + np.cross(w, [0, 0, Z_TCP])
        J6[:, k] = np.hstack([v, w])
    if frame == 6:
        return J6
    R06 = fk_all(q)[-1][:3, :3]
    Rot = np.block([[R06, np.zeros((3, 3))], [np.zeros((3, 3)), R06]])
    return Rot @ J6                      # Craig eq. 5.80


def det_formula(q):
    """Partner's closed-form det J (wrist-centre Jacobian):
       a2 d4 c3 (a2 c2 - d4 s23) (-s5)   -- checked numerically in verify.py"""
    c2, c3 = np.cos(q[1]), np.cos(q[2])
    s23, s5 = np.sin(q[1] + q[2]), np.sin(q[4])
    return A2 * D4 * c3 * (A2 * c2 - D4 * s23) * (-s5)


def singularity_measures(q):
    """The three factors of det J. Near zero = near that singularity."""
    return {
        "elbow (c3)": np.cos(q[2]),
        "shoulder (a2c2-d4s23) [m]": A2 * np.cos(q[1]) - D4 * np.sin(q[1] + q[2]),
        "wrist (s5)": np.sin(q[4]),
    }


def static_torque(q, F_tip):
    """Craig eq. 5.105: tau = J^T F, F = [f; n] exerted BY the tool, in {0}."""
    return jacobian(q, "tcp", 0).T @ F_tip

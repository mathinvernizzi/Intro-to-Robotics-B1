"""
Manipulator dynamics of US-Cut 6 (Craig ch. 6).

Recursive Newton-Euler (Craig Sec. 6.5, eqs. 6.45-6.53), plus the
M(q), V(q,qd), G(q) split of Craig eq. 6.59 built from it.
"""
import numpy as np
from params import N, MASS, COM, INERTIA, G, Z_TCP
from kinematics import link_transforms

Z = np.array([0.0, 0.0, 1.0])


def rne(q, qd, qdd, g=G, f_tip=None, frame_tip=6):
    """
    Joint torques tau for the motion (q, qd, qdd).
    g      : gravity magnitude; gravity is included by giving the base an
             upward acceleration ^0vd_0 = (0, 0, g)  (Craig's trick, Sec. 6.5)
    f_tip  : 3-vector force the knife exerts ON the workpiece, expressed in
             {6}, applied at the tip (Z_TCP along z_6). None = free motion.
    """
    Ts = link_transforms(q)
    R = [T[:3, :3] for T in Ts]            # ^{i-1}_i R
    P = [T[:3, 3] for T in Ts]             # ^{i-1}P_i

    w = np.zeros(3)
    wd = np.zeros(3)
    vd = np.array([0.0, 0.0, g])
    F = np.zeros((N, 3))
    Nm = np.zeros((N, 3))

    # ---- outward iterations  i: 0 -> 5  (joints 1..6)
    for i in range(N):
        Rt = R[i].T                                   # ^{i+1}_i R
        w_new = Rt @ w + qd[i] * Z                                    # 6.45
        wd_new = Rt @ wd + np.cross(Rt @ w, qd[i] * Z) + qdd[i] * Z   # 6.46
        vd_new = Rt @ (np.cross(wd, P[i]) + np.cross(w, np.cross(w, P[i])) + vd)  # 6.47
        vdc = np.cross(wd_new, COM[i]) + np.cross(w_new, np.cross(w_new, COM[i])) + vd_new  # 6.48
        F[i] = MASS[i] * vdc                                          # 6.49
        Nm[i] = INERTIA[i] @ wd_new + np.cross(w_new, INERTIA[i] @ w_new)  # 6.50
        w, wd, vd = w_new, wd_new, vd_new

    # ---- inward iterations  i: 5 -> 0
    if f_tip is None:
        f = np.zeros(3)
        n = np.zeros(3)
    else:
        f = np.asarray(f_tip, float)                 # ^6 f_7
        n = np.cross([0, 0, Z_TCP], f)               # ^6 n_7
    tau = np.zeros(N)
    for i in reversed(range(N)):
        if i == N - 1:
            # tip load: treat as "link 7" with frame = {6}; its moment
            # about the {6} origin is already in n, so P = 0, R = I
            Rn, Pn = np.eye(3), np.zeros(3)
        else:
            Rn, Pn = R[i + 1], P[i + 1]              # ^i_{i+1}R, ^iP_{i+1}
        f_new = Rn @ f + F[i]                                            # 6.51
        n_new = Nm[i] + Rn @ n + np.cross(COM[i], F[i]) + np.cross(Pn, Rn @ f)  # 6.52
        tau[i] = n_new @ Z                                               # 6.53
        f, n = f_new, n_new
    return tau


def gravity(q):
    return rne(q, np.zeros(N), np.zeros(N), g=G)


def coriolis_centrifugal(q, qd):
    return rne(q, qd, np.zeros(N), g=0.0)


def mass_matrix(q):
    """Column j of M = RNE with qdd = e_j, qd = 0, g = 0."""
    M = np.zeros((N, N))
    for j in range(N):
        e = np.zeros(N)
        e[j] = 1.0
        M[:, j] = rne(q, np.zeros(N), e, g=0.0)
    return M

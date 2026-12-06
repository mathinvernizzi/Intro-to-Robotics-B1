"""
Forward and inverse kinematics of US-Cut 6 (Craig ch. 2-4, modified DH).
"""
import numpy as np
from params import DH, N, A2, D4, Z_TCP, BASE_H, Q_MIN, Q_MAX


# ------------------------------------------------------------ ch.2 helpers
def rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def homog(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def inv_homog(T):
    """Craig eq. 2.45: inverse of a homogeneous transform."""
    R, p = T[:3, :3], T[:3, 3]
    return homog(R.T, -R.T @ p)


# ------------------------------------------------------------------- ch.3
def dh_transform(alpha, a, theta, d):
    """Craig eq. 3.6: ^{i-1}_i T for modified DH."""
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array([
        [ct,      -st,      0,   a],
        [st * ca,  ct * ca, -sa, -sa * d],
        [st * sa,  ct * sa,  ca,  ca * d],
        [0,        0,        0,   1],
    ])


def link_transforms(q):
    """List of ^{i-1}_i T, i = 1..6."""
    return [dh_transform(DH[i, 0], DH[i, 1], q[i], DH[i, 2]) for i in range(N)]


def fk_all(q):
    """List of ^0_i T for i = 0..6 (index 0 is identity)."""
    Ts = [np.eye(4)]
    for Ti in link_transforms(q):
        Ts.append(Ts[-1] @ Ti)
    return Ts


T_6_TCP = homog(np.eye(3), [0, 0, Z_TCP])     # ^6_T T  (tool frame)
T_B_0 = homog(np.eye(3), [0, 0, BASE_H])      # ^B_0 T  (station frame)


def fk(q, tool=True):
    """^0_6 T, or ^0_T T (knife tip) if tool=True."""
    T06 = fk_all(q)[-1]
    return T06 @ T_6_TCP if tool else T06


# ------------------------------------------------------------------- ch.4
def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def ik_all(T0T):
    """
    Closed-form IK (Pieper: last three axes intersect).
    Input: desired tool pose ^0_T T.  Output: list of up to 8 solutions.

    1) wrist centre  p = origin of {4}={5}={6} = tool pose minus Z_TCP along z_T
    2) theta1..3 from the position of the wrist centre:
         p0 = ( c1*rho, s1*rho, z ),   rho = a2 c2 - d4 s23,
                                       z   = -a2 s2 - d4 c23
         |p|^2 = a2^2 + d4^2 - 2 a2 d4 s3          ->  theta3 (2 branches)
         (rho, -z) = RotZ(theta2) (a2 - d4 s3, d4 c3) ->  theta2
    3) theta4..6 from  R36 = R03^T R06.  For this DH table
         R36 * RotX(+90) = RotY(theta4) RotZ(theta5) RotY(theta6)
       i.e. Y-Z-Y Euler angles (2 branches).
    """
    T06 = T0T @ inv_homog(T_6_TCP)
    R06, p = T06[:3, :3], T06[:3, 3]
    px, py, pz = p
    sols = []
    r_xy = np.hypot(px, py)
    s3 = (A2**2 + D4**2 - (px**2 + py**2 + pz**2)) / (2 * A2 * D4)
    if abs(s3) > 1 + 1e-12:
        return sols                                   # out of reach
    s3 = np.clip(s3, -1, 1)
    for sgn_rho in (+1, -1):                          # shoulder fwd / back
        rho = sgn_rho * r_xy
        th1 = np.arctan2(py, px) if sgn_rho > 0 else np.arctan2(-py, -px)
        for sgn_c3 in (+1, -1):                       # elbow branch
            c3 = sgn_c3 * np.sqrt(1 - s3**2)
            th3 = np.arctan2(s3, c3)
            u, v = A2 - D4 * s3, D4 * c3
            th2 = np.arctan2(-pz, rho) - np.arctan2(v, u)
            q123 = np.array([th1, th2, th3, 0, 0, 0])
            R03 = fk_all(q123)[3][:3, :3]
            M = R03.T @ R06 @ rotx(np.pi / 2)         # = Ry(t4) Rz(t5) Ry(t6)
            c5 = np.clip(M[1, 1], -1, 1)
            s5 = np.hypot(M[0, 1], M[2, 1])
            for sgn_s5 in (+1, -1):                   # wrist flip
                if s5 < 1e-9:                         # wrist singular
                    th5 = 0.0 if c5 > 0 else np.pi
                    th4 = 0.0
                    # remaining rotation about y goes to theta6
                    th6 = np.arctan2(M[0, 2], M[0, 0]) if c5 > 0 else np.arctan2(-M[0, 2], -M[0, 0])
                else:
                    th5 = np.arctan2(sgn_s5 * s5, c5)
                    th4 = np.arctan2(sgn_s5 * M[2, 1], -sgn_s5 * M[0, 1])
                    th6 = np.arctan2(sgn_s5 * M[1, 2], sgn_s5 * M[1, 0])
                q = _wrap(np.array([th1, th2, th3, th4, th5, th6]))
                sols.append(q)
    return sols


def within_limits(q, tol=1e-9):
    return np.all(q >= Q_MIN - tol) and np.all(q <= Q_MAX + tol)


def ik(T0T, q_ref):
    """Pick the in-limits solution closest to q_ref (continuity along a path).
    Joint 6 (+/-360 deg) is unwrapped toward q_ref."""
    best, best_d = None, np.inf
    for q in ik_all(T0T):
        q = q.copy()
        # unwrap joints with > 360 deg range (joint 6)
        k = np.round((q_ref[5] - q[5]) / (2 * np.pi))
        q[5] += 2 * np.pi * k
        if not within_limits(q):
            continue
        d = np.linalg.norm(q - q_ref)
        if d < best_d:
            best, best_d = q, d
    return best


def pose_error(Ta, Tb):
    """Position error [m] and orientation error [rad] between two poses."""
    dp = np.linalg.norm(Ta[:3, 3] - Tb[:3, 3])
    Rerr = Ta[:3, :3].T @ Tb[:3, :3]
    ang = np.arccos(np.clip((np.trace(Rerr) - 1) / 2, -1, 1))
    return dp, ang

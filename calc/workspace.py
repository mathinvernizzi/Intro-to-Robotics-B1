"""
Lesson 5 (+ Lesson 10): workspace and inverse kinematics checks.

1. Workspace sampling with joint limits: random q inside the limits -> knife-tip
   positions (the workspace is the image of the configuration set).
2. Task-region coverage (requirement R1): every point of the 250 x 300 mm cut area,
   with the knife tilted 30 deg, must have an IK solution inside the joint limits
   (with margin) that is also away from singularities.
3. Damped least-squares (DLS) IK cross-check: the numerical solver of Lesson 5,
   started from the home pose, must converge to one of the analytical solutions.

Outputs: results/workspace.png, results/ik_dls_check.png, results/workspace.json
Run:  python workspace.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from params import (N, Q_MIN, Q_MAX, Q_HOME, DEG, CUT_Z, CUT_X, CUT_LENGTH, CUT_AREA,
                    JOINT_LIMIT_MARGIN, SING_MIN_C3, SING_MIN_S5, SING_MIN_SHOULDER, BASE_H)
from kinematics import fk, ik_all, homog, pose_error, T_B_0
from jacobian import jacobian, singularity_measures
from trajectory import tool_rotation

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")
rng = np.random.default_rng(1)


def ok_solution(q):
    """In the limits with margin, and away from the three singularities."""
    if np.any(q < Q_MIN + JOINT_LIMIT_MARGIN) or np.any(q > Q_MAX - JOINT_LIMIT_MARGIN):
        return False
    s = list(singularity_measures(q).values())
    return abs(s[0]) >= SING_MIN_C3 and abs(s[1]) >= SING_MIN_SHOULDER and abs(s[2]) >= SING_MIN_S5


def coverage(n=13):
    R = tool_rotation()
    xs = np.linspace(CUT_AREA[0], CUT_AREA[1], n)
    ys = np.linspace(CUT_AREA[2], CUT_AREA[3], n)
    ok = np.zeros((n, n), bool)
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            sols = ik_all(homog(R, [x, y, CUT_Z]))
            ok[j, i] = any(ok_solution(q) for q in sols)
    return xs, ys, ok


ORIGINAL_AREA = (0.30, 0.60, -0.15, 0.15)   # first task spec: 300 x 300 mm


def design_study():
    """Lesson 10: three ways to fix R1 on the original 300 x 300 mm area.
    a2 is swept by patching the DH table temporarily; the area is shifted
    towards the base, or its far edge is pulled in (the option chosen)."""
    import kinematics as K
    import jacobian as Jm
    global CUT_AREA
    keep = CUT_AREA
    CUT_AREA = ORIGINAL_AREA
    out = {"a2": {}, "area_shift_x": {}, "area_x_max": {}}
    dh0, a20 = K.DH.copy(), K.A2
    for a2 in (0.35, 0.37, 0.38, 0.40):
        K.DH = dh0.copy(); K.DH[2, 1] = a2; K.A2 = a2; Jm.A2 = a2
        out["a2"][f"{a2:.2f}"] = float(coverage()[2].mean())
    K.DH, K.A2, Jm.A2 = dh0, a20, a20
    b = ORIGINAL_AREA
    for dx in (0.0, -0.02, -0.04, -0.05):
        CUT_AREA = (b[0] + dx, b[1] + dx, b[2], b[3])
        out["area_shift_x"][f"{dx:+.2f}"] = float(coverage()[2].mean())
    for xmax in (0.60, 0.58, 0.56, 0.55):
        CUT_AREA = (b[0], xmax, b[2], b[3])
        out["area_x_max"][f"{xmax:.2f}"] = float(coverage()[2].mean())
    CUT_AREA = keep
    return out


def dls_ik(T_goal, q0, lam=0.05, alpha=0.8, steps=200, tol=1e-10):
    """Lesson 5 damped least squares, 6-D (position + orientation error)."""
    q = q0.copy()
    hist = []
    for _ in range(steps):
        T = fk(q)
        ep = T_goal[:3, 3] - T[:3, 3]
        Re = T_goal[:3, :3] @ T[:3, :3].T               # rotation still to go, in {0}
        eo = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        e = np.hstack([ep, eo])
        hist.append(np.linalg.norm(ep))
        if np.linalg.norm(e) < tol:
            break
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
        q = q + alpha * dq
    return q, np.array(hist)


def main():
    os.makedirs(OUT, exist_ok=True)
    # 1. workspace sampling (tip positions in {B})
    Q = rng.uniform(Q_MIN, Q_MAX, size=(15000, N))
    P = np.array([(T_B_0 @ fk(q))[:3, 3] for q in Q])

    # 2. coverage of the cut area
    xs, ys, ok = coverage()
    cov = ok.mean()

    # 3. DLS cross-check at 5 targets of the cut area
    R = tool_rotation()
    targets = [(CUT_X, -CUT_LENGTH / 2), (CUT_X, CUT_LENGTH / 2), (CUT_AREA[0], 0.0),
               (CUT_AREA[1], 0.0), (CUT_X, 0.0)]
    dls = []
    for (x, y) in targets:
        Tg = homog(R, [x, y, CUT_Z])
        q, hist = dls_ik(Tg, Q_HOME)
        dp, dr = pose_error(fk(q), Tg)
        match = min(np.abs(np.angle(np.exp(1j * (q - s)))).max() for s in ik_all(Tg))
        dls.append(dict(target=[x, y], iters=len(hist), pos_err=dp, rot_err=dr,
                        max_joint_diff_to_analytic_deg=match / DEG, hist=hist.tolist()))

    # figures
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8))
    ax = axs[0]
    r = np.hypot(P[:, 0], P[:, 1])
    ax.scatter(np.sign(P[:, 0]) * r, P[:, 2], s=1, alpha=0.15)
    ax.add_patch(Rectangle((CUT_AREA[0], BASE_H + CUT_Z - 0.003), CUT_AREA[1] - CUT_AREA[0], 0.006,
                           color="crimson", label="cut area (side)"))
    ax.set_aspect("equal"); ax.set_xlabel("radial distance from J1 axis [m]"); ax.set_ylabel("z_B [m]")
    ax.set_title("Workspace (tip), joint limits applied"); ax.legend(loc="lower left"); ax.grid(alpha=.3)
    ax = axs[1]
    ax.scatter(P[:, 0], P[:, 1], s=1, alpha=0.1)
    ax.add_patch(Rectangle((CUT_AREA[0], CUT_AREA[2]), CUT_AREA[1] - CUT_AREA[0], CUT_AREA[3] - CUT_AREA[2],
                           fill=False, ec="crimson", lw=2, ls="--"))
    X, Y = np.meshgrid(xs, ys)
    ax.scatter(X[ok], Y[ok], c="tab:green", s=14, label="reachable, 30 deg tilt")
    ax.scatter(X[~ok], Y[~ok], c="crimson", marker="x", s=20, label="not reachable")
    ax.set_aspect("equal"); ax.set_xlim(-0.2, 1.0); ax.set_ylim(-0.6, 0.6)
    ax.set_xlabel("x_0 [m]"); ax.set_ylabel("y_0 [m]")
    ax.set_title(f"R1: cut-area coverage = {cov*100:.0f} %"); ax.legend(loc="upper left", fontsize=8); ax.grid(alpha=.3)
    ax = axs[2]
    for d in dls:
        ax.semilogy(np.maximum(d["hist"], 1e-16), label=f"target ({d['target'][0]:.2f}, {d['target'][1]:.2f})")
    ax.set_xlabel("DLS iteration"); ax.set_ylabel("position error [m]")
    ax.set_title("Lesson 5: DLS IK from the home pose"); ax.legend(fontsize=8); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "workspace.png"), dpi=150)

    study = design_study()
    print("design study (coverage):", study)
    res = dict(samples=len(Q), coverage=float(cov), grid=[len(xs), len(ys)], design_study=study,
               cause="far corner: the 30 deg tilt moves the wrist centre 0.147 m sideways, so it is "
                     "0.667-0.687 m from the shoulder, beyond a2 + d4 = 0.650 m",
               reach_max_m=float(np.linalg.norm(P - T_B_0[:3, 3], axis=1).max()),
               dls=[{k: v for k, v in d.items() if k != "hist"} for d in dls])
    with open(os.path.join(OUT, "workspace.json"), "w") as fh:
        json.dump(res, fh, indent=2)
    print(f"cut-area coverage (in limits with {JOINT_LIMIT_MARGIN/DEG:.0f} deg margin, non-singular): {cov*100:.1f} %")
    print(f"max tip distance from {{0}}: {res['reach_max_m']:.3f} m")
    for d in res["dls"]:
        print(f"DLS {d['target']}: {d['iters']} it, pos err {d['pos_err']:.1e} m, "
              f"rot err {d['rot_err']:.1e} rad, matches analytic within {d['max_joint_diff_to_analytic_deg']:.1e} deg")


if __name__ == "__main__":
    main()

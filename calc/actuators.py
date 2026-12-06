"""
Lesson 10 (+ Lesson 7): actuator torque check (requirements R3, R4).

R3  static worst case over the whole joint space (sampled inside the limits):
    hold the arm + 1 kg payload at the tip + 20 N in the worst direction,
        |tau_i| <= |G_i(q) + J_v,i^T (m_p g z)| + 20 N * ||J_v,i|| + m_p g r_off
    (r_off = 50 mm: payload centre of mass off the tool axis, so J6 is loaded too)
    and require  allowable torque >= 1.5 x worst case   (partner's sizing rule).
R4  dynamic: the peak torque along the cut trajectory (with the 20 N cut force)
    stays below the allowable torque.

Allowable torques and reducer sizes are the partner's catalogue-order values
(params.REDUCERS / TAU_ALLOW) and must be confirmed with a supplier.
Outputs: results/actuators.png, results/actuators.json
Run after trajectory.py:  python actuators.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import (N, Q_MIN, Q_MAX, G, PAYLOAD, CUT_FORCE, SAFETY_FACTOR, TAU_ALLOW, REDUCERS)
from jacobian import jacobian
from dynamics import gravity

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")
rng = np.random.default_rng(2)
R_OFF = 0.05   # m, assumed payload COM offset from the tool axis


def static_worst(n=6000):
    """Worst static torque per joint over random poses inside the limits, plus a
    dense sweep of q2, q3 (the gravity-loaded joints) with the wrist straight out."""
    Qr = rng.uniform(Q_MIN, Q_MAX, size=(n, N))
    g2, g3 = np.meshgrid(np.linspace(Q_MIN[1], Q_MAX[1], 61), np.linspace(Q_MIN[2], Q_MAX[2], 61))
    Qs = np.zeros((g2.size, N)); Qs[:, 1] = g2.ravel(); Qs[:, 2] = g3.ravel(); Qs[:, 4] = np.pi / 2
    worst = np.zeros(N); arg = [None] * N
    for q in np.vstack([Qr, Qs]):
        Jv = jacobian(q)[:3]
        tau = np.abs(gravity(q) + Jv.T @ np.array([0, 0, PAYLOAD * G])) + CUT_FORCE * np.linalg.norm(Jv, axis=0) \
            + PAYLOAD * G * R_OFF
        for i in np.where(tau > worst)[0]:
            worst[i] = tau[i]; arg[i] = q
    return worst, arg


def main():
    d = np.genfromtxt(os.path.join(OUT, "trajectory.csv"), delimiter=",", names=True)
    TAUC = np.column_stack([d[f"tau_cut{i}"] for i in range(1, 7)])
    peak_path = np.abs(TAUC).max(axis=0)
    rms_path = np.sqrt((TAUC ** 2).mean(axis=0))
    worst, _ = static_worst()
    required = SAFETY_FACTOR * worst
    margin = TAU_ALLOW / required
    res = dict(reducers=REDUCERS, allowable=TAU_ALLOW.tolist(), static_worst=worst.round(2).tolist(),
               required_1p5x=required.round(2).tolist(), margin=margin.round(2).tolist(),
               path_peak=peak_path.round(2).tolist(), path_rms=rms_path.round(2).tolist(),
               r3_pass=bool(np.all(margin >= 1.0)), r4_pass=bool(np.all(peak_path <= TAU_ALLOW)),
               note="allowable torques are catalogue-order values from the partner's report; confirm with a supplier")
    with open(os.path.join(OUT, "actuators.json"), "w") as fh:
        json.dump(res, fh, indent=2)

    x = np.arange(N); w = 0.27
    fig, ax = plt.subplots(figsize=(10, 4.6))
    ax.bar(x - w, peak_path, w, label="peak on the cut path (20 N)")
    ax.bar(x, required, w, label=f"{SAFETY_FACTOR} x static worst case (1 kg + 20 N)")
    ax.bar(x + w, TAU_ALLOW, w, color="0.35", label="allowable (reducer, catalogue-order)")
    for i in range(N):
        ax.text(x[i], max(required[i], TAU_ALLOW[i]) + 3, f"x{margin[i]:.2f}", ha="center", fontsize=9,
                color="tab:green" if margin[i] >= 1 else "crimson", weight="bold")
    ax.set_xticks(x); ax.set_xticklabels([f"J{i+1}\n{REDUCERS[i]}" for i in range(N)])
    ax.set_ylabel("torque [N m]")
    ax.set_title("Lesson 10: torque demand vs actuator capacity (margin = allowable / required)")
    ax.legend(fontsize=8, loc="upper right"); ax.grid(alpha=.3, axis="y")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "actuators.png"), dpi=150)

    print("joint  reducer  path peak  static worst  1.5x req  allowable  margin")
    for i in range(N):
        print(f"  J{i+1}   {REDUCERS[i]:6s} {peak_path[i]:9.2f} {worst[i]:12.2f} {required[i]:9.2f} "
              f"{TAU_ALLOW[i]:9.1f}  {margin[i]:5.2f}")
    print(f"R3 (static, 1.5x): {'PASS' if res['r3_pass'] else 'REVISE'}   R4 (path peak): {'PASS' if res['r4_pass'] else 'REVISE'}")


if __name__ == "__main__":
    main()

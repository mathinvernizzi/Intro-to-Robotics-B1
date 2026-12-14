"""
Lesson 10 (+ Lesson 7): actuator torque check (requirements R3, R4).

R3  static worst case over the whole joint space (sampled inside the limits):
    hold the arm + 1 kg payload at the tip + 20 N in the worst direction,
        |tau_i| <= |G_i(q) + J_v,i^T (m_p g z)| + 20 N * ||J_v,i|| + m_p g r_off
    (r_off = 50 mm: payload centre of mass off the tool axis, so J6 is loaded too).
    The arm may hold this load for a long time, so 1.5 x worst case must stay
    below the catalogue "limit for average torque" (the stricter of the two limits).
R4  along the cut trajectory (with the 20 N cut force), Harmonic Drive's selection
    procedure: peak torque <= "limit for repeated peak torque", and the average
    load torque  T_av = ( sum |n| t |T|^3 / sum |n| t )^(1/3)  <= "limit for
    average torque" (n = input speed, here proportional to |qd|).

Reducers: Harmonic Drive CSF series, ratio 100, values in params.py from the
manufacturer's catalogue.
Outputs: results/actuators.png, results/actuators.json
Run after trajectory.py:  python actuators.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import (N, Q_MIN, Q_MAX, G, PAYLOAD, CUT_FORCE, SAFETY_FACTOR, REDUCERS,
                    TAU_RATED, TAU_AVG, TAU_PEAK)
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
    QD = np.column_stack([d[f"qd{i}"] for i in range(1, 7)])
    peak_path = np.abs(TAUC).max(axis=0)
    rms_path = np.sqrt((TAUC ** 2).mean(axis=0))
    wgt = np.abs(QD)                                       # input speed ~ |qd| (constant ratio)
    t_av = np.cbrt((wgt * np.abs(TAUC) ** 3).sum(axis=0) / np.maximum(wgt.sum(axis=0), 1e-12))
    worst, _ = static_worst()
    required = SAFETY_FACTOR * worst
    margin = TAU_AVG / required
    margin_peak = TAU_PEAK / required
    r4_peak = peak_path / TAU_PEAK
    r4_avg = t_av / TAU_AVG
    res = dict(reducers=REDUCERS, rated=TAU_RATED.tolist(), limit_average=TAU_AVG.tolist(),
               limit_repeated_peak=TAU_PEAK.tolist(), static_worst=worst.round(2).tolist(),
               required_1p5x=required.round(2).tolist(), margin=margin.round(2).tolist(),
               margin_vs_repeated_peak=margin_peak.round(2).tolist(),
               path_peak=peak_path.round(2).tolist(), path_rms=rms_path.round(2).tolist(),
               path_average_torque=t_av.round(2).tolist(),
               r4_peak_ratio=float(r4_peak.max()), r4_avg_ratio=float(r4_avg.max()),
               r3_pass=bool(np.all(margin >= 1.0)), r4_pass=bool(r4_peak.max() <= 1 and r4_avg.max() <= 1),
               source="Harmonic Drive CSF catalogue (csf-csg.pdf), ratio 100")
    with open(os.path.join(OUT, "actuators.json"), "w") as fh:
        json.dump(res, fh, indent=2)

    x = np.arange(N); w = 0.2
    fig, ax = plt.subplots(figsize=(10.5, 4.8))
    ax.bar(x - 1.5 * w, peak_path, w, label="peak on the cut path (20 N)")
    ax.bar(x - 0.5 * w, required, w, label=f"{SAFETY_FACTOR} x static worst case (1 kg + 20 N)")
    ax.bar(x + 0.5 * w, TAU_AVG, w, color="0.35", label="limit for average torque (catalogue)")
    ax.bar(x + 1.5 * w, TAU_PEAK, w, color="0.7", label="limit for repeated peak torque (catalogue)")
    for i in range(N):
        ax.text(x[i] - 0.5 * w, required[i] * 1.12, f"x{margin[i]:.2f}", ha="center", fontsize=9,
                color="tab:green" if margin[i] >= 1 else "crimson", weight="bold")
    ax.set_yscale("log"); ax.set_ylim(0.3, 800)
    ax.set_xticks(x); ax.set_xticklabels([f"J{i+1}\n{REDUCERS[i]}-100" for i in range(N)])
    ax.set_ylabel("torque [N m] (log scale)")
    ax.set_title("Lesson 10: torque demand vs Harmonic Drive CSF limits (margin = avg-torque limit / required)")
    ax.legend(fontsize=8, loc="upper right", ncol=2); ax.grid(alpha=.3, axis="y")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "actuators.png"), dpi=150)

    print("joint  reducer  path peak  path avg  static worst  1.5x req  avg limit  peak limit  margin(avg)  margin(peak)")
    for i in range(N):
        print(f"  J{i+1}   {REDUCERS[i]:7s} {peak_path[i]:8.2f} {t_av[i]:9.2f} {worst[i]:12.2f} {required[i]:9.2f} "
              f"{TAU_AVG[i]:9.1f} {TAU_PEAK[i]:10.1f}  {margin[i]:10.2f} {margin_peak[i]:12.2f}")
    print(f"R3 (static, 1.5x vs avg limit): {'PASS' if res['r3_pass'] else 'REVISE'}   "
          f"R4 (path: peak/peak-limit {r4_peak.max():.2f}, avg/avg-limit {r4_avg.max():.2f}): "
          f"{'PASS' if res['r4_pass'] else 'REVISE'}")


if __name__ == "__main__":
    main()

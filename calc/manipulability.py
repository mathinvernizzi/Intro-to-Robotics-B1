"""
Lesson 6: Jacobian, singular values and manipulability along the cut trajectory.

For every sample of results/trajectory.csv:
  - singular values of the linear part J_v (3x6) of the tip Jacobian,
  - Yoshikawa manipulability w = sqrt(det(J_v J_v^T)),
  - the three factors of det J (elbow c3, shoulder a2c2 - d4s23, wrist s5),
  - joint-limit margin and peak joint speed (requirements R2, R5, R8).

Outputs: results/jacobian_along_cut.png, results/manipulability.json
Run after trajectory.py:  python manipulability.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import (DEG, Q_MIN, Q_MAX, QD_MAX, SING_MIN_C3, SING_MIN_S5, SING_MIN_SHOULDER)
from jacobian import jacobian, singularity_measures

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")


def main():
    d = np.genfromtxt(os.path.join(OUT, "trajectory.csv"), delimiter=",", names=True)
    t, seg = d["t"], d["seg"]
    Q = np.column_stack([d[f"q{i}"] for i in range(1, 7)])
    QD = np.column_stack([d[f"qd{i}"] for i in range(1, 7)])

    sv, w, fac = [], [], []
    for q in Q:
        Jv = jacobian(q)[:3]
        s = np.linalg.svd(Jv, compute_uv=False)
        sv.append(s)
        w.append(np.sqrt(np.linalg.det(Jv @ Jv.T)))
        fac.append(list(singularity_measures(q).values()))
    sv, w, fac = np.array(sv), np.array(w), np.abs(np.array(fac))

    cut = seg == 2
    margin = np.minimum(Q - Q_MIN, Q_MAX - Q).min(axis=0)
    res = dict(
        sigma_min_cut=float(sv[cut, -1].min()), sigma_max_cut=float(sv[cut, 0].max()),
        condition_max_cut=float((sv[cut, 0] / sv[cut, -1]).max()),
        w_min_cut=float(w[cut].min()), w_max_cut=float(w[cut].max()),
        min_c3=float(fac[:, 0].min()), min_shoulder_m=float(fac[:, 1].min()), min_s5=float(fac[:, 2].min()),
        singularity_ok=bool(fac[:, 0].min() >= SING_MIN_C3 and fac[:, 1].min() >= SING_MIN_SHOULDER
                            and fac[:, 2].min() >= SING_MIN_S5),
        joint_limit_margin_deg=(margin / DEG).round(1).tolist(),
        qd_peak=np.abs(QD).max(axis=0).round(3).tolist(), qd_limit=QD_MAX,
    )
    with open(os.path.join(OUT, "manipulability.json"), "w") as fh:
        json.dump(res, fh, indent=2)

    fig, axs = plt.subplots(1, 3, figsize=(15, 4.3))
    for ax in axs:
        m = seg == 2
        ax.axvspan(t[m][0], t[m][-1], color="#fde8e8", lw=0)
    for k in range(3):
        axs[0].plot(t, sv[:, k], label=f"$\\sigma_{k+1}(J_v)$")
    axs[0].set_title("Singular values of the tip Jacobian $J_v$ [m/rad]"); axs[0].legend()
    axs[1].plot(t, w)
    axs[1].set_title("Yoshikawa manipulability $w=\\sqrt{\\det J_vJ_v^T}$")
    axs[2].plot(t, fac[:, 0], label="|c3| (elbow)")
    axs[2].plot(t, fac[:, 1] / 0.65, label="shoulder / (a2+d4)")
    axs[2].plot(t, fac[:, 2], label="|s5| (wrist)")
    axs[2].axhline(SING_MIN_C3, color="k", ls="--", lw=1, label="R2 threshold sin 15°")
    axs[2].set_ylim(0, 1.05); axs[2].set_title("Distance to the 3 singularities (det J factors)")
    axs[2].legend(fontsize=8)
    for ax in axs:
        ax.set_xlabel("t [s]  (red = cut)"); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "jacobian_along_cut.png"), dpi=150)

    print(f"cut: sigma_min {res['sigma_min_cut']:.3f} m/rad, condition <= {res['condition_max_cut']:.2f}, "
          f"w {res['w_min_cut']:.4f}..{res['w_max_cut']:.4f}")
    print(f"singularity factors (whole task): |c3|>={res['min_c3']:.3f}, shoulder>={res['min_shoulder_m']:.3f} m, "
          f"|s5|>={res['min_s5']:.3f}  -> R2 {'PASS' if res['singularity_ok'] else 'REVISE'}")
    print("joint-limit margin [deg]:", res["joint_limit_margin_deg"])
    print("peak |qd| [rad/s]:", res["qd_peak"], "limit", QD_MAX)


if __name__ == "__main__":
    main()

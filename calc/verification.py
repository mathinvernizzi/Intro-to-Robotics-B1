"""
Lesson 10: verification matrix  requirement -> metric -> PASS / REVISE.

Reads the results of the other scripts (run them first):
  workspace.py, manipulability.py, gravity_comp.py, actuators.py, trajectory.py,
  and the Isaac Sim log results/sim_log.csv (for the model-validity check).
Writes results/verification.png, results/verification.json, results/verification.md
Run:  python verification.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import (DEG, SING_MIN_C3, SING_MIN_S5, SING_MIN_SHOULDER, JOINT_LIMIT_MARGIN, QD_MAX,
                    CUT_SPEED, TIP_ACCURACY, SAFETY_FACTOR, PAYLOAD, CUT_FORCE, DT_SIM)
from kinematics import fk

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")


def load(name):
    with open(os.path.join(OUT, name)) as fh:
        return json.load(fh)


def main():
    ws, mn, acc, act = (load(f) for f in ("workspace.json", "manipulability.json",
                                          "accuracy.json", "actuators.json"))
    tr = np.genfromtxt(os.path.join(OUT, "trajectory.csv"), delimiter=",", names=True)
    cut = tr["seg"] == 2
    Q = np.column_stack([tr[f"q{i}"] for i in range(1, 7)])
    tip = np.array([fk(q)[:3, 3] for q in Q[cut]])
    v = np.linalg.norm(np.gradient(tip, DT_SIM, axis=0), axis=1)
    steady = v[int(0.1 * len(v)):int(0.9 * len(v))]
    speed_err = float(np.abs(steady - CUT_SPEED).max() / CUT_SPEED)

    # model validity: Isaac Sim torques vs Newton-Euler
    s = np.genfromtxt(os.path.join(OUT, "sim_log.csv"), delimiter=",", names=True)
    n = min(len(s), len(tr))
    tau_ne = np.column_stack([tr[f"tau{i}"][:n] for i in range(1, 7)])
    tau_is = np.column_stack([s[f"tau_meas{i}"][:n] for i in range(1, 7)])
    rel = float(np.sqrt(np.mean((tau_is - tau_ne) ** 2)) / np.sqrt(np.mean(tau_ne ** 2)))

    sing = min(mn["min_c3"] / SING_MIN_C3, mn["min_s5"] / SING_MIN_S5, mn["min_shoulder_m"] / SING_MIN_SHOULDER)
    peak_ratio = max(act["r4_peak_ratio"], act["r4_avg_ratio"])
    j_min = int(np.argmin(act["margin"])) + 1
    b_final = acc["budget"]["PD + gravity comp. + integral, 20 N cut"]
    b_pd = acc["budget"]["PD only, 20 N cut"]

    # (id, requirement, measured text, threshold text, normalised metric >= 1 means pass, lesson, script)
    R = [
        ("R1", "Workspace: whole 250x300 mm cut area reachable with the 30 deg knife tilt",
         f"{ws['coverage']*100:.1f} % covered", "100 %", ws["coverage"], "L5, L10", "workspace.py"),
        ("R2", "No singularity along the task (|c3|, |s5| >= sin 15 deg; wrist >= 5 cm off J1)",
         f"min factor ratio {sing:.2f}", ">= 1", sing, "L6", "manipulability.py"),
        ("R3", f"Static: {PAYLOAD:.0f} kg payload + {CUT_FORCE:.0f} N anywhere, x{SAFETY_FACTOR} <= reducer average-torque limit",
         f"min margin x{min(act['margin']):.2f} (J{j_min})", ">= 1", min(act["margin"]), "L7, L10", "actuators.py"),
        ("R4", "Cut path: peak <= repeated-peak limit, average <= average-torque limit",
         f"max load ratio {peak_ratio:.2f}", "<= 1", 1 / peak_ratio, "L7, L10", "actuators.py"),
        ("R5", "Cut speed 20 mm/s within 5 %", f"max deviation {speed_err*100:.2f} %", "<= 5 %",
         0.05 / max(speed_err, 1e-6), "L8", "trajectory.py"),
        ("R6", f"Joint speeds <= {QD_MAX:.0f} rad/s", f"max {max(mn['qd_peak']):.2f} rad/s", f"<= {QD_MAX:.0f}",
         QD_MAX / max(mn["qd_peak"]), "L8", "manipulability.py"),
        ("R7", f"Joint limits never closer than {JOINT_LIMIT_MARGIN/DEG:.0f} deg",
         f"min margin {min(mn['joint_limit_margin_deg']):.1f} deg", f">= {JOINT_LIMIT_MARGIN/DEG:.0f} deg",
         min(mn["joint_limit_margin_deg"]) / (JOINT_LIMIT_MARGIN / DEG), "L4, L5", "manipulability.py"),
        ("R8", "Tip accuracy during the cut <= 0.5 mm (with gravity comp. + integral)",
         f"{b_final['total_mm']:.3f} mm (PD only: {b_pd['total_mm']:.2f} mm)", "<= 0.5 mm",
         TIP_ACCURACY * 1e3 / b_final["total_mm"], "L7, L9", "gravity_comp.py"),
        ("R9", "Model validity: Isaac Sim torques = hand-derived Newton-Euler",
         f"RMS difference {rel*100:.2f} %", "<= 1 %", 0.01 / max(rel, 1e-9), "L7", "compare_torques.py"),
    ]
    rows = [dict(id=r[0], requirement=r[1], measured=r[2], threshold=r[3], metric=float(r[4]),
                 status="PASS" if r[4] >= 1 else "REVISE", lesson=r[5], script=r[6]) for r in R]
    with open(os.path.join(OUT, "verification.json"), "w") as fh:
        json.dump(rows, fh, indent=2)
    md = ["| Req. | Requirement | Measured | Target | Status | Lesson | Script |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        st = "**PASS**" if r["status"] == "PASS" else "**REVISE**"
        md.append(f"| {r['id']} | {r['requirement']} | {r['measured']} | {r['threshold']} | {st} | "
                  f"{r['lesson']} | `{r['script']}` |")
    with open(os.path.join(OUT, "verification.md"), "w") as fh:
        fh.write("\n".join(md) + "\n")

    fig, ax = plt.subplots(figsize=(10, 5.2))
    y = np.arange(len(rows))[::-1]
    m = np.array([min(r["metric"], 3.0) for r in rows])
    ok = np.array([r["status"] == "PASS" for r in rows])
    ax.barh(y, m, color=np.where(ok, "#2ca25f", "#de2d26"), alpha=0.85)
    ax.axvline(1.0, color="k", lw=1.5, label="requirement met (= 1)")
    for yi, r, mi in zip(y, rows, m):
        ax.text(mi + 0.04, yi, f"{r['status']}  {r['measured']}", va="center", fontsize=8.5,
                weight="bold" if r["status"] == "REVISE" else None)
    ax.set_yticks(y); ax.set_yticklabels([f"{r['id']}" for r in rows])
    ax.set_xlim(0, 4.3); ax.set_xlabel("normalised metric (measured vs target, capped at 3)")
    ax.set_title("Lesson 10: verification matrix, requirement -> metric -> decision")
    ax.grid(axis="x", alpha=.3); ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "verification.png"), dpi=150)

    for r in rows:
        print(f"{r['id']}  {r['status']:6s}  {r['measured']:40s} target {r['threshold']}")


if __name__ == "__main__":
    main()

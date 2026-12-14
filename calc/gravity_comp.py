"""
Lesson 9 (+ Lesson 7): tip accuracy during the cut (requirement R8).

1. Servo error of the joint position drives. With a PD drive
       tau = Kp (q_d - q) + Kd (qd_d - qd) + tau_ff
   that tracks the velocity well, the joint error is e ~= Kp^-1 (tau_needed - tau_ff):
     - PD only:                tau_ff = 0
     - PD + gravity comp.:     tau_ff = G(q_d)                (Lesson 9, script 03)
     - computed torque:        tau_ff = full Newton-Euler tau (Lesson 9, script 05)
   The PD-only prediction is checked against the Isaac Sim run (results/sim_log.csv), and
   the PD + gravity compensation one against the run with G(q) feed-forward (sim_log_gc.csv).
2. Mechanical deflection under the 20 N cut force (Lesson 7 statics):
     reducers   dtheta = twist(tau + J^T F) - twist(tau),  dx = J dtheta
                (catalogue stiffness curve of each CSF reducer, params.reducer_twist;
                 tau = the torque the reducer already carries, so the working point
                 on the curve is right)
     links      cantilever tubes, k = 3EI/L^3
   The reducers also wind up under the arm's own weight. Along the cut this sag is
   nearly constant (an offset the workpiece touch-off removes); only its change
   along the path counts as path error ("gravity wind-up" below).
3. Accuracy budget = servo error + reducer deflection (cut force) + gravity wind-up
   variation + link deflection.

Outputs: results/accuracy.png, results/accuracy.json
Run after trajectory.py:  python gravity_comp.py
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from params import DRIVE_KP, CUT_FORCE, TIP_ACCURACY, A2, D4, reducer_twist
from kinematics import fk
from jacobian import jacobian
from dynamics import gravity

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")

# link tubes as cantilevers (partner report method): (name, E [Pa], r_out, r_in, L)
TUBES = [("upper arm 70x4 Al", 69e9, 0.035, 0.031, A2),
         ("forearm 56x3 Al", 69e9, 0.028, 0.025, D4),
         ("knife grip PETG", 2.1e9, 0.023, 0.01695, 0.145)]


def tip_error(q, e):
    return np.linalg.norm(fk(q - e)[:3, 3] - fk(q)[:3, 3])


def main():
    d = np.genfromtxt(os.path.join(OUT, "trajectory.csv"), delimiter=",", names=True)
    t, seg = d["t"], d["seg"]
    Q = np.column_stack([d[f"q{i}"] for i in range(1, 7)])
    TAU = np.column_stack([d[f"tau{i}"] for i in range(1, 7)])          # free motion
    TAUC = np.column_stack([d[f"tau_cut{i}"] for i in range(1, 7)])     # with 20 N cut force
    G = np.array([gravity(q) for q in Q])
    cut = seg == 2
    Kinv = 1.0 / DRIVE_KP

    cases = {
        "PD only": (TAU, 0 * G), "PD + gravity compensation": (TAU, G), "computed torque": (TAU, TAU),
        "PD only, 20 N cut": (TAUC, 0 * G), "PD + gravity comp., 20 N cut": (TAUC, G),
        # integral action removes the steady part of the load the model does not know (the cut
        # force, which is constant during the cut); the dynamic residual tau - G is left
        "PD + gravity comp. + integral, 20 N cut": (TAUC, G + (TAUC - TAU)),
    }
    err = {k: np.array([tip_error(q, Kinv * (tn - tf)) for q, tn, tf in zip(Q, a, b)])
           for k, (a, b) in cases.items()}

    # validation of the PD-only model against Isaac Sim (no contact in the sim)
    val = None
    simf = os.path.join(OUT, "sim_log.csv")
    if os.path.exists(simf):
        s = np.genfromtxt(simf, delimiter=",", names=True)
        n = min(len(s), len(Q))
        qm = np.column_stack([s[f"q_meas{i}"] for i in range(1, 7)])[:n]
        qc = np.column_stack([s[f"q_cmd{i}"] for i in range(1, 7)])[:n]
        meas = np.array([np.linalg.norm(fk(a)[:3, 3] - fk(b)[:3, 3]) for a, b in zip(qm, qc)])
        q2_meas = (qc - qm)[:, 1]
        val = dict(sim_tip_err_cut_mean_mm=float(meas[cut[:n]].mean() * 1e3),
                   model_tip_err_cut_mean_mm=float(err["PD only"][:n][cut[:n]].mean() * 1e3),
                   q2_err_rms_diff_mrad=float(np.sqrt(np.mean((q2_meas - Kinv[1] * TAU[:n, 1]) ** 2)) * 1e3))
    # validation of PD + gravity compensation against the Isaac Sim run with G(q) feed-forward
    val_gc, meas_gc = None, None
    simf = os.path.join(OUT, "sim_log_gc.csv")
    if os.path.exists(simf):
        s = np.genfromtxt(simf, delimiter=",", names=True)
        n = min(len(s), len(Q))
        qm = np.column_stack([s[f"q_meas{i}"] for i in range(1, 7)])[:n]
        qc = np.column_stack([s[f"q_cmd{i}"] for i in range(1, 7)])[:n]
        meas_gc = np.array([np.linalg.norm(fk(a)[:3, 3] - fk(b)[:3, 3]) for a, b in zip(qm, qc)])
        val_gc = dict(sim_tip_err_cut_mean_mm=float(meas_gc[cut[:n]].mean() * 1e3),
                      sim_tip_err_cut_max_mm=float(meas_gc[cut[:n]].max() * 1e3),
                      model_tip_err_cut_max_mm=float(err["PD + gravity compensation"][:n][cut[:n]].max() * 1e3))

    # mechanical deflection under the cut force, at every cut sample
    F = np.array([0, CUT_FORCE, 0])          # opposes the motion along +y0
    red = []
    for q, tau in zip(Q[cut], TAU[cut]):
        Jv = jacobian(q)[:3]
        dth = reducer_twist(tau + Jv.T @ F) - reducer_twist(tau)
        red.append(np.linalg.norm(Jv @ dth))
    red = float(np.max(red))
    # gravity wind-up of the reducers along the cut: constant part = offset, varying part = path error
    sag = np.array([fk(q - reducer_twist(tau))[:3, 3] - fk(q)[:3, 3] for q, tau in zip(Q[cut], TAU[cut])])
    sag_offset = float(np.linalg.norm(sag.mean(axis=0)))
    sag_var = float(np.linalg.norm(sag - sag.mean(axis=0), axis=1).max())
    links = {}
    for name, E, ro, ri, L in TUBES:
        I = np.pi / 4 * (ro**4 - ri**4)
        links[name] = CUT_FORCE / (3 * E * I / L**3)
    link = float(sum(links.values()))

    budget = {}
    for k in ("PD only, 20 N cut", "PD + gravity comp., 20 N cut", "PD + gravity comp. + integral, 20 N cut"):
        servo = float(err[k][cut].max())
        tot = servo + red + sag_var + link
        budget[k] = dict(servo_mm=servo * 1e3, reducers_mm=red * 1e3, gravity_windup_mm=sag_var * 1e3,
                         links_mm=link * 1e3, total_mm=tot * 1e3, pass_=bool(tot <= TIP_ACCURACY))

    res = dict(servo_err_cut_max_mm={k: float(v[cut].max() * 1e3) for k, v in err.items()},
               validation_vs_isaac=val, validation_gc_vs_isaac=val_gc, reducer_deflection_mm=red * 1e3,
               gravity_windup_offset_mm=sag_offset * 1e3, gravity_windup_variation_mm=sag_var * 1e3,
               link_deflection_mm={k: v * 1e3 for k, v in links.items()}, budget=budget,
               limit_mm=TIP_ACCURACY * 1e3)
    with open(os.path.join(OUT, "accuracy.json"), "w") as fh:
        json.dump(res, fh, indent=2)

    fig, axs = plt.subplots(1, 2, figsize=(13, 5.4))
    ax = axs[0]
    ax.axvspan(t[cut][0], t[cut][-1], color="#fde8e8", lw=0)
    for k, ls in (("PD only, 20 N cut", "-"), ("PD + gravity comp., 20 N cut", "-"),
                  ("PD + gravity comp. + integral, 20 N cut", "-")):
        ax.plot(t, err[k] * 1e3, ls, label=k)
    if val is not None:
        ax.plot(t[:len(meas)], meas * 1e3, "k--", lw=1, label="Isaac Sim, PD only (no cut force)")
    if meas_gc is not None:
        ax.plot(t[:len(meas_gc)], meas_gc * 1e3, "--", color="tab:purple", lw=1.2,
                label="Isaac Sim, PD + gravity comp. (no cut force)")
    ax.axhline(TIP_ACCURACY * 1e3, color="crimson", ls=":", label="R8 limit 0.5 mm")
    ax.set_xlabel("t [s]  (red = cut)"); ax.set_ylabel("tip error from servo [mm]")
    ax.set_title("Lesson 9: servo tip error, PD vs gravity compensation"); ax.grid(alpha=.3)
    ax.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=2)
    ax = axs[1]
    names = list(budget.keys())
    bottom = np.zeros(len(names))
    for part, c in (("servo_mm", "tab:blue"), ("reducers_mm", "tab:orange"),
                    ("gravity_windup_mm", "tab:purple"), ("links_mm", "tab:green")):
        vals = np.array([budget[n][part] for n in names])
        ax.bar(range(len(names)), vals, bottom=bottom, color=c, label=part.replace("_mm", "").replace("_", " "))
        bottom += vals
    ax.axhline(TIP_ACCURACY * 1e3, color="crimson", ls=":", label="R8 limit")
    ax.set_xticks(range(len(names)))
    ax.set_xticklabels([n.replace(", 20 N cut", "").replace(" + ", "\n+ ") for n in names], fontsize=8)
    ax.set_ylabel("worst tip error during the cut [mm]"); ax.set_title("Accuracy budget with the 20 N cut force")
    ax.legend(fontsize=8); ax.grid(alpha=.3, axis="y")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "accuracy.png"), dpi=150)

    if val:
        print(f"model check: PD-only tip error during cut, model {val['model_tip_err_cut_mean_mm']:.3f} mm "
              f"vs Isaac {val['sim_tip_err_cut_mean_mm']:.3f} mm (q2 RMS diff {val['q2_err_rms_diff_mrad']:.3f} mrad)")
    if val_gc:
        print(f"model check: PD + gravity comp., max tip error during cut, model {val_gc['model_tip_err_cut_max_mm']:.4f} mm "
              f"vs Isaac {val_gc['sim_tip_err_cut_max_mm']:.4f} mm (mean {val_gc['sim_tip_err_cut_mean_mm']:.4f})")
    for k, v in res["servo_err_cut_max_mm"].items():
        print(f"  servo error, {k:32s} {v:6.3f} mm")
    print(f"gravity wind-up of the reducers: offset {sag_offset*1e3:.3f} mm, variation along the cut {sag_var*1e3:.3f} mm")
    print(f"reducers {red*1e3:.3f} mm, links {link*1e3:.3f} mm ({', '.join(f'{k} {v*1e3:.3f}' for k, v in links.items())})")
    for k, b in budget.items():
        print(f"  budget {k:32s} total {b['total_mm']:.3f} mm -> {'PASS' if b['pass_'] else 'REVISE'}")


if __name__ == "__main__":
    main()

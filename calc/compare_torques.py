"""
Validate the dynamics chapter: Isaac Sim measured torques vs our Newton-Euler.
Run after sim/run_cut.py:   python compare_torques.py
Output: results/torque_comparison.png + RMS table.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from params import DEG

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "..", "results")
tr = np.genfromtxt(os.path.join(RES, "trajectory.csv"), delimiter=",", names=True)
sm = np.genfromtxt(os.path.join(RES, "sim_log.csv"), delimiter=",", names=True)
n = min(len(tr), len(sm))
t = tr["t"][:n]
tau_rne = np.column_stack([tr[f"tau{i}"][:n] for i in range(1, 7)])
tau_sim = np.column_stack([sm[f"tau_meas{i}"][:n] for i in range(1, 7)])
q_err = np.column_stack([sm[f"q_meas{i}"][:n] - sm[f"q_cmd{i}"][:n] for i in range(1, 7)])

# Sign convention of Isaac's "measured joint effort" is not guaranteed to match
# Craig's tau; detect ONE global sign (dominated by the big gravity joints 2-3,
# per-joint detection is meaningless where tau ~ 0) and print it.
s = np.sign(np.sum(tau_rne * tau_sim)) or 1.0
sign = np.full(6, s)

fig, axs = plt.subplots(3, 2, figsize=(9, 7), sharex=True)
print("joint  sign  RMS(tau_RNE)  RMS(diff)  max|diff|  max|q err| [deg]")
for i, ax in enumerate(axs.T.flat):
    diff = sign[i] * tau_sim[:, i] - tau_rne[:, i]
    ax.plot(t, tau_rne[:, i], label="Newton-Euler (hand-derived)")
    ax.plot(t, sign[i] * tau_sim[:, i], "--", label="Isaac Sim measured")
    ax.set_ylabel(f"$\\tau_{i+1}$ [N m]"); ax.grid(alpha=.3)
    print(f"  {i+1}    {int(sign[i]):+d}   {np.sqrt(np.mean(tau_rne[:, i]**2)):10.3f}  "
          f"{np.sqrt(np.mean(diff**2)):9.3f}  {np.abs(diff).max():9.3f}  "
          f"{np.abs(q_err[:, i]).max()/DEG:10.4f}")
axs[0, 0].legend(fontsize=8)
for ax in axs[-1]:
    ax.set_xlabel("t [s]")
fig.suptitle("Joint torques: Isaac Sim (physics, position drives) vs Newton-Euler")
fig.tight_layout()
fig.savefig(os.path.join(RES, "torque_comparison.png"), dpi=150)
print("wrote results/torque_comparison.png")

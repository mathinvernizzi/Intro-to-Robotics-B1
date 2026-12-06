"""
Figures for the report / README.  Run after trajectory.py:  python plots.py
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from params import N, DEG, CUT_X, CUT_LENGTH, CUT_Z
from kinematics import fk_all, fk, T_B_0

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "results")
d = np.genfromtxt(os.path.join(OUT, "trajectory.csv"), delimiter=",", names=True)
t, seg = d["t"], d["seg"]
Q = np.column_stack([d[f"q{i}"] for i in range(1, 7)])
TF = np.column_stack([d[f"tau{i}"] for i in range(1, 7)])
TC = np.column_stack([d[f"tau_cut{i}"] for i in range(1, 7)])
SEGS = ["move", "plunge", "cut", "retract", "hold"]


def shade(ax):
    for s, c in zip(range(5), ["#00000000", "#e8f0fe", "#fde8e8", "#e8f0fe", "#00000000"]):
        m = seg == s
        if m.any():
            ax.axvspan(t[m][0], t[m][-1], color=c, lw=0)


# 1. joint angles ----------------------------------------------------------
fig, ax = plt.subplots(figsize=(8, 4))
shade(ax)
for i in range(N):
    ax.plot(t, Q[:, i] / DEG, label=f"$\\theta_{i+1}$")
ax.set_xlabel("t [s]"); ax.set_ylabel("joint angle [deg]")
ax.set_title("US-Cut 6 v0 -- joint trajectory (shaded red = cut)")
ax.legend(ncol=6, fontsize=8); ax.grid(alpha=.3)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "joint_trajectory.png"), dpi=150)

# 2. torques -----------------------------------------------------------------
fig, axs = plt.subplots(3, 2, figsize=(9, 7), sharex=True)
for i, ax in enumerate(axs.T.flat):
    shade(ax)
    ax.plot(t, TF[:, i], label="free motion (RNE)")
    ax.plot(t, TC[:, i], "--", label="with 20 N cut force")
    ax.set_ylabel(f"$\\tau_{i+1}$ [N m]"); ax.grid(alpha=.3)
axs[0, 0].legend(fontsize=8)
for ax in axs[-1]:
    ax.set_xlabel("t [s]")
fig.suptitle("Inverse-dynamics joint torques (Newton-Euler, Craig 6.5)")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "torques_rne.png"), dpi=150)

# 3. stick figure at three instants -----------------------------------------
fig = plt.figure(figsize=(7, 6))
ax = fig.add_subplot(projection="3d")
for k, c in [(0, "0.6"), (np.argmax(seg == 2), "C0"), (np.where(seg == 2)[0][-1], "C3")]:
    pts = [T_B_0[:3, 3] * 0]
    pts += [(T_B_0 @ T)[:3, 3] for T in fk_all(Q[k])]
    pts.append((T_B_0 @ fk(Q[k]))[:3, 3])
    P = np.array(pts)
    ax.plot(P[:, 0], P[:, 1], P[:, 2], "-o", color=c, ms=3, lw=2)
y = np.array([-CUT_LENGTH / 2, CUT_LENGTH / 2])
ax.plot([CUT_X, CUT_X], y, [CUT_Z + 0.3] * 2, "k", lw=3, label="cut line")
ax.set_xlabel("x_B [m]"); ax.set_ylabel("y_B [m]"); ax.set_zlabel("z_B [m]")
ax.set_xlim(-0.1, 0.7); ax.set_ylim(-0.4, 0.4); ax.set_zlim(0, 0.8)
ax.set_title("home (grey), cut start (blue), cut end (red)")
ax.legend()
fig.tight_layout(); fig.savefig(os.path.join(OUT, "stick_figure.png"), dpi=150)
print("figures written to", os.path.abspath(OUT))

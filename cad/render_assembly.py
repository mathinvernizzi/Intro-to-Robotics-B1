"""Render the SolidWorks link meshes posed by the DH forward kinematics (sanity check + figure)."""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "calc")); sys.path.insert(0, HERE)
from import_sw import read_stl
from kinematics import fk_all, T_B_0
from params import Q_HOME
MESH = os.path.join(HERE, "..", "model", "meshes")
COL = {"base": "#55585e", "link1": "#e07b28", "link2": "#c9ccd1", "link3": "#e07b28",
       "link4": "#c9ccd1", "link5": "#e07b28", "link6": "#33363b", "tool": "#2b2d31"}

def draw(ax, q, title):
    Ts = [T_B_0 @ T for T in fk_all(q)]
    poses = {"base": np.eye(4), **{f"link{i}": Ts[i] for i in range(1, 7)}, "tool": Ts[6]}
    for name, T in poses.items():
        tr = read_stl(os.path.join(MESH, f"{name}.stl"))
        v = tr.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
        ax.add_collection3d(Poly3DCollection(v.reshape(-1, 3, 3), facecolors=COL[name], linewidths=0, shade=True))
    ax.set_xlim(-0.25, 0.65); ax.set_ylim(-0.45, 0.45); ax.set_zlim(0, 0.9)
    ax.set_box_aspect((0.9, 0.9, 0.9)); ax.view_init(22, -55); ax.set_title(title, fontsize=10)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])

if __name__ == "__main__":
    tr = np.genfromtxt(os.path.join(HERE, "..", "results", "trajectory.csv"), delimiter=",", names=True)
    Q = np.column_stack([tr[f"q{i}"] for i in range(1, 7)])
    k_cut = int(np.argmax(tr["seg"] == 2))
    fig = plt.figure(figsize=(12, 5.5))
    for j, (q, t) in enumerate([(Q_HOME, "home pose"), (Q[k_cut], "cut start"), (np.zeros(6), "all joints at 0")]):
        draw(fig.add_subplot(1, 3, j + 1, projection="3d"), q, t)
    fig.suptitle("US-Cut 6 v1 links (SolidWorks), posed with the DH forward kinematics")
    fig.tight_layout()
    out = os.path.join(HERE, "..", "results", "cad_v1_assembly.png")
    fig.savefig(out, dpi=140); print("wrote", out)

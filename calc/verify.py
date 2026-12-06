"""
Numerical self-checks. Run:  python verify.py
Every check compares two INDEPENDENT ways of computing the same thing.
"""
import numpy as np
from params import N, Q_MIN, Q_MAX, MASS, COM, INERTIA, G
from kinematics import fk, fk_all, ik_all, ik, pose_error
from jacobian import jacobian, det_formula, static_torque
from dynamics import rne, gravity, mass_matrix

rng = np.random.default_rng(0)
results = []


def check(name, ok, detail):
    results.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def rand_q(margin=0.05):
    return rng.uniform(Q_MIN + margin, Q_MAX - margin)


# 1. IK -> FK round trip ---------------------------------------------------
n_pose, worst_p, worst_r, n_sol = 200, 0.0, 0.0, []
found_orig = 0
for _ in range(n_pose):
    q = rand_q()
    T = fk(q)
    sols = ik_all(T)
    n_sol.append(len(sols))
    for s in sols:
        dp, dr = pose_error(fk(s), T)
        worst_p, worst_r = max(worst_p, dp), max(worst_r, dr)
    # the original q must be one of the solutions (mod 2*pi)
    if any(np.allclose(np.angle(np.exp(1j * (s - q))), 0, atol=1e-6) for s in sols):
        found_orig += 1
check("IK->FK round trip (all 8 solutions, 200 poses)",
      worst_p < 1e-9 and worst_r < 1e-7,
      f"max pos err {worst_p:.2e} m, max rot err {worst_r:.2e} rad, "
      f"solutions per pose {min(n_sol)}-{max(n_sol)}")
check("IK recovers the original q", found_orig == n_pose, f"{found_orig}/{n_pose}")

# 2. Jacobian vs finite differences of FK ---------------------------------
def fd_jacobian(q, h=1e-6):
    J = np.zeros((6, N))
    T0 = fk(q)
    for k in range(N):
        dq = np.zeros(N); dq[k] = h
        T1 = fk(q + dq)
        J[:3, k] = (T1[:3, 3] - T0[:3, 3]) / h
        dR = (T1[:3, :3] - T0[:3, :3]) / h @ T0[:3, :3].T     # skew(w)
        J[3:, k] = [dR[2, 1], dR[0, 2], dR[1, 0]]
    return J

err = max(np.abs(jacobian(q) - fd_jacobian(q)).max() for q in [rand_q() for _ in range(50)])
check("Jacobian (velocity propagation) vs finite-difference FK", err < 1e-5, f"max err {err:.2e}")

# 3. det J closed form (partner's report) ---------------------------------
rel = []
for _ in range(200):
    q = rand_q()
    dn = np.linalg.det(jacobian(q, point="wrist", frame=6))
    df = det_formula(q)
    rel.append(abs(abs(dn) - abs(df)) / max(abs(dn), 1e-9))
check("det J = a2 d4 c3 (a2c2 - d4s23)(-s5)  (up to sign, wrist-centre J)",
      max(rel) < 1e-8, f"max rel err {max(rel):.2e}")

# 4. Gravity torque (RNE) vs gradient of potential energy (Lagrange) -------
def potential(q):
    Ts = fk_all(q)
    return sum(MASS[i] * G * (Ts[i + 1] @ np.append(COM[i], 1))[2] for i in range(N))

err = 0.0
for _ in range(50):
    q = rand_q(); h = 1e-6
    dU = np.array([(potential(q + h * e) - potential(q - h * e)) / (2 * h) for e in np.eye(N)])
    err = max(err, np.abs(gravity(q) - dU).max())
check("RNE gravity vs dU/dq (Lagrange)", err < 1e-5, f"max err {err:.2e} N*m")

# 5. Kinetic energy: 1/2 qd^T M qd vs sum of link energies -----------------
def kinetic(q, qd):
    Ts = fk_all(q)
    K = 0.0
    for i in range(N):
        # velocity of link i COM via finite differences of FK (independent of RNE)
        h = 1e-7
        Ts2 = fk_all(q + h * qd)
        pc = (Ts[i + 1] @ np.append(COM[i], 1))[:3]
        pc2 = (Ts2[i + 1] @ np.append(COM[i], 1))[:3]
        v = (pc2 - pc) / h
        dR = (Ts2[i + 1][:3, :3] - Ts[i + 1][:3, :3]) / h @ Ts[i + 1][:3, :3].T
        w0 = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])
        wi = Ts[i + 1][:3, :3].T @ w0
        K += 0.5 * MASS[i] * v @ v + 0.5 * wi @ INERTIA[i] @ wi
    return K

rel = 0.0
for _ in range(30):
    q, qd = rand_q(), rng.normal(size=N)
    M = mass_matrix(q)
    rel = max(rel, abs(0.5 * qd @ M @ qd - kinetic(q, qd)) / kinetic(q, qd))
check("1/2 qd^T M qd vs sum(1/2 m v^2 + 1/2 w^T I w)", rel < 1e-5, f"max rel err {rel:.2e}")

Ms = [mass_matrix(rand_q()) for _ in range(30)]
sym = max(np.abs(M - M.T).max() for M in Ms)
pd = min(np.linalg.eigvalsh(M).min() for M in Ms)
check("M(q) symmetric & positive definite", sym < 1e-10 and pd > 0,
      f"max asym {sym:.1e}, min eig {pd:.3e}")

# 6. Static tip force: RNE (g=0) vs J^T F ----------------------------------
err = 0.0
for _ in range(50):
    q = rand_q()
    f6 = rng.normal(size=3) * 20
    tau_rne = rne(q, np.zeros(N), np.zeros(N), g=0.0, f_tip=f6)
    R06 = fk_all(q)[-1][:3, :3]
    F0 = np.hstack([R06 @ f6, np.zeros(3)])
    err = max(err, np.abs(tau_rne - static_torque(q, F0)).max())
check("RNE tip force vs J^T F (Craig 5.105)", err < 1e-9, f"max err {err:.2e} N*m")

# 7. Generated URDF reproduces the DH forward kinematics ------------------
import os
import xml.etree.ElementTree as ET
from kinematics import rotx, roty, rotz, homog, T_B_0

urdf = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model", "uscut6_v1.urdf")
if os.path.exists(urdf):
    root = ET.parse(urdf).getroot()
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}

    def urdf_fk(q, tip="tcp"):
        chain, link = [], tip
        while link in joints:
            chain.append(joints[link]); link = joints[link].find("parent").get("link")
        T = np.eye(4); k = 0
        for j in reversed(chain):
            o = j.find("origin")
            xyz = np.array([float(x) for x in o.get("xyz").split()])
            r, p, y = [float(x) for x in o.get("rpy", "0 0 0").split()]
            T = T @ homog(rotz(y) @ roty(p) @ rotx(r), xyz)
            if j.get("type") == "revolute":
                T = T @ homog(rotz(q[k]), np.zeros(3)); k += 1
        return T

    err = max(np.abs(urdf_fk(q) - T_B_0 @ fk(q)).max() for q in [rand_q() for _ in range(100)])
    check("URDF chain FK == T_B_0 * DH FK (100 poses, tool tip)", err < 1e-6, f"max err {err:.2e}")
else:
    print("[SKIP] URDF check: run model/gen_urdf.py first")

print(f"\n{sum(results)}/{len(results)} checks passed")
raise SystemExit(0 if all(results) else 1)

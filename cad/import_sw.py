"""
Bring the SolidWorks build results into the model.

Reads  cad/sw/build_log.txt  (mass properties written by the macro)
       cad/sw/<part>.STL     (meshes exported by the macro)
Writes model/meshes/<part>.stl        (binary STL in metres, link frame)
       cad/link_massprops.json        (mass, COM, inertia per link, incl. actuators/tool)

Checks every part's SolidWorks bounding box against the design spec in
sw_links.py, so a wrongly built part is caught here, not in the sim.
Run:  python import_sw.py [path-to-sw-folder]
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sw_links import LINKS, ACTUATORS, TOOL_MASS, RHO_AL, bbox  # noqa: E402

SW = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "sw")
MESH_OUT = os.path.join(HERE, "..", "model", "meshes")


def read_log(path):
    parts = {}
    for line in open(path, encoding="utf-8", errors="replace"):
        if not line.startswith("MP,"):
            continue
        f = line.strip().split(",")
        name, v = f[1], [float(x) for x in f[2:]]
        vol, rho, mass = v[0], v[1], v[2]
        com = np.array(v[3:6])
        I = np.array(v[6:15]).reshape(3, 3)
        box = np.array(v[15:21])
        parts[name] = dict(vol=vol, rho=rho, mass=mass, com=com, I=I, lo=box[:3], hi=box[3:])
    return parts


def read_stl(path):
    raw = open(path, "rb").read()
    if raw[:5].lower() == b"solid" and b"facet" in raw[:400]:
        tri = []
        for line in raw.decode(errors="replace").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                tri.append([float(x) for x in line.split()[1:4]])
        return np.array(tri).reshape(-1, 3, 3)
    n = int(np.frombuffer(raw[80:84], "<u4")[0])
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(raw[84:84 + n * 50], rec)["v"].astype(float)


def write_stl(path, tris):
    tris = np.asarray(tris, np.float32)
    nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    rec = np.zeros(len(tris), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = nrm, tris
    with open(path, "wb") as fh:
        fh.write(b"US-Cut 6 link mesh, metres, link frame".ljust(80, b" "))
        fh.write(np.uint32(len(tris)).tobytes())
        fh.write(rec.tobytes())


def combine(items):
    """items: list of (mass, com(3), I_about_own_com(3x3)) -> total (m, com, I about com)."""
    m = sum(i[0] for i in items)
    c = sum(i[0] * np.asarray(i[1]) for i in items) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in items:
        d = np.asarray(ci) - c
        I += Ii + mi * (d @ d * np.eye(3) - np.outer(d, d))   # parallel-axis theorem (Craig 6.25)
    return m, c, I


def main():
    parts = read_log(os.path.join(SW, "build_log.txt"))
    os.makedirs(MESH_OUT, exist_ok=True)
    ok = True
    print("part    bbox check (SolidWorks vs spec)        STL units   mass(Al)")
    for name, prims in LINKS.items():
        p = parts[name]
        lo, hi = bbox(prims)
        err = max(np.abs(p["lo"] - lo).max(), np.abs(p["hi"] - hi).max())
        tris = read_stl(os.path.join(SW, f"{name}.STL"))
        ext = tris.reshape(-1, 3).max(0) - tris.reshape(-1, 3).min(0)
        scale = 0.001 if ext.max() > 5 else 1.0                       # mm -> m
        tris = tris * scale
        # SolidWorks' STL export moves the part to positive space: shift it back
        # so the mesh sits in the link frame (the SW bounding box is exact).
        tris = tris + (p["lo"] - tris.reshape(-1, 3).min(0))
        mlo, mhi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        merr = max(np.abs(mlo - lo).max(), np.abs(mhi - hi).max())
        good = err < 1.5e-3 and merr < 1.5e-3
        ok &= good
        write_stl(os.path.join(MESH_OUT, f"{name}.stl"), tris)
        print(f"{name:6s}  {'OK ' if good else 'BAD'} box err {err*1e3:5.2f} mm, mesh err {merr*1e3:5.2f} mm"
              f"   {'mm' if scale < 1 else 'm '}  {p['vol']*RHO_AL:6.3f} kg  ({len(tris)} tris)")
    if not ok:
        raise SystemExit("bounding-box check failed -- fix the SolidWorks build first")

    def struct(name):
        p = parts[name]
        k = RHO_AL / p["rho"]
        return (p["vol"] * RHO_AL, p["com"], p["I"] * k)

    out = {}
    for i in range(1, 7):
        name = f"link{i}"
        items = [struct(name)]
        for _, m, pos in ACTUATORS.get(name, []):
            items.append((m, np.array(pos, float), np.zeros((3, 3))))
        if name == "link6":
            t = parts["tool"]
            k = TOOL_MASS / t["mass"]
            items.append((TOOL_MASS, t["com"], t["I"] * k))
        m, c, I = combine(items)
        I = 0.5 * (I + I.T)
        out[name] = dict(mass=m, com=c.tolist(), inertia=I.tolist(),
                         structure_mass=items[0][0],
                         actuators=[a[0] for a in ACTUATORS.get(name, [])])
    b = struct("base")
    out["base"] = dict(mass=b[0], com=b[1].tolist(), inertia=b[2].tolist())
    with open(os.path.join(HERE, "link_massprops.json"), "w") as fh:
        json.dump(out, fh, indent=2)

    print("\nlink   total kg  (Al structure + actuators/tool)   COM [m] in {i}")
    tot = 0
    for i in range(1, 7):
        d = out[f"link{i}"]
        tot += d["mass"]
        print(f"  {i}    {d['mass']:6.3f}   ({d['structure_mass']:.3f} + {d['mass']-d['structure_mass']:.3f})"
              f"          {np.round(d['com'], 4)}")
    print(f"moving mass (links 1-6 + tool): {tot:.2f} kg")
    print("wrote cad/link_massprops.json and model/meshes/*.stl")


if __name__ == "__main__":
    main()

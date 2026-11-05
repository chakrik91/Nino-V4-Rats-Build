"""Independent checks of nino_v3.urdf against the Inventor data.
1 structure: 21 links, 20 revolute joints, single root, tree, meshes exist
2 physics: mass > 0, inertia positive definite + triangle inequality
3 geometry: forward kinematics at zero pose puts every joint exactly at the Inventor joint origin, and every
  mesh (posed by FK) lands exactly on the Inventor link bounding box
4 inertia sign check: compare off-diagonal signs with a uniform-density mesh inertia
5 optional: pybullet load + self-collision at zero pose + per-joint collision-free range sweep
"""
import json, os, sys, struct
import xml.etree.ElementTree as ET
import numpy as np

SP = os.path.dirname(os.path.abspath(__file__))
OUT = r"C:\Sirena-Technologies\Nino_V3\ESP_Assembly_R0.1\Kinematic\urdf"
R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)
BASE = np.array([-7.567, -12.344, -0.4]) / 1000.0
fails = []


def check(ok, msg):
    print(("  PASS " if ok else "  FAIL ") + msg)
    if not ok: fails.append(msg)


def rot(axis, q):
    a = np.asarray(axis, float); a /= np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def read_stl(p):
    d = open(p, "rb").read(); n = struct.unpack_from("<I", d, 80)[0]
    return np.frombuffer(d, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)["v"].astype(float)


def mesh_inertia(tris):  # unit density, about COM (signed tetrahedra)
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    v = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0; V = v.sum()
    com = ((a + b + c) * v[:, None]).sum(0) / 4.0 / V
    can = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0
    A = np.stack([a, b, c], axis=2)  # (n,3,3), columns = vertices
    C = np.einsum("n,nij,jk,nlk->il", 6 * v, A, can, A)
    C = C - V * np.outer(com, com)
    return V, com, np.trace(C) * np.eye(3) - C


def main():
    root = ET.parse(os.path.join(OUT, "nino_v3.urdf")).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    build = json.load(open(os.path.join(SP, "build.json")))
    lm = {l["link"]: l for l in json.load(open(os.path.join(SP, "linkmass.json"), encoding="utf-8-sig"))}
    print("1. structure")
    check(len(links) == 21, f"{len(links)} links (expect 21)")
    check(len(joints) == 20 and all(j.get("type") == "revolute" for j in joints), f"{len(joints)} revolute joints (expect 20)")
    children = [j.find("child").get("link") for j in joints]
    roots = [l for l in links if l not in children]
    check(roots == ["torso"], f"single root = {roots}")
    check(len(set(children)) == len(children), "every link has exactly one parent (tree, no loops)")
    for l in links.values():
        for m in l.iter("mesh"):
            p = os.path.join(OUT, m.get("filename"))
            if not os.path.exists(p): check(False, f"mesh missing {p}")
    check(all(os.path.exists(os.path.join(OUT, m.get("filename"))) for l in links.values() for m in l.iter("mesh")), "all mesh files exist")

    print("2. physics")
    total = 0
    for n, l in links.items():
        m = float(l.find("inertial/mass").get("value")); total += m
        i = l.find("inertial/inertia").attrib; I = np.array([[float(i["ixx"]), float(i["ixy"]), float(i["ixz"])], [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])], [float(i["ixz"]), float(i["iyz"]), float(i["izz"])]])
        ev = np.sort(np.linalg.eigvalsh(I))
        if not (m > 0 and ev[0] > 0 and ev[0] + ev[1] >= ev[2] * 0.999): check(False, f"{n}: mass {m}, principal inertia {ev}")
    check(True, f"all link masses > 0 and inertias physically valid; total mass {total*1000:.0f} g")

    print("3. geometry vs Inventor (zero pose)")
    jmap = {j.find("child").get("link"): j for j in joints}
    T = {"torso": (np.eye(3), R @ BASE)}  # torso frame origin, expressed in URDF axes
    order = ["torso"]
    while len(order) < len(links):
        for c, j in jmap.items():
            p = j.find("parent").get("link")
            if p in T and c not in T:
                xyz = np.array([float(v) for v in j.find("origin").get("xyz").split()])
                Rp, tp = T[p]; T[c] = (Rp, tp + Rp @ xyz); order.append(c)
    worst = 0
    for bj in build["joints"]:
        _, t = T[bj["child"]]; cad = R.T @ t * 1000.0
        worst = max(worst, np.abs(cad - np.array(bj["origin_mm"])).max())
        ax = np.array([float(v) for v in jmap[bj["child"]].find("axis").get("xyz").split()])
        if np.abs(R.T @ ax - np.array(bj["axis"])).max() > 1e-9: check(False, f"{bj['name']} axis mismatch")
    check(worst < 1e-3, f"FK joint origins match Inventor joint axes (worst {worst:.6f} mm)")
    worstb = 0
    for n in links:
        tris = read_stl(os.path.join(OUT, "meshes", f"{n}.stl")).reshape(-1, 3)
        Rl, tl = T[n]; w = (R.T @ (tris @ Rl.T + tl).T).T * 1000.0
        cad = read_stl(os.path.join(OUT, "cad_stl", f"{n}.stl")).reshape(-1, 3)   # Inventor's own export, CAD world mm
        worstb = max(worstb, np.abs(w - cad).max())
    check(worstb < 0.01, f"every FK-posed mesh vertex lands on Inventor's exported geometry (worst {worstb:.5f} mm)")

    print("4. inertia sign sanity (vs uniform-density mesh)")
    agree = tot = 0
    for n, l in links.items():
        tris = read_stl(os.path.join(OUT, "meshes", f"{n}.stl"))
        V, com, Iu = mesh_inertia(tris)
        if V <= 0: continue
        m = float(l.find("inertial/mass").get("value")); Iu *= m / V
        i = l.find("inertial/inertia").attrib
        for k, (a, b) in {"ixy": (0, 1), "ixz": (0, 2), "iyz": (1, 2)}.items():
            if abs(Iu[a, b]) > 0.15 * np.sqrt(Iu[a, a] * Iu[b, b]):  # only clearly non-zero terms
                tot += 1; agree += np.sign(Iu[a, b]) == np.sign(float(i[k]))
    check(tot == 0 or agree / tot >= 0.75, f"significant products of inertia agree in sign: {agree}/{tot}")

    print("5. simulator")
    try:
        import pybullet as pb
    except ImportError:
        print("  SKIP pybullet not installed"); pb = None
    if pb:
        cid = pb.connect(pb.DIRECT)
        rid = pb.loadURDF(os.path.join(OUT, "nino_v3.urdf"), flags=pb.URDF_USE_SELF_COLLISION | pb.URDF_USE_INERTIA_FROM_FILE)
        nj = pb.getNumJoints(rid); check(nj == 20, f"pybullet loaded robot with {nj} joints")
        names = [pb.getJointInfo(rid, i)[1].decode() for i in range(nj)]
        parent = {i: pb.getJointInfo(rid, i)[16] for i in range(nj)}
        def collisions():
            pb.performCollisionDetection(); hits = set()
            for c in pb.getContactPoints(rid, rid):
                a, b = c[3], c[4]
                if a == b or parent.get(a) == b or parent.get(b) == a: continue
                if c[8] < -0.002: hits.add(tuple(sorted((a, b))))
            return hits
        nm = lambda i: "torso" if i == -1 else pb.getJointInfo(rid, i)[12].decode()
        h = collisions(); check(not h, "no self-collision between non-adjacent links at zero pose (convex hulls, >2 mm)" + ("" if not h else f": {[(nm(a), nm(b)) for a, b in h]}"))
        print("  collision-free range per joint (others at 0, convex-hull collision, 2 mm tolerance):")
        res = {}
        for i, n in enumerate(names):
            lo, hi = pb.getJointInfo(rid, i)[8:10]; rng = []
            for sgn, lim in ((-1, lo), (1, hi)):
                q = 0.0; step = np.radians(2)
                while abs(q) < abs(lim):
                    pb.resetJointState(rid, i, q + sgn * step)
                    if collisions(): break
                    q += sgn * step
                rng.append(q)
            pb.resetJointState(rid, i, 0.0); res[n] = rng
            print(f"    {n:17s} {np.degrees(rng[0]):7.1f} .. {np.degrees(rng[1]):6.1f} deg")
        json.dump(res, open(os.path.join(SP, "joint_ranges.json"), "w"), indent=1)
        pb.disconnect()
    print("\nRESULT:", "ALL CHECKS PASSED" if not fails else f"{len(fails)} FAILED: {fails}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())

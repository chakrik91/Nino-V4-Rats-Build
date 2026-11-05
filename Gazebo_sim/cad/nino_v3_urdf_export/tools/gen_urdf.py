"""Generate nino_v3.urdf from the Inventor kinematic data.

Inputs (scratchpad): build.json (joints), linkmass.json (per-component mass props from Inventor)
                     Kinematic/urdf/cad_stl/<link>.stl (binary STL, mm, CAD world frame, zero pose)
Outputs: Kinematic/urdf/nino_v3.urdf, Kinematic/urdf/meshes/<link>.stl (metres, link frame), mass_report.txt

Frames: CAD world has robot facing -Y, up +Z, robot-left +X.  URDF (REP-103) base: x forward, y left, z up,
so v_urdf = R @ v_cad with R = [[0,-1,0],[1,0,0],[0,0,1]].  Every link frame sits at its parent joint origin with
base orientation (zero pose = the pose saved in ESP_Assembly_R0.1_TOP.iam).
"""
import json, os, struct, sys
import numpy as np

SP = os.path.dirname(os.path.abspath(__file__))
KIN = r"C:\Sirena-Technologies\Nino_V3\ESP_Assembly_R0.1\Kinematic"
OUT = os.path.join(KIN, "urdf")
R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)
BASE_ORIGIN_MM = np.array([-7.567, -12.344, -0.4])  # midpoint of the two hip-yaw joints (pelvis)

# ---- mass model: what each CAD component really weighs ----------------------------------------
AX12A_G, MX28_G = 54.6, 77.0          # Robotis datasheets (AX-12A; MX-28AT/AR protocol 2.0)
PLA_G_CM3 = 1.24                      # printed shells as solid PLA (edit if you print with low infill)
FR4_G_CM3 = 1.85                      # boards / modules without a real material
FIXED_G = {"Camera.ipt": 3.0}         # Raspberry Pi Camera v2 class module
AX_FILES = {"Solid1.ipt", "Solid10.ipt", "Solid11.ipt", "Solid12.ipt", "Solid13.ipt", "Solid14.ipt", "Solid15.ipt", "Solid16.ipt"}
MX_FILES = {"Solid1_1.ipt", "Solid1_2.ipt", "Solid1_3.ipt", "Solid1_4.ipt", "Solid1_5.ipt"}
BOARD_FILES = {"ESP32-P4-Module-DEV-KIT_20250427.iam", "Respeaker USB Mic Array v2.1.1_TOP (1).iam", "Speaker.iam"}
SERVO_LIMITS = {  # rad, N*m, rad/s
    "AX-12A": dict(lower=-2.618, upper=2.618, effort=1.5, velocity=5.9),
    "MX-28": dict(lower=-3.1416, upper=3.1416, effort=2.5, velocity=5.8),
}


def read_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * n != len(data):
        raise ValueError(f"{path}: not a binary STL ({len(data)} bytes for {n} triangles)")
    rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n, offset=84)
    return rec["v"].astype(float)  # (n,3,3)


def write_stl(path, tris):
    n = len(tris)
    e1, e2 = tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    nr = np.cross(e1, e2); ln = np.linalg.norm(nr, axis=1, keepdims=True); ln[ln == 0] = 1; nr /= ln
    rec = np.zeros(n, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = nr, tris
    with open(path, "wb") as f:
        f.write(b"nino_v3 link mesh (m, link frame)".ljust(80, b" ")); f.write(struct.pack("<I", n)); f.write(rec.tobytes())


def collision_hulls(tris, min_volume_m3=200e-9):
    """One convex hull per separate solid body in the link mesh; bodies under 200 mm^3 (SMD parts, screws) are dropped."""
    from scipy.spatial import ConvexHull
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    v = tris.reshape(-1, 3)
    key = np.round(v * 1e6).astype(np.int64)            # weld vertices at 1 micron
    _, vid = np.unique(key, axis=0, return_inverse=True); vid = vid.ravel()
    f = vid.reshape(-1, 3)
    e = np.r_[f[:, [0, 1]], f[:, [1, 2]]]
    n = vid.max() + 1
    ncomp, lab = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(n, n)), directed=False)
    flab = lab[f[:, 0]]
    hulls = []
    for c in range(ncomp):
        pts = tris[flab == c].reshape(-1, 3)
        pts = np.unique(np.round(pts / 1e-3) * 1e-3, axis=0)   # snap to a 1 mm grid -> far fewer hull faces, <= 0.9 mm change
        if len(pts) < 4: continue
        try: h = ConvexHull(pts)
        except Exception: continue
        if h.volume < min_volume_m3: continue
        hulls.append(h.points[h.simplices])
    return hulls


def component_mass_g(c, servo_vol):
    f = c["file"]
    if f in FIXED_G: return FIXED_G[f], "fixed"
    if f in AX_FILES: return AX12A_G * c["volume_cm3"] / servo_vol["AX"], "AX-12A share"
    if f in MX_FILES: return MX28_G * c["volume_cm3"] / servo_vol["MX"], "MX-28 share"
    if f in BOARD_FILES: return FR4_G_CM3 * c["volume_cm3"], "FR4 density"
    return PLA_G_CM3 * c["volume_cm3"], "PLA density"


def main():
    build = json.load(open(os.path.join(SP, "build.json")))
    lm = {l["link"]: l for l in json.load(open(os.path.join(SP, "linkmass.json"), encoding="utf-8-sig"))}
    joints = build["joints"]
    # volume of one complete servo (all its pieces) -> split datasheet mass by volume
    ax_ids = {}; mx_ids = {}
    for l in lm.values():
        for c in l["components"]:
            if c["file"] in AX_FILES:  # occurrence names like "AX-12A motor:3" / "AX-12A motor:3_2"
                k = c["occ"].split(":")[1].split("_")[0]; ax_ids[k] = ax_ids.get(k, 0) + c["volume_cm3"]
            if c["file"] in MX_FILES:
                k = c["occ"].split("__")[0]; mx_ids[k] = mx_ids.get(k, 0) + c["volume_cm3"]
    servo_vol = {"AX": np.mean(list(ax_ids.values())), "MX": np.mean(list(mx_ids.values()))}
    assert len(ax_ids) == 8 and len(mx_ids) == 12, (len(ax_ids), len(mx_ids))
    assert max(ax_ids.values()) / min(ax_ids.values()) < 1.001 and max(mx_ids.values()) / min(mx_ids.values()) < 1.001

    # Inventor inertia convention check: about COM (global axes) vs about origin
    about_origin_votes = 0; total = 0
    for l in lm.values():
        for c in l["components"]:
            m = c["mass_kg"]; x, y, z = np.array(c["com_mm"]) / 10.0  # cm
            if m <= 0: continue
            total += 1
            if c["I_kgcm2"][0] >= m * (y * y + z * z) * 0.999: about_origin_votes += 1
    about_origin = about_origin_votes > total / 2
    print(f"Inventor inertia convention: {'about ORIGIN' if about_origin else 'about COM'} ({about_origin_votes}/{total} votes)")

    child_of = {j["child"]: j for j in joints}
    frame_mm = {"torso": BASE_ORIGIN_MM}
    for j in joints: frame_mm[j["child"]] = np.array(j["origin_mm"], float)

    os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)
    report = ["link             mass_g   com_link_m (x,y,z)            components"]
    links_xml, joints_xml = [], []
    total_g = 0
    for lname, l in lm.items():
        p = frame_mm[lname]
        # mass / com / inertia in CAD world (SI: kg, m)
        M = 0.0; S = np.zeros(3); comps = []
        for c in l["components"]:
            g, why = component_mass_g(c, servo_vol)
            m = g / 1000.0
            com = np.array(c["com_mm"]) / 1000.0
            Ixx, Iyy, Izz, Ixy, Iyz, Ixz = np.array(c["I_kgcm2"]) * 1e-4  # kg m^2 (Inventor density)
            # Inventor returns the inertia-tensor entries directly (verified against mesh inertia: 0.05% vs 19% for the other sign)
            I = np.array([[Ixx, Ixy, Ixz], [Ixy, Iyy, Iyz], [Ixz, Iyz, Izz]])
            if about_origin:
                d = com; I = I - c["mass_kg"] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
            scale = m / c["mass_kg"] if c["mass_kg"] > 0 else 0.0
            comps.append((m, com, I * scale, c["occ"], g, why))
            M += m; S += m * com
        com_w = S / M
        Iw = np.zeros((3, 3))
        for m, com, I, *_ in comps:
            d = com - com_w; Iw += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        com_l = R @ (com_w - p / 1000.0)
        Il = R @ Iw @ R.T
        ev = np.linalg.eigvalsh(Il)
        assert ev.min() > 0, (lname, ev)
        total_g += M * 1000
        report.append(f"{lname:14s} {M*1000:8.1f}   ({com_l[0]:+.4f},{com_l[1]:+.4f},{com_l[2]:+.4f})   " +
                      ", ".join(f"{o}={g:.1f}g[{w}]" for _, _, _, o, g, w in comps))
        # mesh: CAD world mm -> link frame m (URDF axes)
        tris = read_stl(os.path.join(OUT, "cad_stl", f"{lname}.stl"))
        bmin, bmax = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        ib = np.array(l["box_mm"])  # Inventor RangeBox is conservative (loose on freeform faces): mesh must sit inside it and nearly fill it
        inside = (bmin >= ib[:3] - 0.5).all() and (bmax <= ib[3:] + 0.5).all()
        fill = ((bmax - bmin) / (ib[3:] - ib[:3])).min()
        if not inside or fill < 0.7:
            raise SystemExit(f"{lname}: STL box {np.r_[bmin,bmax]} vs Inventor box {ib} (inside={inside}, fill={fill:.2f}) - units/frame wrong")
        tl = ((tris.reshape(-1, 3) - p) / 1000.0) @ R.T
        write_stl(os.path.join(OUT, "meshes", f"{lname}.stl"), tl.reshape(-1, 3, 3))
        hulls = collision_hulls(tl.reshape(-1, 3, 3))
        coll_xml = []
        for k, h in enumerate(hulls):
            fn = f"meshes/collision/{lname}_{k:02d}.stl"; write_stl(os.path.join(OUT, fn), h)
            coll_xml.append(f'    <collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{fn}"/></geometry></collision>')
        report[-1] += f"  | {len(hulls)} collision hulls"
        links_xml.append(f"""  <link name="{lname}">
    <inertial>
      <origin xyz="{com_l[0]:.6f} {com_l[1]:.6f} {com_l[2]:.6f}" rpy="0 0 0"/>
      <mass value="{M:.6f}"/>
      <inertia ixx="{Il[0,0]:.9e}" ixy="{Il[0,1]:.9e}" ixz="{Il[0,2]:.9e}" iyy="{Il[1,1]:.9e}" iyz="{Il[1,2]:.9e}" izz="{Il[2,2]:.9e}"/>
    </inertial>
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="meshes/{lname}.stl"/></geometry><material name="body"/></visual>
""" + "\n".join(coll_xml) + "\n  </link>")
    for j in joints:
        pp, pc = frame_mm[j["parent"]], np.array(j["origin_mm"], float)
        xyz = R @ (pc - pp) / 1000.0; ax = R @ np.array(j["axis"], float)
        lim = SERVO_LIMITS["AX-12A" if any(k in j["name"] for k in ("neck", "head", "shoulder", "elbow")) else "MX-28"]
        joints_xml.append(f"""  <joint name="{j['name']}" type="revolute">
    <parent link="{j['parent']}"/><child link="{j['child']}"/>
    <origin xyz="{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f}" rpy="0 0 0"/>
    <axis xyz="{ax[0]:.0f} {ax[1]:.0f} {ax[2]:.0f}"/>
    <limit lower="{lim['lower']}" upper="{lim['upper']}" effort="{lim['effort']}" velocity="{lim['velocity']}"/>
    <dynamics damping="0.1" friction="0.0"/>
  </joint>""")
    urdf = ['<?xml version="1.0"?>', '<!-- Nino V3 humanoid. Generated from ESP_Assembly_R0.1 (Inventor) Kinematic/ link assemblies. -->',
            '<!-- Zero pose = pose saved in ESP_Assembly_R0.1_TOP.iam. Base frame: x forward, y left, z up, origin between hip-yaw joints. -->',
            '<robot name="nino_v3">', '  <material name="body"><color rgba="0.85 0.85 0.88 1"/></material>'] + links_xml + joints_xml + ["</robot>", ""]
    open(os.path.join(OUT, "nino_v3.urdf"), "w").write("\n".join(urdf))
    report.append(f"TOTAL {total_g:.1f} g")
    open(os.path.join(OUT, "mass_report.txt"), "w").write("\n".join(report) + "\n")
    print("\n".join(report[:1] + [r[:110] for r in report[1:]]))


if __name__ == "__main__":
    main()

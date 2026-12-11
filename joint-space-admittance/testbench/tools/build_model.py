#!/usr/bin/env python3
"""把整机 URDF 转成测试台用的轻量模型 model.js。
用法: python3 build_model.py <robot_description 目录> <输出 model.js> [--urdf 实际加载的.urdf] [--reuse 旧的 model.js]
  --urdf   运动链、质量、质心取自这份 URDF（例如从工控机导出的实际加载版本）；不给则用目录里的 robot_alfav3_mobile.urdf
  --reuse  网格没变时直接沿用旧 model.js 里已经减好面的网格，不用重新处理（也就不需要 trimesh）
每个 visual 网格做减面、16 位量化后以 base64 内嵌；运动链（关节原点、轴、限位）和各连杆质量、质心原样保留。"""
import sys, json, base64, hashlib, argparse, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument("root_dir"); ap.add_argument("out"); ap.add_argument("--urdf"); ap.add_argument("--reuse")
args = ap.parse_args()
root_dir, out = Path(args.root_dir), Path(args.out)
urdf = Path(args.urdf) if args.urdf else root_dir / "urdf" / "robot_alfav3_mobile.urdf"
raw = urdf.read_bytes(); r = ET.fromstring(raw)
f3 = lambda s, d=(0, 0, 0): [float(x) for x in s.split()] if s else list(d)
old = json.loads(Path(args.reuse).read_text().split("=", 1)[1].rstrip().rstrip(";")) if args.reuse else None
if old is None: import trimesh

def cluster(V, F, tgt):
    """顶点聚类减面：把落在同一小格里的顶点并成它们的平均点。对不封闭、零件很碎的 CAD 网格也稳定，
    不会像边折叠那样拉出尖刺。二分格子尺寸直到面数接近目标。"""
    def run(cell):
        key = np.floor(V / cell).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True); inv = inv.reshape(-1)
        n = inv.max() + 1; cnt = np.bincount(inv, minlength=n)[:, None]
        P = np.stack([np.bincount(inv, weights=V[:, k], minlength=n) for k in range(3)], 1) / cnt
        G = inv[F]; G = G[(G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 0] != G[:, 2])]
        _, keep = np.unique(np.sort(G, 1), axis=0, return_index=True)
        return P.astype(np.float32), G[np.sort(keep)]
    lo, hi = 1e-4, float(np.ptp(V, 0).max()) / 4
    for _ in range(14):
        mid = (lo * hi) ** 0.5; P, G = run(mid)
        if len(G) > tgt: lo = mid
        else: hi = mid
    return run(hi)

def budget(n_faces, link):
    if link in ("base_link", "arm_carriage"): n = 18000
    elif "tool" in link: n = 7000
    elif ("left_link" in link or "right_link" in link): n = 10000
    elif link.startswith("ultrasonic") or link.startswith("imu"): n = 300
    else: n = 2500
    return min(n_faces, n)

links, total_tris, src_tris = {}, 0, 0
for l in r.findall("link"):
    vis = []
    if old is not None:   # 沿用旧网格：要求每个连杆的 visual 数量、位姿都没变
        vis = old["links"][l.get("name")]; src = l.findall("visual")
        assert len(vis) == len([v for v in src if v.find("geometry/mesh") is not None]), l.get("name")
        for a, v in zip(vis, [v for v in src if v.find("geometry/mesh") is not None]):
            o = v.find("origin")
            assert np.allclose(a["xyz"], f3(o.get("xyz") if o is not None else None)) and np.allclose(a["rpy"], f3(o.get("rpy") if o is not None else None)), l.get("name")
        total_tris += sum(a["nf"] for a in vis); links[l.get("name")] = vis; continue
    for v in l.findall("visual"):
        m = v.find("geometry/mesh")
        if m is None: continue
        path = root_dir / m.get("filename").split("robot_description/")[1]
        mesh = trimesh.load(path, force="mesh", process=True)
        mesh.merge_vertices(digits_vertex=5)
        src_tris += len(mesh.faces)
        tgt = budget(len(mesh.faces), l.get("name"))
        V, F = np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.int32)
        if len(F) > tgt * 1.15:
            V, F = cluster(V, F, tgt)
        used = np.unique(F); remap = -np.ones(len(V), np.int64); remap[used] = np.arange(len(used))
        V, F = V[used], remap[F]
        wide = len(V) >= 65536
        lo, hi = V.min(0), V.max(0); span = np.where(hi - lo < 1e-9, 1, hi - lo)
        q = np.round((V - lo) / span * 65535).astype("<u2")
        o = v.find("origin"); mat = v.find("material"); col = mat.find("color") if mat is not None else None
        vis.append({"xyz": f3(o.get("xyz") if o is not None else None), "rpy": f3(o.get("rpy") if o is not None else None),
                    "scale": f3(m.get("scale"), (1, 1, 1)), "color": f3(col.get("rgba"))[:3] if col is not None else [.6, .64, .7],
                    "lo": lo.tolist(), "span": span.tolist(), "nv": int(len(V)), "nf": int(len(F)),
                    "v": base64.b64encode(q.tobytes()).decode(), "f": base64.b64encode(F.astype("<u4" if wide else "<u2").tobytes()).decode(), "w": int(wide)})
        total_tris += len(F); print(f"  {l.get('name'):28s} {len(mesh.faces):8d} -> {len(F)}", flush=True)
    links[l.get("name")] = vis

joints = []
for j in r.findall("joint"):
    o, a, lim = j.find("origin"), j.find("axis"), j.find("limit")
    joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
                   "xyz": f3(o.get("xyz") if o is not None else None), "rpy": f3(o.get("rpy") if o is not None else None),
                   "axis": f3(a.get("xyz") if a is not None else None, (0, 0, 1)),
                   "lower": float(lim.get("lower")) if lim is not None and lim.get("lower") else None,
                   "upper": float(lim.get("upper")) if lim is not None and lim.get("upper") else None})
# 各连杆的质量（kg）和质心（m，连杆坐标系）。没有 inertial 的连杆不出现在表里，按 0 质量处理
inertials = {}
for l in r.findall("link"):
    i = l.find("inertial")
    if i is None or i.find("mass") is None: continue
    o = i.find("origin")
    inertials[l.get("name")] = {"m": float(i.find("mass").get("value")), "c": f3(o.get("xyz") if o is not None else None)}
children = {j["child"] for j in joints}
model = {"source": urdf.name, "urdf_sha256": hashlib.sha256(raw).hexdigest(),
         "root": next(n for n in links if n not in children), "gravity": [0, 0, -9.80665],
         "links": links, "joints": joints, "inertials": inertials}
out.write_text("window.ROBOT_MODEL=" + json.dumps(model, separators=(",", ":")) + ";\n")
print(f"links {len(links)} joints {len(joints)} inertials {len(inertials)} triangles {src_tris} -> {total_tris}, {out.stat().st_size/1e6:.2f} MB")

#!/usr/bin/env python3
"""把 robot_description 的整机 URDF 转成测试台用的轻量模型 model.js。
用法: python3 build_model.py <robot_description 目录> <输出 model.js>
每个 visual 网格做减面、16 位量化后以 base64 内嵌；运动链（关节原点、轴、限位）原样保留。"""
import sys, json, base64, hashlib, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, trimesh, fast_simplification

root_dir, out = Path(sys.argv[1]), Path(sys.argv[2])
urdf = root_dir / "urdf" / "robot_alfav3_mobile.urdf"
raw = urdf.read_bytes(); r = ET.fromstring(raw)
f3 = lambda s, d=(0, 0, 0): [float(x) for x in s.split()] if s else list(d)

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
children = {j["child"] for j in joints}
model = {"source": "robot_description urdf/robot_alfav3_mobile.urdf", "urdf_sha256": hashlib.sha256(raw).hexdigest(),
         "root": next(n for n in links if n not in children), "links": links, "joints": joints}
out.write_text("window.ROBOT_MODEL=" + json.dumps(model, separators=(",", ":")) + ";\n")
print(f"links {len(links)} joints {len(joints)} triangles {src_tris} -> {total_tris}, {out.stat().st_size/1e6:.2f} MB")

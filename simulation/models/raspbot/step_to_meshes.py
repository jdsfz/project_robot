#!/usr/bin/env python3
"""Yahboom 공식 3D 파일(Raspbot-V2.STEP) → Gazebo 메시(meshes/*.glb) 변환기.

STEP 파일은 용량(69 MB) 때문에 저장소에 넣지 않는다. 받는 곳:
  http://www.yahboom.net/study/RASPBOT-V2 → Download → 3D_Model_File (Google Drive)

준비 (한 번만, 가상환경 권장):
  python3 -m venv ~/venv-cad && ~/venv-cad/bin/pip install cadquery-ocp numpy
실행:
  ~/venv-cad/bin/python step_to_meshes.py ~/Downloads/Raspbot-V2.STEP
그다음 python3 make_raspbot.py → python3 ../../examples/classroom/make_classroom.py

하는 일
  1) 원본 STEP 의 깨진 참조(면 자리에 점, 점 자리에 면) 몇 십 개를 찾아 그 면만 빼고 읽는다.
     (원본 그대로는 OpenCascade·gmsh 모두 면을 하나도 못 읽음. 빠지는 면은 약 50개 / 5792개)
  2) 면마다 색을 유지해 삼각형으로 쪼갠다.
  3) CAD 좌표(+Y 앞, +Z 위, mm)를 ROS 좌표(+x 앞, +y 왼쪽, +z 위, m)로 바꾸고,
     원점을 네 바퀴 중심의 가운데 바닥(= base_link)으로 옮긴다.
  4) 차체 1개 + 바퀴 4개(각자 바퀴 중심이 원점)로 나눠 glb 로 저장하고, 잰 치수를 출력한다.
"""
import json
import os
import re
import struct
import sys
import tempfile

import numpy as np

# ---- CAD 에서 잰 기준값 (mm, CAD 좌표). 바퀴 허브(노란 부품) 중심과 롤러 바닥에서 얻음 ----
WHEEL_X = (-116.62, 15.93)   # 왼쪽, 오른쪽 바퀴 중심 X
WHEEL_Y = (-88.98, 27.55)    # 뒤, 앞 바퀴 중심 Y
WHEEL_Z = 193.55             # 바퀴 중심 높이
GROUND_Z = 163.31            # 롤러 맨 아래 = 바닥
WHEEL_R_CUT = 31.0           # 이 반지름 안 + 바퀴 폭 안의 삼각형은 바퀴로 분류
WHEEL_INNER_X = (-100.5, -0.2)  # 왼쪽 바퀴는 X < -100.5, 오른쪽 바퀴는 X > -0.2

CX = sum(WHEEL_X) / 2
CY = sum(WHEEL_Y) / 2


def fix_step(src, dst):
    """깨진 참조를 가진 면을 OPEN_SHELL 에서 빼서 새 STEP 으로 저장."""
    with open(src, encoding="latin-1") as f:
        text = f.read()
    head, rest = text.split("DATA;", 1)
    data, tail = rest.split("ENDSEC;", 1)
    ents, order = {}, []
    for m in re.finditer(r"#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|$)", data, re.S):
        ents[int(m.group(1))] = m.group(2)
        order.append(int(m.group(1)))

    def typ(i):
        return ents.get(i, "").split("(")[0].strip()

    def refs(v):
        return [int(x) for x in re.findall(r"#(\d+)", v)]

    bad_edges = {k for k, v in ents.items()
                 if v.startswith("EDGE_CURVE") and any(typ(r) != "VERTEX_POINT" for r in refs(v)[:2])}

    def face_edges(fid):
        out = set()
        for b in refs(ents[fid])[:-1]:
            for oe in refs(ents[refs(ents[b])[0]]):
                out.add(refs(ents[oe])[-1])
        return out

    bad_faces = {k for k, v in ents.items() if v.startswith("ADVANCED_FACE") and face_edges(k) & bad_edges}
    for k, v in list(ents.items()):
        if v.startswith("OPEN_SHELL"):
            ids = [r for r in refs(v) if typ(r) == "ADVANCED_FACE" and r not in bad_faces]
            ents[k] = "OPEN_SHELL ( 'NONE', ( " + ", ".join(f"#{r}" for r in ids) + " ) )"
    with open(dst, "w", encoding="latin-1") as f:
        f.write(head + "DATA;\n" + "".join(f"#{k} = {ents[k]};\n" for k in order) + "ENDSEC;" + tail)
    print(f"깨진 모서리 {len(bad_edges)}개 → 면 {len(bad_faces)}개 제외")


def tessellate(step):
    """면별 색을 유지한 삼각형 목록: [(color(r,g,b), V(n,3) mm, F(m,3))]"""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.collections import Sequence_TDF_Label
    from OCP.Quantity import Quantity_Color, Quantity_TypeOfColor
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS, TopoDS_Shape
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("d"))
    r = STEPCAFControl_Reader()
    r.SetColorMode(True)
    r.ReadFile(step)
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    st.GetFreeShapes(roots)
    shape = TopoDS_Shape()
    st.GetShape_s(roots.Value(1), shape)
    BRepMesh_IncrementalMesh(shape, 0.3, False, 0.4, True)

    faces = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current())
        e.Next()
        c = Quantity_Color()
        col = (0.7, 0.7, 0.7)
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor(f, t, c):
                col = tuple(round(x, 3) for x in c.Values(Quantity_TypeOfColor.Quantity_TOC_sRGB))
                break
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        V = np.array([[p.X(), p.Y(), p.Z()] for p in
                      (tri.Node(i).Transformed(tr) for i in range(1, tri.NbNodes() + 1))])
        F = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
        if f.Orientation() == TopAbs_REVERSED:
            F = F[:, [0, 2, 1]]
        faces.append((col, V, F))
    print(f"면 {len(faces)}개, 삼각형 {sum(len(F) for _, _, F in faces)}개")
    return faces


def to_ros(V):
    """CAD mm (+Y 앞, +Z 위) → ROS m (+x 앞, +y 왼쪽, +z 위), 원점 = base_link"""
    return np.column_stack([V[:, 1] - CY, -(V[:, 0] - CX), V[:, 2] - GROUND_Z]) / 1000.0


def which_wheel(V):
    """면 하나가 통째로 어느 바퀴 안에 있으면 바퀴 이름, 아니면 None"""
    for side, xc in zip(("left", "right"), WHEEL_X):
        in_x = (V[:, 0] < WHEEL_INNER_X[0]) if side == "left" else (V[:, 0] > WHEEL_INNER_X[1])
        if not in_x.all():
            continue
        for end, yc in zip(("rear", "front"), WHEEL_Y):
            rad = np.hypot(V[:, 1] - yc, V[:, 2] - WHEEL_Z)
            if (rad <= WHEEL_R_CUT).all():
                return f"{end}_{side}_wheel"
    return None


def write_glb(path, groups):
    """groups: {color: [(V, F), ...]} → 색마다 primitive 하나인 glb"""
    bin_parts, views, accs, prims, mats = [], [], [], [], []
    offset = 0

    def add(arr, target, comp, typ, minmax=False):
        nonlocal offset
        b = arr.tobytes()
        pad = (-len(b)) % 4
        bin_parts.append(b + b"\0" * pad)
        views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(b), "target": target})
        offset += len(b) + pad
        acc = {"bufferView": len(views) - 1, "componentType": comp, "count": len(arr), "type": typ}
        if minmax:
            acc["min"], acc["max"] = arr.min(0).tolist(), arr.max(0).tolist()
        accs.append(acc)
        return len(accs) - 1

    for col, parts in groups.items():
        V = np.vstack([p[0] for p in parts]).astype(np.float32)
        offs = np.cumsum([0] + [len(p[0]) for p in parts[:-1]])
        F = np.vstack([p[1] + o for p, o in zip(parts, offs)]).astype(np.uint32)
        N = np.zeros_like(V)
        t = V[F]
        fn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        for k in range(3):
            np.add.at(N, F[:, k], fn)
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        pi = add(V, 34962, 5126, "VEC3", True)
        ni = add(N.astype(np.float32), 34962, 5126, "VEC3")
        ii = add(F.reshape(-1), 34963, 5125, "SCALAR")
        mats.append({"pbrMetallicRoughness": {"baseColorFactor": [*col, 1.0], "metallicFactor": 0.0,
                                              "roughnessFactor": 0.7}, "doubleSided": True})
        prims.append({"attributes": {"POSITION": pi, "NORMAL": ni}, "indices": ii, "material": len(mats) - 1})

    gltf = {"asset": {"version": "2.0", "generator": "step_to_meshes.py"},
            "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0}],
            "meshes": [{"primitives": prims}], "materials": mats,
            "buffers": [{"byteLength": offset}], "bufferViews": views, "accessors": accs}
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    binb = b"".join(bin_parts)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(binb)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(binb), 0x004E4942) + binb)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(here, "meshes")
    os.makedirs(out_dir, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        fixed = os.path.join(tmp, "fixed.step")
        fix_step(sys.argv[1], fixed)
        faces = tessellate(fixed)

    wheel_centers = {}
    for end, yc in zip(("rear", "front"), WHEEL_Y):
        for side, xc in zip(("left", "right"), WHEEL_X):
            wheel_centers[f"{end}_{side}_wheel"] = to_ros(np.array([[xc, yc, WHEEL_Z]]))[0]

    meshes = {"chassis": {}}
    meshes.update({k: {} for k in wheel_centers})
    for col, V, F in faces:
        w = which_wheel(V)
        P = to_ros(V)
        if w:
            P = P - wheel_centers[w]
        meshes[w or "chassis"].setdefault(col, []).append((P, F))

    for name, groups in meshes.items():
        path = os.path.join(out_dir, f"{name}.glb")
        write_glb(path, groups)
        ntri = sum(len(F) for parts in groups.values() for _, F in parts)
        print(f"  {name}.glb  삼각형 {ntri}  {os.path.getsize(path) / 1e6:.1f} MB")

    body = np.vstack([P for parts in meshes["chassis"].values() for P, _ in parts])
    lo, hi = body.min(0), body.max(0)
    print("\n[make_raspbot.py 에 넣을 값, m]")
    fl = wheel_centers["front_left_wheel"]
    print(f"  WHEELBASE = {2 * fl[0]:.5f}   TRACK = {2 * fl[1]:.5f}   WHEEL_R = {fl[2]:.5f}")
    print(f"  차체 x {lo[0]:.4f}..{hi[0]:.4f}  y {lo[1]:.4f}..{hi[1]:.4f}  z {lo[2]:.4f}..{hi[2]:.4f}")


if __name__ == "__main__":
    main()

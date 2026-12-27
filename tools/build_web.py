"""体験ページ(docs/)用のモデルを作る。元はアームの公式メッシュ(Apache 2.0)とチェスモデル。

公式グリッパのメッシュはGPLなので配布せず、外形寸法だけを合わせた回転体で代用する。
実機用の指と駒は、寸法の一部しかわかっていない。わからない所は「仮」と書いた値で作り、
本物の形(finger_chess/ と pieces/)が届いたら差し替える。
"""
import json
import sys
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

warnings.filterwarnings("ignore", category=DeprecationWarning)
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "reachability"))
from cobotta import ARM_JOINTS, ARM_LINKS, Cobotta, merged_urdf, xyz  # noqa: E402
from gripping import MODELS, PIECES                                                # noqa: E402

OUT = ROOT / "docs/models"
# 実機の資料にある値(mm)
TIP = 130                                                       # J6の面から指先まで
FINGER_LENGTH, NARROW, RUBBER = 93.9, 70, (10, 1, 30)           # 指の全長、細い部分の長さ、ゴムの幅・厚さ・長さ
HEIGHT = {"king": 62, "queen": 56, "bishop": 46, "knight": 39, "rook": 36, "pawn": 33}
VMAX = np.radians([23, 22, 42, 42, 42, 64])                     # 関節の速度の上限
# 仮の値
NARROW_SIZE, WIDE_SIZE = (10, 5), (14, 9)                       # 指の細い部分と根元の、幅と厚さ(mm)
WIDEN = 1.5                                                     # 駒の太さ。元の22 mmマス用を何倍にするか(キングの底で直径25.5 mm)


def gripper_body():
    """半径28 mmの円筒に丸みをつけた形。高さは公式と同じ35.2 mm。"""
    profile = [(0, 0), (24, 0), (27, 3), (28, 9), (28, 22), (26, 30), (23, 35.2), (0, 35.2)]
    return trimesh.creation.revolve(np.array(profile) / 1e3, sections=48)


def fingers():
    """内側の面をy=0とする指と、つかむ面のゴム。原点は手の取付面。"""
    def box(size, z0, z1, y0):
        b = trimesh.creation.box((size[0], size[1], z1 - z0))
        return b.apply_translation((0, y0 + size[1] / 2, (z0 + z1) / 2))
    w, t, length = RUBBER
    left = trimesh.util.concatenate([box(NARROW_SIZE, TIP - NARROW, TIP, t),
                                     box(WIDE_SIZE, TIP - FINGER_LENGTH, TIP - NARROW, t)]).apply_scale(1e-3)
    pad = box((w, t), TIP - length, TIP, 0).apply_scale(1e-3)
    turn = trimesh.transformations.rotation_matrix(np.pi, (0, 0, 1))
    return {"left_finger": left, "right_finger": left.copy().apply_transform(turn),
            "left_pad": pad, "right_pad": pad.copy().apply_transform(turn)}


def band(base):
    """土台に巻く、高さ80 mmの色の帯。"""
    low = base.vertices[base.vertices[:, 2] < 0.08][:, :2]
    outline = trimesh.convex.convex_hull(np.vstack([np.column_stack([low, np.full(len(low), z)]) for z in (0, 0.08)]))
    outline.vertices[:, :2] *= 1.015
    return outline


def main():
    robot = Cobotta("long")
    robot.tip = TIP / 1e3
    parts = {f"arm_{n}": robot.meshes[n] for n in ARM_LINKS}
    parts["gripper"] = gripper_body()
    parts["band"] = band(robot.meshes["base_link"])
    parts |= fingers()
    tall = {}
    for n in PIECES:
        mesh = trimesh.load_mesh(MODELS / f"meshes/{n}.stl")
        tall[n] = HEIGHT[n] / mesh.bounds[1, 2]
        parts[n] = mesh.apply_scale([WIDEN / 1e3, WIDEN / 1e3, tall[n] / 1e3])
    blob, meshes = [], {}
    at = 0
    for name, mesh in parts.items():
        smooth = trimesh.graph.smooth_shade(mesh, angle=np.radians(35))
        data = np.hstack([smooth.vertices[smooth.faces].reshape(-1, 3),
                          smooth.vertex_normals[smooth.faces].reshape(-1, 3)]).astype("<f4")
        meshes[name] = {"offset": at, "vertices": len(data)}
        blob.append(data.tobytes())
        at += len(blob[-1])
    urdf = ET.fromstring(merged_urdf("long"))
    joints = {j.get("name"): j for j in urdf.findall("joint")}
    pieces = {}
    for n in PIECES:
        link = ET.parse(MODELS / f"urdf/white_{n}.urdf").getroot().find("link")
        inertial = link.find("inertial")
        geoms = []
        for c in link.findall("collision"):
            shape = c.find("geometry")[0]
            size = ([float(shape.get("radius")), float(shape.get("length")) / 2] if shape.tag == "cylinder"
                    else [v / 2 for v in map(float, shape.get("size").split())])
            stretch = [WIDEN, tall[n]] if shape.tag == "cylinder" else [WIDEN, WIDEN, tall[n]]
            geoms.append({"type": shape.tag, "size": [a * b for a, b in zip(size, stretch)],
                          "pos": (xyz(c.find("origin")) * [WIDEN, WIDEN, tall[n]]).tolist()})
        above = parts[n].vertices[parts[n].vertices[:, 2] > 0.0115]
        # 太さと高さを変えた分だけ、質量と慣性も変える(同じ材料で刷ると考える)
        gain = WIDEN**2 * tall[n]
        ixx, iyy, izz = (float(inertial.find("inertia").get(k)) for k in ("ixx", "iyy", "izz"))
        inertia = [gain * ((i - izz / 2) * tall[n]**2 + izz / 2 * WIDEN**2) for i in (ixx, iyy)] + [gain * izz * WIDEN**2]
        pieces[n] = {"mass": gain * float(inertial.find("mass").get("value")),
                     "com": (xyz(inertial.find("origin")) * [WIDEN, WIDEN, tall[n]]).tolist(),
                     "inertia": inertia,
                     "geoms": geoms, "height": float(parts[n].bounds[1, 2]),
                     "radius": float(np.hypot(above[:, 0], above[:, 1]).max())}   # 指が入る高さより上での太さ
    data = {
        "meshes": meshes, "pieces": pieces,
        "joints": [{"pos": xyz(joints[j].find("origin")).tolist(), "axis": np.abs(xyz(joints[j].find("axis"))).tolist(),
                    "lower": float(lo), "upper": float(hi), "vmax": v}
                   for j, lo, hi, v in zip(ARM_JOINTS, robot.lower, robot.upper, VMAX.tolist())],
        "ik": {k: float(getattr(robot, k)) for k in
               ("shoulder_z", "upper_arm", "forearm", "elbow_skew", "wrist_side", "wrist_len", "tip")}}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "models.bin").write_bytes(b"".join(blob))
    (OUT / "models.json").write_text(json.dumps(data) + "\n")
    # JavaScript版の逆運動学を照合するための正解
    rng, cases = np.random.default_rng(0), []
    while len(cases) < 200:
        p, yaw = rng.uniform([0.1, -0.2, 0], [0.35, 0.2, 0.2]), 0.0
        q = robot.ik(p, yaw)
        m = np.nan_to_num(robot.limit_margin(q).min(-1), nan=-9)
        if m.max() > 0:
            cases.append({"p": p.tolist(), "yaw": yaw, "q": q[m.argmax()].tolist()})
    (ROOT / "tools/ik_cases.json").write_text(json.dumps(cases))
    print(f"models.bin {at/1e6:.2f} MB, 三角形 {sum(m['vertices'] for m in meshes.values())//3}")


if __name__ == "__main__":
    main()

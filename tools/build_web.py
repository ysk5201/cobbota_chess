"""体験ページ(docs/)用のモデルを作る。元はアームの公式メッシュ(Apache 2.0)、チェスモデル、自作の指。

公式グリッパのメッシュはGPLなので配布せず、外形寸法だけを合わせた回転体で代用する。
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
from cobotta import ARM_JOINTS, ARM_LINKS, LONG_FINGER, Cobotta, merged_urdf, xyz  # noqa: E402
from gripping import MODELS, PIECES                                                # noqa: E402

OUT = ROOT / "docs/models"


def gripper_body():
    """半径28 mmの円筒に丸みをつけた形。高さは公式と同じ35.2 mm。"""
    profile = [(0, 0), (24, 0), (27, 3), (28, 9), (28, 22), (26, 30), (23, 35.2), (0, 35.2)]
    return trimesh.creation.revolve(np.array(profile) / 1e3, sections=48)


def main():
    robot = Cobotta("long")
    parts = {f"arm_{n}": robot.meshes[n] for n in ARM_LINKS}
    parts["gripper"] = gripper_body()
    for n in ("left_finger", "right_finger"):
        parts[n] = trimesh.load_mesh(LONG_FINGER / f"{n}.stl").apply_scale(1e-3)
    for n in PIECES:
        parts[n] = trimesh.load_mesh(MODELS / f"meshes/{n}.stl").apply_scale(1e-3)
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
    vmax = [float(joints[j].find("limit").get("velocity")) for j in ARM_JOINTS]
    pieces = {}
    for n in PIECES:
        link = ET.parse(MODELS / f"urdf/white_{n}.urdf").getroot().find("link")
        inertial = link.find("inertial")
        geoms = []
        for c in link.findall("collision"):
            shape = c.find("geometry")[0]
            size = ([float(shape.get("radius")), float(shape.get("length")) / 2] if shape.tag == "cylinder"
                    else [v / 2 for v in map(float, shape.get("size").split())])
            geoms.append({"type": shape.tag, "size": size, "pos": xyz(c.find("origin")).tolist()})
        above = parts[n].vertices[parts[n].vertices[:, 2] > 0.0095]
        pieces[n] = {"mass": float(inertial.find("mass").get("value")), "com": xyz(inertial.find("origin")).tolist(),
                     "inertia": [float(inertial.find("inertia").get(k)) for k in ("ixx", "iyy", "izz")],
                     "geoms": geoms, "height": float(parts[n].bounds[1, 2]),
                     "radius": float(np.hypot(above[:, 0], above[:, 1]).max())}   # 指が入る高さより上での太さ
    place = json.loads((ROOT / "results/placement.json").read_text())["recommended"]
    data = {
        "meshes": meshes, "pieces": pieces, "placement_mm": place,
        "joints": [{"pos": xyz(joints[j].find("origin")).tolist(), "axis": np.abs(xyz(joints[j].find("axis"))).tolist(),
                    "lower": float(lo), "upper": float(hi), "vmax": v}
                   for j, lo, hi, v in zip(ARM_JOINTS, robot.lower, robot.upper, vmax)],
        "ik": {k: float(getattr(robot, k)) for k in
               ("shoulder_z", "upper_arm", "forearm", "elbow_skew", "wrist_side", "wrist_len", "tip")}}
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "models.bin").write_bytes(b"".join(blob))
    (OUT / "models.json").write_text(json.dumps(data) + "\n")
    # JavaScript版の逆運動学を照合するための正解
    rng, cases = np.random.default_rng(0), []
    while len(cases) < 200:
        p, yaw = rng.uniform([0.1, -0.2, 0], [0.35, 0.2, 0.2]), rng.uniform(0, np.pi)
        q = robot.ik(p, yaw)
        m = np.nan_to_num(robot.limit_margin(q).min(-1), nan=-9)
        if m.max() > 0:
            cases.append({"p": p.tolist(), "yaw": yaw, "q": q[m.argmax()].tolist()})
    (ROOT / "tools/ik_cases.json").write_text(json.dumps(cases))
    print(f"models.bin {at/1e6:.2f} MB, 三角形 {sum(m['vertices'] for m in meshes.values())//3}")


if __name__ == "__main__":
    main()

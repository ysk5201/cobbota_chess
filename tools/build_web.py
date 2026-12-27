"""体験ページ(docs/)用のモデルを作る。元はアームの公式メッシュ(Apache 2.0)とチェスモデル。

公式グリッパのメッシュはGPLなので配布せず、外形寸法だけを合わせた回転体で代用する。
指と駒は、実機用に印刷するSTL(assets/cobotta_chess_parts/)をそのまま使う。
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

OUT = ROOT / "docs/models"
PARTS = ROOT / "assets/cobotta_chess_parts"
TIP = 130                                                       # J6の面から指先まで(mm)
RUBBER = (10, 1, 30, 0.25)                                      # 指に貼るゴムの幅、厚さ、長さと、指が閉じたときの中央の面からのすき間
# 関節の速度と加速度の上限。公式ROSパッケージ(f489272)の denso_cobotta_moveit_config/config/joint_limits.yaml の値(rad/s, rad/s^2)。
# 公式のファイルにも「正しくないかもしれない」と書かれている
VMAX = np.array([0.4031710572, 0.3921754829, 0.725707903, 0.7391469382, 0.7391469382, 1.1093312726])
AMAX = np.array([1.46607, 1.46607, 2.44346, 3.29867, 3.29867, 4.88692])
# つかむときの指先の高さ(駒の底から)。実機用の計画の値(pieces/classic_profiles.py の GRASP_TIP)
GRASP = {"king": 35.9, "queen": 36.5, "bishop": 24.1, "knight": 11.4, "rook": 22.7, "pawn": 20.2}
PIECES = list(GRASP)
HEAD, CROSS = (1.11, 18.55), (3.1, 51.31)                       # ナイトの頭を載せる所(軸からのずれと高さ)、キングの十字の厚さと差し込む高さ
FACES = 3000                                                    # 1部品の面の数の上限
# 仮の値
DENSITY = 1.24e-3                                               # g/mm^3。PLAを中まで詰めて刷ったとき。実際の重さは量っていない


def gripper_body():
    """半径28 mmの円筒に丸みをつけた形。高さは公式と同じ35.2 mm。"""
    profile = [(0, 0), (24, 0), (27, 3), (28, 9), (28, 22), (26, 30), (23, 35.2), (0, 35.2)]
    return trimesh.creation.revolve(np.array(profile) / 1e3, sections=48)


def fingers():
    """本物の指と、つかむ面のゴム。原点は手の取付面、y=0は指が閉じたときの中央の面。"""
    w, t, length, gap = RUBBER
    left = trimesh.load_mesh(PARTS / "chess_finger_130.stl")
    left.apply_transform(trimesh.transformations.rotation_matrix(np.pi, (0, 1, 0))).apply_translation((0, 0, TIP)).apply_scale(1e-3)
    pad = trimesh.creation.box((w, t, length)).apply_translation((0, gap + t / 2, TIP - length / 2)).apply_scale(1e-3)
    turn = trimesh.transformations.rotation_matrix(np.pi, (0, 0, 1))
    return {"left_finger": left, "right_finger": left.copy().apply_transform(turn),
            "left_pad": pad, "right_pad": pad.copy().apply_transform(turn)}


def piece(name):
    """印刷した部品を組み立てた駒(mm)。ナイトの顔とキングの十字の面は+xを向く。"""
    def load(part):
        return trimesh.load_mesh(PARTS / f"{part}.stl")

    def placed(mesh, rows, move):
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = rows, move
        return mesh.apply_transform(m)
    parts = [load(name)]
    if name == "knight":                                        # 寝かせて印刷した左右の半分を起こして、貼り合わせる
        parts += [placed(load("knight_head_right"), [[-1, 0, 0], [0, 0, 1], [0, 1, 0]], (-HEAD[0], 0, HEAD[1])),
                  placed(load("knight_head_left"), [[1, 0, 0], [0, 0, -1], [0, 1, 0]], (-HEAD[0], 0, HEAD[1]))]
    if name == "king":
        parts.append(placed(load("king_cross"), [[0, 0, 1], [1, 0, 0], [0, 1, 0]], (-CROSS[0] / 2, 0, CROSS[1])))
    return parts


def cuts(parts, step=0.5):
    """高さごとの輪切り。(高さ, 軸からの最大の距離, xの半幅, xの中央, yの半幅)の列"""
    whole, rows = trimesh.util.concatenate(parts), []
    for z in np.arange(step / 2, whole.bounds[1, 2], step):
        p = whole.section(plane_origin=(0, 0, z), plane_normal=(0, 0, 1)).vertices
        lo, hi = p.min(0), p.max(0)
        rows.append((z, np.hypot(p[:, 0], p[:, 1]).max(), (hi[0] - lo[0]) / 2, (hi[0] + lo[0]) / 2, (hi[1] - lo[1]) / 2))
    return np.array(rows)


def solids(name, rows, step=0.5):
    """物理計算に使う簡単な形。太さの変化が1 mm以内の所をまとめて、円柱を積み重ねる。ナイトの頭と十字は箱、ポーンの頭は球"""
    flat = {"knight": HEAD[1], "king": CROSS[1]}.get(name, 1e9)
    ball = 20.6 if name == "pawn" else 1e9                      # ここから上が球(襟のすぐ上)
    out, i = [], 0
    while i < len(rows) and rows[i, 0] < ball:
        j, boxy = i + 1, rows[i, 0] > flat
        while j < len(rows) and rows[j, 0] < ball and (rows[j, 0] > flat) == boxy and np.ptp(rows[i:j + 1, 1]) < (2 if boxy else 1):
            j += 1
        half, mid, big = (j - i) * step / 2, (rows[i, 0] + rows[j - 1, 0]) / 2, rows[i:j].max(0)
        if boxy:
            out.append({"type": "box", "size": [big[2], big[4], half], "pos": [rows[i:j, 3].mean(), 0, mid]})
        else:
            out.append({"type": "cylinder", "size": [big[1], half], "pos": [0, 0, mid]})
        i = j
    if name == "pawn":
        radius, top = rows[rows[:, 0] > ball, 1].max(), rows[-1, 0] + step / 2
        out.append({"type": "sphere", "size": [radius], "pos": [0, 0, top - radius]})
    for g in out:
        g["size"], g["pos"] = [(np.array(g[k]) / 1e3).round(7).tolist() for k in ("size", "pos")]
    return out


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
    pieces = {}
    for n in PIECES:
        made = piece(n)
        solid = trimesh.util.concatenate(made)
        solid.density = DENSITY / 1e3                           # kg/mm^3
        rows = cuts(made)
        above = rows[rows[:, 0] > GRASP[n]]
        pieces[n] = {"mass": float(solid.mass), "com": (solid.center_mass / 1e3).round(7).tolist(),
                     "inertia": np.diag(solid.moment_inertia * 1e-6).tolist(), "geoms": solids(n, rows),
                     "height": round(float(solid.bounds[1, 2]) / 1e3, 5), "grasp": GRASP[n] / 1e3,
                     "grip": round(float(above[:, 1].max()) / 1e3, 5),          # 指が当たる所の、軸からの距離
                     "profile": (rows[1::2, 1] / 1e3).round(5).tolist()}         # 高さ1 mmごとの太さ。指が隣の駒に触れないかを調べる
        # 表示と輪郭の計算用に、面の数を減らす
        parts[n] = trimesh.util.concatenate([m.simplify_quadric_decimation(face_count=FACES) if len(m.faces) > FACES else m for m in made]).apply_scale(1e-3)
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
    # 指を箱に分けた形。もとの原点は標準の指の先(J6から60 mm)
    boxes = json.loads((PARTS / "collision_130.json").read_text())["left_finger"]["boxes"]
    slabs = [{"pos": [v / 1e3 for v in (x, y, z + 60)], "size": [v / 2e3 for v in size]} for x, y, z, *size in boxes]
    data = {
        "meshes": meshes, "pieces": pieces, "finger": slabs, "gap": 2 * RUBBER[3] / 1e3,
        "joints": [{"pos": xyz(joints[j].find("origin")).tolist(), "axis": np.abs(xyz(joints[j].find("axis"))).tolist(),
                    "lower": float(lo), "upper": float(hi), "vmax": v, "amax": a}
                   for j, lo, hi, v, a in zip(ARM_JOINTS, robot.lower, robot.upper, VMAX.tolist(), AMAX.tolist())],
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

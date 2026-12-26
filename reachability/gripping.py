"""駒が並んだ盤で、グリッパがどこまで下りられるかを実際の駒の形で調べ、results/gripping.md に書き出す。

座標はscene.pyの盤座標。腕は考えず、グリッパだけを真上から下ろす。
"""
import json
import warnings
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import coal
import numpy as np
import trimesh
import yaml

warnings.filterwarnings("ignore", category=DeprecationWarning)

from cobotta import GRIPPER_LINKS, ROOT, Cobotta, box, to_coal  # noqa: E402
from scene import Placement, Scene                               # noqa: E402

MODELS = ROOT / "assets/chess_sim_models"
PIECES = ["king", "queen", "bishop", "knight", "rook", "pawn"]
AROUND = [(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
_kit = _long = None


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def hit(a, b):
    return coal.collide(a[0], a[1], b[0], b[1], coal.CollisionRequest(), coal.CollisionResult()) > 0


class Kit:
    def __init__(self, cfg, finger="official"):
        self.robot, self.cfg = Cobotta(finger), cfg
        self.sq = cfg["board"]["square"] / 1e3
        self.height, self.shape = {}, {}
        for name in PIECES:
            mesh = trimesh.load(MODELS / f"meshes/{name}.stl")
            mesh.apply_scale(1e-3)
            self.height[name], self.shape[name] = mesh.bounds[1, 2], to_coal(mesh)
        poses = self.robot.fk(np.zeros(6))
        inv = poses["gripper_base"].inverse()
        self.rel = {n: (inv * poses[n]).act(self.robot.offsets[n]) for n in GRIPPER_LINKS}
        g = cfg["gripping"]
        self.yaws = np.radians(np.arange(0, 180, g["yaw_step"]))
        lo, hi, step = g["opening"]
        self.openings = np.arange(lo, hi + step / 2, step) / 1e3
        self.initial = {}
        for p in json.loads((MODELS / "initial_position.json").read_text()):
            x, y, _ = p["xyz_m"]                              # モデルのxはa→h、yは1→8
            self.initial[p["square"]] = (p["model"].split("_")[1], (y, -x), p["yaw_rad"] - np.pi / 2)

    def piece(self, name, xy, yaw=0.0):
        return self.shape[name], coal.Transform3s(rot_z(yaw), np.array([*xy, 0.0]))

    def initial_case(self, square):
        """初期配置の1駒と、その2マス以内の駒。対象の駒を原点に置く。"""
        name, at, yaw = self.initial[square]
        near = [self.piece(n, np.subtract(xy, at), a) for s, (n, xy, a) in self.initial.items()
                if s != square and np.abs(np.subtract(xy, at)).max() < 2.5 * self.sq]
        return name, self.piece(name, (0, 0), yaw), near

    def crowded_case(self, name, neighbour="king", yaw=0.0):
        """周囲8マスがすべて同じ駒の場合。キングは最も背が高く、ナイトは盤上10 mmより上で最も太い。"""
        return name, self.piece(name, (0, 0)), [
            self.piece(neighbour, (a * self.sq, b * self.sq), yaw) for a, b in AROUND]

    def gripper(self, tip, opening, yaw):
        down = rot_z(yaw) @ np.diag([1.0, -1.0, -1.0])
        side = {"gripper_base": 0, "left_finger": opening, "right_finger": -opening}
        return [(self.robot.shapes[n], coal.Transform3s(
            down, down @ (self.rel[n] + [0, side[n], 0]) + [0, 0, tip + self.robot.tip])) for n in GRIPPER_LINKS]

    def lowest_tip(self, case):
        """純正グリッパを開いたまま真上から1mmずつ下ろし、何にも触れずに行ける最低の指先高さ[mm]。"""
        _, target, near = case
        things, best = [target, *near], 60
        for yaw in self.yaws:
            for op in self.openings:
                free = 60                                     # 60 mmなら全駒より上
                for tip in range(59, 0, -1):
                    if any(hit(p, t) for p in self.gripper(tip / 1e3, op, yaw) for t in things):
                        break
                    free = tip
                best = min(best, free)
        return best

    def custom_thickness(self, case, width, yaws=None):
        """幅widthの直方体の指が、周囲にcustom_gapを残して入れる最大の厚さ[mm]。0なら入らない。

        指は上下に一様なので、最後の位置で触れなければ途中でも触れない。
        """
        _, target, near = case
        gap = self.cfg["gripping"]["custom_gap"] / 1e3
        tip, top, best = self.cfg["gripping"]["custom_tip"] / 1e3, 0.06, 0.0
        for yaw in self.yaws if yaws is None else yaws:
            for op in np.arange(1.0, 15.01, 0.5) / 1e3:
                thick = 0.0
                for t in np.arange(0.5, 15.01, 0.5) / 1e3:
                    parts = []
                    for sign in (1, -1):
                        shape, _ = box((width / 1e3 + 2 * gap, t + 2 * gap, top - tip), (0, 0, 0))
                        centre = rot_z(yaw) @ [0, sign * (op + t / 2), (top + tip) / 2]
                        parts.append((shape, coal.Transform3s(rot_z(yaw), centre)))
                    if any(hit(p, o) for p in parts for o in [target, *near]):
                        break
                    thick = t
                best = max(best, thick)
        return best * 1e3


def init(cfg):
    global _kit, _long
    _kit, _long = Kit(cfg), Kit(cfg, "long")


def make_case(key):
    kind, name = key
    if kind == "alone":
        return name, _kit.piece(name, (0, 0)), []
    if kind.startswith("knights"):                            # 白と黒では向きが逆になる
        return _kit.crowded_case(name, "knight", np.pi if kind.endswith("_black") else 0.0)
    return _kit.initial_case(name) if kind == "initial" else _kit.crowded_case(name)


def job(args):
    key, width = args
    case = make_case(key)
    if width in (None, "long"):
        return (_long if width else _kit).lowest_tip(case)
    return _kit.custom_thickness(case, width)


def main():
    cfg = yaml.safe_load(Path(__file__).with_name("config.yaml").read_text(encoding="utf-8"))
    init(cfg)
    g, h = cfg["gripping"], {n: _kit.height[n] * 1e3 for n in PIECES}
    # 初期配置は左右・白黒で鏡像なので、白の16駒を調べれば足りる
    white = [f + r for r in "12" for f in "abcdefgh"]
    keys = [("initial", s) for s in white] + [(k, n) for k in ("crowded", "alone") for n in PIECES]
    jobs = [(k, w) for k in keys for w in [None, "long", *g["custom_width"]] if w in (None, "long") or k[0] != "alone"]
    knights = [(k, n) for k in ("knights_white", "knights_black") for n in PIECES]
    jobs += [(k, w) for k in knights for w in ["long", *g["custom_width"]]]
    with ProcessPoolExecutor(4, initializer=init, initargs=(cfg,)) as pool:
        res = dict(zip(jobs, pool.map(job, jobs)))

    def cell(key, name):
        tip = res[key, None]
        over = h[name] - tip
        return f"{'○' if over >= g['min_overlap'] else '×'} {tip}(重なり{max(over, 0):.0f})"

    lines = ["| 駒 | 高さ | 単独 | 初期配置 | 周囲8マスがキング |", "|---|---|---|---|---|"]
    for n in PIECES:
        squares = [s for s in white if _kit.initial[s][0] == n]
        worst = max(squares, key=lambda s: res[("initial", s), None])
        lines.append(f"| {n} | {h[n]:.1f} | {cell(('alone', n), n)} | {cell(('initial', worst), n)} {worst} | {cell(('crowded', n), n)} |")
    ok = sum(h[_kit.initial[s][0]] - res[("initial", s), None] >= g["min_overlap"] for s in white)

    custom = ["| 指の幅 | 初期配置 | 周囲8マスがキング | 周囲8マスがナイト |", "|---|---|---|---|"]
    for w in g["custom_width"]:
        vals = [min(res[k, w] for k in keys + knights if k[0].startswith(kind)) for kind in ("initial", "crowded", "knights")]
        custom.append(f"| {w} | " + " | ".join("入らない" if not v else "厚さ 15 以上も可" if v > 14.9 else f"厚さ {v:.1f} まで" for v in vals) + " |")
    body = _kit.robot.meshes["gripper_base"].bounds[1, 2]
    reach = (_kit.robot.tip - body) * 1e3
    need = max(h.values()) + 2 - g["custom_tip"]
    longs = ["| 駒 | 初期配置 | 周囲8マスがキング | 周囲8マスがナイト |", "|---|---|---|---|"]
    for n in PIECES:
        worst = [max(res[k, "long"] for k in keys + knights if k[0].startswith(kind)
                     and (_kit.initial[k[1]][0] if kind == "initial" else k[1]) == n) for kind in ("initial", "crowded", "knights")]
        longs.append(f"| {n} | " + " | ".join(f"{'○' if v <= g['custom_tip'] else '×'} {v}" for v in worst) + " |")
    place = json.loads((ROOT / "results/placement.json").read_text())["recommended"]
    pick = dict(cfg, heights=dict(cfg["heights"], grasp_tip=g["custom_tip"]))
    reach_ok = Scene(_long.robot, pick).evaluate(Placement(**place))
    counts = {k: sum(r["ok"] and r["yaws"] == len(cfg["gripper_yaw"]) for r in v) for k, v in reach_ok.items()}
    out = ["# 駒が並んだ盤でつかめるか", "`./run_reachability.sh` が自動生成。単位は mm。",
           "## 純正グリッパ",
           "何にも触れずに下りられる最低の指先高さ(盤の上面から)。重なりは駒の頂上から指先までの長さ。"
           f"重なりが{g['min_overlap']} mm以上なら○。指の向きと開き量は最も有利なもの。初期配置の欄は、同じ種類で最も条件の悪いマス。",
           "\n".join(lines), f"初期配置でつかめる駒: {ok}/16(白。黒は鏡像で同じ)",
           "## 自作の指に許される太さ",
           f"指先を盤上 {g['custom_tip']} mm まで下ろすとき、全駒で使える指(直方体)の片側の厚さの上限。駒との間に{g['custom_gap']} mmのすき間を残す。15 mmまで調べた。", "\n".join(custom),
           "指は盤の対角方向に開くと、隣の駒の間に入りやすい。",
           f"必要な指の長さ: グリッパ本体から {need:.0f} mm 以上(純正は {reach:.1f} mm、差 {need - reach:.0f} mm)。"
           "本体がキングの頭の2 mm上に収まる長さ。",
           "## 作った長い指(`assets/long_finger/`)",
           f"触れずに下りられる最低の指先高さ。狙いの {g['custom_tip']} mm 以下なら○。", "\n".join(longs),
           f"推奨配置での到達性: つかむ高さ(指先 {g['custom_tip']} mm){counts['grasp']}/64、運ぶ高さ {counts['carry']}/64。"]
    (ROOT / "results").mkdir(exist_ok=True)
    (ROOT / "results/gripping.md").write_text("\n\n".join(out) + "\n", encoding="utf-8")
    print("\n\n".join(out))


if __name__ == "__main__":
    main()

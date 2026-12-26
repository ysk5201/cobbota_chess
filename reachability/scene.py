"""盤とロボットの配置、および1姿勢ごとの合否。

盤座標: 原点は盤上面の中心。xはロボットから遠ざかる向き、yは左、zは上。
"""
from dataclasses import dataclass

import coal
import numpy as np

from cobotta import ARM_LINKS, CONNECTED, GRIPPER_LINKS, LINKS, box, distance

FILES = "abcdefgh"
SQUARES = [f + str(r) for r in range(1, 9) for f in FILES]
SELF_PAIRS = [(a, b) for i, a in enumerate(LINKS) for b in LINKS[i + 1:]
              if frozenset((a, b)) not in CONNECTED]


@dataclass(frozen=True)
class Placement:
    distance: float
    height: float
    lateral: float


class Scene:
    def __init__(self, robot, cfg):
        self.robot, self.cfg = robot, cfg
        b, p = cfg["board"], cfg["piece"]
        self.sx, self.sy, self.th, self.sq = (b[k] / 1e3 for k in ("size_x", "size_y", "thickness", "square"))
        self.piece_h, self.piece_d = p["height"] / 1e3, p["diameter"] / 1e3
        self.grasp = cfg["heights"]["grasp_tip"] / 1e3
        self.carry = self.piece_h + cfg["heights"]["carry_clearance"] / 1e3 + self.grasp
        self.yaws = np.radians(cfg["gripper_yaw"])
        # ロボットは1段目(ランク1)の側に置く。反対側ならa1をh8と読み替える
        self.xy = np.array([[(r - 3.5) * self.sq, (3.5 - f) * self.sq] for r in range(8) for f in range(8)])

    def base(self, pl):
        """盤座標でのロボット原点(底面のJ1軸上)。"""
        return np.array([-self.sx / 2 - pl.distance / 1e3, pl.lateral / 1e3, -self.th + pl.height / 1e3])

    def targets(self, pl, tip_h):
        return np.column_stack([self.xy, np.full(64, tip_h)]) - self.base(pl)

    def obstacles(self, pl):
        """ロボット座標での障害物。盤とロボットは、共通の台の上にそれぞれ箱で底上げする。"""
        o = -self.base(pl)
        floor = min(0.0, pl.height / 1e3) - self.th         # 台の上面(盤座標)
        front = self.robot.meshes["base_link"].bounds
        obs = {
            "盤": box((self.sx, self.sy, -floor), o + [0, 0, floor / 2]),
            "台": box((2, 2, 0.1), o + [0, 0, floor - 0.05]),
        }
        if pl.height > 0:                                    # ロボットの底上げ台
            h = pl.height / 1e3
            size = front[1] - front[0]
            obs["底上げ台"] = box((size[0], size[1], h), [*(front.mean(0)[:2]), -h / 2])
        self.layer = box((8 * self.sq, 8 * self.sq, self.piece_h), o + [0, 0, self.piece_h / 2])
        return obs

    def clearances(self, q, obstacles, finger, held):
        """(種類, 相手) -> 距離。heldならキングをつかんだ状態で調べる。"""
        poses = self.robot.fk(q, finger)
        parts = self.robot.placed(poses)
        # 土台は台に接しているのが正常なので、盤とだけ比べる
        out = {("自己干渉", f"{a}-{b}"): distance(parts[a], parts[b]) for a, b in SELF_PAIRS}
        for name, o in obstacles.items():
            for link in LINKS:
                if name == "盤" or link != "base_link":
                    if not (name == "底上げ台" and link == "J1"):
                        out[(f"{name}と干渉", link)] = distance(parts[link], o)
        for link in ARM_LINKS:                                # 腕が駒の上面を払わないか
            out[("駒と干渉", link)] = distance(parts[link], self.layer)
        if held:
            flange = poses["gripper_base"]
            king = (coal.Cylinder(self.piece_d / 2, self.piece_h), coal.Transform3s(
                flange.rotation, flange.act(np.array([0, 0, self.robot.tip + self.grasp - self.piece_h / 2]))))
            for link in ARM_LINKS:
                out[("自己干渉", f"{link}-持った駒")] = distance(parts[link], king)
            for name, o in obstacles.items():
                out[(f"{name}と干渉", "持った駒")] = distance(king, o)
            out[("駒と干渉", "持った駒")] = distance(king, self.layer)
        return out

    def check(self, target, obstacles, finger, held):
        """1つの目標点を調べる。指の向きごとに試し、1つでも通れば成功。"""
        robot, results = self.robot, []
        for yaw in self.yaws:
            sols = robot.ik(target, yaw)
            sols = sols[~np.isnan(sols).any(-1)]
            if not len(sols):
                return dict(ok=False, reason="腕が届かない(距離)", yaws=0)
            margin = robot.limit_margin(sols)
            q = sols[margin.min(-1).argmax()]                 # 可動端から最も遠い候補
            m = robot.limit_margin(q)
            res = dict(ok=False, q=q, margin=np.degrees(m.min()), joint=int(m.argmin()) + 1)
            if m.min() < 0:
                j = res["joint"]
                res["reason"] = (f"J{j}が可動範囲外({np.degrees(q[j-1]):.1f}度、"
                                 f"範囲{np.degrees(robot.lower[j-1]):.0f}〜{np.degrees(robot.upper[j-1]):.0f}度)")
            else:
                c = self.clearances(q, obstacles, finger, held)
                key = min(c, key=c.get)
                res.update(clearance=c[key] * 1e3, nearest=key)
                res["ok"] = c[key] > 0
                res["reason"] = "" if res["ok"] else f"{key[0]}({key[1]})"
            results.append(res)
        good = [r for r in results if r["ok"]]
        best = max(good or results, key=lambda r: (r.get("clearance", -1), r["margin"]))
        return best | dict(yaws=len(good), worst=min((r["clearance"] for r in good), default=0.0))

    def evaluate(self, pl):
        obs = self.obstacles(pl)
        f = self.cfg["finger"]
        return {
            "grasp": [self.check(t, obs, f["open"] / 1e3, False) for t in self.targets(pl, self.grasp)],
            "carry": [self.check(t, obs, f["hold"] / 1e3, True) for t in self.targets(pl, self.carry)],
        }

    def joint_margins(self, pl, tip_heights):
        """関節余裕だけの高速評価。(高さ, 64) の度数、解なしは-180。q6は常に余裕があるため1向きで足りる。"""
        t = np.stack([self.targets(pl, h) for h in tip_heights])
        m = self.robot.limit_margin(self.robot.ik(t, 0.0)).min(-1)
        return np.degrees(np.nan_to_num(m, nan=-np.pi).max(-1))


def neighbour_diameter(robot, scene, tip_h, finger, yaw, height):
    """周囲8マスに高さheightの駒があるとき、純正グリッパに触れない最大の直径[m]。0なら細さによらず当たる。"""
    f = robot.fk(np.zeros(6), finger)
    c, s = np.cos(yaw), np.sin(yaw)
    down = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
    parts = []
    for n in GRIPPER_LINKS:
        rel = f["gripper_base"].inverse() * f[n]
        parts.append((robot.shapes[n], coal.Transform3s(
            down @ rel.rotation, down @ rel.act(robot.offsets[n]) + [0, 0, tip_h + robot.tip])))
    thin = 1e-4                                               # 駒の軸を細い棒で表し、その距離を半径とみなす
    gaps = [distance(p, (coal.Cylinder(thin, height), coal.Transform3s(
                np.eye(3), np.array([dx * scene.sq, dy * scene.sq, height / 2]))))
            for p in parts for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
    return 2 * (min(gaps) + thin) if min(gaps) > 0 else 0.0

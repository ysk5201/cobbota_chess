"""64マスの到達性を調べ、ロボットの配置を探索し、results/ に書き出す。"""
import argparse
import csv
import itertools
import json
import warnings
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

warnings.filterwarnings("ignore", category=DeprecationWarning)   # pycollada内部の警告

from cobotta import ROOT, Cobotta                                 # noqa: E402
from scene import FILES, SQUARES, Placement, Scene, neighbour_diameter  # noqa: E402

STATES = {"grasp": "つかむ高さ", "carry": "運ぶ高さ"}
OUT = ROOT / "results"
_scene = None


def init(cfg):
    global _scene
    _scene = Scene(Cobotta(), cfg)


def evaluate(pl):
    return _scene.evaluate(pl)


def grid(spec):
    lo, hi, step = spec
    return np.arange(lo, hi + step / 2, step)


def all_ok(result, min_clear, n_yaw):
    return all(r["ok"] and r["yaws"] == n_yaw and r["worst"] >= min_clear - 1e-3
               for rs in result.values() for r in rs)


def board_table(cells):
    lines = ["| | " + " | ".join(FILES) + " |", "|---" * 9 + "|"]
    for rank in range(8, 0, -1):
        lines.append(f"| **{rank}** | " + " | ".join(cells[(rank - 1) * 8:rank * 8]) + " |")
    return "\n".join(lines)


def ok_cells(rs):
    def cell(r):
        if r["ok"]:
            return f"○ {r['margin']:.0f}"
        if "joint" not in r:
            return "× 距離"
        return f"× J{r['joint']}" if r["margin"] < 0 else "× 干渉"
    return [cell(r) for r in rs]


def summary(result):
    lines = []
    for key, name in STATES.items():
        rs = result[key]
        bad = [(s, r["reason"]) for s, r in zip(SQUARES, rs) if not r["ok"]]
        lines.append(f"**{name}: {64 - len(bad)}/64 マス成功**(数字は最も厳しい関節の余裕、度)\n\n" + board_table(ok_cells(rs)))
        if bad:
            lines.append("失敗したマスと理由:\n\n" + "\n".join(f"- {s}: {why}" for s, why in bad))
    return "\n\n".join(lines)


def stats(result):
    rs = [r for v in result.values() for r in v if r["ok"]]
    return min(r["margin"] for r in rs), min(rs, key=lambda r: r["worst"])


def margin_job(job):
    return robust_margin(_scene, *job)


def robust_margin(scene, pl, tips):
    """設置誤差の箱の中心と8頂点、全高さ、全マスでの関節余裕の最小(度)。"""
    e = scene.cfg["search"]["placement_error"]
    shifts = [(0, 0, 0), *itertools.product((-e, e), repeat=3)]
    return min(scene.joint_margins(Placement(pl.distance + a, pl.height + b, pl.lateral + c), tips).min()
               for a, b, c in shifts)


def search(scene, pool, workers, cfg):
    """関節余裕の大きい順に並べ、干渉の条件も満たす最初の配置を選ぶ。

    余裕は0.5度単位に丸めて比べ、同点なら横ずれと底上げの小さい配置を優先する。
    """
    s = cfg["search"]
    tips = np.array(s["tip_heights"]) / 1e3
    tips = np.unique(np.r_[tips, scene.grasp, scene.carry])
    grids = [grid(s[k]) for k in ("distance", "height", "lateral")]
    cands = [Placement(*map(float, c)) for c in itertools.product(*grids)]
    margin = dict(zip(cands, pool.map(margin_job, [(pl, tips) for pl in cands], chunksize=50)))
    ranked = sorted((pl for pl in cands if margin[pl] > 0),
                    key=lambda pl: (-round(2 * margin[pl]), abs(pl.lateral), abs(pl.height), -margin[pl]))

    def first_ok(pls):
        for i in range(0, len(pls), workers):
            chunk = pls[i:i + workers]
            for pl, res in zip(chunk, pool.map(evaluate, chunk)):
                if all_ok(res, s["min_clearance"], len(scene.yaws)):
                    return pl, res
        return None, None

    best = first_ok(ranked)
    flat = first_ok([pl for pl in ranked if pl.height == 0])
    return margin, tips, best, flat


def lift_path(scene, pl):
    """つかむ高さから運ぶ高さまで、10mm以下の刻みで真上に持ち上げられるか。"""
    obs, steps = scene.obstacles(pl), int(np.ceil((scene.carry - scene.grasp) / 0.01)) + 1
    zs = np.linspace(scene.grasp, scene.carry, steps)
    worst_step, bad = 0.0, []
    paths = np.stack([scene.targets(pl, z) for z in zs])
    for i, square in enumerate(SQUARES):
        prev = None
        for t in paths[:, i]:
            sols = scene.robot.ik(t, scene.yaws[0])
            margins = np.nan_to_num(scene.robot.limit_margin(sols).min(-1), nan=-9)
            q = sols[margins.argmax()]
            if margins.max() < 0 or min(scene.clearances(q, obs, scene.cfg["finger"]["hold"] / 1e3, False).values()) <= 0:
                bad.append(square)
                break
            if prev is not None:
                worst_step = max(worst_step, np.degrees(np.abs(q - prev).max()))
            prev = q
    return bad, worst_step, steps


def margin_map(margin, cfg):
    s = cfg["search"]
    ds, hs = grid(s["distance"]), grid(s["height"])[::4]
    lines = ["| 高さ \\ 距離 | " + " | ".join(f"{d:.0f}" for d in ds) + " |", "|---" * (len(ds) + 1) + "|"]
    for h in hs[::-1]:
        cells = [margin[Placement(float(d), float(h), 0.0)] for d in ds]
        lines.append(f"| **{h:.0f}** | " + " | ".join("×" if m < 0 else f"{m:.0f}" for m in cells) + " |")
    return "\n".join(lines)


def neighbour_table(scene, cfg):
    narrow = cfg["piece"]["diameter"] / 2 + 1
    heights = (25, 35, cfg["piece"]["height"])
    lines = ["| 指先の高さ | 指の開き(片側) | " + " | ".join(f"隣の駒の高さ {h}" for h in heights) + " |", "|---" * 5 + "|"]
    for tip in (5, 15, 26, 35):
        for op in (cfg["finger"]["open"], narrow):
            cells = []
            for h in heights:
                d = max(neighbour_diameter(scene.robot, scene, tip / 1e3, op / 1e3, y, h / 1e3) for y in scene.yaws) * 1e3
                cells.append("不可" if d == 0 else "可" if d >= cfg["piece"]["diameter"] else f"直径{d:.0f}まで")
            lines.append(f"| {tip} | {op:g} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


def write_csv(path, results):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["placement", "square", "state", "ok", "reason", "joint_margin_deg", "tightest_joint",
                    "clearance_mm", "nearest", "yaws_ok"] + [f"q{i}_deg" for i in range(1, 7)])
        for label, result in results.items():
            for key in STATES:
                for sq, r in zip(SQUARES, result[key]):
                    q = np.degrees(r["q"]).round(2).tolist() if "q" in r else [""] * 6
                    w.writerow([label, sq, key, int(r["ok"]), r["reason"],
                                round(r["margin"], 2) if "margin" in r else "", r.get("joint", ""),
                                round(r["clearance"], 2) if "clearance" in r else "",
                                " ".join(r["nearest"]) if "nearest" in r else "", r["yaws"]] + q)


def draw(scene, pl, result, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(15, 6.5))
    for k, (state, sq) in enumerate((("grasp", "e1"), ("carry", "e1"), ("grasp", "a8"))):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        poses = scene.robot.fk(result[state][SQUARES.index(sq)]["q"], 0.0085)
        for n, m in scene.robot.meshes.items():
            tri = (m.triangles + scene.robot.offsets[n]) @ poses[n].rotation.T + poses[n].translation + scene.base(pl)
            ax.add_collection3d(Poly3DCollection(tri * 1e3, facecolor="#d9822b" if "finger" in n else "#9fb3c8",
                                                 edgecolor="#33475b", linewidth=.1))
        for (x, y), name in zip(scene.xy * 1e3, SQUARES):
            c = "#769656" if (FILES.index(name[0]) + int(name[1])) % 2 else "#eeeed2"
            h = scene.sq * 500
            ax.add_collection3d(Poly3DCollection([[(x-h, y-h, 0), (x+h, y-h, 0), (x+h, y+h, 0), (x-h, y+h, 0)]], facecolor=c))
        ax.set(xlim=(-330, 130), ylim=(-230, 230), zlim=(-20, 440), xlabel="x [mm]", zlabel="z [mm]",
               title=f"{state} {sq}")
        ax.view_init(12, -75)
        ax.set_proj_type("ortho")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def describe(pl):
    return f"距離 {pl.distance:.0f} mm / 高さ {pl.height:+.0f} mm / 横ずれ {pl.lateral:.0f} mm"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=Path(__file__).with_name("config.yaml"))
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    init(cfg)
    scene = _scene
    OUT.mkdir(exist_ok=True)
    first = Placement(**cfg["initial_placement"])
    with ProcessPoolExecutor(args.workers, initializer=init, initargs=(cfg,)) as pool:
        initial = pool.submit(evaluate, first)
        margin, tips, (best, best_res), (flat, flat_res) = search(scene, pool, args.workers, cfg)
        initial = initial.result()

    out = ["# 到達性検証の結果", "`./run_reachability.sh` が自動生成。前提と読み方はリポジトリのREADME.mdを参照。",
           f"つかむ高さは指先が盤上 {scene.grasp*1e3:.0f} mm、運ぶ高さは盤上 {scene.carry*1e3:.0f} mm。"
           "表の下端(ランク1)がロボット側。",
           f"## 1. 初期配置({describe(first)})", summary(initial)]
    results = {"initial": initial}
    lo_hi, err = f"{tips.min()*1e3:.0f}〜{tips.max()*1e3:.0f}", cfg["search"]["placement_error"]
    if best is None:
        out.append("## 2. 推奨配置\n\n探索範囲に、全条件を満たす配置はなかった。")
    else:
        results["recommended"] = best_res
        m, tight = stats(best_res)
        base = scene.base(best) * 1e3
        slack = min(scene.robot.reach_slack(scene.targets(best, t)).min() for t in tips) * 1e3
        out += [f"## 2. 推奨配置({describe(best)})",
                f"- J1軸の位置(盤の中心・上面が原点): x = {base[0]:.1f}, y = {base[1]:.1f}, ロボット底面 z = {base[2]:.1f} mm\n"
                f"- 2つの高さでの関節余裕の最小: {m:.1f} 度\n"
                f"- 指先 {lo_hi} mm の全高さ、かつ設置誤差±{err} mm での関節余裕の最小: {margin[best]:.1f} 度\n"
                f"- 同じ全高さで、届く限界までの距離の余裕の最小(誤差なし): {slack:.1f} mm\n"
                f"- すき間の最小: {tight['worst']:.1f} mm({tight['nearest'][0]}: {tight['nearest'][1]})",
                summary(best_res)]
        bad, step, n = lift_path(scene, best)
        out.append(f"真上への持ち上げ(つかむ高さから運ぶ高さまで{n}点): " + (
            f"64マスすべて同じ腕の形のまま可能。1刻みの関節変化は最大 {step:.1f} 度。" if not bad
            else "途中で失敗するマス: " + ", ".join(bad)))
        draw(scene, best, best_res, OUT / "recommended.png")
    if flat is not None and flat != best:
        results["no_riser"] = flat_res
        out.append(f"### 底上げなしの最良({describe(flat)})\n\n"
                   f"{sum(r['ok'] for v in flat_res.values() for r in v)}/128 成功。関節余裕の最小は2つの高さで {stats(flat_res)[0]:.1f} 度、"
                   f"全高さ・設置誤差込みで {margin[flat]:.1f} 度。")
    out += ["## 3. 配置ごとの関節余裕",
            f"横ずれ0、指先 {lo_hi} mm の全高さ・全マス・設置誤差±{err} mm での最小値(度)。×は届かないマスが出る配置。干渉はこの表に含まない。",
            margin_map(margin, cfg),
            "## 4. 参考: 隣の駒とグリッパ",
            "上の合否には含まない。周囲8マスすべてに駒があるとき、純正グリッパが触れずに降りられる駒の太さ(mm)。"
            "指の向きは4方向のうち最も有利なもの。「可」は直径17 mmの円柱でも当たらない、「不可」はどんなに細くても当たる。"
            "駒が指先より低ければ当たらない。", neighbour_table(scene, cfg)]
    (OUT / "report.md").write_text("\n\n".join(out) + "\n", encoding="utf-8")
    write_csv(OUT / "reachability.csv", results)
    (OUT / "placement.json").write_text(json.dumps(
        {"unit": "mm", "recommended": vars(best) if best else None, "no_riser": vars(flat) if flat else None},
        indent=2) + "\n")
    print("\n\n".join(out))


if __name__ == "__main__":
    main()

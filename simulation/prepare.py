"""Gazebo用のロボットと世界、1手ぶんの軌道を simulation/build/ に作る(ROSは不要)。

世界座標はチェスモデルと同じ: 原点は盤の底面中央、xはa→h、yは1→8、zは上。
"""
import argparse
import copy
import json
import re
import sys
import warnings
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

warnings.filterwarnings("ignore", category=DeprecationWarning)
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reachability"))
from cobotta import ARM_JOINTS, GRIPPER_DIR, LONG_FINGER, ROOT, Cobotta, load_mesh, merged_urdf  # noqa: E402
from gripping import MODELS, Kit, hit                                       # noqa: E402
from scene import SQUARES, Placement, Scene                       # noqa: E402

BUILD = HERE / "build"
FINGERS = ["joint_gripper", "joint_gripper_mimic"]


def sub(parent, tag, text=None, **attrs):
    e = ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})
    e.text = text
    return e


def cylinder_inertia(link, mass, radius, height, origin):
    old = link.find("inertial")
    if old is not None:
        link.remove(old)
    i = sub(link, "inertial")
    sub(i, "mass", value=mass)
    sub(i, "origin", xyz=origin, rpy="0 0 0")
    side = mass * (3 * radius**2 + height**2) / 12
    sub(i, "inertia", ixx=side, iyy=side, izz=mass * radius**2 / 2, ixy=0, ixz=0, iyz=0)


def official_masses():
    """ROS 1版の公式URDFにある各リンクの質量と慣性の近似(ROS 2版は全リンク1 kgの仮の値)。"""
    text = (GRIPPER_DIR / "cobotta.urdf.xacro").read_text()
    mass = dict(re.findall(r'name="(\w+)_mass" value="([\d.]+)"', text))
    found = re.findall(r'inertia_macro radius="([\d.]+)" height="([\d.]+)" mass="\$\{(\w+)_mass\}">\s*'
                       r'<origin rpy="[^"]*" xyz="([^"]*)"', text)
    return {("base_link" if n == "base" else n): (float(mass[n]), float(r), float(h), xyz) for r, h, n, xyz in found}


def make_robot(cfg, base):
    long = cfg["finger"] == "long"
    robot = ET.fromstring(merged_urdf(cfg["finger"]))
    links = {e.get("name"): e for e in robot.findall("link")}
    for name, (m, r, h, xyz) in official_masses().items():
        cylinder_inertia(links[name], m, r, h, xyz)
    # グリッパの質量は公開値がないため仮の値
    cylinder_inertia(links["gripper_base"], 0.15, 0.028, 0.035, "0 0 0.018")
    for name, side in (("left_finger", 1), ("right_finger", -1)):
        cylinder_inertia(links[name], 0.01, 0.01, 0.024, f"0 {side*0.005} -0.012")
        # つかむ面は直方体にして接触計算を安定させ、残りは実形状の凸包を0.5 mm外へずらして重ねる
        col = links[name].find("collision")
        hull = (load_mesh(LONG_FINGER / f"{name}.stl", 1e-3) if long
                else load_mesh(GRIPPER_DIR / f"{name}.dae")).convex_hull
        hull.export(BUILD / f"{name}_hull.stl")
        outer = copy.deepcopy(col)
        outer.find("origin").set("xyz", f"0 {side*0.0005} -0.06")
        outer.find("geometry/mesh").set("scale", "1 1 1")
        outer.find("geometry/mesh").set("filename", str(BUILD / f"{name}_hull.stl"))
        links[name].append(outer)
        col.find("origin").set("xyz", f"0 {side*0.002} {-0.0035 if long else -0.0115}")
        geo = col.find("geometry")
        geo.clear()
        sub(geo, "box", size="0.008 0.004 0.040" if long else "0.018 0.004 0.021")
        g = sub(robot, "gazebo", reference=name)
        sub(g, "mu1", "1.0")
        sub(g, "mu2", "1.0")
    for mesh in robot.iter("mesh"):
        mesh.set("filename", "file://" + mesh.get("filename"))
    for j in robot.findall("joint"):
        name, limit = j.get("name"), j.find("limit")
        if name == "joint_w":
            sub(j, "origin", xyz=" ".join(map(str, base)), rpy=f"0 0 {np.pi/2}")
        elif name in FINGERS:
            limit.set("effort", "6")                         # 公式設定のmin_effort
            # 公式URDFのmimicを残し、実機と同じく1つの指令で左右を連動させる
        elif name in ARM_JOINTS:
            limit.set("effort", "50")                        # 公開値がないため、支えられる仮の値
    control = sub(robot, "ros2_control", name="cobotta", type="system")
    sub(sub(control, "hardware"), "plugin", "gz_ros2_control/GazeboSimSystem")
    for name in ARM_JOINTS + FINGERS:
        j = sub(control, "joint", name=name)
        if name != "joint_gripper_mimic":
            sub(j, "command_interface", name="position")
        state = sub(j, "state_interface", name="position")
        start = dict(zip(ARM_JOINTS, cfg["start"])).get(name, 0.0)
        sub(state, "param", str(start), name="initial_value")
        sub(j, "state_interface", name="velocity")
    plugin = sub(sub(robot, "gazebo"), "plugin", filename="gz_ros2_control-system",
                 name="gz_ros2_control::GazeboSimROS2ControlPlugin")
    sub(plugin, "parameters", str(HERE / "controllers.yaml"))
    (BUILD / "cobotta.urdf").write_text(ET.tostring(robot, encoding="unicode"))


def make_world():
    text = (MODELS / "chess_world.sdf").read_text()
    extra = """
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <model name="viewer"><static>true</static><pose>-0.78 0.13 0.42 0 0.33 -0.32</pose><link name="l">
    <sensor name="camera" type="camera"><topic>viewer</topic><update_rate>5</update_rate><always_on>1</always_on>
      <camera><horizontal_fov>0.75</horizontal_fov><image><width>800</width><height>600</height></image>
      <clip><near>0.02</near><far>10</far></clip></camera></sensor></link></model>
"""
    text, n = re.subn(r'(<world name="chess">)', r"\1" + extra, text)
    assert n == 1
    (BUILD / "world.sdf").write_text(text)


def check_gripper(cfg, rcfg):
    """実際の指と駒の形で、元のマスと置くマスに下ろすときに何にも触れないことを確かめる。初期配置だけに対応。"""
    kit = Kit(rcfg, cfg["finger"])
    name, at, turn = kit.initial[cfg["from"]]
    others = [kit.piece(n, xy, a) for s, (n, xy, a) in kit.initial.items() if s != cfg["from"]]
    if cfg["to"] in kit.initial:
        raise SystemExit(f"{cfg['to']} には駒がある。駒を取る手は未対応")
    scene_xy = dict(zip(SQUARES, Scene(kit.robot, rcfg).xy))
    for square in ("from", "to"):
        xy = scene_xy[cfg[square]]
        near = [*others, kit.piece(name, xy, turn)]
        for tip in range(cfg["grasp_tip_mm"], 80):
            parts = kit.gripper(tip / 1e3, cfg["open_mm"] / 1e3, np.radians(cfg["yaw_deg"]))
            for shape, pose in parts:
                pose.setTranslation(pose.getTranslation() + np.array([*xy, 0]))
            if any(hit(p, o) for p in parts for o in near):
                raise SystemExit(f"{cfg[square]} でグリッパが駒に当たる(指先 {tip} mm)")


def line(robot, a, b, yaw, base, step=0.004):
    """盤座標の2点を結ぶ直線を、連続した関節角の列にする。"""
    n = max(2, int(np.ceil(np.linalg.norm(b - a) / step)) + 1)
    out = []
    for p in np.linspace(a, b, n):
        q = robot.ik(p - base, yaw)
        margin = np.nan_to_num(robot.limit_margin(q).min(-1), nan=-9)
        if margin.max() < 0:
            raise SystemExit(f"軌道の途中で届かない: {p}")
        out.append(q[margin.argmax()])
    if np.abs(np.diff(out, axis=0)).max() > 0.2:
        raise SystemExit("軌道の途中で腕の形が切り替わる")
    return np.array(out)


def timed(qs, robot_speed, scale):
    """各関節の最高速度のscale倍を超えないよう、滑らかな加減速で時刻を割り当てる。"""
    s = np.r_[0, np.cumsum(np.abs(np.diff(qs, axis=0) / robot_speed).max(1))]
    total = max(1.5 * s[-1] / scale, 0.4)                     # 3次の加減速では最高速度が平均の1.5倍
    u = s / s[-1]
    t = np.array([np.interp(x, 3 * v**2 - 2 * v**3, v) for v in [np.linspace(0, 1, 2001)] for x in u])
    return [{"t": float(a * total), "q": q.tolist()} for a, q in zip(t, qs)][1:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--move", default=HERE / "move.yaml")
    ap.add_argument("--unchecked", action="store_true", help="グリッパと駒の事前チェックを省く(失敗の検出を試すため)")
    args = ap.parse_args()
    cfg = yaml.safe_load(Path(args.move).read_text(encoding="utf-8"))
    rcfg = yaml.safe_load((ROOT / "reachability/config.yaml").read_text(encoding="utf-8"))
    place = json.loads((ROOT / "results/placement.json").read_text())["recommended"]
    BUILD.mkdir(exist_ok=True)
    if not args.unchecked:
        check_gripper(cfg, rcfg)
    robot = Cobotta(cfg["finger"])
    scene = Scene(robot, rcfg)
    base = scene.base(Placement(**place))                     # 盤座標(x: 1→8, y: h→a, 上面が0)
    world = [-base[1], base[0], base[2] + scene.th]           # 世界座標

    speed = robot.model.velocityLimit[[robot.model.joints[robot.model.getJointId(j)].idx_v for j in ARM_JOINTS]]
    yaw, grasp = np.radians(cfg["yaw_deg"]), cfg["grasp_tip_mm"] / 1e3
    carry = scene.piece_h + rcfg["heights"]["carry_clearance"] / 1e3 + grasp
    src, dst = (np.r_[scene.xy[SQUARES.index(cfg[k])], 0] for k in ("from", "to"))
    up, down = np.array([0, 0, carry]), np.array([0, 0, grasp + cfg["place_gap_mm"] / 1e3])
    centre = np.array([0, 0, 0.15])
    cfg["start"] = line(robot, centre, centre + 1e-6, yaw, base)[0].tolist()
    opened, closed = cfg["open_mm"] / 1e3, 0.0

    def arm(name, a, b):
        return {"name": name, "arm": timed(line(robot, a, b, yaw, base), speed, cfg["speed"])}

    steps = [
        {"name": "指を開く", "finger": opened},
        arm("駒の上へ", centre, src + up), arm("下ろす", src + up, src + [0, 0, grasp]),
        {"name": "つかむ", "finger": closed},
        arm("持ち上げる", src + [0, 0, grasp], src + up), arm("運ぶ", src + up, dst + up),
        arm("置く", dst + up, dst + down),
        {"name": "放す", "finger": opened},
        arm("離れる", dst + down, dst + up), arm("戻る", dst + up, centre)]
    make_robot(cfg, world)
    make_world()
    centre_of = {s: [float(-y), float(x)] for s, (x, y) in zip(SQUARES, scene.xy)}
    (BUILD / "plan.json").write_text(json.dumps(
        {"piece": cfg["piece"], "to": cfg["to"], "target": centre_of[cfg["to"]], "steps": steps,
         "arm_joints": ARM_JOINTS, "finger_joints": FINGERS[:1]}, ensure_ascii=False))
    print(f"計画: {cfg['piece']} を {cfg['from']} → {cfg['to']}、腕の動作 "
          f"{sum(s['arm'][-1]['t'] for s in steps if 'arm' in s):.1f} 秒")


if __name__ == "__main__":
    main()

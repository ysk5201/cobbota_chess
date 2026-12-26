"""COBOTTAの公式モデル、真下向き姿勢の逆運動学、干渉判定。

長さはm、角度はrad。寸法はすべて公式URDFから読む。
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin
import trimesh

ROOT = Path(__file__).resolve().parent.parent
ARM_DIR = ROOT / "third_party/denso_robot_ros2/denso_robot_descriptions/robots/cobotta"
GRIPPER_DIR = ROOT / "third_party/denso_cobotta_ros/denso_cobotta_descriptions/cobotta_description"
LONG_FINGER = ROOT / "assets/long_finger"
XACRO = "{http://www.ros.org/wiki/xacro}"

ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]
ARM_LINKS = ["base_link", "J1", "J2", "J3", "J4", "J5", "J6"]
GRIPPER_LINKS = ["gripper_base", "left_finger", "right_finger"]
LINKS = ARM_LINKS + GRIPPER_LINKS
# 機構としてつながっている組だけを除外する。公式SRDFが"Never"で省く組も調べる。
CONNECTED = {frozenset(p) for p in zip(ARM_LINKS, ARM_LINKS[1:])} | {
    frozenset(p) for p in [
        ("J6", "gripper_base"), ("J5", "gripper_base"),  # J6は厚さ3.5mmの円板でJ5とほぼ接する
        ("gripper_base", "left_finger"), ("gripper_base", "right_finger"),
        ("left_finger", "right_finger")]}


def merged_urdf(finger="official"):
    """ROS 2版のアームとROS 1版のグリッパを、公式の取付け(J6に恒等変換)で結合する。finger="long"で自作の指に替える。"""
    text = (ARM_DIR / "urdf/denso_robot_kinematics.xacro").read_text()
    text = text.replace("$(arg namespace)", "")
    text = re.sub(r'file:///[^"]*/meshes/', f"{ARM_DIR}/meshes/", text)
    robot = ET.Element("robot", name="cobotta")
    robot.extend(ET.fromstring(text).find(f"{XACRO}macro"))
    text = (GRIPPER_DIR / "parallel.urdf.xacro").read_text()
    text = text.replace("package://denso_cobotta_descriptions/cobotta_description", str(GRIPPER_DIR))
    robot.extend(e for e in ET.fromstring(text) if e.tag in ("link", "joint"))
    if finger == "long":
        for name in GRIPPER_LINKS[1:]:
            for mesh in robot.find(f"link[@name='{name}']").iter("mesh"):
                mesh.set("filename", str(LONG_FINGER / f"{name}.stl"))
                mesh.set("scale", "0.001 0.001 0.001")
    return ET.tostring(robot, encoding="unicode")


def xyz(origin):
    return np.array(origin.get("xyz").split(), float)


def load_mesh(path, scale=1.0):
    mesh = trimesh.load_mesh(path) if str(path).endswith(".stl") else trimesh.load(path).to_geometry()
    return mesh.apply_scale(scale)


def to_coal(mesh):
    bvh = coal.BVHModelOBBRSS()
    bvh.beginModel(len(mesh.faces), len(mesh.vertices))
    points, faces = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    for v in np.asarray(mesh.vertices, float):
        points.append(v)
    for f in mesh.faces.tolist():
        faces.append(coal.Triangle(*f))
    bvh.addSubModel(points, faces)
    bvh.endModel()
    return bvh


class Cobotta:
    def __init__(self, finger="official"):
        urdf = merged_urdf(finger)
        self.model = pin.buildModelFromXML(urdf)
        self.data = self.model.createData()
        root = ET.fromstring(urdf)
        self.meshes, self.shapes, self.offsets = {}, {}, {}
        for link in root.iter("link"):
            col = link.find("collision")
            if col is None:
                continue
            name = link.get("name")
            self.meshes[name] = load_mesh(
                col.find("geometry/mesh").get("filename"), float(col.find("geometry/mesh").get("scale", "1").split()[0]))
            self.shapes[name] = to_coal(self.meshes[name])
            self.offsets[name] = xyz(col.find("origin"))
        self.frame = {n: self.model.getFrameId(n) for n in LINKS}

        origin, limits = {}, {}
        for j in root.findall("joint"):
            if j.find("origin") is None:                 # world固定の関節
                continue
            origin[j.get("name")] = xyz(j.find("origin"))
            if j.find("limit") is not None:
                limits[j.get("name")] = [float(j.find("limit").get(k)) for k in ("lower", "upper")]
        self.lower, self.upper = np.array([limits[j] for j in ARM_JOINTS]).T
        self.shoulder_z = (origin["joint_1"] + origin["joint_2"])[2]
        self.upper_arm = origin["joint_3"][2]
        fore = origin["joint_4"] + origin["joint_5"]     # J3軸からJ5中心
        self.forearm = np.hypot(fore[0], fore[2])
        self.elbow_skew = np.arctan2(-fore[0], fore[2])
        self.wrist_side = -origin["joint_6"][1]          # J5中心から手先軸への横ずれ
        self.wrist_len = origin["joint_6"][2]
        self.tip = max((self.meshes[n].vertices[:, 2] + self.offsets[n][2]).max()
                       for n in GRIPPER_LINKS[1:]) + origin["joint_gripper"][2]  # フランジから指先
        # 下のikが前提とする軸配置。モデルが変わったら黙って誤答せず止める。
        assert abs(fore[1]) < 1e-9 and abs(origin["joint_6"][0]) < 1e-9
        assert np.allclose(origin["joint_1"][:2], 0) and np.allclose(origin["joint_2"][:2], 0)
        assert np.allclose(origin["joint_3"][:2], 0)

    def ik(self, tip_xyz, yaw):
        """指先を真下に向ける逆運動学の全候補。戻り値は (..., 4, 6)、解なしはNaN。

        真下向きではJ5軸が水平で前腕と直交するため、q4は0か180度に限られる。
        可動範囲は±170度なので180度は使えず、残るのは J1の前後 x 肘の上下 の4候補。
        (前腕が鉛直だとq4は任意だが、q5=180度が必要になり、これも範囲外)
        """
        x, y, z = np.moveaxis(np.asarray(tip_xyz, float), -1, 0)
        r = np.hypot(x, y)
        with np.errstate(invalid="ignore", divide="ignore"):
            side = np.arcsin(self.wrist_side / r)
            rho = np.sqrt(r**2 - self.wrist_side**2)
            w = z + self.tip + self.wrist_len - self.shoulder_z
            c = (rho**2 + w**2 - self.upper_arm**2 - self.forearm**2) / (2 * self.upper_arm * self.forearm)
            bend = np.arccos(c)
        out = []
        for q1, rh in ((np.arctan2(y, x) + side, rho), (np.arctan2(y, x) - np.pi - side, -rho)):
            for b in (bend, -bend):
                q2 = np.arctan2(rh, w) - np.arctan2(self.forearm * np.sin(b),
                                                   self.upper_arm + self.forearm * np.cos(b))
                q3 = b + self.elbow_skew
                q5 = np.pi - q2 - q3
                # 指の向きは180度対称なので、q6は±90度に収める
                q6 = (q1 - yaw + np.pi / 2) % np.pi - np.pi / 2
                out.append(np.stack([wrap(q1), wrap(q2), wrap(q3), q3 * 0, wrap(q5), q6 + q3 * 0], -1))
        return np.stack(out, -2)

    def reach_slack(self, tip_xyz):
        """J3が下限まで伸びたときの届く距離と、必要な距離との差[m]。負なら遠すぎる。"""
        x, y, z = np.moveaxis(np.asarray(tip_xyz, float), -1, 0)
        w = z + self.tip + self.wrist_len - self.shoulder_z
        need = np.sqrt(x**2 + y**2 - self.wrist_side**2 + w**2)
        bend = self.lower[2] - self.elbow_skew
        longest = np.sqrt(self.upper_arm**2 + self.forearm**2 + 2 * self.upper_arm * self.forearm * np.cos(bend))
        return longest - need

    def limit_margin(self, q):
        """各関節の可動端までの余裕。負なら範囲外。"""
        return np.minimum(q - self.lower, self.upper - q)

    def fk(self, q, finger=0.0):
        full = np.zeros(self.model.nq)
        for name, value in zip(ARM_JOINTS + ["joint_gripper", "joint_gripper_mimic"],
                               [*q, finger, -finger]):
            full[self.model.joints[self.model.getJointId(name)].idx_q] = value
        pin.forwardKinematics(self.model, self.data, full)
        pin.updateFramePlacements(self.model, self.data)
        return {n: self.data.oMf[i].copy() for n, i in self.frame.items()}

    def placed(self, poses):
        return {n: (self.shapes[n], coal.Transform3s(
            poses[n].rotation, poses[n].act(self.offsets[n]))) for n in LINKS}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def distance(a, b):
    """2物体の最短距離。干渉していれば0。"""
    if coal.collide(a[0], a[1], b[0], b[1], coal.CollisionRequest(), coal.CollisionResult()):
        return 0.0
    return max(0.0, coal.distance(a[0], a[1], b[0], b[1], coal.DistanceRequest(), coal.DistanceResult()))


def box(size, center):
    return coal.Box(*size), coal.Transform3s(np.eye(3), np.asarray(center, float))

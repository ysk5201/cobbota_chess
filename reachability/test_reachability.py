import unittest
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml

from cobotta import ARM_JOINTS, Cobotta, GRIPPER_DIR, GRIPPER_LINKS, wrap
from gripping import Kit
from scene import SQUARES, Placement, Scene

CFG = yaml.safe_load((Path(__file__).parent / "config.yaml").read_text())


def random_down_pose(robot, rng):
    """可動範囲内で、手先が真下を向く姿勢を直接作る。"""
    while True:
        q = rng.uniform(robot.lower, robot.upper)
        q[3], q[4] = 0, wrap(np.pi - q[1] - q[2])
        if (robot.limit_margin(q) > 0).all():
            return q


class Kinematics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = Cobotta()

    def tip(self, q):
        return self.robot.fk(q)["gripper_base"].act(np.array([0, 0, self.robot.tip]))

    def test_published_arm_lengths(self):
        self.assertAlmostEqual(self.robot.upper_arm, 0.165)
        self.assertAlmostEqual(self.robot.forearm * np.cos(self.robot.elbow_skew), 0.1775)

    def test_ik_matches_urdf_forward_kinematics(self):
        rng, n = np.random.default_rng(0), 0
        for _ in range(500):
            target, yaw = self.tip(random_down_pose(self.robot, rng)), rng.uniform(0, np.pi)
            for q in self.robot.ik(target, yaw):
                n += 1
                pose = self.robot.fk(q)["gripper_base"]
                np.testing.assert_allclose(self.tip(q), target, atol=1e-9)
                np.testing.assert_allclose(pose.rotation[:, 2], [0, 0, -1], atol=1e-9)
                opening = np.arctan2(pose.rotation[1, 1], pose.rotation[0, 1])
                self.assertAlmostEqual(np.sin(opening - yaw - np.pi / 2), 0, places=9)
        self.assertGreater(n, 1000)

    def test_ik_finds_every_known_reachable_pose(self):
        rng = np.random.default_rng(1)
        for _ in range(500):
            q = random_down_pose(self.robot, rng)
            err = np.abs(wrap(self.robot.ik(self.tip(q), 0.0)[:, :5] - q[:5])).max(-1)
            self.assertLess(err.min(), 1e-6)

    def test_reach_slack_matches_joint3_limit(self):
        rng = np.random.default_rng(3)
        for _ in range(100):
            q = random_down_pose(self.robot, rng)
            q[2] = self.robot.lower[2]
            q[4] = wrap(np.pi - q[1] - q[2])
            self.assertAlmostEqual(float(self.robot.reach_slack(self.tip(q))), 0, places=9)

    def test_numerical_ik_agrees_on_reachability(self):
        """式を使わない反復解法と、届く・届かないの判定が一致する。"""
        scene, rng = Scene(self.robot, CFG), np.random.default_rng(2)
        pl = Placement(**CFG["initial_placement"])
        targets = scene.targets(pl, scene.grasp)
        margins = scene.joint_margins(pl, [scene.grasp])[0]
        picks = [0, 3, 7, 8, 11, 24, 31, 56, 63]
        self.assertTrue((margins[picks] < 0).any() and (margins[picks] > 0).any())
        for i in picks:
            self.assertEqual(self.numerical(targets[i], rng), margins[i] >= 0, i)

    def numerical(self, target, rng):
        m, d = self.robot.model, self.robot.data
        idx = [m.joints[m.getJointId(j)].idx_q for j in ARM_JOINTS]
        fid = self.robot.frame["gripper_base"]
        flange = target + [0, 0, self.robot.tip]
        for _ in range(60):
            q = np.zeros(m.nq)
            q[idx] = rng.uniform(self.robot.lower, self.robot.upper)
            for _ in range(150):
                pin.computeJointJacobians(m, d, q)
                pin.updateFramePlacements(m, d)
                pose = d.oMf[fid]
                err = np.r_[flange - pose.translation, np.cross(pose.rotation[:, 2], [0, 0, -1])]
                if np.linalg.norm(err) < 1e-6 and pose.rotation[2, 2] < 0:
                    return True
                jac = pin.getFrameJacobian(m, d, fid, pin.LOCAL_WORLD_ALIGNED)[:, idx]
                step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-6 * np.eye(6), err)
                q[idx] = np.clip(q[idx] + np.clip(step, -.3, .3), self.robot.lower, self.robot.upper)
        return False


class Collision(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = Cobotta()
        cls.scene = Scene(cls.robot, CFG)
        cls.pl = Placement(120, 0, 0)
        cls.obs = cls.scene.obstacles(cls.pl)

    def at(self, tip_h, held=False):
        t = self.scene.targets(self.pl, tip_h)[27]
        return self.scene.check(t, self.obs, 0.0085, held)

    def test_board_is_detected(self):
        self.assertTrue(self.at(0.005)["ok"])
        self.assertAlmostEqual(self.at(0.005)["clearance"], 5, places=1)
        bad = self.at(-0.005)
        self.assertFalse(bad["ok"])
        self.assertIn("盤と干渉", bad["reason"])

    def test_held_king_clears_other_pieces_by_requested_gap(self):
        c = self.at(self.scene.carry, held=True)
        self.assertAlmostEqual(c["clearance"], CFG["heights"]["carry_clearance"], places=1)

    def test_self_collision_is_detected(self):
        q = np.radians([-4, 82, 132, -48, 36, -61])       # 手首が土台にめり込む姿勢
        c = self.scene.clearances(q, {}, 0.0, False)
        folded = min(v for k, v in c.items() if k[0] == "自己干渉")
        straight = min(v for k, v in self.scene.clearances(
            np.radians([0, 0, 30, 0, 60, 0]), {}, 0.0, False).items() if k[0] == "自己干渉")
        self.assertEqual(folded, 0)
        self.assertGreater(straight, 0)

    def test_finger_length(self):
        self.assertAlmostEqual(self.robot.tip, 0.060, places=4)
        body = self.robot.meshes[GRIPPER_LINKS[0]].bounds[1, 2]
        self.assertAlmostEqual(self.robot.tip - body, 0.0248, places=3)
        self.assertTrue(GRIPPER_DIR.exists())


class Gripping(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kit = Kit(CFG)

    def test_piece_frame_matches_scene(self):
        """モデルの座標から読んだ初期位置が、到達性の計算で使うマスの中心と一致する。"""
        xy = Scene(self.kit.robot, CFG).xy
        for square, (_, at, _) in self.kit.initial.items():
            np.testing.assert_allclose(at, xy[SQUARES.index(square)], atol=1e-9)

    def test_lone_king_stops_at_gripper_body(self):
        case = ("king", self.kit.piece("king", (0, 0)), [])
        self.assertEqual(self.kit.lowest_tip(case), 25)       # 49 - 24.8 を1mm単位に切り上げ

    def test_custom_finger_detects_neighbours(self):
        case = self.kit.crowded_case("king")
        # 盤上10mmより上のキングは半径5.6mm。内側は7.6以上、外側は14.4以下なので、0.5mm刻みで8.0〜14.0
        self.assertAlmostEqual(self.kit.custom_thickness(case, 6, [0.0]), 6.0)
        self.assertGreater(self.kit.custom_thickness(case, 6, [np.pi / 4]), 6.0)


if __name__ == "__main__":
    unittest.main()

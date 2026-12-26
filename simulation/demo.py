"""計画した軌道をコントローラに送り、駒が目的のマスに立ったかを確かめる。"""
import json
import math
import os
import sys
import time
from pathlib import Path

import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

BUILD = Path(__file__).resolve().parent / "build"


class Demo(Node):
    def __init__(self):
        super().__init__("chess_demo", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.plan = json.loads((BUILD / "plan.json").read_text())
        self.poses, self.joints, self.frames, self.worst = {}, {}, 0, 0.0
        # 駒の真の位置は採点にだけ使う。ros_gz_bridgeを通すと名前が落ちるため、Gazeboから直接読む
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/chess/dynamic_pose/info", self.on_poses)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(Image, "/viewer", self.on_image, qos_profile_sensor_data)
        self.clients_ = {k: ActionClient(self, FollowJointTrajectory, f"/{k}_controller/follow_joint_trajectory")
                         for k in ("arm", "gripper")}

    def on_poses(self, msg):
        for m in msg.pose:
            p, r = m.position, m.orientation
            if m.name.startswith(("white_", "black_")):
                tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (r.x**2 + r.y**2)))))
                self.poses[m.name] = (p.x * 1e3, p.y * 1e3, p.z * 1e3, tilt)

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def on_image(self, msg):
        (BUILD / f"frame_{self.frames:04d}.ppm").write_bytes(
            f"P6 {msg.width} {msg.height} 255\n".encode() + bytes(msg.data))
        self.frames += 1

    def wait(self, ready, what, limit=60):
        end = time.time() + limit
        while not ready():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() > end:
                raise SystemExit(f"時間切れ: {what}")

    def pause(self, seconds):
        start = self.get_clock().now().nanoseconds
        self.wait(lambda: self.get_clock().now().nanoseconds - start > seconds * 1e9, "シミュレーション時刻")

    def send(self, kind, joints, points):
        traj = JointTrajectory(joint_names=joints)
        for t, q in points:
            traj.points.append(JointTrajectoryPoint(
                positions=q, time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
        future = self.clients_[kind].send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        self.wait(future.done, "指令の受付")
        if not future.result().accepted:
            raise SystemExit("コントローラが軌道を拒否した")
        result = future.result().get_result_async()
        self.wait(result.done, "動作の完了", 300)
        if result.result().result.error_code != 0:
            raise SystemExit(f"動作に失敗: {result.result().result.error_string}")

    def run(self):
        plan = self.plan
        for c in self.clients_.values():
            self.wait(c.server_is_ready, "コントローラの起動")
        self.wait(lambda: len(self.poses) == 32 and self.joints, "駒と関節の状態")
        self.pause(1.0)
        before, log = dict(self.poses), []
        for s in plan["steps"]:
            if "arm" in s:
                self.send("arm", plan["arm_joints"], [(p["t"], p["q"]) for p in s["arm"]])
                self.pause(0.3)
                err = max(abs(self.joints[j] - q) for j, q in zip(plan["arm_joints"], s["arm"][-1]["q"]))
                self.worst = max(self.worst, math.degrees(err))
            else:
                self.send("gripper", plan["finger_joints"], [(0.8, [s["finger"]])])
                self.pause(0.5)
            x, y, z, tilt = self.poses[plan["piece"]]
            print(f"  {s['name']}: 駒 x={x:.1f} y={y:.1f} z={z:.1f} mm 傾き {tilt:.1f}度", flush=True)
            log.append({"step": s["name"], "piece_mm": [round(v, 2) for v in (x, y, z)], "tilt_deg": round(tilt, 2)})
        self.pause(0.5)
        x, y, z, tilt = self.poses[plan["piece"]]
        tx, ty = (v * 1e3 for v in plan["target"])
        off = math.hypot(x - tx, y - ty)
        others = {n: math.dist(before[n][:3], self.poses[n][:3]) for n in before if n != plan["piece"]}
        moved = max(others, key=others.get)
        fallen = [n for n, p in self.poses.items() if p[3] > 5]
        lifted = max(v["piece_mm"][2] for v in log)
        ok = off < 3 and tilt < 2 and abs(z - 20) < 1 and lifted > 60 and others[moved] < 1 and not fallen
        out = {"ok": ok, "piece": plan["piece"], "to": plan["to"], "position_error_mm": round(off, 2),
               "final_tilt_deg": round(tilt, 2), "max_lift_mm": round(lifted - 20, 1),
               "largest_shift_of_other_piece_mm": round(others[moved], 2), "fallen": fallen,
               "largest_joint_error_deg": round(self.worst, 3), "steps": log}
        (BUILD / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n")
        print(("成功" if ok else "失敗") + f": {plan['to']}の中心から {off:.2f} mm、傾き {tilt:.1f}度、"
              f"他の駒の最大のずれ {others[moved]:.2f} mm({moved})、倒れた駒 {fallen or 'なし'}", flush=True)
        return ok


if __name__ == "__main__":
    rclpy.init()
    ok = Demo().run()
    sys.stdout.flush()
    os._exit(0 if ok else 1)                                  # gz-transportが終了処理中に落ちるため、後始末を省く

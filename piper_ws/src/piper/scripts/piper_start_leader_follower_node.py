#!/usr/bin/env python3
"""原版 mode 0 示教反馈和 mode 1 回放的 ROS 2 节点。"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from piper_msgs.msg import PiperStatusMsg, PosCmd
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from piper_config import arm_parameters, load_config
from piper_x import PiperX


JOINT_NAMES = [f"joint{index}" for index in range(7)]
STATUS_FIELDS = ("ctrl_mode", "arm_status", "mode_feedback", "teach_status",
                 "motion_status", "trajectory_num", "err_code")


def quaternion_from_rpy(roll, pitch, yaw):
    sr, sp, sy = (math.sin(angle / 2.0) for angle in (roll, pitch, yaw))
    cr, cp, cy = (math.cos(angle / 2.0) for angle in (roll, pitch, yaw))
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class PiperNode(Node):
    def __init__(self):
        super().__init__("piper_start_all_node")
        operational = self.declare_parameters("", [
            ("side", "left"), ("mode", 0), ("auto_enable", False), ("allow_teleop_services", False),
        ])
        params = {param.name: param.value for param in operational}
        if params["side"] not in ("left", "right"):
            raise ValueError("side 必须为 left 或 right")
        # 直接运行节点也从项目 YAML 取默认值，launch 可传入已合并的逐侧覆盖。
        defaults = arm_parameters(load_config("arms"), params["side"])
        hardware = self.declare_parameters("", list(defaults.items()))
        params.update({param.name: param.value for param in hardware})
        side, channel, firmware = params["side"], params["can_port"], params["firmware"]
        self.mode = params["mode"]
        services = params["allow_teleop_services"]
        if self.mode not in (0, 1):
            raise ValueError("mode 必须为 0 或 1")
        if (self.mode == 1 or services) and not firmware:
            raise ValueError("控制功能需要已核实的 firmware")
        if params["publish_hz"] <= 0:
            raise ValueError("publish_hz 必须大于零")
        self.speed = {"j": params["joint_speed_percent"], "p": params["eef_speed_percent"]}
        if any(not 0 <= speed <= 100 for speed in self.speed.values()):
            raise ValueError("速度百分比必须在 0 至 100 之间")

        self.gripper_max_width = params["gripper_max_width_m"]
        self.gripper_force = params["gripper_force_n"]
        self.enable_timeout = params["enable_timeout_sec"]
        self.enable_retry = params["enable_retry_sec"]
        if not (self.gripper_max_width > 0 and self.gripper_force >= 0):
            raise ValueError("夹爪最大开口应大于零，夹持力应大于或等于零")
        if not 0 < self.enable_retry <= self.enable_timeout:
            raise ValueError("要求 0 < enable_retry_sec <= enable_timeout_sec")

        self.arm = PiperX(channel, firmware, params["max_frame_age_sec"], params["max_frame_skew_sec"])
        self.robot = self.arm.robot
        self.gripper = self.arm.gripper
        self.published_ns = {}
        self.motion_mode = None
        self.enabled = False
        self.enable_deadline = None
        self.next_enable_request = 0.0

        self.follower_pub = self.create_publisher(JointState, f"/follower/joint_{side}", 1)
        self.status_pub = self.create_publisher(PiperStatusMsg, f"/follower/arm_status_{side}", 1)
        self.pose_pub = self.create_publisher(PoseStamped, f"/follower/end_pose_{side}", 1)
        self.euler_pub = self.create_publisher(PosCmd, f"/follower/end_pose_euler_{side}", 1)
        if self.mode == 0:
            self.raw_pub = (self.create_publisher(String, "/piper/right/samples_v2", 64)
                            if side == "right" else None)
            self.raw_last = {}
            self.raw_sequence = 0
            self.leader_pub = self.create_publisher(JointState, f"/leader/joint_{side}", 1)
            if services:
                # 服务按逻辑侧别命名，换接 USB-CAN 后采集器的默认服务名仍然有效。
                for name, action in (
                    ("go_zero_leader", self.robot.move_leader_to_home),
                    ("go_zero_leader_follower", self.robot.move_leader_follower_to_home),
                    ("restore_leader_follower_mode", self.robot.restore_leader_drag_mode),
                ):
                    self.create_service(Trigger, f"/can_{side}/{name}", self._trigger(action))
        else:
            self.create_subscription(JointState, f"/leader/joint_{side}", self._joint_command, 1)
            self.create_subscription(PosCmd, f"/follower/pos_cmd_{side}", self._pose_command, 1)
            self.create_subscription(Bool, "/enable_flag", self._enable_command, 1)
            if params["auto_enable"]:
                self._request_enable()

        self.create_timer(1.0 / params["publish_hz"], self._tick)
        try:
            self.robot.connect()
        except Exception:
            self.robot.disconnect()
            raise
        self.get_logger().info(
            f"{side} {channel} mode={self.mode}, firmware={firmware or 'common-feedback (read only)'}"
        )

    def _joint_state(self, position, velocity, effort):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position, msg.velocity, msg.effort = position, velocity, effort
        return msg

    def _publish_snapshot(self, publisher, groups, *values):
        msg = self._joint_state(*values)
        if self.mode == 0:
            # 定时器可能多次读到同一份缓存，不能用新的发布时间伪造新样本。
            ns = self.arm.snapshot_ns[groups]
            if ns == self.published_ns.get(groups):
                return
            self.published_ns[groups] = ns
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        publisher.publish(msg)

    def _tick(self):
        if self.robot.has_comm_error():
            raise RuntimeError(f"CAN 通信错误：{self.robot.get_comm_error()}")
        follower = self.arm.follower_joints()
        if follower is not None:
            self._publish_snapshot(self.follower_pub, self.arm.follower_groups, *follower)
        else:
            self.get_logger().warning("等待从臂完整六轴和宽度模式夹爪反馈", throttle_duration_sec=5.0)
        self._publish_status()
        pose = self.arm.flange_pose()
        if pose is not None:
            self._publish_pose(pose, follower)
        if self.mode == 0:
            if self.raw_pub is not None and self.raw_pub.get_subscription_count():
                self._publish_raw()
            leader = self.arm.leader_joints()
            if leader is not None:
                positions, grip_force = leader
                # 共线目标帧只给夹爪指令力；NaN 明确标记无关节力矩来源。
                self._publish_snapshot(self.leader_pub, self.arm.leader_groups,
                                       positions, [], [math.nan] * 6 + [grip_force])
            else:
                self.get_logger().warning("等待主臂六轴和宽度模式夹爪广播目标", throttle_duration_sec=5.0)
        elif self.enable_deadline is not None:
            self._poll_enable()

    def _publish_raw(self):
        # 不更改旧话题。一个包携带本次更新的所有流，整数纳秒不经过浮点数组。
        rows = dict(self.arm.acquisition_samples())
        feedback = self.robot.get_arm_status()
        if self.arm.fresh(feedback):
            stamp = feedback.timestamp
            row = {key: int(getattr(feedback.msg, key)) for key in STATUS_FIELDS}
            if feedback.timestamp == stamp:
                rows["follower/status"] = dict(timestamp_ns=round(stamp*1e9), **row)
        updates = {}
        for key, row in rows.items():
            stamp = row["timestamp_ns"]
            signature = row.get("subframe_ns", (stamp,))
            last = self.raw_last.get(key)
            # 不把仅部分子帧刷新的组合再发布成新目标。
            if last and any(a <= b for a, b in zip(signature, last)):
                continue
            self.raw_last[key] = signature
            updates[key] = row
        if updates:
            self.raw_sequence += 1
            packet = [self.raw_sequence, time.time_ns(), updates]
            self.raw_pub.publish(String(data=json.dumps(packet, separators=(",", ":"))))

    def _publish_status(self):
        feedback = self.robot.get_arm_status()
        if not self.arm.fresh(feedback):
            return
        status = feedback.msg
        msg = PiperStatusMsg()
        for field in STATUS_FIELDS:
            setattr(msg, field, int(getattr(status, field)))
        for index in range(1, 7):
            for field in (f"joint_{index}_angle_limit", f"communication_status_joint_{index}"):
                setattr(msg, field, getattr(status.err_status, field))
        self.status_pub.publish(msg)

    def _publish_pose(self, pose, follower):
        x, y, z, roll, pitch, yaw = pose
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = quaternion_from_rpy(roll, pitch, yaw)
        self.pose_pub.publish(msg)
        if follower is not None:
            self.euler_pub.publish(PosCmd(
                x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, gripper=follower[0][6],
            ))

    def _trigger(self, action):
        def callback(_request, response):
            try:
                action()
            except (RuntimeError, OSError, ValueError) as exc:
                response.message = str(exc)
            else:
                response.success = True
                response.message = "CAN 请求已发送"
            return response

        return callback

    def _request_enable(self):
        now = time.monotonic()
        self.enable_deadline = now + self.enable_timeout
        self.next_enable_request = now

    def _poll_enable(self):
        now = time.monotonic()
        if now >= self.enable_deadline:
            self.enable_deadline = None
            self.get_logger().error("从臂使能超时")
            return
        if now < self.next_enable_request:
            return
        self.next_enable_request = now + self.enable_retry
        self.robot.enable()
        grip = self.gripper.get_gripper_status()
        if self.robot.get_joint_enable_status() and self.arm.fresh(grip) and grip.msg.mode == "width":
            self.gripper.reset_gripper()
            self.gripper.move_gripper_m(0.0, self.gripper_force)
            self.enabled = True
            self.enable_deadline = None

    def _enable_command(self, msg):
        if msg.data:
            if not self.enabled:
                self._request_enable()
        else:
            self.enabled = False
            self.enable_deadline = None
            self.motion_mode = None
            self.robot.disable()
            self.gripper.disable_gripper()

    def _move(self, mode, values):
        if not self.enabled:
            return
        if len(values) != 7 or not all(math.isfinite(value) for value in values):
            self.get_logger().error("回放指令需要六个有限数值和一个夹爪开口")
            return
        try:
            if self.motion_mode != mode:
                self.robot.set_speed_percent(self.speed[mode])
                self.motion_mode = mode
            move = self.robot.move_j if mode == "j" else self.robot.move_p
            move(values[:6])
            self.gripper.move_gripper_m(min(self.gripper_max_width, max(0.0, values[6])), self.gripper_force)
        except (ValueError, RuntimeError, OSError) as exc:
            self.get_logger().error(f"回放指令失败：{exc}", throttle_duration_sec=1.0)

    def _joint_command(self, msg):
        self._move("j", list(msg.position))

    def _pose_command(self, msg):
        self._move("p", [msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.gripper])


def main():
    rclpy.init()
    node = None
    try:
        node = PiperNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.robot.disconnect()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

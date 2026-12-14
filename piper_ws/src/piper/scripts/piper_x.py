"""将固定版本 pyAgxArm 的反馈转换为 piper-aio 使用的数据。"""

import time

from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config


class PiperX:
    firmware_profiles = {PiperFW.DEFAULT, PiperFW.V183, PiperFW.V188, PiperFW.V189}
    follower_groups = ("joint_12", "joint_34", "joint_56")
    leader_groups = ("leader_joint_12", "leader_joint_34", "leader_joint_56")
    pose_groups = ("end_pose_xy", "end_pose_zrx", "end_pose_ryrz")

    def __init__(self, channel, firmware, max_age, max_skew):
        if firmware and firmware not in self.firmware_profiles:
            raise ValueError(f"无效的 Piper 固件档位 {firmware!r}")
        if not 0.0 < max_skew <= max_age:
            raise ValueError("要求 0 < max_frame_skew_sec <= max_frame_age_sec")
        self.snapshot_ns = {}
        self.max_age = max_age
        self.max_skew = max_skew
        self.robot = AgxArmFactory.create_arm(create_agx_arm_config(
            robot=ArmModel.PIPER_X,
            firmeware_version=firmware or PiperFW.DEFAULT,
            channel=channel,
            interface="socketcan",
            bitrate=1_000_000,
        ))
        self.gripper = self.robot.init_effector(self.robot.OPTIONS.EFFECTOR.AGX_GRIPPER)

    def fresh(self, message):
        return message is not None and 0 <= time.time() - message.timestamp <= self.max_age

    def _group_stamps(self, groups):
        # SDK 公共 getter 只返回最后一组的时间戳。这里检查绑定提交的接收缓存，
        # 防止把缺失子帧的默认零值或上次接收的值当成完整六轴反馈。
        parser = self.robot._parser
        return tuple(getattr(getattr(parser, name, None), "timestamp", 0.0) for name in groups)

    def _snapshot(self, groups, getter, extra=()):
        before = self._group_stamps(groups)
        stamps = (*before, *(message.timestamp for message in extra))
        now = time.time()
        if not all(0 <= now - stamp <= self.max_age for stamp in stamps):
            return None
        if max(stamps) - min(stamps) > self.max_skew:
            return None
        result = getter()
        values = list(result.msg) if result is not None else None
        after = (*self._group_stamps(groups), *(message.timestamp for message in extra))
        if after != stamps or values is None:
            return None
        # 取三组六轴子帧中最早的 SDK 时间，避免只更新一组就把旧轴标为新数据。
        self.last_subframes = tuple(round(t * 1e9) for t in before)
        self.snapshot_ns[groups] = round(min(before) * 1_000_000_000)
        return values

    def follower_joints(self):
        grip = self.gripper.get_gripper_status()
        if not self.fresh(grip) or grip.msg.mode != "width":
            return None
        motors = [self.robot.get_motor_states(index) for index in range(1, 7)]
        if not all(self.fresh(motor) for motor in motors):
            return None
        width, force = grip.msg.value, grip.msg.force
        stamp = grip.timestamp
        angles = self._snapshot(self.follower_groups, self.robot.get_joint_angles, (grip,))
        if angles is None or grip.timestamp != stamp:
            return None
        # 原 HDF5 effort 的前六列为零，第七列保存夹爪反馈力。
        return angles + [width], [motor.msg.velocity for motor in motors] + [0.0], [0.0] * 6 + [force]

    def leader_joints(self):
        grip = self.gripper.get_gripper_ctrl_states()
        if not self.fresh(grip) or grip.msg.status_code not in (0, 1, 2, 3):
            return None
        width, force = grip.msg.value, grip.msg.force
        stamp = grip.timestamp
        angles = self._snapshot(self.leader_groups, self.robot.get_leader_joint_angles, (grip,))
        return (angles + [width], force) if angles is not None and grip.timestamp == stamp else None

    def flange_pose(self):
        return self._snapshot(self.pose_groups, self.robot.get_flange_pose)

    def acquisition_samples(self):
        """仅供 mode 0。分开读取，任何一路停发都不阻塞其他反馈。"""
        for key, groups, getter, field in (
            ("leader/joint", self.leader_groups, self.robot.get_leader_joint_angles, "qpos"),
            ("follower/joint", self.follower_groups, self.robot.get_joint_angles, "qpos"),
            ("follower/pose", self.pose_groups, self.robot.get_flange_pose, "eef_euler"),
        ):
            values = self._snapshot(groups, getter)
            if values is not None:
                stamps = self.last_subframes
                yield key, dict(timestamp_ns=max(stamps), subframe_ns=stamps, **{field: values})

        for role, getter in (("leader", self.gripper.get_gripper_ctrl_states),
                             ("follower", self.gripper.get_gripper_status)):
            grip = getter()
            if not self.fresh(grip):
                continue
            stamp, msg = grip.timestamp, grip.msg
            row = dict(timestamp_ns=round(stamp*1e9), width=float(msg.value))
            if role == "leader":
                row.update(mode=int(msg.status_code), force_command=float(msg.force),
                           valid=msg.status_code in (0, 1, 2, 3))
            else:
                row.update(mode=str(msg.mode), force_feedback=float(msg.force), valid=msg.mode == "width")
            if stamp == grip.timestamp:
                yield role + "/gripper", row

        # 电机反馈并非六轴位置子帧，分别保存各自的源时间。
        for i in range(1, 7):
            motor = self.robot.get_motor_states(i)
            if self.fresh(motor):
                stamp = motor.timestamp
                row = dict(timestamp_ns=round(stamp*1e9), qvel=float(motor.msg.velocity),
                           current=float(motor.msg.current), effort=float(motor.msg.torque))
                if stamp == motor.timestamp:
                    yield f"follower/motor{i}", row

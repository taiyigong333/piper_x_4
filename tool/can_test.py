from __future__ import annotations

import math
import time


JOINT_STEP_DEG = 0.5
FLANGE_STEP_MM = 2
TEST_SPEED_PERCENT = 5
STILL_SPEED_RAD_S = math.radians(0.2)
STILL_DURATION_S = 0.25
JOINT_FRAMES = ("joint_12", "joint_34", "joint_56")
FLANGE_FRAMES = ("end_pose_xy", "end_pose_zrx", "end_pose_ryrz")


def is_fresh(feedback, after: float = 0.0) -> bool:
    return (feedback is not None and feedback.timestamp > after
            and 0 <= time.time() - feedback.timestamp <= 0.25)


def read_vector(arm, joint: bool, after: float = 0.0):
    # 固定版本 SDK 的聚合读数会为尚未收到的分帧保留零值。点动前核对所有分帧，
    # 点动后则只用发送后收到的完整反馈判断结果。
    frames = JOINT_FRAMES if joint else FLANGE_FRAMES
    if not all(is_fresh(getattr(arm._parser, frame, None), after) for frame in frames):
        return None
    feedback = arm.get_joint_angles() if joint else arm.get_flange_pose()
    if feedback is not None and len(feedback.msg) == 6 and all(map(math.isfinite, feedback.msg)):
        return list(feedback.msg)
    return None


def wait_ready(arm, joint: bool) -> list[float]:
    deadline = time.monotonic() + 1.0
    still_since = None
    while time.monotonic() < deadline:
        status = arm.get_arm_status()
        drivers = [arm.get_driver_states(joint_index) for joint_index in range(1, 7)]
        motors = [arm.get_motor_states(joint_index) for joint_index in range(1, 7)]
        vector = read_vector(arm, joint)
        if is_fresh(status):
            if status.msg.ctrl_mode != 1:
                raise RuntimeError("臂端当前未处于 CAN 控制模式，请先应用 CAN 模式并查询状态。")
            if status.msg.arm_status != 0:
                raise RuntimeError(f"臂端状态异常（{status.msg.arm_status:#04x}），暂不能点动。")
        all_drivers_fresh = all(map(is_fresh, drivers))
        if all_drivers_fresh and any(not driver.msg.foc_status.driver_enable_status for driver in drivers):
            raise RuntimeError("六轴尚未全部使能，请在工位完成使能后再测试。")
        # 固件的到位位可能保留上一个目标的结果，连续的六轴实际速度用于判断当前是否静止。
        if (is_fresh(status) and all_drivers_fresh and vector is not None
                and all(is_fresh(motor) and abs(motor.msg.velocity) <= STILL_SPEED_RAD_S
                        for motor in motors)):
            now = time.monotonic()
            if still_since is None:
                still_since = now
            elif now - still_since >= STILL_DURATION_S:
                return vector
        else:
            still_since = None
        time.sleep(0.02)
    raise RuntimeError("未确认六轴连续静止，或状态、使能、位置、速度反馈不完整。未发送点动目标。")


def jog(arm, joint: bool, axis: int, direction: int) -> str:
    if axis not in range(6 if joint else 3) or direction not in (-1, 1):
        raise ValueError("点动轴或方向无效")
    start = wait_ready(arm, joint)
    target = start.copy()
    step = math.radians(JOINT_STEP_DEG) if joint else FLANGE_STEP_MM / 1000
    target[axis] += direction * step
    if joint:
        limits = arm.get_config()["joint_limits"]
        if not all(limits[f"joint{i}"][0] <= angle <= limits[f"joint{i}"][1]
                   for i, angle in enumerate(target, 1)):
            raise RuntimeError("目标超出 Piper X 关节限位，未发送点动目标。")

    arm.set_speed_percent(TEST_SPEED_PERCENT)
    move = arm.move_j if joint else arm.move_l
    move(target)
    sent_at = time.time()

    name = f"J{axis + 1}" if joint else f"末端 {'XYZ'[axis]}"
    convert = math.degrees if joint else lambda value: value * 1000
    unit = "°" if joint else " mm"
    tolerance = step * 0.4
    deadline = time.monotonic() + 3.0
    measured = None
    while time.monotonic() < deadline:
        status = arm.get_arm_status()
        if is_fresh(status, sent_at) and (status.msg.arm_status != 0 or status.msg.ctrl_mode != 1):
            raise RuntimeError("点动已发送，但控制模式已变化或臂端报错，请现场检查。")
        feedback = read_vector(arm, joint, after=sent_at)
        if feedback is not None:
            measured = convert(feedback[axis] - start[axis])
            if abs(feedback[axis] - target[axis]) <= tolerance:
                return f"{name} 点动已回读，实测位移 {measured:+.2f}{unit}。"
        time.sleep(0.03)
    detail = "未收到完整位置回读" if measured is None else f"实测位移 {measured:+.2f}{unit}"
    raise RuntimeError(f"{name} 点动已发送，3 秒内未确认到达目标（{detail}）。")

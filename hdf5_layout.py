"""Piper AIO HDF5 的侧别和每侧字段顺序。"""

ARM_SIDES = {"both": ("left", "right"), "left": ("left",), "right": ("right",)}
ARM_WIDTH = 7


def read_episode_metadata(root):
    """旧文件缺少文本时返回空字典，不用当前任务配置冒充历史记录。"""
    group = root.get("metadata")
    if group is None:
        return {}
    return {key: group[key].asstr()[()] for key in ("task_name", "subdir", "language_instruction", "comment")
            if key in group}


def read_episode_side(root, qpos, action, eef_pose):
    side = root.attrs.get("arm_side")
    if isinstance(side, bytes):
        side = side.decode("utf-8")
    if side is None:
        if qpos.ndim != 2 or qpos.shape[1] != ARM_WIDTH * 2:
            raise ValueError("HDF5 缺少 arm_side，无法确定单侧数据属于左臂还是右臂")
        side = "both"  # 旧版 HDF5 固定按左、右顺序保存双侧数据。
    if not isinstance(side, str) or side not in ARM_SIDES:
        raise ValueError(f"HDF5 arm_side 无效：{side!r}")

    expected = (len(qpos), ARM_WIDTH * len(ARM_SIDES[side])) if qpos.ndim == 2 else None
    for name, data in (("qpos", qpos), ("action", action), ("eef_pose", eef_pose)):
        if data.shape != expected:
            raise ValueError(f"HDF5 {name} 的形状 {data.shape} 与 {side} 布局不符，预期 {expected}")
    return side


def split_arm_values(values, sides):
    for index, side in enumerate(sides):
        offset = index * ARM_WIDTH
        yield side, values[offset : offset + ARM_WIDTH]


def resolved_actions(root):
    """只在原始整侧缺报且下一帧已判为等待时采用补值，其他异常拒绝执行。"""
    import numpy as np

    actions = root["action"][:]
    if np.isfinite(actions).all():
        return actions
    if "action_train" not in root or root["action_train"].shape != actions.shape:
        raise ValueError("原始动作缺失且没有同形训练动作")
    for k, side in enumerate(ARM_SIDES[root.attrs["arm_side"]]):
        block = slice(k*ARM_WIDTH, (k+1)*ARM_WIDTH)
        missing = np.flatnonzero(~np.isfinite(actions[:, block]).all(axis=1))
        if not len(missing):
            continue
        status = root[f"status/{side}"]
        # 文件最后一行的动作可能来自未作为观测落盘的尾帧。
        if (not np.isnan(actions[missing, block]).all()
                or not np.all(status["action_source"][:][missing] == 2)
                or not status["training_valid"][:][missing].all()
                or not status["next_is_waiting"][:][missing].all()):
            raise ValueError(f"{side} 含非等待缺报或跨时间缺口动作，禁止回放或转换")
        actions[missing, block] = root["action_train"][:][missing, block]
    if not np.isfinite(actions).all():
        raise ValueError("存在非有限的动作值")
    return actions

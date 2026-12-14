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


def v2_grid(root):
    if root.attrs.get("schema_version") != 2 or not (
            root.attrs.get("raw_complete") and root.attrs.get("aligned_complete")):
        raise ValueError("需要完整的 V2 文件")
    if root.attrs["arm_side"] != "right":
        raise ValueError("当前 V2 限右侧双相机")
    return root[f"aligned/{root.attrs['frame_rate']}hz"]


def v2_arrays(root):
    """只拼装小型数值数组，图像经 read_image 按需解码。"""
    import numpy as np
    grid = v2_grid(root)
    result = {}
    for side in ARM_SIDES[root.attrs["arm_side"]]:
        group = grid[side]
        obs, act, leader = group["observations"], group["actions"], group["leader"]
        width = obs["gripper/width"][:-1]
        values = {
            "action_joint": (act["joint"][:], act["gripper"][:]),
            "action_eef": (act["eef_euler"][:], act["gripper"][:]),
            "observations/qpos": (obs["joint/qpos"][:-1], width),
            "observations/eef_pose": (obs["pose/eef_euler"][:-1], width),
            "observations/leader/qpos": (leader["joint/qpos"][:-1], leader["gripper/width"][:-1]),
            "observations/leader/eef_pose": (leader["joint/eef_euler"][:-1], leader["gripper/width"][:-1]),
        }
        for key in ("qvel", "effort"):
            grip = obs["gripper/force_feedback"][:-1] if key == "effort" else np.full(len(width), np.nan)
            values["observations/"+key] = tuple(obs[f"motor{i}/{key}"][:-1] for i in range(1, 7))+(grip,)
        for key, columns in values.items():
            result.setdefault(key, []).extend(columns)
    arrays = {key: np.column_stack(columns) for key, columns in result.items()}
    arrays["action_train"] = arrays["action_joint"]
    return arrays


def read_image(root, camera, index):
    if root.attrs.get("schema_version") != 2:
        return root["observations/images/"+camera][index]
    from piper_v2.image_codec import decode
    group = v2_grid(root)["cameras/"+camera]
    if index < 0 or index >= len(group["valid"]) or not group["valid"][index]:
        raise IndexError("网格无有效图像")
    return decode(root["raw/cameras/"+camera], int(group["raw_index"][index]))


def valid_segments(root, minimum=1):
    """缺失行两侧须拆成不同 episode，防止动作窗口跨过时间缺口。"""
    import numpy as np
    grid = v2_grid(root)
    if root.attrs.get("quarantined") or minimum < 1:
        raise ValueError("隔离文件或非法窗口长度")
    mask = grid["training_valid_joint"][:] & grid["training_valid_eef"][:]
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)
    return [(int(a), int(b)) for a, b in edges if b-a >= minimum]


class IndexedImages:
    """为逐帧查看提供类似 HDF5 Dataset 的接口，拒绝无效负索引。"""
    def __init__(self, root, camera, count):
        self.root, self.camera = root, camera
        self.shape = (count, *root["raw/cameras/"+camera].attrs["shape"])

    def __len__(self):
        return self.shape[0]

    def __getitem__(self, index):
        if not 0 <= index < len(self):
            raise IndexError(index)
        return read_image(self.root, self.camera, index)


class EpisodeView(dict):
    """只读查看适配。保持值只作为动作展示，不标记为新广播。"""
    def __init__(self, root):
        super().__init__(v2_arrays(root))
        self.root, self.attrs = root, root.attrs
        self["metadata"] = root["metadata"]
        self["action"] = self["action_joint"]
        self["observations/images"] = {
            name: IndexedImages(root, name, len(self["action"]))
            for name in v2_grid(root)["cameras"] if "raw/cameras/"+name in root
        }

    def __getitem__(self, key):
        if key.startswith("observations/images/"):
            return self["observations/images"][key.split("/")[-1]]
        return super().__getitem__(key)


def episode_view(root):
    return EpisodeView(root) if root.attrs.get("schema_version") == 2 else root


def missing_preview(shape):
    """只供查看器和视频预览使用，训练读取仍拒绝无效网格。"""
    import cv2
    import numpy as np
    blank = np.zeros(shape, dtype=np.uint8)
    return cv2.putText(blank, "MISSING", (12, 35), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 90, 90), 2)


class PreviewImages:
    """视频/Rerun 逐帧读取。缺帧显示带有提示的占位图，仅供预览。"""
    ndim = 4

    def __init__(self, root, name):
        self.path, self.name = root.filename, name
        self.valid = v2_grid(root)["cameras/"+name+"/valid"][:-1]
        self.shape = (len(self.valid), *root["raw/cameras/"+name].attrs["shape"])

    def __getitem__(self, index):
        import h5py
        if not self.valid[index]:
            return missing_preview(self.shape[1:])
        with h5py.File(self.path) as root:
            return read_image(root, self.name, index)


def preview_arrays(root):
    arrays = v2_arrays(root)
    images = {name: PreviewImages(root, name) for name in v2_grid(root)["cameras"]}
    return arrays["observations/qpos"], arrays["action_joint"], arrays["observations/eef_pose"], images

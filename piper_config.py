"""加载项目配置，供启动文件、录制脚本和回放脚本共用。"""

import math
import os
from argparse import Namespace
from pathlib import Path

import yaml


def config_directory():
    override = os.environ.get("PIPER_CONFIG_DIR")
    if override:
        return Path(override).expanduser()
    source_dir = Path(__file__).resolve().parent / "config"
    if source_dir.is_dir():
        return source_dir
    # 直接使用 ros2 launch 时，从已安装的 ROS 包读取默认配置。
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("piper")) / "config"


def merge_config(base, override):
    """递归覆盖字典，列表和标量整体替换。"""
    merged = dict(base)
    for key, value in override.items():
        current = merged.get(key)
        if isinstance(current, dict) and isinstance(value, dict):
            merged[key] = merge_config(current, value)
        else:
            merged[key] = value
    return merged


def read_mapping(path):
    try:
        with path.open(encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"无法读取配置 {path}\n{exc}") from exc
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} 应为 YAML 字典")
    return data


# 旧版采集命令按首段映射到新目录，避免维护两套 YAML。
_CONFIG_PATHS = {
    "arms.yaml": "devices/arms.yaml",
    "cameras.yaml": "devices/cameras.yaml",
    "cameras_v2.yaml": "devices/cameras_v2.yaml",
    "collection.yaml": "defaults/collection.yaml",
    "tasks.yaml": "defaults/tasks.yaml",
    "replay.yaml": "defaults/replay.yaml",
    "conversion.yaml": "defaults/conversion.yaml",
    "collection_v2.yaml": "v2/collection.yaml",
    "camera_test": "v1/camera_test",
    "rotating_red_square": "v1/rotating_red_square",
    "camera_test_v2": "v2/camera_test",
    "exposure_test_v2": "v2/exposure_test",
    "rotating_red_square_v2": "v2/rotating_red_square",
}


def _config_path(directory, relative):
    mapped = _CONFIG_PATHS.get(relative.parts[0]) if relative.parts else None
    if mapped:
        candidate = directory / mapped / Path(*relative.parts[1:])
        if candidate.is_file():
            return candidate
    # 兼容通过 PIPER_CONFIG_DIR 指定的旧版平铺配置目录。
    return directory / relative


def _explicit_config(path, directory):
    path = Path(path).expanduser()
    if path.exists():
        return path
    # 仅替换项目配置目录下的旧路径，外部文件拼写有误时仍报原路径。
    for root in (directory, Path(__file__).resolve().parent / "config"):
        try:
            relative = path.resolve().relative_to(root.resolve())
        except ValueError:
            continue
        return _config_path(root, relative)
    return path


def load_config(name, explicit_path=None):
    directory = config_directory()
    base = read_mapping(_config_path(directory, Path(f"{name}.yaml")))
    local = directory / "local" / f"{name}.yaml"
    if local.is_file():
        base = merge_config(base, read_mapping(local))
    if explicit_path:
        base = merge_config(base, read_mapping(_explicit_config(explicit_path, directory)))
    return base


def arm_parameters(settings, side):
    values = merge_config(settings["arm_defaults"], settings["arms"][side])
    float_fields = {
        "max_frame_age_sec", "max_frame_skew_sec", "gripper_max_width_m",
        "gripper_force_n", "enable_timeout_sec", "enable_retry_sec",
    }
    integer_fields = {"publish_hz", "joint_speed_percent", "eef_speed_percent"}
    string_fields = {"can_port", "firmware"}
    fields = float_fields | integer_fields | string_fields
    if values.keys() != fields:
        missing = fields - values.keys()
        unknown = values.keys() - fields
        raise ValueError(f"{side} 参数缺少 {sorted(missing)}，未知字段 {sorted(map(str, unknown))}")
    for key in float_fields:
        value = values[key]
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(f"{side}.{key} 应为有限数值")
        # ROS 2 要求覆盖值与声明类型一致。
        values[key] = float(value)
    for key in integer_fields:
        if type(values[key]) is not int:
            raise ValueError(f"{side}.{key} 应为整数")
    for key in string_fields:
        if not isinstance(values[key], str):
            raise ValueError(f"{side}.{key} 应为字符串")
    return values


def _validate_value(action, value):
    if action.nargs == "+":
        if not isinstance(value, list) or not value or not all(isinstance(item, str) for item in value):
            raise ValueError(f"{action.dest} 应为非空字符串列表")
        return
    expected = action.type or bool
    # YAML 的整数可以用作允许小数的选项，但布尔值没有数值含义。
    if expected is float:
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(f"{action.dest} 应为有限数值")
    elif type(value) is not expected:
        raise ValueError(f"{action.dest} 应为 {expected.__name__}")
    if action.choices is not None and value not in action.choices:
        raise ValueError(f"{action.dest} 应为 {', '.join(action.choices)} 之一")


def episode_directory(args):
    """让采集与回放按同一规则定位目录，子目录不能跳出任务目录。"""
    base = Path(args.dataset_dir).expanduser().resolve()
    for value in (args.task_name, args.subdir):
        path = Path(value)
        if path.is_absolute() or ".." in path.parts or "errors" in path.parts or "\x00" in value:
            raise ValueError("任务名和子目录须为相对路径，不可含 .. 或保留目录 errors")
    task = (base / args.task_name).resolve()
    target = (task / args.subdir).resolve()
    if not task.is_relative_to(base) or not target.is_relative_to(task):
        raise ValueError("任务名或子目录越界")
    return target


def parse_workflow(parser, workflow, argv=None):
    parser.add_argument("--config", type=Path, help=f"覆盖默认 {workflow}.yaml 的配置文件")
    explicit = vars(parser.parse_args(argv))
    try:
        options = load_config(workflow, explicit.pop("config", None))
        task_name = explicit.get("task_name", options.get("task_name"))
        if not isinstance(task_name, str):
            raise ValueError("请用 --task_name 或在流程 YAML 中指定任务名")
        task = load_config("tasks").get(task_name, {})
        if not isinstance(task, dict):
            raise ValueError(f"任务 {task_name} 应为 YAML 字典")
        profile = task.get(workflow, {})
        if not isinstance(profile, dict) or "task_name" in profile:
            raise ValueError(f"任务 {task_name} 的 {workflow} 配置应为 YAML 字典，任务名由任务键指定")
        # 兼容已有 tasks.yaml 顶层 language_instruction，流程字段和显式命令行仍优先。
        if workflow in ("collection", "replay") and "subdir" in task:
            options["subdir"] = task["subdir"]
        if workflow == "collection":
            for field in ("language_instruction", "comment"):
                if field in task:
                    options[field] = task[field]
        options.update(profile)
        options.update(explicit)
        # 复用命令行声明检查 YAML，避免维护两套类型和选项列表。
        actions = {action.dest: action for action in parser._actions if action.dest not in {"help", "config"}}
        unknown = options.keys() - actions.keys()
        if unknown:
            raise ValueError(f"{workflow} 有未知字段 {', '.join(sorted(map(str, unknown)))}")
        for key, value in options.items():
            _validate_value(actions[key], value)
        missing = actions.keys() - options.keys()
        if missing:
            raise ValueError(f"{workflow} 缺少字段 {', '.join(sorted(missing))}")
        if workflow in ("collection", "replay"):
            episode_directory(Namespace(**options))
        if workflow == "collection" and any("\x00" in options[k] for k in ("language_instruction", "comment")):
            raise ValueError("描述与注释不能包含空字符")
        if options["frame_rate"] <= 0:
            raise ValueError("frame_rate 应大于零")
    except ValueError as exc:
        parser.error(str(exc))
    return Namespace(**options)

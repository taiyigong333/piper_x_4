"""右侧 V2 流式转换。不同连续段分开写入，拒绝覆盖目标。"""
import argparse
import sys
from pathlib import Path
import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdf5_layout import read_episode_metadata, read_image, valid_segments, v2_arrays, v2_grid
from piper_config import load_config


def features(root):
    result = {name: dict(dtype="float32", shape=(7,)) for name in
              ("observation.state", "observation.eef_pose", "action", "eef_action")}
    result["grid_index"] = dict(dtype="int64", shape=(1,))
    for camera in v2_grid(root)["cameras"]:
        shape = tuple(map(int, root["raw/cameras/"+camera].attrs["shape"]))
        result["observation.images."+camera] = dict(dtype="video", shape=shape,
                                                    names=["height", "width", "channel"])
    return result


def export(root, dataset, instruction, minimum):
    arrays = v2_arrays(root)
    names = list(v2_grid(root)["cameras"])
    for start, end in valid_segments(root, minimum):
        for i in range(start, end):
            row = {"observation.state": arrays["observations/qpos"][i],
                   "observation.eef_pose": arrays["observations/eef_pose"][i],
                   "action": arrays["action_joint"][i], "eef_action": arrays["action_eef"][i]}
            if not all(np.isfinite(v).all() for v in row.values()):
                raise ValueError(f"第 {i} 行有效性与数值不符")
            frame = {k: v.astype(np.float32) for k, v in row.items()}
            frame["grid_index"] = np.array([i], np.int64)
            frame.update({"observation.images."+name: read_image(root, name, i) for name in names})
            dataset.add_frame(frame, task=instruction)
        dataset.save_episode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="+", type=Path)
    parser.add_argument("--repo-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--window", type=int, default=1)
    parser.add_argument("--instruction", default="")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("目标目录已存在，请使用新路径")
    jobs = []
    for path in args.files:
        with h5py.File(path) as root:
            if not valid_segments(root, args.window):
                continue
            task = read_episode_metadata(root).get("language_instruction") or args.instruction
            layout = (int(root.attrs["frame_rate"]), features(root))
            if not task or (jobs and layout != reference):
                parser.error("缺少指令或输入布局、频率不一致")
            reference = layout
            jobs.append((path, task))
    if not jobs:
        parser.error("没有可用的连续片段")
    # 同一个 Python 包名对应多代数据格式，在创建输出目录前校验。
    from lerobot.common.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset
    if CODEBASE_VERSION != "v2.1":
        parser.error("请用 scripts/lerobot_python.sh 运行，要求 Dataset v2.1")
    options = load_config("conversion")
    dataset = LeRobotDataset.create(repo_id=args.repo_id, root=args.output, fps=reference[0],
                                    features=reference[1], robot_type=options["robot_type"],
                                    image_writer_threads=options["image_writer_threads"])
    for path, task in jobs:
        with h5py.File(path) as root:
            export(root, dataset, task, args.window)
    print(f"Dataset {CODEBASE_VERSION} · {dataset.meta.total_episodes} 段 · "
          f"{dataset.meta.total_frames} 帧 · {args.output}")


if __name__ == "__main__":
    main()

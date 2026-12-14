"""离线检查本项目导出的右臂 Dataset v2.1，默认检查各段首尾。"""
import argparse
import json
import os
from pathlib import Path

# 禁止在本地数据不完整时尝试向 Hub 查询或下载。
os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["HF_DATASETS_OFFLINE"] = "1"

import torch
from lerobot.common.datasets.lerobot_dataset import CODEBASE_VERSION, LeRobotDataset


def check(path, backend, full):
    root = path.resolve()
    info = json.loads((root/"meta/info.json").read_text())
    if CODEBASE_VERSION != "v2.1" or info["codebase_version"] != "v2.1":
        raise ValueError("解释器和输出数据均须使用 Dataset v2.1")
    cameras = [k for k, v in info["features"].items() if v["dtype"] == "video"]
    if len(cameras) != 2 or info["total_videos"] != 2*info["total_episodes"]:
        raise ValueError("需要每段两路视频")
    ds = LeRobotDataset(repo_id="local/"+root.name, root=root, video_backend=backend)
    if not len(ds) or len(ds) != info["total_frames"]:
        raise ValueError("数据集长度异常")
    count = 0
    for episode in range(info["total_episodes"]):
        start = int(ds.episode_data_index["from"][episode])
        end = int(ds.episode_data_index["to"][episode])
        first = None
        for i in (range(start, end) if full else sorted({start, end-1})):
            frame = ds[i]
            grid = int(frame["grid_index"].item())
            if first is None:
                first = grid
            if int(frame["episode_index"]) != episode or grid != first+i-start or not frame["task"].strip():
                raise ValueError(f"第 {i} 行任务或网格异常")
            for key in ("observation.state", "observation.eef_pose", "action", "eef_action"):
                if frame[key].shape != (7,) or not torch.isfinite(frame[key]).all():
                    raise ValueError(f"第 {i} 行 {key} 异常")
            for key in cameras:
                h, w, c = info["features"][key]["shape"]
                if tuple(frame[key].shape) != (c, h, w):
                    raise ValueError(f"第 {i} 行 {key} 形状异常")
            count += 1
    print(f"Dataset v2.1 · {info['fps']} Hz · {info['total_episodes']} 段 · "
          f"{len(ds)} 帧 · {backend} 已回读 {count} 帧 · {', '.join(cameras)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--backend", choices=("torchcodec", "pyav"), default="torchcodec")
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    check(args.path, args.backend, args.full)

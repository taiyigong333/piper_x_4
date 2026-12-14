"""汇总右侧双相机 V2 各次实录。按文件内的真实配置分组，包含隔离文件。"""
import argparse
import json
from pathlib import Path

import h5py
import numpy as np


def number(value):
    return "NA" if value is None else f"{value:.2f}"


def summarize(path):
    with h5py.File(path, "r") as root:
        if root.attrs.get("schema_version") != 2:
            raise ValueError("非 V2 文件")
        cfg = json.loads(root["metadata/config_json"].asstr()[()])
        hz = int(root.attrs["frame_rate"])
        title = f"{cfg['camera_fps']}→{hz} Hz  {path}"
        if not root.attrs.get("aligned_complete") or not root.attrs.get("raw_complete"):
            return [title+"  未完成  "+str(root.get("quality/failures").asstr()[()]
                                        if "quality/failures" in root else root.attrs.get("error_types", ""))]
        grid = root[f"aligned/{hz}hz"]
        times = grid["timestamps_ns"][:]
        steps = np.diff(times)
        regular = len(steps) > 0 and np.all(abs(steps*hz-10**9) < hz)
        state = "隔离 "+root.attrs.get("error_types", "") if root.attrs.get("quarantined") else "正常目录"
        lines = [f"{title}  {state}  网格 {len(times)} 点  等间隔 {bool(regular)}  "
                 f"关节/末端有效对 {grid['training_valid_joint'][:].sum()}/"
                 f"{grid['training_valid_eef'][:].sum()}（共 {len(steps)}）"]
        for name in cfg["camera_names"]:
            key = f"quality/cameras/{name}/summary"
            if key not in root:
                lines.append(f"  {name} 无数据")
                continue
            info = json.loads(root[key].asstr()[()])
            group = grid["cameras/"+name]
            good = group["valid"][:]
            offsets = abs(group["offset_ns"][:][good])/1e6
            idx = group["raw_index"][:][good]
            stats = root["quality/write/cameras/"+name].attrs
            # 元数据不全时，帧号跳变不能直接归因于设备丢帧。
            lines.append(f"  {name} 实测 {number(info['fps'])} fps  "
                         f"帧间隔P95 {number((info['interval_ms'] or {}).get('p95'))} ms  "
                         f"写入/接收 {stats['written']}/{stats['received']}  "
                         f"元数据 {info['metadata_frames']}  帧号缺口 {info['frame_number_gaps']}  "
                         f"异常时间 {info['bad_time']}  匹配 {good.mean():.1%}  "
                         f"重复索引 {len(idx)-len(np.unique(idx))}  "
                         f"绝对偏差P95 {number(np.percentile(offsets, 95) if len(offsets) else None)} ms")
        return lines


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("datasets/camera_test_v2/640x480"))
    args = parser.parse_args()
    for case in ("30hz_to_30hz", "60hz_to_60hz", "60hz_to_30hz"):
        folder = args.root/case
        paths = sorted(folder.glob("episode_*.hdf5")) + sorted((folder/"errors").glob("episode_*.hdf5"))
        if not paths:
            print(case, "尚无数据")
        for path in paths:
            try:
                print(*summarize(path), sep="\n")
            except (OSError, KeyError, ValueError, TypeError) as exc:
                print(path, "检查失败", exc)

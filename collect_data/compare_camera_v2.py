"""汇总右侧双相机 V2 各次实录。按文件内的真实配置分组，包含隔离文件。"""
import argparse
import json
import hashlib
import sys
from pathlib import Path

import h5py
import numpy as np


def number(value):
    return "NA" if value is None else f"{value:.2f}"


def inspect_rgb(root, name, verify_pixels):
    # 原始元数据和图像各走一条 ROS 话题，不能只统计匹配到图像的元数据。
    meta = root.get("raw/metadata/"+name)
    camera = root.get("raw/cameras/"+name)
    if meta is None:
        text = "无独立元数据"
    else:
        ts = meta["timestamp_ns"][:]
        # 用整段帧元数据核对实际曝光，不能只看启动请求或文件名。
        rows = [json.loads(row) for row in meta["json_data"].asstr()[:]]
        frames = np.asarray([row.get("frame_number", -1) for row in rows], dtype=np.int64)
        gaps = int(np.maximum(np.diff(frames)-1, 0).sum()) if len(frames)>1 and (frames>=0).all() else None
        rgb = camera["timestamp_ns"][:] if camera is not None else np.array([], dtype=np.int64)
        missing = int((~np.isin(ts, rgb)).sum())
        text = f"原始元数据 {len(ts)} 帧号缺口 {gaps} 有元数据无图 {missing}"
        for key, label in (("actual_exposure", "曝光"), ("gain_level", "增益"), ("auto_exposure", "自动曝光")):
            values = [row[key] for row in rows if row.get(key) is not None]
            if values:
                low, high = min(values), max(values)
                value = str(low) if low == high else f"{low}~{high}"
                text += f" {label} {value}({len(values)}/{len(rows)})"
            else:
                text += f" {label} 未记录"
    if verify_pixels and camera is not None:
        from piper_v2.image_codec import decode
        # 解码后逐帧按完整 RGB 内容查重，不用缩略图或有损编码比较。
        seen = set()
        n = len(camera["timestamp_ns"])
        for i in range(n):
            seen.add(hashlib.sha256(decode(camera, i)).digest())
        text += f" 完全重复像素帧 {n-len(seen)}"
    return text


def summarize(path, verify_pixels=False):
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
            detail = inspect_rgb(root, name, verify_pixels)
            key = f"quality/cameras/{name}/summary"
            if key not in root:
                lines.append(f"  {name} 无 RGB 数据  {detail}")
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
                         f"图像序列帧号缺口 {info['frame_number_gaps']}  {detail}  "
                         f"异常时间 {info['bad_time']}  匹配 {good.mean():.1%}  "
                         f"重复索引 {len(idx)-len(np.unique(idx))}  "
                         f"绝对偏差P95 {number(np.percentile(offsets, 95) if len(offsets) else None)} ms")
        return lines


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path)
    parser.add_argument("--exposure", action="store_true", help="检查曝光基线、A、B 三组")
    parser.add_argument("--verify-pixels", action="store_true", help="解码全部原始 RGB，按段按相机查重")
    args = parser.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    if args.exposure:
        root = args.root or Path("datasets/exposure_test_v2/640x360/60hz_to_30hz")
        cases = ("baseline", "a", "b")
    else:
        root = args.root or Path("datasets/camera_test_v2/640x360")
        cases = ("30hz_to_30hz", "60hz_to_60hz", "60hz_to_30hz")
    for case in cases:
        folder = root/case
        paths = sorted(folder.glob("episode_*.hdf5")) + sorted((folder/"errors").glob("episode_*.hdf5"))
        if not paths:
            print(case, "尚无数据")
        for path in paths:
            try:
                print(*summarize(path, args.verify_pixels), sep="\n", flush=True)
            except (OSError, KeyError, ValueError, TypeError) as exc:
                print(path, "检查失败", exc)

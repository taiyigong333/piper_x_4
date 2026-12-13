"""逐文件检查固定和右腕相机，仅读取 HDF5，不依赖 ROS。"""
import argparse
import hashlib
from pathlib import Path

import h5py
import numpy as np


def timing(t, hz):
    dt = np.diff(t)
    if len(dt) == 0:
        raise ValueError("不足两帧，无法评估频率")
    span = int(t[-1]) - int(t[0])
    rate = len(dt) * 1e9 / span if span > 0 else float("nan")
    return (f"{len(t)} 帧 {rate:.2f} Hz，间隔 P50/P95/最大 "
            f"{np.median(dt)/1e6:.2f}/{np.percentile(dt,95)/1e6:.2f}/{dt.max()/1e6:.2f} ms，"
            f"长间隔 {sum(dt > 1.5e9/hz)}，重复时间 {len(t)-len(np.unique(t))}，倒退 {sum(dt < 0)}")


def duplicates(images):
    # 包括非相邻重复，内存只保留摘要和首次出现的行号。
    seen = {}
    for i, image in enumerate(images):
        digest = hashlib.blake2b(image, digest_size=16).digest()
        if digest in seen:
            yield seen[digest], i
        else:
            seen[digest] = i


def inspect(f):
    hz = int(f.attrs["frame_rate"])
    n = len(f["action"])
    print(f"目标 {hz} Hz，隔离 {bool(f.attrs['quarantined'])}，错误 {f.attrs['error_types'] or '无'}")
    for key in ("observations/qpos", "timestamps/relative", "timestamps/next_frame_dt", "valid/continuous"):
        if len(f[key]) != n:
            raise ValueError(f"{key} 与 action 长度不一致")
    front = f["timestamps/img_front"][:]
    for stream, key in (("img_front", "cam_high"), ("img_right", "cam_right_wrist")):
        t = f[f"timestamps/{stream}"][:]
        images = f[f"observations/images/{key}"]
        if images.shape != (n, 480, 640, 3) or len(t) != n or images.dtype != np.uint8:
            raise ValueError(f"{key} 图像 {images.shape} {images.dtype}，时间 {len(t)}，动作 {n}")
        raw = f[f"raw/cameras/{stream}/timestamps_ns"][:]
        print(f"  {key} 输入 {timing(raw, hz)}")
        print(f"  {key} 保存 {timing(t, hz)}")
        # 首尾可能存在等待组帧或用于下一步动作的帧，只比较实际保存窗口。
        within = np.unique(raw[(raw >= t[0]) & (raw <= t[-1])])
        repeats = list(duplicates(images))
        print(f"    窗口内未选时间戳 {len(np.setdiff1d(within,t))}，无输入来源 {sum(~np.isin(t,raw))}，"
              f"像素完全重复 {len(repeats)}，前五对行号 {repeats[:5]}")
    offset = np.abs(f["timestamps/img_right"][:] - front) / 1e6
    print(f"  双路绝对时差 P50/P95/最大 {np.median(offset):.2f}/{np.percentile(offset,95):.2f}/"
          f"{offset.max():.2f} ms，超半周期 {sum(offset > 500/hz)}，超容差 {sum(offset > f.attrs['sync_tolerance_ms'])}")
    dt = np.diff(front)
    if (not np.array_equal(f["timestamps/relative"][:], front-front[0])
            or not np.array_equal(f["timestamps/next_frame_dt"][:-1], dt)
            or not np.array_equal(f["valid/continuous"][:-1], (dt > 0) & (dt <= 1.5e9/hz))):
        raise ValueError("相对时间、帧间隔或连续标记与固定相机不一致")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, nargs="?", default=Path("datasets/camera_test/640x480"))
    path = parser.parse_args().path
    files = [path] if path.is_file() else sorted(path.rglob("*.hdf5"))
    if not files:
        parser.error(f"{path} 没有 HDF5 文件")
    failed = False
    for file in files:
        print(file)
        try:
            with h5py.File(file) as f:
                inspect(f)
        except (KeyError, OSError, ValueError, IndexError) as exc:
            print(f"无法完整检查：{exc}")
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())

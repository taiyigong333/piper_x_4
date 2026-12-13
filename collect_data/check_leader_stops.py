"""只读检查右臂主目标停发后的跟随误差。时间来自 ROS，不能推断主臂物理停下的精确时刻。"""
import argparse
import csv
from pathlib import Path
import sys

import h5py
import numpy as np


def stops(f, minimum_ms, tail_ms):
    raw = f["raw/right"]
    t = raw["leader/timestamps_ns"][:]
    target = raw["leader/qpos"][:]
    s = raw["follower/timestamps_ns"][:]
    q = raw["follower/qpos"][:]
    if not len(t) or not len(s):
        return
    # 排除没有上一个目标的录制前缀。末段只评估到最后收到的反馈。
    ends = np.minimum(np.r_[t[1:], s[-1]+1], s[-1]+1)
    for i in np.flatnonzero(ends-t >= minimum_ms*1e6):
        a, b = t[i], ends[i]
        lo, mid, hi = np.searchsorted(s, [a, b-round(tail_ms*1e6), b])
        if (hi-mid < 2 or np.diff(np.r_[a, s[lo:hi], b]).max() > 20_000_000
                or not np.isfinite(q[lo:hi]).all() or not np.isfinite(target[i]).all()):
            continue
        block = q[lo:hi]
        tail = q[mid:hi]
        err = np.abs(block-target[i])
        yield dict(start_s=round((a-f["timestamps/img_front"][0])/1e9,4),
                   gap_ms=round((b-a)/1e6,2), motion_deg=np.degrees(np.ptp(block[:,:6],axis=0).max()),
                   initial_deg=np.degrees(err[0,:6].max()), final_deg=np.degrees(err[-1,:6].max()),
                   tail_error_deg=np.degrees(err[-len(tail):,:6].max()),
                   tail_range_deg=np.degrees(np.ptp(tail[:,:6],axis=0).max()),
                   grip_error_mm=err[-len(tail):,6].max()*1000,
                   grip_range_mm=np.ptp(tail[:,6])*1000)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, nargs="?", default=Path("datasets/camera_test"))
    parser.add_argument("--minimum_ms", type=float, default=100)
    parser.add_argument("--tail_ms", type=float, default=50)
    args = parser.parse_args()
    if not 0 < args.tail_ms <= args.minimum_ms:
        parser.error("需要 0 < tail_ms <= minimum_ms")
    files = [args.path] if args.path.is_file() else sorted(args.path.rglob("*.hdf5"))
    if not files:
        parser.error("没有 HDF5 文件")
    writer = None
    for path in files:
        with h5py.File(path) as f:
            for row in stops(f, args.minimum_ms, args.tail_ms):
                if writer is None:
                    writer = csv.DictWriter(sys.stdout, fieldnames=["file", *row])
                    writer.writeheader()
                writer.writerow(dict(file=path, **row))

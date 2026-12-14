"""按频率重建独立 V2 文件，源文件始终只读。"""
import argparse
from pathlib import Path
import sys

import h5py

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_v2.episode_alignment import alignment


def rebuild(source, target, hz):
    with h5py.File(source, "r") as src:
        if not src.attrs.get("raw_complete") or src.attrs.get("schema_version") != 2:
            raise ValueError("必须提供完整 V2 原始数据")
        # 外部链接可复用同一份原始图像，需保留源文件路径。
        with h5py.File(target, "x") as dst:
            dst.attrs.update(schema_version=2, arm_side=src.attrs["arm_side"], frame_rate=hz,
                             raw_complete=True, aligned_complete=False)
            for name in ("raw", "metadata", "quality/write", "quality/failures"):
                if name in src:
                    dst[name] = h5py.ExternalLink(str(Path(source).resolve()), "/"+name)
            alignment(src, hz, dst)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("target")
    parser.add_argument("--hz", type=int, required=True)
    args = parser.parse_args()
    rebuild(args.source, args.target, args.hz)

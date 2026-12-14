"""输出 V2 实测频率、缺口、写盘、主臂保持、FK 误差与可用片段。"""
import argparse
import json
from pathlib import Path
import sys
import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdf5_layout import v2_grid, read_image, valid_segments
from piper_v2.episode_quality import distribution


def report(root, verify_images=False):
    result = {k: str(v) for k, v in root.attrs.items()}
    result["write"] = {}
    if "quality/write" in root:
        def count(name, group):
            if "received" in group.attrs:
                result["write"][name] = {k: int(v) for k, v in group.attrs.items()}
        root["quality/write"].visititems(count)
    if "quality/failures" in root:
        result["failures"] = json.loads(root["quality/failures"].asstr()[()])
    if not root.attrs.get("aligned_complete"):
        return result
    grid = v2_grid(root)
    result["observations"] = len(grid["timestamps_ns"])
    result["valid_pairs"] = int(grid["training_valid_eef"][:].sum())
    result["segments"] = [] if root.attrs["quarantined"] else valid_segments(root)
    for name, group in grid["cameras"].items():
        key = f"quality/cameras/{name}/summary"
        if key not in root:
            continue
        result[name] = json.loads(root[key].asstr()[()])
        good = group["valid"][:]
        result[name]["abs_offset_ms"] = distribution(abs(group["offset_ns"][:][good])/1e6)
        if verify_images:
            from piper_v2.image_codec import decode
            raw = root["raw/cameras/"+name]
            for i in range(len(raw["timestamp_ns"])):
                decode(raw, i)
            for i in np.flatnonzero(good):
                read_image(root, name, int(i))
    front, wrist = grid["cameras"].values()
    both = front["valid"][:] & wrist["valid"][:]
    result["camera_skew_ms"] = distribution(abs(front["offset_ns"][:]-wrist["offset_ns"][:])[both]/1e6)
    for key in ("joint", "gripper"):
        leader = grid["right/leader/"+key]
        result[key] = dict(held=int(grid["right/actions/"+key+"_held"][:].sum()),
                           age_ms=distribution(leader["age_ns"][:][leader["valid"][:]]/1e6))
    if "quality/right/fk/summary" in root:
        result["fk"] = json.loads(root["quality/right/fk/summary"].asstr()[()])
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path")
    parser.add_argument("--verify-images", action="store_true")
    args = parser.parse_args()
    with h5py.File(args.path) as root:
        print(json.dumps(report(root, args.verify_images), ensure_ascii=False, indent=2))

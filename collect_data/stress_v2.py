"""从 V1 双相机历史文件循环回灌，计时只覆盖模拟源至写盘，结束后逐像素核验。"""
import argparse
import json
from pathlib import Path
import resource
import sys
import tempfile
import time

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from collect_data import get_arguments
from collection_v2 import configuration
from piper_v2.image_codec import decode
from piper_v2.raw_recorder import Recorder
from piper_v2.episode_alignment import alignment


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source")
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--directory", default=".")
    opts = parser.parse_args()
    cfg = configuration(get_arguments(["--config", "config/v2/collection.yaml"]))
    with h5py.File(opts.source) as f:
        frames = [d[i] for d in f["observations/images"].values()
                  for i in np.linspace(0, len(d)-1, 48, dtype=int)]
    with tempfile.TemporaryDirectory(dir=opts.directory) as tmp:
        path = Path(tmp)/"sample.hdf5"
        start, cpu = time.monotonic(), time.process_time()
        writer = Recorder(path, cfg, cfg["image_workers"], cfg["image_queue_frames"], cfg["flush_seconds"])
        epoch = time.time_ns()
        try:
            for i in range(opts.seconds*60):
                ts = epoch+round(i*1e9/60)
                for j, name in enumerate(cfg["camera_names"]):
                    writer.put("cameras/"+name, dict(timestamp_ns=ts, receive_ns=time.time_ns()),
                               frames[(i+j) % len(frames)])
                    writer.put("metadata/"+name, dict(timestamp_ns=ts, receive_ns=time.time_ns(),
                               json_data=json.dumps(dict(frame_number=i, frame_timestamp=i*1000/60))))
                for side in cfg["arms"]:
                    for k in range(75):
                        writer.put("can/"+side, dict(timestamp_ns=ts+k*200000, can_id=11, dlc=8, flags=0,
                                   kernel_drops=0, recv_flags=0, receive_ns=time.time_ns(), data=list(range(8))))
                    for k in range(i*200//60, (i+1)*200//60):
                        t = epoch+k*5000000
                        base = dict(timestamp_ns=t, receive_ns=time.time_ns(), publish_ns=t, packet=k)
                        for role in ("leader", "follower"):
                            writer.put(side+"/"+role+"/joint", dict(base, qpos=[.1]*6, subframe_ns=[t]*3))
                            writer.put(side+"/"+role+"/gripper", dict(base, width=.02, force_feedback=1.))
                        writer.put(side+"/follower/status", dict(base, arm_status=0, err_code=0))
                        writer.put(side+"/follower/pose", dict(base, eef_euler=[.2]*6, subframe_ns=[t]*3))
                        for motor in range(1, 7):
                            writer.put(side+f"/follower/motor{motor}", dict(base, qvel=.1, effort=1., current=.1))
                if writer.error or writer.failures:
                    raise RuntimeError(writer.error or writer.failures)
                time.sleep(max(0, start+(i+1)/60-time.monotonic()))
        finally:
            stop = time.monotonic()
            writer.close(start_ns=epoch, end_ns=epoch+opts.seconds*10**9-1)
        print(dict(seconds=time.monotonic()-start, drain=time.monotonic()-stop,
                   cpu=time.process_time()-cpu, rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                   size=path.stat().st_size, peak=dict(writer.peak), lost=dict(writer.received-writer.written)),
              flush=True)
        with h5py.File(path, "r+") as f:
            begin = time.monotonic()
            aligned = alignment(f, 30)
            print("alignment seconds", time.monotonic()-begin, "pairs", aligned["training_valid_eef"][:].sum())
            for j, name in enumerate(cfg["camera_names"]):
                g = f["raw/cameras/"+name]
                assert len(g["sequence"]) == opts.seconds*60
                for i in range(len(g["sequence"])):
                    np.testing.assert_array_equal(decode(g, i), frames[(i+j) % len(frames)])
            print("verified", opts.seconds*120, flush=True)


if __name__ == "__main__":
    main()

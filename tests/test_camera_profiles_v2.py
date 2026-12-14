"""离线核对三个现场配置及相机相位错开时的实际对齐结果。"""
import tempfile
import unittest
from pathlib import Path

import h5py
import numpy as np

from collect_data.collect_data import get_arguments
from collect_data.compare_camera_v2 import summarize
from collection_v2 import configuration
from episode_alignment import alignment
from piper_config import episode_directory
from raw_recorder import Recorder


class CameraProfiles(unittest.TestCase):
    def test_three_rates(self):
        paths = set()
        for fps, hz in ((30, 30), (60, 60), (60, 30)):
            with self.subTest(fps=fps, hz=hz), tempfile.TemporaryDirectory() as folder:
                key = f"{fps}hz_to_{hz}hz"
                args = get_arguments(["--config", f"config/camera_test_v2/{key}.yaml"])
                cfg = configuration(args)
                self.assertEqual((args.schema_version, args.side, args.camera_fps, args.frame_rate),
                                 (2, "right", fps, hz))
                self.assertEqual(cfg["requested"][0], dict(front=f"640x480x{fps}", right=f"640x480x{fps}"))
                self.assertTrue(args.start_on_motion and args.start_devices and args.record_raw_can)
                self.assertEqual(episode_directory(args).name, key)
                paths.add(episode_directory(args))
                path = Path(folder)/"episode_0.hdf5"
                writer = Recorder(path, cfg, 2, 120, 1)
                start = 1700000000000000000
                try:
                    # 相机相位接近半帧，30 Hz 源需要比 60 Hz 源更宽的容差。
                    for i in range(fps):
                        for name, lag in zip(args.camera_names, (1, 15 if fps == 30 else 8)):
                            t = start+round(i*1e9/fps)+lag*1000000
                            writer.put("cameras/"+name, dict(timestamp_ns=t), np.full((8, 8, 3), i, np.uint8))
                    for i in range(200):
                        t = start+i*5000000
                        for role in ("leader", "follower"):
                            writer.put("right/"+role+"/joint", dict(timestamp_ns=t, qpos=[.1]*6))
                            writer.put("right/"+role+"/gripper", dict(timestamp_ns=t, width=.02, force_feedback=.1))
                        writer.put("right/follower/pose", dict(timestamp_ns=t, eef_euler=[.1]*6))
                        writer.put("right/follower/status", dict(timestamp_ns=t, arm_status=0, err_code=0))
                finally:
                    writer.close(start_ns=start, end_ns=start+999999999)
                with h5py.File(path, "r+") as root:
                    grid = alignment(root, hz)
                    self.assertEqual(len(grid["timestamps_ns"]), hz)
                    self.assertEqual(grid["training_valid_eef"][:].sum(), hz-1)
                    for name in args.camera_names:
                        self.assertEqual(len(root["raw/cameras/"+name+"/timestamp_ns"]), fps)
                        np.testing.assert_array_equal(grid["cameras/"+name+"/raw_index"][:],
                                                      np.arange(hz)*(fps//hz))
                lines = summarize(path)
                self.assertIn(f"{fps}→{hz}", lines[0])
                self.assertEqual(len(lines), 3)
                self.assertTrue(all("100.0%" in line for line in lines[1:]))
        self.assertEqual(len(paths), 3)

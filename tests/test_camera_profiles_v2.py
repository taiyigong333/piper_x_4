"""离线核对三个现场配置及相机相位错开时的实际对齐结果。"""
import tempfile
import unittest
from pathlib import Path

import h5py
import numpy as np

from collect_data.collect_data import get_arguments
from collect_data.compare_camera_v2 import summarize
from collection_v2 import configuration
from piper_v2.episode_alignment import alignment
from piper_config import episode_directory
from piper_v2.raw_recorder import Recorder


class CameraProfiles(unittest.TestCase):
    def test_camera_options(self):
        # 固定 10 月 7 日参数基线，避免将左腕覆盖项误用为右腕或退回自动曝光。
        for path in ("config/collection_v2.yaml", "config/rotating_red_square_v2/cw_fast.yaml",
                     "config/camera_test_v2/30hz_to_30hz.yaml"):
            args = get_arguments(["--config", path])
            cfg = configuration(args)
            self.assertEqual(set(cfg["camera_overrides"]), {"front", "right"})
            for role, module, exposure, gain, sharpness in (
                    ("front", "rgb_camera", 150, 48, 50), ("right", "depth_module", 4000, 64, 49)):
                request = cfg["camera_overrides"][role]
                self.assertEqual(request["profile"], f"640x360x{args.camera_fps}")
                params = request["ros_parameters"]
                expected = dict(exposure=exposure, gain=gain, white_balance=4600.0, sharpness=sharpness,
                                enable_auto_exposure=False, enable_auto_white_balance=False, contrast=50,
                                saturation=64, gamma=300, hue=0, brightness=0, power_line_frequency=3)
                self.assertEqual(params["color_qos"], "DEFAULT")
                for name, value in expected.items():
                    key = f"{module}.{name}"
                    self.assertEqual(params[key], value)
                    self.assertIs(type(params[key]), type(value))
                    self.assertEqual(cfg["cameras"]["cameras"][role]["ros_parameters"][key], value)

    def test_external_and_legacy_camera_options(self):
        from collection_devices import camera_overrides
        args = get_arguments(["--config", "config/collection_v2.yaml", "--no-start_devices",
                              "--resolution", "", "--camera_fps", "0"])
        self.assertEqual(configuration(args)["camera_overrides"], {})
        legacy = get_arguments(["--task_name", "demo_right"])
        self.assertEqual(camera_overrides(legacy, {"front": "640x480x30"}),
                         {"front": {"profile": "640x480x30"}})

    def test_exposure_profiles(self):
        normal = get_arguments(["--config", "config/rotating_red_square_v2/cw_slow.yaml"])
        reference = configuration(normal)["camera_overrides"]
        for case, front, right in (("baseline", 150, 4000), ("a", 75, 4000), ("b", 50, 2000)):
            with self.subTest(case=case):
                args = get_arguments(["--config", f"config/exposure_test_v2/{case}.yaml"])
                cfg = configuration(args)
                self.assertEqual((args.schema_version, args.frame_rate, args.camera_fps), (2, 30, 60))
                self.assertEqual(episode_directory(args), Path(
                    f"datasets/exposure_test_v2/640x360/60hz_to_30hz/{case}").resolve())
                for role, module, value in (("front", "rgb_camera", front), ("right", "depth_module", right)):
                    item = cfg["camera_overrides"][role]
                    self.assertEqual(item["profile"], "640x360x60")
                    expected = reference[role]["ros_parameters"].copy()
                    expected[module+".exposure"] = value
                    self.assertEqual(item["ros_parameters"], expected)
                    self.assertEqual(cfg["cameras"]["cameras"][role]["ros_parameters"][module+".exposure"], value)
        self.assertEqual(configuration(normal)["camera_overrides"], reference)

    def test_exposure_guard(self):
        from contextlib import redirect_stderr
        from io import StringIO
        for options in (["--task_name", "demo_right", "--front_exposure", "75"],
                        ["--config", "config/collection_v2.yaml", "--right_exposure", "-1"],
                        ["--config", "config/exposure_test_v2/a.yaml", "--no-start_devices",
                         "--camera_fps", "0", "--resolution", ""]):
            with redirect_stderr(StringIO()) as err, self.assertRaises(SystemExit):
                get_arguments(options)
            self.assertIn("曝光", err.getvalue())

    def test_exposure_metadata(self):
        from collect_data.compare_camera_v2 import inspect_rgb
        with h5py.File("metadata.h5", "w", driver="core", backing_store=False) as f:
            meta = f.create_group("raw/metadata/cam_high")
            meta["timestamp_ns"] = [1, 2, 3]
            meta["json_data"] = ['{"actual_exposure":75}', '{"actual_exposure":76}', '{}']
            summary = inspect_rgb(f, "cam_high", False)
            self.assertIn("曝光 75~76(2/3)", summary)
            self.assertIn("增益 未记录", summary)

    def test_three_rates(self):
        paths = set()
        for fps, hz in ((30, 30), (60, 60), (60, 30)):
            with self.subTest(fps=fps, hz=hz), tempfile.TemporaryDirectory() as folder:
                key = f"{fps}hz_to_{hz}hz"
                args = get_arguments(["--config", f"config/camera_test_v2/{key}.yaml"])
                cfg = configuration(args)
                self.assertEqual((args.schema_version, args.side, args.camera_fps, args.frame_rate),
                                 (2, "right", fps, hz))
                self.assertEqual(cfg["requested"][0], dict(front=f"640x360x{fps}", right=f"640x360x{fps}"))
                self.assertTrue(args.start_on_motion and args.start_devices and args.record_raw_can)
                self.assertEqual(episode_directory(args).name, key)
                self.assertEqual(episode_directory(args).parent.name, "640x360")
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

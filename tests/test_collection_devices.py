"""不启动硬件，验证设备命令行与配置合并。"""
import unittest
from unittest.mock import patch

from collect_data.collect_data import get_arguments
from collection_devices import device_settings, recording_devices


class DeviceOptionsTest(unittest.TestCase):
    def test_inherit_per_camera(self):
        args = get_arguments(["--task_name", "demo_right", "--start_devices"])
        cameras = {"camera_defaults": {"profile": "848x480x60"},
                   "cameras": {"front": {}, "right": {"profile": "640x480x15"}}}
        arms = {"arm_defaults": {"publish_hz": 150}, "arms": {"right": {}}}
        with patch("collection_devices.load_config", side_effect=[cameras, arms]):
            self.assertEqual(device_settings(args), ({"front": "848x480x60", "right": "640x480x15"},
                                                     {"right": 150}))

    def test_explicit(self):
        args = get_arguments(["--task_name", "demo_right", "--start_devices", "--resolution", "848x480",
                              "--camera_fps", "60", "--frame_rate", "25", "--arm_hz", "120", "--no-record_raw"])
        self.assertEqual(device_settings(args), ({"front": "848x480x60", "right": "848x480x60"}, {"right": 120}))
        self.assertEqual(args.frame_rate, 25)
        self.assertFalse(args.record_raw)

    def test_external_devices_unchanged(self):
        args = get_arguments(["--task_name", "demo_right"])
        with recording_devices(args, None):
            self.assertTrue(args.record_raw)

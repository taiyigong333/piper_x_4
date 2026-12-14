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

    def test_v2_fixed_interface(self):
        import json
        import tempfile
        from pathlib import Path
        from collection_devices import resolve_can_port

        with tempfile.TemporaryDirectory() as folder, patch("collection_devices.subprocess.check_output") as query:
            base = Path(folder)
            links = []
            for name, serial in (("can0", "0012"), ("can1", "0034")):
                (base/name/"device").mkdir(parents=True)
                (base/name/"serial").write_text(serial+"\n")
                links.append(dict(ifname=name, flags=["UP"], linkinfo=dict(
                    info_data=dict(state="ERROR-ACTIVE", bittiming=dict(bitrate=1000000)))))
            query.return_value = json.dumps(links)
            self.assertEqual(resolve_can_port("can1", "0034", sys_net=base), "can1")
            with self.assertRaisesRegex(RuntimeError, "序列号不符"):
                resolve_can_port("can1", "0012", sys_net=base)
            query.return_value = json.dumps(links[:1])
            with self.assertRaisesRegex(ValueError, "Device 'can1' does not exist.*can0 UP"):
                resolve_can_port("can1", "0012", sys_net=base)
            links[0]["flags"] = []
            query.return_value = json.dumps(links)
            with self.assertRaisesRegex(RuntimeError, "DOWN"):
                resolve_can_port("can0", "0012", sys_net=base)
            links[0]["flags"] = ["UP"]
            links[0]["linkinfo"]["info_data"]["bittiming"]["bitrate"] = 500000
            query.return_value = json.dumps(links)
            with self.assertRaisesRegex(RuntimeError, "1 Mbps"):
                resolve_can_port("can0", "0012", sys_net=base)

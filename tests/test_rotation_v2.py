"""六档正式采集参数和 Ctrl+C 退出顺序，不连接现场设备。"""
from contextlib import nullcontext
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import collection_v2 as v2
from collect_data.collect_data import get_arguments
from piper_config import episode_directory


class RotationV2(unittest.TestCase):
    def test_profiles(self):
        for direction, label in (("cw", "顺时针"), ("ccw", "逆时针")):
            for speed, level, rate in (("slow", "低", 10), ("medium", "中", 20), ("fast", "高", 30)):
                with self.subTest(direction=direction, speed=speed):
                    path = f"config/v2/rotating_red_square/{direction}_{speed}.yaml"
                    a = get_arguments(["--config", path])
                    self.assertEqual(episode_directory(a), Path(
                        f"datasets/rotating_red_square_v2/{direction}/{speed}").resolve())
                    self.assertEqual(a.comment, f"{label}，{level}速，{rate}°/s")
                    self.assertEqual(a.language_instruction, "grasp the rotating red square")
                    self.assertEqual((a.schema_version, a.side, a.camera_names),
                                     (2, "right", ["cam_high", "cam_right_wrist"]))
                    self.assertEqual((a.resolution, a.camera_fps, a.frame_rate, a.camera_tolerance_ms),
                                     ("640x360", 60, 30, 10.0))
                    self.assertTrue(a.start_devices and a.start_on_motion and a.record_raw_can)
                    self.assertFalse(a.stop_on_idle)

    def test_keyboard_interrupt_order(self):
        args = get_arguments(["--config", "config/v2/rotating_red_square/cw_slow.yaml"])
        keys, events = Mock(), []
        keys.wait_for_key.side_effect = KeyboardInterrupt
        with patch.object(v2, "rclpy") as ros, patch.object(v2, "BackgroundExecutor") as executor, \
                patch.object(v2, "resolve_can_port", return_value="can1"), patch.object(v2, "CanReader"), \
                patch.object(v2, "recording_devices", return_value=nullcontext()):
            executor.return_value.close.side_effect = lambda: events.append("executor")
            ros.create_node.return_value.destroy_node.side_effect = lambda: events.append("node")
            ros.try_shutdown.side_effect = lambda: events.append("context")
            v2.run_v2(args, Path("."), None, keys, lambda _: 0)
            ros.init.assert_called_once_with(signal_handler_options=v2.SignalHandlerOptions.SIGTERM)
            self.assertEqual(events, ["executor", "node", "context"])

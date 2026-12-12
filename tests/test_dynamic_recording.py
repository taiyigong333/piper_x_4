"""不用设备，验证从订阅队列到右臂 HDF5 的真实录制路径。"""
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import h5py
import numpy as np

from collect_data.collect_data import get_arguments, save_data
from collect_data.replay_data import load_hdf5
from ros_operator import RosOperator, COLLECTION_STREAMS, Image, PosCmd


class DynamicRecordingTest(unittest.TestCase):
    def setUp(self):
        op = self.op = RosOperator.__new__(RosOperator)
        op.args = get_arguments(["--task_name", "demo_right"])
        op.mode = "collection"
        op.collection_ready = threading.Condition()
        op.collection_sides = ("right",)
        op.collection_streams = {
            name: (queue, cls) for name, queue, cls, side in COLLECTION_STREAMS
            if side in ("front", "right") and not name.endswith("_depth")
        }
        op.bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, enc: np.zeros((480, 640, 3), np.uint8))
        op.reset()
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = str(Path(temp.name) / "episode_0")

    def send(self, ns, skip=(), value=0.0):
        for name, (queue, cls) in self.op.collection_streams.items():
            if name in skip:
                continue
            msg = cls()
            stamp = ns + (4_000_000 if name == "img_right" else 0)
            if cls is PosCmd:
                self.op.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
                    now=lambda: SimpleNamespace(nanoseconds=stamp)))
            else:
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                if cls is not Image:
                    msg.position = [value] * 7
                    msg.velocity = msg.effort = [0.] * 7
            self.op._make_queue_callback(queue, cls is PosCmd)(msg)

    def record(self, keys):
        keys = iter(keys)
        keyboard = SimpleNamespace(get_key=lambda: next(keys), wait_for_key=lambda _: "s")
        with patch("ros_operator.rclpy.ok", return_value=True):
            steps, actions, choice = self.op.process(keyboard)
        self.assertEqual(choice, "s")
        return save_data(self.op.args, steps, actions, self.path)

    def test_static_zero_and_next_action(self):
        t = 1797086287000000123
        for delta in (0, 33_333_333, 100_000_001):
            self.send(t + delta)
        self.assertFalse(self.op.args.stop_on_idle)
        self.assertEqual(self.record([None, None, None, " "]), self.path)
        with h5py.File(self.path + ".hdf5") as f:
            np.testing.assert_array_equal(f["timestamps/relative"][:], [0, 33_333_333])
            np.testing.assert_array_equal(f["timestamps/action_right"][:], [t+33_333_333, t+100_000_001])
            self.assertEqual(f["timestamps/img_right"][0], t+4_000_000)
            self.assertTrue(f["valid/leader_arm_right"][:].all())
            self.assertFalse(f.attrs["quarantined"])
            np.testing.assert_array_equal(f["valid/continuous"][:], [True, False])
            np.testing.assert_array_equal(f["timestamps/next_frame_dt"][:], [33_333_333, 66_666_668])

    def test_dropout_and_recovery(self):
        self.send(10**9)
        self.send(1033000000, ["leader_arm_right", "follower_arm_right_pose"])
        self.send(1066000000, value=.1)
        saved = self.record([None, None, None, " "])
        self.assertEqual(Path(saved).parent.name, "errors")
        with h5py.File(saved + ".hdf5") as f:
            self.assertIn("leader_arm_right:out_of_sync", f.attrs["error_types"])
            self.assertEqual(len(f["observations/images/cam_right_wrist"]), 3)
            self.assertTrue(np.isnan(f["observations/eef_pose"][1, :6]).all())
            self.assertTrue(np.isnan(f["action"][0]).all())
            self.assertTrue(np.isnan(f["observations/leader/qvel"][2]).all())
            np.testing.assert_array_equal(f["valid/action_right"][:], [False, True, False])
        with self.assertRaises(ValueError):
            load_hdf5(str(Path(saved).parent), "episode_0")

    def test_single_frame_without_arms(self):
        self.send(10**9, [k for k in self.op.collection_streams if not k.startswith("img_")])
        saved = self.record([None, " "])
        with h5py.File(saved + ".hdf5") as f:
            self.assertIn("leader_arm_right:missing", f.attrs["error_types"])
            self.assertTrue(np.isnan(f["observations/qpos"][0]).all())
            self.assertEqual(f["timestamps/action_right"][0], -1)

    def test_opt_in_idle(self):
        self.op.args = get_arguments(["--task_name", "demo_right", "--stop_on_idle", "--idle_seconds", ".03"])
        self.send(10**9)
        self.send(1033000000)
        self.record([None, None, None])

    def test_duplicate_stamp_is_not_a_new_sample(self):
        self.send(10**9)
        self.send(10**9)
        self.assertTrue(self.op.get_collection_frame()[0])
        self.assertFalse(self.op.get_collection_frame()[0])

    def test_prefer_nearer_earlier_sample(self):
        self.send(10**9, ["img_front", "img_right"], value=.2)
        self.send(1001000000, ["leader_arm_right"])
        self.send(1005000000, ["img_front", "img_right"], value=.3)
        ok, frame = self.op.get_collection_frame()
        self.assertTrue(ok)
        self.assertEqual(frame[-1].position[0], .2)
        self.assertEqual(self.op.last_collection_ns["leader_arm_right"], 10**9)

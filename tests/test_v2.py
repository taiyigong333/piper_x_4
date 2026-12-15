"""离线回灌。只使用临时目录，不启动设备。"""
import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import h5py
import numpy as np

from collect_data.collect_data import get_arguments
from collection_v2 import Session, configuration
from piper_v2.episode_alignment import alignment, grid, match
from hdf5_layout import read_image, v2_arrays, valid_segments
from piper_v2.raw_recorder import Recorder

T = 1700000000000000000
MS = 1000000


class TestV2(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"episode_0.hdf5"
        self.args = get_arguments(["--config", "config/v2/collection.yaml"])
        self.rgb = np.arange(60, dtype=np.uint8).reshape(4, 5, 3)

    def sample(self, late=False, fault=False):
        cfg = configuration(self.args)
        writer = Recorder(self.path, cfg, 2, 50, 1)
        def send(key, ms, image=None, **values):
            writer.put(key, dict(timestamp_ns=T+ms*MS, receive_ns=T+ms*MS, **values), image)
        for name in self.args.camera_names:
            for i in [1, 34, 66, 133, 166]:
                send("cameras/"+name, i, self.rgb+i)
        for side in cfg["arms"]:
            for i in [0, 20, 90]:
                send(side+"/leader/joint", i, qpos=[i/1000]*6, subframe_ns=[T+i*MS]*3)
            for i in ([45] if late else [0, 45]):
                send(side+"/leader/gripper", i, width=i/1000)
            for i in range(0, 171, 5):
                send(side+"/follower/joint", i, qpos=[i/100]*6)
                send(side+"/follower/gripper", i, width=.01, force_feedback=2.)
                if i < 55 or i > 80:
                    send(side+"/follower/pose", i, eef_euler=[.1]*6)
                send(side+"/follower/status", i, arm_status=0, err_code=int(fault and i == 25))
        writer.close(start_ns=T, end_ns=T+170*MS)
        with h5py.File(self.path, "r+") as f:
            self.assertTrue(f.attrs["raw_complete"])
            alignment(f, 30)

    def test_next_target(self):
        self.sample()
        with h5py.File(self.path) as f:
            g = f["aligned/30hz"]
            self.assertEqual(len(g["timestamps_ns"]), 6)
            a = g["right/actions"]
            np.testing.assert_allclose(a["joint"][:, 0], [.02, .02, .09, .09, .09])
            np.testing.assert_allclose(a["gripper"][:], [0, .045, .045, .045, .045])
            for stream in ("joint", "gripper"):
                ts = f["raw/right/leader/"+stream+"/timestamp_ns"][:]
                self.assertTrue(np.all(ts[a[stream+"_raw_index"][:]] <= a["target_ns"][:]))
            self.assertEqual(valid_segments(f), [(0, 2), (4, 5)])
            self.assertTrue(np.isnan(v2_arrays(f)["observations/eef_pose"][2, 0]))
            self.assertEqual(v2_arrays(f)["observations/qpos"][2, 0], .65)
            np.testing.assert_array_equal(read_image(f, "cam_high", 1), self.rgb+34)
            with self.assertRaises(IndexError):
                read_image(f, "cam_high", 3)
            with h5py.File(self.path.parent/"other", "x") as other:
                alignment(f, 10, other)
                self.assertEqual(other["aligned/10hz/right/actions/joint"][0, 0], .09)
                self.assertNotIn("aligned/10hz", f)

    def test_late_gripper(self):
        self.sample(late=True)
        with h5py.File(self.path) as f:
            a = v2_arrays(f)["action_joint"]
            self.assertEqual(a.shape, (5, 7))
            self.assertTrue(np.isnan(a[0, 6]))
            self.assertEqual(valid_segments(f), [(1, 2), (4, 5)])

    def test_side_guard(self):
        for side in ("left", "both"):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                get_arguments(["--config", "config/v2/collection.yaml", "--side", side])

    def test_fault(self):
        self.sample(fault=True)
        with h5py.File(self.path) as f:
            self.assertTrue(f.attrs["quarantined"])
            self.assertFalse(f["aligned/30hz/training_valid_joint"][:].any())

    def test_motion_reset(self):
        session = Session(self.args)
        for field in ("gripper", "joint"):
            writer = Mock()
            session.arm(writer, T)
            for i in range(2):
                row = dict(width=i*.01) if field == "gripper" else dict(qpos=[.1*i]*6)
                session.accept("right/leader/"+field, dict(row, timestamp_ns=T+i, receive_ns=T+i))
            writer.put.assert_called_once()
            self.assertEqual(session.start, T+1)

    def test_grid_and_ties(self):
        self.assertEqual(grid(T, T+3600*10**9, 30)[-1], T+3600*10**9)
        src = dict(timestamp_ns=np.array([T-1, T+1]), valid=np.ones(2, bool))
        with h5py.File(self.path, "x") as f:
            idx = match(src, f, np.array([T, T+10*MS]), (T-1, T+10*MS), 1)
            self.assertEqual(idx.tolist(), [0, -1])

    def test_bad_image_and_exclusive_create(self):
        writer = Recorder(self.path, configuration(self.args), 1, 2, 1)
        writer.put("cameras/cam_high", dict(timestamp_ns=T), np.ones((2, 2)))
        writer.close(start_ns=T, end_ns=T+1)
        with h5py.File(self.path) as f:
            self.assertFalse(f.attrs["raw_complete"])
            self.assertEqual(f["quality/write/cameras/cam_high"].attrs["failed"], 1)
        with self.assertRaises(FileExistsError):
            Recorder(self.path, configuration(self.args), 1, 2, 1).close()

    def test_preview_missing_grid(self):
        import cv2
        from collect_data.view_episodes import describe, image_bytes
        self.sample()
        with h5py.File(self.path) as f:
            timing = describe(f)["timing"]
            self.assertEqual(timing["grid_hz"], 30)
            self.assertIn(3, timing["invalid"])
            self.assertIn("cam_high 网格无匹配图像", timing["issues"][3])
            jpeg = image_bytes(f, "images/cam_high", 3)
            self.assertEqual(cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1).shape, self.rgb.shape)
            # 预览占位不能进入训练数据。
            with self.assertRaises(IndexError):
                read_image(f, "cam_high", 3)

    def test_tools(self):
        import json
        from collect_data.view_episodes import describe, image_bytes, adjacent_duplicates
        from collect_data.realign_episode import rebuild
        from collect_data.check_v2 import report
        from collect_data.replay_data import load_hdf5
        from hdf5_layout import episode_view
        from convert_data.convert_v2 import export, features
        self.sample()
        with h5py.File(self.path) as f:
            self.assertEqual(report(f, True)["valid_pairs"], 3)
            self.assertEqual(len(describe(f)["cameras"]), 2)
            json.dumps(describe(f), allow_nan=False)
            self.assertTrue(image_bytes(f, "images/cam_high", 1))
            self.assertEqual(adjacent_duplicates(episode_view(f))["cam_high"], [])
            self.assertEqual(features(f)["action"]["shape"], (7,))
            dataset = Mock()
            export(f, dataset, "抓取", 1)
            self.assertEqual(dataset.save_episode.call_count, 2)
            self.assertEqual([int(c.args[0]["grid_index"][0]) for c in dataset.add_frame.call_args_list],
                             [0, 1, 4])
        with self.assertRaises(ValueError):
            load_hdf5(self.path.parent, "episode_0")
        out = self.path.parent/"episode_1.hdf5"
        rebuild(self.path, out, 20)
        with h5py.File(out) as f:
            self.assertEqual(len(f["aligned/20hz/timestamps_ns"]), 4)
            np.testing.assert_array_equal(read_image(f, "cam_high", 0), self.rgb+1)

    def test_sdk_split(self):
        import sys
        from types import SimpleNamespace as NS
        from unittest.mock import patch
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"piper_ws/src/piper/scripts"))
        from piper_start_leader_follower_node import PiperNode
        from piper_x import PiperX
        import json
        arm = PiperX.__new__(PiperX)
        arm.max_age, arm.max_skew, arm.snapshot_ns = .15, .05, {}
        arm.robot = Mock()
        arm.gripper = Mock()
        arm.robot.get_motor_states.return_value = None
        arm.robot.get_arm_status.return_value = None
        arm.robot.get_leader_joint_angles.return_value = NS(msg=[.3]*6)
        arm.gripper.get_gripper_status.return_value = None
        arm.gripper.get_gripper_ctrl_states.return_value = None
        stamps = [10., 10.001, 10.002]
        arm._group_stamps = lambda groups: tuple(stamps) if groups == arm.leader_groups else (0.,)*3
        node = NS(arm=arm, robot=arm.robot, raw_last={}, raw_sequence=0, raw_pub=Mock())
        with patch("piper_x.time.time", return_value=10.01):
            PiperNode._publish_raw(node)
            stamps[0] = 10.003
            PiperNode._publish_raw(node)
            arm.gripper.get_gripper_ctrl_states.return_value = NS(
                timestamp=10.005, msg=NS(value=.02, force=1., status_code=1))
            PiperNode._publish_raw(node)
            PiperNode._publish_raw(node)
        packets = [json.loads(c.args[0].data)[2] for c in node.raw_pub.publish.call_args_list]
        self.assertEqual([list(row) for row in packets], [["leader/joint"], ["leader/gripper"]])
        self.assertEqual(packets[0]["leader/joint"]["timestamp_ns"], 10002000000)

    def test_overflow(self):
        writer = Recorder(self.path, configuration(self.args), 1, 1, 1)
        key = "cameras/cam_high"
        writer.slots[key].acquire()
        writer.put(key, dict(timestamp_ns=T), self.rgb)
        writer.close(start_ns=T, end_ns=T+MS)
        with h5py.File(self.path) as f:
            self.assertFalse(f.attrs["raw_complete"])
            self.assertEqual(f["quality/write/"+key].attrs["failed"], 1)

    def test_feedback_cannot_change_action(self):
        self.sample()
        with h5py.File(self.path, "r+") as root:
            expected = v2_arrays(root)
            root["raw/right/follower/joint/qpos"][:] = .5
            with h5py.File(self.path.parent/"alt", "x") as other:
                grid30 = alignment(root, 30, other)
                np.testing.assert_allclose(grid30["right/actions/joint"][:], expected["action_joint"][:, :6])
                np.testing.assert_allclose(grid30["right/actions/eef_euler"][:], expected["action_eef"][:, :6])
                self.assertEqual(grid30["right/observations/joint/qpos"][1, 0], .5)

    def test_reversed_time(self):
        writer = Recorder(self.path, configuration(self.args), 1, 10, 1)
        for ns in [T, T, T-1]:
            writer.put("cameras/cam_high", dict(timestamp_ns=ns), self.rgb)
        writer.close(start_ns=T, end_ns=T+MS)
        with h5py.File(self.path) as f:
            self.assertFalse(f.attrs["raw_complete"])
            self.assertEqual(f["raw/cameras/cam_high/valid"][:].tolist(), [True, False, False])

    def test_rerun(self):
        from collect_data.visualize_episodes_rerun import load_hdf5, _validate_episode_shapes
        self.sample()
        episode = load_hdf5(self.path)
        _validate_episode_shapes(episode)
        np.testing.assert_array_equal(episode.image_dict["cam_high"][1], self.rgb+34)

    def test_camera_preflight_and_exit(self):
        from collection_v2 import exit_message
        from types import SimpleNamespace
        from unittest.mock import patch
        session = Session(self.args)
        self.assertNotIn(".partial", exit_message(session))
        session.partial = self.path.with_suffix(".partial")
        session.partial.touch()
        self.assertIn(str(session.partial), exit_message(session))
        session.partial.unlink()
        self.assertNotIn("中断", exit_message(session))
        stamp = SimpleNamespace(sec=1, nanosec=0)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
        with patch("piper_v2.session.time.monotonic", return_value=42):
            session.receive_image("cam_high", msg)
            self.assertEqual(session.stale_cameras(), ["cam_right_wrist"])
            self.assertFalse(session.cameras_ready(timeout=0))
            session.receive_image("cam_right_wrist", msg)
            self.assertTrue(session.cameras_ready(timeout=0))
        with patch("piper_v2.session.time.monotonic", return_value=44):
            self.assertFalse(session.cameras_ready(timeout=0))

    def test_image_subscription(self):
        from sensor_msgs.msg import Image
        from rclpy.qos import ReliabilityPolicy
        node = Mock()
        Session(self.args).subscribe(node)
        qos = [c.args[-1] for c in node.create_subscription.call_args_list if c.args[0] == Image]
        self.assertEqual(len(qos), 2)
        self.assertTrue(all(q.reliability == ReliabilityPolicy.RELIABLE for q in qos))

    def test_independent_metadata(self):
        from collect_data.compare_camera_v2 import inspect_rgb
        import json
        self.sample()
        with h5py.File(self.path, "r+") as f:
            group = f.create_group("raw/metadata/cam_high")
            group["timestamp_ns"] = np.r_[f["raw/cameras/cam_high/timestamp_ns"][:], T+175*MS]
            group["json_data"] = [json.dumps(dict(frame_number=i)) for i in range(6)]
            text = inspect_rgb(f, "cam_high", True)
            self.assertIn("帧号缺口 0 有元数据无图 1", text)
            self.assertIn("完全重复像素帧 0", text)

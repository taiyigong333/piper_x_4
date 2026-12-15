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
        op.args = get_arguments(["--task_name", "demo_right", "--no-start_on_motion", "--no-keep_leader_pauses"])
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
        return save_data(self.op.args, steps, actions, self.path,
                         raw=self.op.raw_streams, status=self.op.status_samples)

    def test_camera_diagnostics(self):
        import contextlib
        import io
        from collect_data.check_camera_test import inspect
        from collection_devices import device_settings

        self.assertFalse(self.op.args.camera_diagnostics)
        for hz in (30, 60):
            args = get_arguments(["--config", f"config/v1/camera_test/{hz}hz.yaml"])
            self.assertEqual(device_settings(args)[0], dict.fromkeys(("front", "right"), f"640x480x{hz}"))
            self.assertEqual(args.frame_rate, hz)
            self.assertTrue(args.start_devices)
            self.assertTrue(args.start_on_motion)
            args.start_on_motion = False
            self.op.args = args
            self.op.reset()
            # 注入重复输入，图像模拟器输出全黑，验证两种重复能分别识别。
            for i in (0, 0, 1, 2):
                self.send(10**9 + round(i*1e9/hz), value=.1)
            saved = self.record([None, None, None, " "])
            output = io.StringIO()
            with h5py.File(saved + ".hdf5") as f, contextlib.redirect_stdout(output):
                self.assertEqual(len(f["raw/cameras/img_front/timestamps_ns"]), 4)
                self.assertEqual(len(f["timestamps/img_front"]), 2)
                inspect(f)
            self.assertEqual(output.getvalue().count("重复时间 1"), 2)
            self.assertEqual(output.getvalue().count("像素完全重复 1"), 2)

    def test_next_joint_eef_sources_and_final_observation(self):
        from collect_data.view_episodes import describe
        from pyAgxArm import ArmModel
        from pyAgxArm.utiles.mdh_kinematics import get_mdh, fk_from_mdh
        self.op.args.keep_leader_pauses = True
        t = 10**9
        for i in range(4):
            ns = t + i*33_000_000
            self.send(ns, ["leader_arm_right"], .01*i)
            if i != 2:
                self.send(ns+1_000_000, [k for k in self.op.collection_streams if k != "leader_arm_right"], .1*i)
            self.op.raw_streams["follower_arm_right_pose"][-1][1].x = .25+i*.01
        saved = self.record([None]*4+[" "])
        with h5py.File(saved+".hdf5") as f:
            self.assertEqual(f["action_joint"].id, f["action_train"].id)
            self.assertEqual(f["action_joint_raw"].id, f["action"].id)
            np.testing.assert_array_equal(f["status/right/action_eef_source"][:], [1,2,1])
            np.testing.assert_allclose(f["action_joint"][:,0], [.1,.02,.3])
            np.testing.assert_allclose(f["action_eef"][1], [.27,0,0,0,0,0,.02])
            self.assertTrue(np.isnan(f["action_eef_raw"][1]).all())
            pose = fk_from_mdh(get_mdh(ArmModel.PIPER_X), [.3]*6)
            np.testing.assert_allclose(f["action_eef"][-1], [*pose,.3], atol=1e-6)
            self.assertEqual(f["timestamps/action_joint_right"][0], t+34_000_000)
            self.assertEqual(f["timestamps/action_eef_right"][1], t+66_000_000)
            self.assertIn("末端动作 · 下一组", describe(f)["series"])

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
        self.op.args.keep_leader_pauses = True
        self.send(10**9)
        self.send(1033000000, ["leader_arm_right", "follower_arm_right_pose"])
        self.send(1066000000, value=.1)
        saved = self.record([None, None, None, " "])
        self.assertEqual(Path(saved).parent.name, "errors")
        with h5py.File(saved + ".hdf5") as f:
            self.assertIn("leader_arm_right:out_of_sync", f.attrs["error_types"])
            self.assertEqual(len(f["observations/images/cam_right_wrist"]), 3)
            self.assertTrue(np.isnan(f["observations/eef_pose"][1, :6]).all())
            self.assertTrue(np.isfinite(f["action_joint"][0]).all())
            self.assertTrue(np.isnan(f["action_eef"][0]).all())
            self.assertEqual(f["timestamps/action_eef_right"][0], -1)
            self.assertTrue(np.isnan(f["action"][0]).all())
            self.assertTrue(np.isnan(f["observations/leader/qvel"][2]).all())
            np.testing.assert_array_equal(f["valid/action_right"][:], [False, True, False])
        with self.assertRaises(ValueError):
            load_hdf5(str(Path(saved).parent), "episode_0")

    def test_single_frame_without_arms(self):
        self.op.args.language_instruction = "等木块到达"
        self.op.args.comment = "断流测试"
        self.send(10**9, [k for k in self.op.collection_streams if not k.startswith("img_")])
        saved = self.record([None, " "])
        with h5py.File(saved + ".hdf5") as f:
            self.assertIn("leader_arm_right:missing", f.attrs["error_types"])
            self.assertEqual(f["metadata/comment"].asstr()[()], "断流测试")
            self.assertEqual(f["metadata/language_instruction"].asstr()[()], "等木块到达")
            self.assertTrue(np.isnan(f["observations/qpos"][0]).all())
            self.assertEqual(f["timestamps/action_right"][0], -1)

    def test_opt_in_idle(self):
        self.op.args = get_arguments(["--task_name", "demo_right", "--no-start_on_motion", "--stop_on_idle", "--idle_seconds", ".03"])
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

    def test_wait_uses_next_follower_without_modifying_raw(self):
        self.op.args.wait_seconds = .06
        self.op.bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, enc: np.zeros((60, 80, 3), np.uint8))
        for i in range(5):
            stamp = 10**9 + i * 33_000_000
            self.send(stamp, ["leader_arm_right"] if i else [], .1+i*.0001)
            self.op.status_samples["right"].append((stamp, 0, 0))
            # 两次视频帧之间的额外反馈不能被组帧吞掉。
            self.send(stamp+5_000_000, ["img_front", "img_right", "leader_arm_right"], .1+i*.0001)
        saved = self.record([None]*5 + [" "])
        self.assertEqual(saved, self.path)
        self.assertFalse(self.op.recording)
        self.send(2*10**9)
        self.assertEqual(len(self.op.raw_streams["leader_arm_right"]), 1)
        with h5py.File(saved+".hdf5") as f:
            self.assertFalse(f.attrs["quarantined"])
            self.assertEqual(f["observations/images/cam_high"].shape, (4,60,80,3))
            self.assertEqual(f["raw/right/follower/qpos"].shape, (10,7))
            self.assertEqual(f["raw/right/leader/qpos"].shape, (1,7))
            self.assertEqual(f["raw/right/pose/eef_pose"].shape, (10,6))
            self.assertTrue(np.isnan(f["action_raw"][:]).all())
            np.testing.assert_array_equal(f["status/right/is_waiting"][:], [False,True,True,True])
            np.testing.assert_array_equal(f["status/right/action_source"][:], [2]*4)
            np.testing.assert_allclose(f["action_train"][:,0], [.1001,.1002,.1003,.1004])
            self.assertTrue(f["status/right/training_valid"][:].all())
        action, _, _ = load_hdf5(str(Path(saved).parent), "episode_0")
        np.testing.assert_allclose(action[:,0], [.1001,.1002,.1003,.1004])
        with h5py.File(saved+".hdf5","r+") as f:
            f["status/right/action_source"][0] = 0
        with self.assertRaises(ValueError):
            load_hdf5(str(Path(saved).parent), "episode_0")

    def test_motion_gate_and_partial_pause(self):
        self.op.args = get_arguments(["--config", "config/v1/camera_test/60hz.yaml"])
        self.op.reset(start_ns=10**9)
        self.send(10**9, ["leader_arm_right"])
        self.send(1010000000, value=.1)
        self.send(1020000000, value=.1001)
        self.assertTrue(self.op.armed)
        self.assertFalse(any(self.op.raw_streams.values()))
        self.send(1030000000, [k for k in self.op.collection_streams if k != "leader_arm_right"], .12)
        self.assertFalse(self.op.armed)
        self.send(1025000000, value=.1)
        for i in range(4):
            t = 1031000000 + i*16_666_667
            self.send(t, ["leader_arm_right"] if i < 2 else [], .12+i*.01)
            self.op.status_samples["right"].append((t,0,0))
        saved = self.record([None]*4+[" "])
        self.assertEqual(saved, self.path)
        with h5py.File(saved+".hdf5") as f:
            self.assertFalse(f.attrs["quarantined"])
            self.assertFalse(f.attrs["incomplete_actions"])
            self.assertEqual(f["timestamps/img_front"][0], 1031000000)
            self.assertEqual(f["raw/right/leader/timestamps_ns"][0], 1030000000)
            self.assertEqual(f["raw/cameras/img_front/timestamps_ns"][0], 1031000000)
            self.assertTrue(f["status/right/training_valid"][0])
            self.assertTrue(f["status/right/training_valid"][1])
            self.assertEqual(f["timestamps/action_right"][1], 1031000000 + 2*16_666_667)
            np.testing.assert_allclose(f["action_joint"][0], f["observations/qpos"][1])
            np.testing.assert_allclose(f["action_eef"][0], f["observations/eef_pose"][1])
            self.assertEqual(f["status/right/action_source"][0], 2)
        with self.assertRaises(ValueError):
            load_hdf5(str(Path(saved).parent), Path(saved).name)

    def test_settling_with_blocked_gripper(self):
        self.op.args.keep_leader_pauses = True
        # 主臂停发后前 60 ms 仍在跟随，末段稳定，夹爪与目标相差 20 mm。
        for i in range(33):
            t = 10**9 + i*5_000_000
            skip = ["leader_arm_right"]
            if i%8:
                skip += ["img_front", "img_right"]
            if not i:
                self.send(t, [name for name in self.op.collection_streams if name != "leader_arm_right"], .1)
            self.send(t, skip, .1 + max(0, 12-i)*.003)
            self.op.raw_streams["follower_arm_right"][-1].position[6] = .08
            self.op.status_samples["right"].append((t, 0, 0))
        saved = self.record([None]*5+[" "])
        with h5py.File(saved+".hdf5") as f:
            status = f["status/right"]
            self.assertTrue(status["is_settling"][1])
            self.assertFalse(status["is_waiting"][1])
            self.assertTrue(status["settled_at_target"][2])
            self.assertAlmostEqual(status["settle_grip_error_mm"][2], 20)
            np.testing.assert_allclose(f["action_joint"][0], f["observations/qpos"][1])
            np.testing.assert_allclose(f["action_eef"][0], f["observations/eef_pose"][1])
            self.assertEqual(f["status/right/action_source"][0], 2)
            self.assertEqual(status["action_source"][1], 2)
            self.assertAlmostEqual(f["action_train"][1,6], .08, places=6)
        with self.assertRaises(ValueError):
            load_hdf5(str(Path(saved).parent), Path(saved).name)

    def test_fault_preserves_feedback_but_stays_quarantined(self):
        self.op.args.keep_leader_pauses = True
        self.op.args.wait_seconds = .05
        for i in range(6):
            stamp = 10**9 + i*33_000_000
            self.send(stamp, ["leader_arm_right"], i*.01 if i<3 else .03)
            self.op.status_samples["right"].append((stamp, 0, int(i>=3)))
        saved = self.record([None]*6 + [" "])
        self.assertEqual(Path(saved).parent.name, "errors")
        with h5py.File(saved+".hdf5") as f:
            self.assertFalse(f["status/right/is_waiting"][:].any())
            self.assertTrue(f.attrs["quarantined"])
            np.testing.assert_allclose(f["action_joint"][:-1], f["observations/qpos"][1:])
            self.assertTrue(np.isnan(f["action_joint"][-1]).all())
            self.assertTrue(np.isnan(f["action_eef"][-1]).all())
            self.assertEqual(f["raw/right/leader/qpos"].shape, (0,7))

    def test_camera_gap_requires_continuous_static_evidence(self):
        self.op.args.wait_seconds = .06
        for i in range(21):
            stamp = 10**9 + i*5_000_000
            skip = ["leader_arm_right"]
            if i not in (0, 14, 20):
                skip += ["img_front", "img_right"]
            self.send(stamp, skip, .2)
            self.op.status_samples["right"].append((stamp, 0, 0))
        saved = self.record([None]*3 + [" "])
        self.assertEqual(saved, self.path)
        with h5py.File(saved+".hdf5") as f:
            self.assertFalse(f["valid/continuous"][0])
            self.assertTrue(f["status/right/verified_static_gap"][0])
            self.assertEqual(f["status/right/action_source"][0], 2)
            np.testing.assert_allclose(f["action_train"][0], .2)

    def test_motion_hidden_in_camera_gap(self):
        self.op.args.wait_seconds = .06
        for i in range(31):
            stamp = 10**9 + i*5_000_000
            skip = ["leader_arm_right"]
            if i not in (0, 14, 22, 30):
                skip += ["img_front", "img_right"]
            self.send(stamp, skip, .4 if i==7 else .2)
            self.op.status_samples["right"].append((stamp, 0, 0))
        saved = self.record([None]*4+[" "])
        self.assertEqual(Path(saved).parent.name, "errors")
        with h5py.File(saved+".hdf5") as f:
            self.assertFalse(f["status/right/verified_static_gap"][0])
            self.assertFalse(f["status/right/training_valid_joint"][0])
            self.assertFalse(f["status/right/training_valid_eef"][0])
            np.testing.assert_allclose(f["action_joint"][0], f["observations/qpos"][1])
            np.testing.assert_allclose(f["action_eef"][0], f["observations/eef_pose"][1])
            self.assertEqual(f["status/right/action_source"][0], 2)

    def test_drop_inflight_frames_before_enter(self):
        self.op.reset(start_ns=2_000_000_000)
        self.send(10**9)
        self.assertFalse(self.op.get_collection_frame()[0])
        self.send(2*10**9)
        self.assertTrue(self.op.get_collection_frame()[0])
        self.assertEqual(len(self.op.raw_streams["leader_arm_right"]), 1)

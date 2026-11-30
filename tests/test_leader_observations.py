"""检查主臂同帧观测、下一帧动作与分侧回位目标的区别。"""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import h5py
import numpy as np

from collect_data.collect_data import get_arguments, save_data
from collect_data.view_episodes import describe
from scripts.guide_pair_return import episode_target


class LeaderObservationsTest(unittest.TestCase):
    def test_task_layouts(self):
        for task, side, cameras in (
            ("demo_left", "left", ["cam_high", "cam_left_wrist"]),
            ("demo_right", "right", ["cam_high", "cam_right_wrist"]),
            ("demo", "both", ["cam_high", "cam_left_wrist", "cam_right_wrist"]),
        ):
            args = get_arguments(["--task_name", task])
            self.assertEqual((args.side, args.camera_names), (side, cameras))
            self.assertFalse(args.restore_before_recording)

    def test_observation_and_action_are_distinct(self):
        args = get_arguments(["--task_name", "demo"])
        args.camera_names = []  # 只测试主从臂字段，避免装入三路图像。
        leader = np.linspace(0, .1, 14)
        follower = leader + .02
        action = leader + .04
        obs = {"qpos": follower, "qvel": np.zeros(14), "effort": np.zeros(14),
               "eef_pose": np.zeros(14), "leader/qpos": leader,
               "leader/qvel": np.full(14, np.nan), "leader/effort": np.full(14, np.nan)}
        with tempfile.TemporaryDirectory() as directory:
            stem = Path(directory) / "episode_0"
            save_data(args, [SimpleNamespace(observation=obs)], [action], str(stem))
            path = stem.with_suffix(".hdf5")
            with h5py.File(path) as file:
                np.testing.assert_allclose(file["action"][0], action)
                np.testing.assert_allclose(file["observations/leader/qpos"][0], leader)
                self.assertTrue(np.isnan(file["observations/leader/qvel"][0]).all())
                self.assertEqual(len(describe(file)["series"]), 9)
            np.testing.assert_allclose(episode_target(path, "right", 0), follower[7:13])
            with self.assertRaises(ValueError):
                episode_target(path, "left", 1)

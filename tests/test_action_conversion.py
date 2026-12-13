"""只测试动作数组装配，不启动 LeRobot 视频编码器。"""
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import h5py
import numpy as np


class ActionConversionTest(unittest.TestCase):
    def test_pre_aligned_actions_and_legacy(self):
        from convert_data import features
        modules = {"features": features, "tqdm": SimpleNamespace(tqdm=None), "lerobot.common.datasets.lerobot_dataset": SimpleNamespace(LeRobotDataset=None)}
        with patch.dict(sys.modules, modules):
            from convert_data.convert_to_lerobot import load_hdf5_dataset
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"test.hdf5"
            with h5py.File(path, "w") as f:
                for name in ("cam_high", "cam_left_wrist", "cam_right_wrist"):
                    f["observations/images/"+name] = np.zeros((3,2,2,3), np.uint8)
                f["observations/qpos"] = np.zeros((3,14))
                f["observations/eef_pose"] = np.arange(42).reshape(3,14)
                f["action"] = np.zeros((3,14))
            old, _ = load_hdf5_dataset(path)
            self.assertEqual(len(old), 2)
            self.assertEqual(old[0]["eef_action"][0], 14)
            with h5py.File(path, "a") as f:
                f["action_joint"] = np.full((3,14), .3)
                f["action_eef"] = np.arange(42).reshape(3,14)+10
            new, _ = load_hdf5_dataset(path, zero_arm="right")
            self.assertEqual(len(new), 3)
            self.assertEqual(new[0]["action"][0], .3)
            self.assertEqual(new[-1]["eef_action"][0], 38)
            self.assertEqual(new[0]["eef_action"][-1], 0)

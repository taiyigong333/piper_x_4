"""检查查看器的时间轴、动作缺失和原始图像查重。"""
import json
import unittest

import h5py
import numpy as np

from collect_data.view_episodes import adjacent_duplicates, describe


class ViewerTest(unittest.TestCase):
    def setUp(self):
        f = self.file = h5py.File("preview.hdf5", "w", driver="core", backing_store=False)
        self.addCleanup(f.close)
        f.attrs["arm_side"] = "right"
        for key in ["action", "observations/qpos", "observations/eef_pose"]:
            f[key] = np.zeros((4, 7))
        f["observations/images/cam_high"] = np.array([0, 1, 1, 2], dtype=np.uint8)[:, None, None, None]

    def test_legacy(self):
        info = describe(self.file)
        self.assertEqual(info["metadata"], {})
        self.assertIsNone(info["timing"]["ms"])
        self.assertEqual(info["timing"]["unchanged"], [1, 2, 3])
        self.assertEqual(adjacent_duplicates(self.file), {"cam_high": [2]})

    def test_timeline(self):
        f = self.file
        t = 1797086287000000123
        f.attrs["quarantined"] = True
        f["action"][0] = f["action"][3] = np.nan
        f["timestamps/img_front"] = [t, t+33000000, t+120000000, t+153000000]
        f["timestamps/img_right"] = [t+1, t+1, t+120000001, t+153000001]
        f["timestamps/leader_arm_right"] = [t, -1, t+120000000, t+153000000]
        f["timestamps/action_right"] = [-1, t+120000000, t+153000000, -1]
        f["timestamps/next_frame_dt"] = [33000000, 87000000, 33000000, -1]
        f["valid/continuous"] = [True, False, True, False]
        for key in ("img_front", "img_right", "leader_arm_right", "action_right"):
            f["valid/"+key] = f["timestamps/"+key][:] >= 0
        f["errors/leader_arm_right"] = ["", "missing", "", ""]
        info = describe(f)
        json.dumps(info, allow_nan=False)
        timing = info["timing"]
        self.assertEqual(timing["gaps"], [1])
        self.assertEqual(timing["invalid"], [0, 3])
        self.assertEqual(timing["offsets"]["img_right"][0], .000001)
        self.assertEqual(timing["offsets"]["action_right"][1], 87)
        self.assertIn("leader_arm_right · missing", timing["issues"][1])
        self.assertIn("img_right · 时间戳重复或倒退", timing["issues"][1])

    def test_waiting_is_not_an_unresolved_action(self):
        self.test_timeline()
        f = self.file
        f["action_train"] = np.zeros((4, 7))
        group = f.create_group("status/right")
        group["is_waiting"] = [False, True, False, False]
        group["action_source"] = [2, 1, 1, 0]
        group["training_valid"] = [True, False, True, False]
        group["training_timestamp_ns"] = f["timestamps/img_front"][:]
        group["verified_static_gap"] = [False, True, False, False]
        f["raw/right/follower/timestamps_ns"] = [1, 5000001, 10000001]
        f["raw/right/follower/valid"] = [True]*3
        info = describe(f)
        self.assertEqual(info["raw"][0]["hz"], 200)
        self.assertEqual(info["timing"]["waiting"], {1: ["right"]})
        self.assertEqual(info["timing"]["filled"], {0: ["right"]})
        self.assertNotIn(0, info["timing"]["invalid"])
        self.assertNotIn(0, info["timing"]["issues"])
        self.assertEqual(info["timing"]["issues"][1], ["img_right · 时间戳重复或倒退"])

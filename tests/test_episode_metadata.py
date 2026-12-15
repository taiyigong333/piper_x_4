"""只在临时文件夹验证采集参数和历史文件，不启动设备。"""
import contextlib
import io
import os
import shutil
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import h5py
import numpy as np

from collect_data.collect_data import get_arguments, get_next_episode_idx, save_data
from collect_data.replay_data import get_arguments as replay_arguments
from collect_data.view_episodes import describe
from piper_config import episode_directory


class MetadataTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        source = Path(__file__).resolve().parents[1] / "config"
        for name in ["collection.yaml", "replay.yaml"]:
            shutil.copy(source/"defaults"/name, self.base/name)
        (self.base/"tasks.yaml").write_text("""
pick:
  language_instruction: "移动木块"
  comment: "默认注释"
  subdir: "慢速/第一轮"
  collection:
    side: right
    comment: "采集注释"
""", encoding="utf-8")
        env = patch.dict(os.environ, PIPER_CONFIG_DIR=str(self.base))
        env.start()
        self.addCleanup(env.stop)
        self.argv = ["--task_name", "pick", "--dataset_dir", str(self.base)]

    def test_defaults_and_overrides(self):
        args = get_arguments(self.argv)
        self.assertEqual((args.language_instruction, args.comment), ("移动木块", "采集注释"))
        expected = self.base/"pick/慢速/第一轮"
        self.assertEqual(episode_directory(args), expected)
        self.assertEqual(episode_directory(replay_arguments(self.argv)), expected)
        self.assertEqual(get_arguments(self.argv+["--comment", ""]).comment, "")
        self.assertEqual(episode_directory(get_arguments(self.argv+["--subdir", ""])), self.base/"pick")

    def test_unicode_round_trip_and_numbering(self):
        text, note = "抓取红色木块 🟥", "测试 #3\n稍有遮挡 <b>"
        args = get_arguments(self.argv+["--language_instruction", text, "--comment", note, "--subdir", "快/一"])
        folder = episode_directory(args)
        folder.mkdir(parents=True)
        args.camera_names = []
        q = np.zeros(7)
        obs = {key: q for key in ("qpos", "qvel", "effort", "eef_pose", "leader/qpos", "leader/qvel", "leader/effort")}
        stem = str(folder/"episode_0")
        save_data(args, [SimpleNamespace(observation=obs)], [q], stem)
        self.assertEqual(get_next_episode_idx(folder), 1)
        self.assertEqual(get_next_episode_idx(self.base/"pick/快/二"), 0)
        with h5py.File(stem+".hdf5") as f:
            self.assertEqual(describe(f)["metadata"], dict(task_name="pick", subdir="快/一",
                                                           language_instruction=text, comment=note))

    def test_invalid_paths(self):
        for path in ("../outside", "/absolute", "run/errors"):
            with self.subTest(path=path), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                get_arguments(self.argv+["--subdir", path])

"""校验目录迁移和自定义配置根目录的兼容性，不连接设备。"""
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from piper_config import load_config


class ConfigLayoutTest(unittest.TestCase):
    def test_previous_entry_points(self):
        # 既有现场命令经 --config 传入，避免保留第二套配置文件。
        root = Path(__file__).resolve().parents[1] / "config"
        pairs = {"camera_test": "v1/camera_test",
                 "rotating_red_square": "v1/rotating_red_square",
                 "camera_test_v2": "v2/camera_test",
                 "exposure_test_v2": "v2/exposure_test",
                 "rotating_red_square_v2": "v2/rotating_red_square"}
        with patch.dict(os.environ, PIPER_CONFIG_DIR=str(root)):
            for old, new in pairs.items():
                files = list((root / new).glob("*.yaml"))
                self.assertTrue(files)
                for path in files:
                    with self.subTest(path=path.name):
                        self.assertEqual(load_config("collection", root / old / path.name),
                                         load_config("collection", path))
            self.assertEqual(load_config("collection", root / "collection_v2.yaml"),
                             load_config("collection", root / "v2/collection.yaml"))

    def test_flat_local_and_explicit_priority(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, PIPER_CONFIG_DIR=tmp):
            root = Path(tmp)
            (root / "arms.yaml").write_text("port: old")
            self.assertEqual(load_config("arms")["port"], "old")
            (root / "devices").mkdir()
            (root / "devices/arms.yaml").write_text("port: new\nrate: 100")
            (root / "local").mkdir()
            (root / "local/arms.yaml").write_text("rate: 200")
            self.assertEqual(load_config("arms"), {"port": "new", "rate": 200})
            (root / "override.yaml").write_text("port: explicit")
            self.assertEqual(load_config("arms", root / "override.yaml"),
                             {"port": "explicit", "rate": 200})
            with self.assertRaises(ValueError):
                load_config("arms", root / "missing.yaml")

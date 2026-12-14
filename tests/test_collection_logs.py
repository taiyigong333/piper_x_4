"""用真实子进程模拟一键启动，不访问 ROS 设备。"""
import io
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from collect_data.collect_data import get_arguments
from collection_devices import recording_devices
from collection_logs import collection_session, progress


class LogTest(unittest.TestCase):
    def test_launch_and_attempts(self):
        popen = subprocess.Popen
        def launch(command, **options):
            name = command[0].name
            code = (f"import sys,time;print('{name} stdout');print('{name} stderr',file=sys.stderr);"
                    "print('[ERROR] 故障示例');time.sleep(30)")
            return popen([sys.executable, "-u", "-c", code], **options)

        args = get_arguments(["--task_name", "demo_right", "--start_devices"])
        names = iter([[], ["camera_f", "camera_r", "piper_right"]])
        node = SimpleNamespace(get_node_names=lambda: next(names))
        terminal = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(terminal):
            with collection_session(tmp) as logs, patch("collection_devices.subprocess.Popen", launch):
                with recording_devices(args, node, logs):
                    with logs.episode(0):
                        print("第一次丢弃")
                        print("录制器诊断", file=sys.stderr)
                        progress("录制进度")
                        # 等待两条真实管道的输出，避免依赖调度顺序。
                        import time
                        deadline = time.monotonic()+3
                        while terminal.getvalue().count("故障示例") < 2 and time.monotonic() < deadline:
                            time.sleep(.01)
                    with logs.episode(0):
                        print("第二次保存 episode_0.hdf5")
            self.assertNotIn("start_cam.sh stdout", terminal.getvalue())
            self.assertNotIn("start_mode0.sh stderr", terminal.getvalue())
            self.assertIn("设备报错", terminal.getvalue())
            def read(name):
                return (logs.directory / (name+".log")).read_text()
            self.assertIn("start_cam.sh stderr", read("camera"))
            self.assertIn("start_mode0.sh stdout", read("arm"))
            self.assertNotIn("start_cam.sh", read("arm"))
            self.assertIn("录制器诊断", read("attempt_0001"))
            self.assertIn("录制进度", read("attempt_0001"))
            self.assertNotIn("第一次丢弃", read("attempt_0002"))
            self.assertIn("第二次保存", read("attempt_0002"))
            self.assertFalse(list(Path(tmp).rglob("*.hdf5")))

    def test_interactive_progress(self):
        terminal = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(terminal), patch.object(terminal, "isatty", return_value=True):
            with collection_session(tmp) as logs, logs.episode(1):
                progress("30 帧")
                progress("60 帧")
                print("停止")
            self.assertIn("30 帧\r\033[K60 帧\r\033[K停止", terminal.getvalue())
            text = (logs.directory/"attempt_0001.log").read_text()
            self.assertNotIn("\033", text)
            self.assertIn("30 帧", text)
            self.assertIn("60 帧", text)

    def test_interrupted_attempt_and_new_session(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "模拟失败"):
                with collection_session(tmp) as first, first.episode(0):
                    print("\033[33m准备\033[0m")
                    raise RuntimeError("模拟失败")
            with collection_session(tmp) as second:
                self.assertNotEqual(first.directory, second.directory)
            text = (first.directory/"attempt_0001.log").read_text()
            self.assertNotIn("\033", text)
            self.assertIn("RuntimeError: 模拟失败", text)
            self.assertRegex(text, r"^\d{4}-\d\d-\d\dT")

    def test_exception_after_traceback(self):
        reason = "ValueError: Device 'can1' does not exist."
        stream = io.StringIO("Traceback (most recent call last):\n[arm-1] " + reason + "\n")
        terminal = io.StringIO()
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(terminal):
            with collection_session(tmp) as logs:
                logs.drain("arm", SimpleNamespace(stdout=stream))
            self.assertIn(reason, terminal.getvalue())
            self.assertIn(reason, (logs.directory/"arm.log").read_text())

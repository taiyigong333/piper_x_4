"""采集日志只写外部文本文件。设备按启动批次记录，每次回车另存一份汇总。"""
import re
import sys
import threading
import time
import traceback
from contextlib import contextmanager, redirect_stderr, redirect_stdout
from datetime import datetime
from pathlib import Path

ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
CRITICAL = re.compile(r"\[(?:ERROR|FATAL)\]|Traceback \(most recent call last\)|process has died|Frames Timeout", re.I)


# Traceback 首行可能先触发限频，仍须单独输出最后一行的具体异常。
EXCEPTION_LINE = re.compile(r"(?:^|\] )(?:[\w.]+Error|[\w.]*Exception): ")


class Console:
    """保持原终端即时输出，按行给日志加时间，避免颜色控制码进入文件。"""

    def __init__(self, session, stream):
        self.session = session
        self.stream = stream
        self.partial = ""
        self.in_progress = False

    def __getattr__(self, name):
        return getattr(self.stream, name)

    def write(self, text):
        with self.session.lock:
            if self.in_progress:
                self.stream.write("\r\033[K")
                self.in_progress = False
            self.stream.write(text)
            parts = (self.partial + text).split("\n")
            self.partial = parts.pop()
            for line in parts:
                self.session.record("collector", line)
        return len(text)

    def flush(self):
        with self.session.lock:
            self.stream.flush()
            if self.partial:
                self.session.record("collector", self.partial)
                self.partial = ""


def progress(message):
    """交互终端复用一行，重定向输出仍使用普通文本。"""
    out = sys.stdout
    if not isinstance(out, Console) or not out.isatty():
        print(message, flush=True)
        return
    with out.session.lock:
        out.stream.write("\r\033[K" + message)
        out.stream.flush()
        out.in_progress = True
        out.session.record("collector", message)


class Session:
    def __init__(self, directory):
        self.directory = directory
        self.lock = threading.RLock()
        self.files = {}
        self.attempt = None
        self.number = 0
        self.stopping = threading.Event()
        self.closed = False
        self.failed = False

    def record(self, source, line):
        line = ANSI.sub("", line).strip("\r\n")
        if not line.strip():
            return
        with self.lock:
            if self.closed or self.failed:
                return
            try:
                self._write(source, line)
            except OSError as exc:
                # 磁盘写入失败时仍需继续排空子进程管道，避免设备阻塞。
                self.failed = True
                sys.__stderr__.write(f"采集日志写入失败 {exc}\n")

    def _write(self, source, line):
        if source not in self.files:
            self.files[source] = (self.directory / f"{source}.log").open("a", encoding="utf-8", buffering=1)
        stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.files[source].write(f"{stamp} {line}\n")
        if self.attempt:
            self.attempt.write(f"{stamp} [{source}] {line}\n")

    @contextmanager
    def episode(self, index):
        # 隔离段独立编号，丢弃后也会重用候选编号，所以另设尝试序号。
        self.number += 1
        name = f"attempt_{self.number:04d}.log"
        with (self.directory / name).open("x", encoding="utf-8", buffering=1) as log:
            with self.lock:
                self.attempt = log
            try:
                print(f"第 {self.number} 次录制 · 候选 episode_{index} · {name}", flush=True)
                yield
            except BaseException:
                self.record("collector", traceback.format_exc())
                raise
            finally:
                with self.lock:
                    self.attempt = None

    def drain(self, source, proc):
        # 独立读取两个 launch 管道，避免 ROS 输出占用组帧线程。
        last_notice = -float("inf")
        with proc.stdout as stream:
            for line in stream:
                self.record(source, line)
                clean = ANSI.sub("", line).strip()
                if EXCEPTION_LINE.search(clean):
                    print(f"设备异常 · {source}.log · {clean}", flush=True)
                elif (not self.stopping.is_set() and CRITICAL.search(clean)
                        and time.monotonic() - last_notice > 5):
                    print(f"\n设备报错 · 请查看 {source}.log · {ANSI.sub('', line).strip()[:150]}", flush=True)
                    last_notice = time.monotonic()
        if not self.stopping.is_set():
            print(f"\n设备输出已结束，请检查 {source}.log", flush=True)


@contextmanager
def collection_session(dataset_dir):
    directory = Path(dataset_dir) / "logs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    directory.mkdir(parents=True)
    session = Session(directory)
    out, err = Console(session, sys.stdout), Console(session, sys.stderr)
    with redirect_stdout(out), redirect_stderr(err):
        try:
            print(f"本次日志 {directory}", flush=True)
            yield session
        except Exception:
            session.record("collector", traceback.format_exc())
            raise
        finally:
            out.flush()
            err.flush()
            with session.lock:
                session.closed = True
                for log in session.files.values():
                    log.close()

"""V2 有界异步写入。每路保留接收序号，HDF5 始终由同一线程持有。"""
import json
import queue
import threading
import time
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor

import h5py
import numpy as np

from piper_v2.image_codec import encode


def append(group, key, values):
    values = np.asarray(values, dtype=np.uint8 if key == "data" else None)
    if key not in group:
        tail = values.shape[1:]
        dtype = h5py.string_dtype() if values.dtype.kind == "U" else values.dtype
        group.create_dataset(key, (0, *tail), maxshape=(None, *tail), dtype=dtype,
                             chunks=(1048576 if key == "bytes" else 512, *tail))
    ds = group[key]
    start = len(ds)
    ds.resize(start + len(values), axis=0)
    ds[start:] = values.astype(object) if values.dtype.kind == "U" else values


def compress(image):
    if isinstance(image, np.ndarray):
        rgb = image
    else:
        # 持有 ROS 消息引用直到工作线程读完，兼容带行填充的 RGB/BGR。
        if image.encoding not in ("rgb8", "bgr8"):
            raise ValueError(f"不支持 {image.encoding}")
        rgb = np.ndarray((image.height, image.width, 3), np.uint8,
                         buffer=image.data, strides=(image.step, 3, 1))
        if image.encoding == "bgr8":
            rgb = rgb[:, :, ::-1]
    return rgb.shape, encode(rgb)


class Recorder:
    def __init__(self, path, metadata, workers, capacity, flush_seconds):
        self.path, self.metadata = path, metadata
        self.queue = queue.Queue(maxsize=32768)
        self.pool = ThreadPoolExecutor(workers)
        self.slots = defaultdict(lambda: threading.BoundedSemaphore(capacity))
        self.flush_seconds = flush_seconds
        self.received, self.written, self.encoded = Counter(), Counter(), Counter()
        self.peak, self.latency = Counter(), Counter()
        self.failures = {}
        self.last = {}
        self.error = None
        self.thread = threading.Thread(target=self.run, name="episode-writer")
        self.thread.start()

    def fail(self, key, reason):
        self.failures.setdefault(key, str(reason))

    def put(self, key, row, image=None):
        self.received[key] += 1
        seq = self.received[key]
        future = None
        if image is not None:
            if not self.slots[key].acquire(False):
                self.fail(key, f"编码队列已满，首个缺失序号 {seq}")
                return
            future = self.pool.submit(compress, image)
        try:
            self.queue.put_nowait((key, dict(row, sequence=seq), future, time.monotonic_ns()))
            self.peak[key] = max(self.peak[key], seq-self.written[key])
        except queue.Full:
            if future is not None:
                future.add_done_callback(lambda _: self.slots[key].release())
            self.fail(key, f"写入队列已满，首个缺失序号 {seq}")

    def batch(self, root, key, records):
        group = root.require_group("raw/" + key)
        rows, blocks = [], []
        for row, future, start in records:
            if future is not None:
                try:
                    shape, data = future.result()
                    if "shape" not in group.attrs:
                        group.attrs.update(shape=shape, codec="zstd-1", color="RGB8",
                                           capture_source="ROS header proxy, exposure unverified")
                        append(group, "offsets", np.array([0], np.int64))
                    elif tuple(group.attrs["shape"]) != shape:
                        raise ValueError("录制中分辨率发生变化")
                    blocks.append(data)
                    self.encoded[key] += 1
                except Exception as exc:
                    self.fail(key, f"编码失败 {row['sequence']} {exc}")
                    continue
                finally:
                    self.slots[key].release()
            ns = row["timestamp_ns"]
            last = self.last.get(key, 0)
            row["time_valid"] = ns > last and ns > 0
            self.last[key] = max(ns, last)
            if 0 < ns < last:
                self.fail(key, f"源时钟倒退 {row['sequence']}")
            row["valid"] = bool(row.get("valid", True) and row["time_valid"])
            if "qpos" in row or "width" in row or "eef_euler" in row:
                value = row.get("qpos", row.get("width", row.get("eef_euler")))
                row["valid"] &= bool(np.isfinite(value).all())
            rows.append(row)
        if not rows:
            return
        if blocks:
            offset = len(group["bytes"]) if "bytes" in group else 0
            append(group, "bytes", np.concatenate(blocks))
            append(group, "offsets", offset + np.cumsum([len(b) for b in blocks]))
        if key.endswith("/follower/pose"):
            from piper_v2.episode_alignment import quaternion
            append(group, "eef_quat", quaternion(np.array([r["eef_euler"] for r in rows])))
        for field in rows[0]:
            append(group, field, [r[field] for r in rows])
        if key.endswith("/joint") and "available_ns" not in group:
            group["available_ns"] = group["timestamp_ns"]
        if key.startswith("cameras/") and "capture_timestamp_ns" not in group:
            group["capture_timestamp_ns"] = group["timestamp_ns"]
        self.written[key] += len(rows)
        self.latency[key] = max(self.latency[key], time.monotonic_ns()-records[0][2])

    def run(self):
        try:
            with h5py.File(self.path, "x") as root:
                root.attrs.update(schema_version=2, raw_complete=False, aligned_complete=False,
                                  arm_side=self.metadata["side"], frame_rate=self.metadata["frame_rate"])
                meta = root.create_group("metadata")
                for key in ("task_name", "subdir", "language_instruction", "comment"):
                    meta[key] = self.metadata[key]
                meta["config_json"] = json.dumps(self.metadata, ensure_ascii=False)
                root.create_group("raw")
                root.flush()
                last_flush = time.monotonic()
                done = False
                while not done:
                    batches = defaultdict(list)
                    deadline = time.monotonic()+0.1
                    for _ in range(8192):
                        try:
                            item = self.queue.get(timeout=max(0, deadline-time.monotonic()))
                        except queue.Empty:
                            break
                        if item is None:
                            done = True
                            break
                        key, *record = item
                        batches[key].append(record)
                        if time.monotonic() >= deadline:
                            break
                    for key, records in batches.items():
                        self.batch(root, key, records)
                    if time.monotonic()-last_flush >= self.flush_seconds:
                        root.flush()
                        last_flush = time.monotonic()
                meta.attrs.update(self.boundaries)
                for key, count in self.received.items():
                    stats = root.require_group("quality/write/" + key)
                    stats.attrs.update(received=count, encoded=self.encoded[key], written=self.written[key],
                                       failed=count-self.written[key], peak=self.peak[key],
                                       max_latency_ns=self.latency[key])
                root["quality/failures"] = json.dumps(self.failures, ensure_ascii=False)
                for key, count in self.written.items():
                    if not count:
                        continue
                    group = root["raw/"+key]
                    lengths = {len(d) for name, d in group.items() if name not in ("bytes", "offsets")}
                    if lengths != {count}:
                        raise IOError(f"{key} 数据长度不一致")
                    if "bytes" in group and (len(group["offsets"]) != count+1 or
                                             group["offsets"][-1] != len(group["bytes"])):
                        raise IOError(f"{key} 图像索引不完整")
                root.flush()
                root.attrs["raw_complete"] = bool(self.received and not self.failures
                                                   and self.received == self.written)
        except Exception as exc:
            self.error = exc

    def close(self, **boundaries):
        self.boundaries = boundaries
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.2)
                break
            except queue.Full:
                continue
        self.thread.join()
        self.pool.shutdown()
        if self.error:
            raise self.error

"""在浏览器中只读查看 Piper HDF5。"""
import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import cv2
import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hdf5_layout import episode_view, missing_preview, v2_grid, ARM_SIDES, ARM_WIDTH, read_episode_metadata, read_episode_side


FIELDS = {
    "主臂 · 下一时刻动作": "action",
    "关节动作 · 下一组": "action_joint",
    "末端动作 · 下一组": "action_eef",
    "主臂 · 下一组末端原值": "action_eef_raw",
    "旧版训练动作 · 含等待补值": "action_train",
    "主臂 · 同帧关节目标": "observations/leader/qpos",
    "主臂 · 目标速度（差分）": "observations/leader/qvel",
    "主臂 · 末端目标（正解）": "observations/leader/eef_pose",
    "主臂 · 夹爪指令力": "observations/leader/effort",
    "从臂 · 关节反馈": "observations/qpos",
    "从臂 · 末端位姿": "observations/eef_pose",
    "从臂 · 速度": "observations/qvel",
    "从臂 · 力反馈": "observations/effort",
}


def raw_summary(file):
    """只读时间向量，主臂停发时不把整个视频长度当作有效发布时长。"""
    rows = []
    if file.attrs.get("schema_version") == 2:
        for role in ("leader", "follower"):
            for key, stream in file.root["raw/right/"+role].items():
                ts = stream["timestamp_ns"][:]
                d = np.diff(ts)
                d = d[d > 0]
                rows.append(dict(side="right", stream=role+"/"+key, samples=len(ts),
                                 invalid=int((~stream["valid"][:]).sum()),
                                 hz=round(1e9/np.median(d), 1) if len(d) else None,
                                 max_ms=round(float(d.max())/1e6, 2) if len(d) else None))
        return rows
    for side, group in file.get("raw", {}).items():
        for key in ("leader", "follower", "pose"):
            if key not in group:
                continue
            stream = group[key]
            stamps = stream["timestamps_ns"][:]
            delta = np.diff(stamps)
            positive = delta[delta > 0]
            rows.append(dict(side=side, stream=key, samples=len(stamps),
                             invalid=int(np.count_nonzero(~stream["valid"][:])),
                             hz=round(1e9/np.median(positive), 1) if len(positive) else None,
                             max_ms=round(float(positive.max())/1e6, 2) if len(positive) else None))
    return rows


def timeline(file):
    """保留逐行诊断，避免曲线抽样跳过短暂缺失。"""
    action = file["action"][:]
    invalid = ~np.isfinite(action).all(axis=1)
    unchanged = np.flatnonzero(np.all(action[1:] == action[:-1], axis=1)) + 1
    result = dict(quarantined=bool(file.attrs.get("quarantined", False)),
                  error_types=str(file.attrs.get("error_types", "")),
                  unchanged=unchanged.tolist(), invalid=np.flatnonzero(invalid).tolist(),
                  issues={}, gaps=[], ms=None, dt=None, offsets={})
    if file.attrs.get("schema_version") == 2:
        result["grid_hz"] = int(file.attrs["frame_rate"])
        grid = v2_grid(file.root)
        ts = grid["timestamps_ns"][:]
        result["ms"] = ((ts[:-1]-ts[0])/1e6).tolist()
        result["dt"] = (np.diff(ts)/1e6).tolist()
        result["invalid"] = np.flatnonzero(~grid["training_valid_eef"][:]).tolist()
        for name, stream in grid["cameras"].items():
            good = stream["valid"][:-1]
            result["offsets"][name] = np.where(good, stream["offset_ns"][:-1]/1e6, None).tolist()
            for i in np.flatnonzero(~good):
                result["issues"].setdefault(int(i), []).append(name+" 网格无匹配图像")
        return result
    if "timestamps/img_front" not in file:
        return result
    if "action_train" in file:
        result.update(settling={}, settled={}, waiting={}, filled={}, verified={}, training_ms={})
    for side in ("left", "right"):
        group = file.get(f"status/{side}")
        if group is None or "filled" not in result:
            continue
        ns = group["training_timestamp_ns"][:]
        result["training_ms"][side] = np.where(ns >= 0, (ns-file["timestamps/img_front"][:])/1e6, None).tolist()
        for i in np.flatnonzero(group["verified_static_gap"][:]):
            result["verified"].setdefault(int(i), []).append(side)
        for field, key in (("is_settling", "settling"), ("settled_at_target", "settled")):
            if field in group:
                for i in np.flatnonzero(group[field][:]):
                    result[key].setdefault(int(i), []).append(side)
        for i in np.flatnonzero(group["is_waiting"][:]):
            result["waiting"].setdefault(int(i), []).append(side)
        for i in np.flatnonzero(group["action_source"][:] == 2):
            result["filled"].setdefault(int(i), []).append(side)
    times = file["timestamps"]
    front = times["img_front"][:]
    # 先在服务器用 int64 相减，避免浏览器直接读 Unix 纳秒时丢失精度。
    result["ms"] = ((front - front[0]) / 1e6).tolist()
    dt = times["next_frame_dt"][:]
    result["dt"] = [None if d < 0 else d / 1e6 for d in dt]
    result["gaps"] = np.flatnonzero((dt >= 0) & ~file["valid/continuous"][:].astype(bool)).tolist()
    for key, ds in times.items():
        if key in ("relative", "next_frame_dt"):
            continue
        stamps = ds[:]
        good = (stamps >= 0) & file[f"valid/{key}"][:].astype(bool)
        result["offsets"][key] = np.where(good, (stamps - front) / 1e6, None).tolist()
        if key.startswith("action_"):
            invalid |= ~good
        reasons = file.get(f"errors/{key}")
        for i in np.flatnonzero(~good):
            # 已归类的等待缺报单独展示，其他侧或其他流异常仍保留。
            if key.startswith("leader_arm_") and key[11:] in result.get("waiting", {}).get(int(i), []):
                continue
            if key.startswith("action_") and key[7:] in result.get("filled", {}).get(int(i), []):
                continue
            reason = reasons.asstr()[i] if reasons is not None else ""
            result["issues"].setdefault(int(i), []).append(f"{key} · {reason or '无有效值'}")
        indices = np.flatnonzero(good)
        for i in indices[1:][np.diff(stamps[indices]) <= 0]:
            result["issues"].setdefault(int(i), []).append(f"{key} · 时间戳重复或倒退")
    if "action_train" in file:
        invalid = ~np.isfinite(file["action_train"][:]).all(axis=1)
        for side in result["training_ms"]:
            invalid |= ~file[f"status/{side}/training_valid"][:]
    result["invalid"] = np.flatnonzero(invalid).tolist()
    return result


def adjacent_duplicates(file):
    """只在用户点击时扫描 RGB 原始像素，每路仅保留相邻两帧。"""
    result = {}
    for name, ds in file.get("observations/images", {}).items():
        previous = None
        repeated = []
        for i in range(len(ds)):
            if file.attrs.get("schema_version") == 2 and not v2_grid(file.root)["cameras/"+name+"/valid"][i]:
                previous = None
                continue
            current = ds[i]
            if previous is not None and np.array_equal(previous, current):
                repeated.append(i)
            previous = current
        result[name] = repeated
    return result


def describe(file):
    if isinstance(file, h5py.File):
        file = episode_view(file)
    side = read_episode_side(file, file["observations/qpos"], file["action"], file["observations/eef_pose"])
    count = len(file["action"])
    if not count:
        raise ValueError("该段录制没有帧")
    cameras = {}
    for group in ("images", "images_depth"):
        for camera, ds in file.get(f"observations/{group}", {}).items():
            if len(ds) != count:
                raise ValueError(f"{camera} 图像数与动作数不一致")
            cameras[f"{group}/{camera}"] = camera + f" · {ds.shape[2]}×{ds.shape[1]}" + (" · 深度" if group == "images_depth" else "")
    # 长轨迹仅抽样绘制趋势，当前帧读数仍按原始索引获取。
    indices = np.linspace(0, count - 1, min(count, 800), dtype=int)
    timing = timeline(file)
    # 缺口及恢复处即使在长序列中也要保留，避免误画连续曲线。
    bad = np.array(sorted(set(timing["issues"]) | set(timing["invalid"]) | set(timing["gaps"])), dtype=int)
    if "filled" in timing:
        # 短等待段也保留边界，原始动作图不可跨缺失插值。
        bad = np.union1d(bad, np.asarray(list(timing["filled"])+list(timing["waiting"]), dtype=int))
    if bad.size:
        edges = bad[np.r_[True, np.diff(bad) > 1] | np.r_[np.diff(bad) > 1, True]]
        indices = np.unique(np.r_[indices, edges-1, edges, edges+1].clip(0, count-1))
    series = {}
    for label, key in FIELDS.items():
        if key == "action_train" and "action_joint" in file:
            continue
        if key in file:
            if file[key].shape != file["action"].shape:
                raise ValueError(f"{key} 维度与动作不一致")
            series[label] = numeric(file[key][indices])
    return dict(metadata=read_episode_metadata(file), sides=ARM_SIDES[side], width=ARM_WIDTH, frames=count,
                fps=float(file.attrs["frame_rate"]) if "frame_rate" in file.attrs else None,
                raw=raw_summary(file), timing=timing, cameras=cameras, indices=indices.tolist(), series=series)


def numeric(data):
    return np.where(np.isfinite(data), data, None).tolist()


def image_bytes(file, camera, index):
    group, name = camera.split("/")
    if group not in ("images", "images_depth"):
        raise ValueError("未知相机组")
    if isinstance(file, h5py.File):
        file = episode_view(file)
    ds = file[f"observations/{group}/{name}"]
    # 首点常只有一路匹配，保留另一幅图和当前读数。真实解码错误仍向上报告。
    if (file.attrs.get("schema_version") == 2 and 0 <= index < len(ds)
            and not v2_grid(file.root)["cameras/"+name+"/valid"][index]):
        frame = missing_preview(ds.shape[1:])
    else:
        frame = ds[index]
    if group == "images_depth":
        # 深度仅作预览，逐帧按有效深度范围着色。
        valid = frame > 0
        scaled = np.zeros(frame.shape, np.uint8)
        if valid.any():
            lo, hi = np.percentile(frame[valid], [2, 98])
            scaled[valid] = np.clip((frame[valid] - lo) * 255 / max(hi - lo, 1), 0, 255)
        frame = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
        frame[~valid] = 0
    else:
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", frame)
    if not ok:
        raise ValueError("图像编码失败")
    return encoded.tobytes()


def handler(root):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            try:
                mime, body = self.read_request()
            except (KeyError, ValueError, IndexError, OSError) as exc:
                self.send_error(400, explain=str(exc))
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass  # 拖动时间轴时浏览器可能取消旧的图片请求。

        def read_request(self):
            url = urlsplit(self.path)
            query = parse_qs(url.query)
            if url.path == "/":
                return "text/html; charset=utf-8", Path(__file__).with_name("episode_viewer.html").read_bytes()
            if url.path == "/episodes":
                data = sorted(str(p.relative_to(root)) for p in root.rglob("episode_*.hdf5")
                              if p.is_file() and p.resolve().is_relative_to(root))
            else:
                path = (root / query["file"][0]).resolve()
                if not path.is_relative_to(root) or not path.match("episode_*.hdf5"):
                    raise ValueError("文件超出数据目录或文件名无效")
                with h5py.File(path, "r") as root_file:
                    file = episode_view(root_file)
                    if url.path == "/info":
                        data = describe(file)
                    elif url.path == "/duplicates":
                        data = adjacent_duplicates(file)
                    else:
                        index = int(query["i"][0])
                        if not 0 <= index < len(file["action"]):
                            raise ValueError("帧索引越界")
                        if url.path == "/image":
                            return "image/jpeg", image_bytes(file, query["camera"][0], index)
                        if url.path != "/values":
                            raise ValueError("未知请求")
                        data = {label: numeric(file[key][index]) for label, key in FIELDS.items() if key in file and not (key == "action_train" and "action_joint" in file)}
            return "application/json", json.dumps(data, allow_nan=False).encode()

        def log_message(self, fmt, *args):
            pass  # 连续播放时避免逐图刷屏。

    return Handler


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("datasets"))
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    root = args.root.expanduser().resolve()
    if not root.is_dir():
        parser.error(f"数据目录不存在：{root}")
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler(root)) as server:
        print(f"浏览器打开 http://127.0.0.1:{server.server_port} ，Ctrl+C 退出", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass

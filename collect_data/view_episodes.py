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
from hdf5_layout import ARM_SIDES, ARM_WIDTH, read_episode_side


FIELDS = {
    "主臂 · 下一时刻动作": "action",
    "主臂 · 同帧关节目标": "observations/leader/qpos",
    "主臂 · 目标速度（差分）": "observations/leader/qvel",
    "主臂 · 末端目标（正解）": "observations/leader/eef_pose",
    "主臂 · 夹爪指令力": "observations/leader/effort",
    "从臂 · 关节反馈": "observations/qpos",
    "从臂 · 末端位姿": "observations/eef_pose",
    "从臂 · 速度": "observations/qvel",
    "从臂 · 力反馈": "observations/effort",
}


def describe(file):
    side = read_episode_side(file, file["observations/qpos"], file["action"], file["observations/eef_pose"])
    count = len(file["action"])
    if not count:
        raise ValueError("该段录制没有帧")
    cameras = {}
    for group in ("images", "images_depth"):
        for camera, ds in file.get(f"observations/{group}", {}).items():
            if len(ds) != count:
                raise ValueError(f"{camera} 图像数与动作数不一致")
            cameras[f"{group}/{camera}"] = camera + (" · 深度" if group == "images_depth" else "")
    # 长轨迹仅抽样绘制趋势，当前帧读数仍按原始索引获取。
    indices = np.linspace(0, count - 1, min(count, 800), dtype=int)
    series = {}
    for label, key in FIELDS.items():
        if key in file:
            if file[key].shape != file["action"].shape:
                raise ValueError(f"{key} 维度与动作不一致")
            series[label] = numeric(file[key][indices])
    return dict(sides=ARM_SIDES[side], width=ARM_WIDTH, frames=count,
                fps=float(file.attrs["frame_rate"]) if "frame_rate" in file.attrs else None,
                cameras=cameras, indices=indices.tolist(), series=series)


def numeric(data):
    return np.where(np.isfinite(data), data, None).tolist()


def image_bytes(file, camera, index):
    group, name = camera.split("/")
    if group not in ("images", "images_depth"):
        raise ValueError("未知相机组")
    frame = file[f"observations/{group}/{name}"][index]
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
                with h5py.File(path, "r") as file:
                    if url.path == "/info":
                        data = describe(file)
                    else:
                        index = int(query["i"][0])
                        if not 0 <= index < len(file["action"]):
                            raise ValueError("帧索引越界")
                        if url.path == "/image":
                            return "image/jpeg", image_bytes(file, query["camera"][0], index)
                        if url.path != "/values":
                            raise ValueError("未知请求")
                        data = {label: numeric(file[key][index]) for label, key in FIELDS.items() if key in file}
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

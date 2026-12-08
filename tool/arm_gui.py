from __future__ import annotations

import argparse
from queue import Empty, Queue
import sys
from threading import Thread
import tkinter as tk
from tkinter import ttk

from arm_tool import (FIRMWARES, arm_connection, parse_rating, read_assist, read_status,
                      set_assist, switch_mode)
from can_test import FLANGE_STEP_MM, JOINT_STEP_DEG, TEST_SPEED_PERCENT, jog


MODES = {
    "CAN 运动控制": "can",
    "主臂零力拖动": "leader",
    "从臂受控": "follower",
    "恢复主臂零力拖动": "restore-drag",
}
MOTIONS = {
    "j · 关节位置速度": "j",
    "p · 笛卡尔点位": "p",
    "l · 直线": "l",
    "c · 圆弧": "c",
    "mit · 电机透传": "mit",
    "js · 快速关节跟踪": "js",
    "cpv · 关节位置与速度": "cpv",
}


class ArmWindow:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.busy = False
        self.closing = False
        self.events = Queue()
        self.actions = []
        self.inputs = []
        root.title("Piper X 控制工具")
        root.minsize(720, 615)
        root.protocol("WM_DELETE_WINDOW", self._close)
        style = ttk.Style(root)
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Title.TLabel", font=("TkDefaultFont", 19, "bold"))
        style.configure("TButton", padding=(9, 5))

        self.channel = tk.StringVar(value="can1")
        self.firmware = tk.StringVar(value="v189")
        self.isolated = tk.BooleanVar()
        self.mode = tk.StringVar(value=next(iter(MODES)))
        self.motion = tk.StringVar(value=next(iter(MOTIONS)))
        self.status = tk.StringVar(value="等待查询臂端状态")
        self.notice = tk.StringVar(value="确认 CAN 总线上只接了目标臂。")
        self.actual = [tk.StringVar(value="—") for _ in range(6)]
        self.desired = [tk.StringVar() for _ in range(6)]
        self.all_level = tk.StringVar()
        self.joint = tk.StringVar(value="J1")
        self.flange = tk.StringVar(value="X")

        body = ttk.Frame(root, padding=16)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="Piper X 控制工具", style="Title.TLabel").pack(anchor="w", pady=(0, 12))
        connection = ttk.LabelFrame(body, text="目标机械臂", padding=10)
        connection.pack(fill="x", pady=(0, 10))
        ttk.Label(connection, text="CAN 接口").grid(row=0, column=0, padx=(0, 6))
        channel_input = ttk.Entry(connection, textvariable=self.channel, width=12)
        channel_input.grid(row=0, column=1, padx=(0, 14))
        ttk.Label(connection, text="固件档位").grid(row=0, column=2, padx=(0, 6))
        firmware_input = ttk.Combobox(connection, values=FIRMWARES, textvariable=self.firmware,
                                      width=9, state="readonly")
        firmware_input.grid(row=0, column=3, padx=(0, 14))
        isolation = ttk.Checkbutton(connection, text="该 CAN 仅连接目标臂", variable=self.isolated)
        isolation.grid(row=0, column=4, sticky="w")
        self.inputs.extend((channel_input, firmware_input, isolation))

        tabs = ttk.Notebook(body)
        tabs.pack(fill="both", expand=True)
        self._build_mode(tabs)
        self._build_assist(tabs)
        self._build_test(tabs)
        ttk.Separator(body).pack(fill="x", pady=(10, 7))
        ttk.Label(body, textvariable=self.notice, wraplength=660).pack(anchor="w")

        for target in (self.channel, self.firmware):
            target.trace_add("write", self._target_changed)
        for setting in (self.isolated, self.mode):
            setting.trace_add("write", self._sync_controls)
        self._sync_controls()
        root.after(40, self._poll)

    def _tab(self, tabs, title):
        page = ttk.Frame(tabs, padding=16)
        tabs.add(page, text=title)
        return page

    def _button(self, parent, text, command, row, column, **grid):
        button = ttk.Button(parent, text=text, command=command)
        button.grid(row=row, column=column, sticky="w", **grid)
        self.actions.append(button)

    def _build_mode(self, tabs):
        page = self._tab(tabs, "模式与状态")
        ttk.Label(page, text="控制模式").grid(row=0, column=0, sticky="w", pady=(0, 5))
        ttk.Label(page, text="CAN 运动模式").grid(row=0, column=1, sticky="w", pady=(0, 5))
        mode = ttk.Combobox(page, values=tuple(MODES), textvariable=self.mode, state="readonly")
        mode.grid(row=1, column=0, sticky="w", padx=(0, 12))
        self.inputs.append(mode)
        self.motion_input = ttk.Combobox(page, values=tuple(MOTIONS), textvariable=self.motion,
                                         state="readonly")
        self.motion_input.grid(row=1, column=1, sticky="w", padx=(0, 12))
        self._button(page, "应用模式", self._set_mode, 1, 2)
        state = ttk.LabelFrame(page, text="臂端状态", padding=12)
        state.grid(row=2, column=0, columnspan=3, pady=16, sticky="ew")
        self._button(state, "查询状态", self._get_status, 0, 0)
        ttk.Label(state, textvariable=self.status, wraplength=540).grid(
            row=1, column=0, sticky="w", pady=(10, 0))

    def _build_assist(self, tabs):
        page = self._tab(tabs, "六轴助力")
        for column, name in enumerate(("关节", "回读等级", "待设等级（留空跳过）")):
            ttk.Label(page, text=name).grid(row=0, column=column, sticky="w", padx=(0, 16))
        for index, (actual, desired) in enumerate(zip(self.actual, self.desired), 1):
            ttk.Label(page, text=f"J{index}").grid(row=index, column=0, sticky="w")
            ttk.Label(page, textvariable=actual).grid(row=index, column=1, sticky="w")
            field = ttk.Spinbox(page, from_=0, to=10, textvariable=desired, width=10)
            field.grid(row=index, column=2, sticky="w", pady=3)
            self.inputs.append(field)
        self._button(page, "读取六轴", self._get_assist, 7, 0, columnspan=2, pady=(8, 0))
        self._button(page, "应用已填关节", lambda: self._write_assist(False), 7, 2, pady=(8, 0))
        ttk.Label(page, text="全轴统一等级").grid(row=8, column=0, columnspan=2, sticky="w", pady=10)
        level = ttk.Spinbox(page, from_=0, to=10, textvariable=self.all_level, width=10)
        level.grid(row=8, column=2, sticky="w")
        self.inputs.append(level)
        self._button(page, "应用到六轴", lambda: self._write_assist(True), 8, 3)

    def _build_test(self, tabs):
        page = self._tab(tabs, "CAN 点动测试")
        ttk.Label(page, text=f"点动会移动真机。清空运动范围，备好工位急停。\n"
                            f"需处于 CAN 控制且六轴已使能，测试速度设为 {TEST_SPEED_PERCENT}%。",
                  wraplength=580).grid(row=0, column=0, columnspan=4, sticky="w", pady=(0, 14))
        for row, is_joint, title, axis, choices, amount in (
            (1, True, "单关节点动", self.joint, tuple(f"J{i}" for i in range(1, 7)), f"{JOINT_STEP_DEG}°"),
            (2, False, "末端平移（基座坐标）", self.flange, ("X", "Y", "Z"), f"{FLANGE_STEP_MM} mm"),
        ):
            ttk.Label(page, text=title).grid(row=row, column=0, sticky="w", padx=(0, 10), pady=6)
            selector = ttk.Combobox(page, textvariable=axis, values=choices, state="readonly", width=5)
            selector.grid(row=row, column=1, padx=(0, 10))
            self.inputs.append(selector)
            for column, direction, sign in ((2, -1, "−"), (3, 1, "+")):
                self._button(page, f"{sign}{amount}",
                             lambda joint=is_joint, sign=direction: self._jog(joint, sign),
                             row, column, padx=(0, 8))

    def _target_changed(self, *_):
        self.isolated.set(False)
        self.status.set("等待查询臂端状态")
        self.notice.set("目标已更改，请重新确认 CAN 接线。")
        for actual in self.actual:
            actual.set("—")
        for field in (*self.desired, self.all_level):
            field.set("")

    def _sync_controls(self, *_):
        for widget in self.inputs:
            widget.state(["disabled" if self.busy else "!disabled"])
        self.motion_input.state(["disabled" if self.busy or MODES[self.mode.get()] != "can" else "!disabled"])
        for button in self.actions:
            button.state(["disabled" if self.busy or not self.isolated.get() else "!disabled"])

    def _submit(self, task, render):
        channel = self.channel.get().strip()
        if self.busy or not self.isolated.get():
            return
        if not channel:
            self.notice.set("请输入 CAN 接口名。")
            return
        firmware = self.firmware.get()
        self.notice.set(f"正在访问 {channel} / {firmware}…")
        self.busy = True
        self._sync_controls()

        def work():
            # SDK 等待应答时保持窗口可响应。后台只通过队列传结果。
            try:
                with arm_connection(channel, firmware) as arm:
                    result = task(arm)
                self.events.put((render, result))
            except Exception as exc:
                self.events.put((self.notice.set, f"操作失败。{exc}"))
            finally:
                self.events.put((self._finished, None))

        Thread(target=work).start()

    def _finished(self, _):
        self.busy = False
        if not self.closing:
            self._sync_controls()

    def _poll(self):
        try:
            while True:
                callback, result = self.events.get_nowait()
                callback(result)
        except Empty:
            pass
        if self.closing and not self.busy:
            self.root.destroy()
        else:
            self.root.after(40, self._poll)

    def _close(self):
        if self.busy:
            self.closing = True
            self.notice.set("当前操作结束后自动关闭。若运动异常，请使用工位急停。")
        else:
            self.root.destroy()

    def _set_mode(self):
        mode = MODES[self.mode.get()]
        motion = MOTIONS[self.motion.get()] if mode == "can" else None
        self.status.set("模式请求后请重新查询臂端状态")
        self._submit(lambda arm: switch_mode(arm, mode, motion), self.notice.set)

    def _get_status(self):
        self.status.set("等待臂端反馈…")

        def render(result):
            self.status.set(result)
            self.notice.set("已收到臂端状态。")

        self._submit(read_status, render)

    def _get_assist(self):
        def render(levels):
            for actual, level in zip(self.actual, levels):
                actual.set(str(level))
            self.notice.set("已读取六轴助力等级。")

        self._submit(read_assist, render)

    def _write_assist(self, all_joints):
        if all_joints:
            entries = [("all", self.all_level.get().strip())]
        else:
            entries = [(str(i), field.get().strip()) for i, field in enumerate(self.desired, 1)]
        try:
            ratings = [parse_rating(f"{joint}={level}") for joint, level in entries if level]
        except argparse.ArgumentTypeError:
            self.notice.set("助力等级请输入 0–10 的整数。")
            return
        if not ratings:
            self.notice.set("请先填写待设的助力等级。")
            return
        for joint, _ in ratings:
            for index in range(6) if joint == 255 else (joint - 1,):
                self.actual[index].set("—")

        def work(arm):
            for change in set_assist(arm, ratings):
                self.events.put((self._show_written, change))
            return "助力等级已回读确认。"

        self._submit(work, self.notice.set)

    def _show_written(self, change):
        joint, level = change
        for index in range(6) if joint == 255 else (joint - 1,):
            self.actual[index].set(str(level))
            self.desired[index].set("")
        if joint == 255:
            self.all_level.set("")

    def _jog(self, joint, direction):
        axis = int(self.joint.get()[1:]) - 1 if joint else "XYZ".index(self.flange.get())
        self.status.set("点动后请重新查询臂端状态")
        self._submit(lambda arm: jog(arm, joint, axis, direction), self.notice.set)


def main() -> int:
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        print(f"无法打开图形界面，请在带桌面的会话中启动。{exc}", file=sys.stderr)
        return 1
    ArmWindow(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())

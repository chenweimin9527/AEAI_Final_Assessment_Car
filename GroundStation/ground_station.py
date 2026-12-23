#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AEAI 终轮考核 PC 地面站
=========================
功能：
  1. 通过 HC-05 蓝牙 SPP 虚拟串口（9600 8N1）连接小车，接收结构化遥测帧；
  2. 实时显示位置 X/Y、航向 Yaw、姿态 Roll/Pitch、左右轮速度、运动模式；
  3. 在俯视图上绘制小车当前位置、航向箭头与运动轨迹；
  4. 鼠标点击地图任意位置，立即向小车发送 `G,<X_cm>,<Y_cm>` 指令导航到该点；
  5. 可选 CSV 记录遥测数据，便于后期画曲线/写报告。

遥测协议（与 STM32 端 Telemetry.c 对应，每 100ms 一帧）：
  $T,<tick_ms>,<x_mm>,<y_mm>,<yaw_centi_deg>,<vL_mm_s>,<vR_mm_s>,<mode>,<roll_centi_deg>,<pitch_centi_deg>
  - 前 8 个字段与旧版一致；末尾两个姿态字段可缺省（缺省时界面显示 --）。
  - 坐标：X 向前为正，Y 向左为正，单位 cm（协议内为 mm）；Yaw 逆时针为正。

依赖：Python 3.9+，tkinter（标准库），pyserial（pip install pyserial）。
运行：python ground_station.py    （或双击同目录 start_ground_station.bat）
"""

from __future__ import annotations

import argparse
import csv
import math
import queue
import re
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Deque, Dict, List, Optional, Tuple

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - 仅用于给出友好提示
    print("缺少 pyserial，请先执行：python -m pip install pyserial")
    sys.exit(1)

import tkinter as tk
from tkinter import ttk


# =============================================================================
# 常量与配色
# =============================================================================

BAUD_RATE = 9600
WORLD_HALF_CM = 200.0          # 地图显示范围：±200cm（100cm 目标点约占半屏）
GRID_STEP_CM = 50.0            # 网格间距 50cm
TARGET_TOLERANCE_CM = 9.0      # 与固件到达判定半径 MOTION_GOTO_ARRIVE_RADIUS_MM=90mm 保持一致
FRAME_STALE_S = 2.0            # 超过该时间没收到帧，地图提示等待遥测

FONT_UI = "Microsoft YaHei UI"

COLORS = {
    "bg": "#0a111d",
    "panel": "#111c2e",
    "card": "#16243a",
    "card_hover": "#1c2f4a",
    "border": "#253a57",
    "text": "#e7effc",
    "muted": "#8ea5c2",
    "dim": "#5f7898",
    "accent": "#38bdf8",
    "accent_dark": "#06202e",
    "green": "#34d399",
    "amber": "#fbbf24",
    "pink": "#f472b6",
    "red": "#f87171",
    "map_bg": "#081120",
    "grid": "#15263c",
    "axis": "#2e4a6b",
    "trail": "#38bdf8",
    "car": "#fbbf24",
    "target": "#f472b6",
    "line_to_target": "#3d5878",
}

MODE_NAMES: Dict[int, str] = {
    0: "停止",
    1: "前进",
    2: "后退",
    3: "左转",
    4: "右转",
    5: "导航",
}


# =============================================================================
# 遥测协议与坐标换算（纯函数，便于测试）
# =============================================================================

@dataclass
class TelemetryFrame:
    """一帧解析后的遥测数据。角度单位为度，位置 mm，速度 mm/s。"""
    tick_ms: int
    x_mm: float
    y_mm: float
    yaw_deg: float
    v_left_mm_s: float
    v_right_mm_s: float
    mode: int
    roll_deg: Optional[float] = None
    pitch_deg: Optional[float] = None


def parse_telemetry_line(line: str) -> Optional[TelemetryFrame]:
    """解析一行 ASCII 遥测帧；格式不对返回 None，绝不抛异常。"""
    if not line:
        return None
    idx = line.find("$T,")
    if idx < 0:
        return None
    parts = line[idx:].strip().split(",")
    if len(parts) < 8:
        return None
    try:
        tick_ms = int(parts[1])
        x_mm = float(parts[2])
        y_mm = float(parts[3])
        yaw_deg = int(parts[4]) / 100.0
        v_left = float(parts[5])
        v_right = float(parts[6])
        mode = int(parts[7])
        roll: Optional[float] = None
        pitch: Optional[float] = None
        if len(parts) >= 10:
            roll = int(parts[8]) / 100.0
            pitch = int(parts[9]) / 100.0
    except (ValueError, IndexError):
        return None
    return TelemetryFrame(tick_ms, x_mm, y_mm, yaw_deg, v_left, v_right, mode, roll, pitch)


def world_to_screen(x_cm: float, y_cm: float, cx: float, cy: float, scale: float) -> Tuple[float, float]:
    """世界坐标(cm, X 向前 / Y 向左) -> 画布像素。画布上方为 +X（前），左方为 +Y（左）。"""
    return cx - y_cm * scale, cy - x_cm * scale


def screen_to_world(sx: float, sy: float, cx: float, cy: float, scale: float) -> Tuple[float, float]:
    """画布像素 -> 世界坐标(cm)。"""
    return (cy - sy) / scale, (cx - sx) / scale


def wrap_deg_180(angle: float) -> float:
    """把角度归一化到 (-180, +180]。"""
    angle = (angle + 180.0) % 360.0 - 180.0
    if angle == -180.0:
        angle = 180.0
    return angle


def raw_to_display_pose(
    x_raw_cm: float, y_raw_cm: float, yaw_raw_deg: float,
    frame_ox: float, frame_oy: float, frame_yaw_deg: float,
) -> Tuple[float, float, float]:
    """固件原始里程计坐标 -> 地面站显示坐标（重新建系后的平移+旋转）。"""
    dx = x_raw_cm - frame_ox
    dy = y_raw_cm - frame_oy
    rad = math.radians(frame_yaw_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    x_disp = dx * c + dy * s
    y_disp = -dx * s + dy * c
    yaw_disp = wrap_deg_180(yaw_raw_deg - frame_yaw_deg)
    return x_disp, y_disp, yaw_disp


def display_to_raw_xy(
    x_disp_cm: float, y_disp_cm: float,
    frame_ox: float, frame_oy: float, frame_yaw_deg: float,
) -> Tuple[float, float]:
    """地面站显示坐标 -> 固件原始里程计坐标（用于把点击目标换算成 G 指令）。"""
    rad = math.radians(frame_yaw_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    x_raw = frame_ox + x_disp_cm * c - y_disp_cm * s
    y_raw = frame_oy + x_disp_cm * s + y_disp_cm * c
    return x_raw, y_raw


def fmt_cm(value: float) -> str:
    """坐标显示：接近整数时不带小数，重新建系旋转后保留 1 位小数。"""
    rounded = round(value)
    if abs(value - rounded) < 0.05:
        return str(int(rounded))
    return f"{value:.1f}"


# =============================================================================
# 串口读取线程
# =============================================================================

class SerialReader(threading.Thread):
    """后台线程：按行读取串口字节，把完整文本行放入队列。"""

    def __init__(self, port: serial.Serial, out_queue: "queue.Queue[Tuple[str, str]]") -> None:
        super().__init__(daemon=True)
        self._port = port
        self._queue = out_queue
        self._stop_event = threading.Event()
        self._buffer = bytearray()

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                waiting = getattr(self._port, "in_waiting", 0) or 1
                chunk = self._port.read(min(max(waiting, 1), 512))
            except Exception as exc:  # 串口被拔出/蓝牙断开
                if not self._stop_event.is_set():
                    self._queue.put(("error", str(exc)))
                return

            if not chunk:
                continue

            self._buffer.extend(chunk)
            if len(self._buffer) > 2048 and b"\n" not in self._buffer:
                self._buffer.clear()
                continue

            while True:
                newline = self._buffer.find(b"\n")
                if newline < 0:
                    break
                raw = bytes(self._buffer[:newline]).decode("ascii", "ignore").strip()
                del self._buffer[: newline + 1]
                if raw:
                    self._queue.put(("line", raw))


# =============================================================================
# 蓝牙串口识别辅助
# =============================================================================

def _bt_device_name(mac: str) -> str:
    """按蓝牙 MAC（12 位十六进制）从 Windows 注册表读取已配对设备名；读不到返回空串。"""
    if sys.platform != "win32" or not mac:
        return ""
    try:
        import winreg  # type: ignore

        sub = r"SYSTEM\CurrentControlSet\Services\BTHPORT\Parameters\Devices" + "\\" + mac.lower()
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, sub) as key:
            val, _ = winreg.QueryValueEx(key, "Name")
        if isinstance(val, (bytes, bytearray)):
            return bytes(val).decode("utf-8", "ignore").strip("\x00").strip()
        return str(val).strip()
    except Exception:
        return ""


def _classify_port(port) -> Tuple[str, int]:
    """返回 (下拉框显示文本, 优先级)。优先级越小越可能是 HC-05：
    0 = 设备名含 HC-05 的蓝牙 SPP，1 = 其他蓝牙远端设备 SPP，
    2 = 普通串口（CH340 等），3 = 本机蓝牙传入口（连不上小车，勿选）。
    """
    desc = (port.description or "").strip()
    hwid = port.hwid or ""
    upper = hwid.upper()
    if "BTHENUM" in upper:
        if "LOCALMFG&0000" in upper:
            return f"{port.device}  本机蓝牙传入口·勿选", 3
        match = re.search(r"&([0-9A-Fa-f]{12})_", hwid)
        mac = match.group(1).upper() if match else ""
        name = _bt_device_name(mac) if mac else ""
        tail = mac[-4:] if mac else "????"
        if name:
            text = f"{port.device}  {name}（蓝牙 {tail}）"
            rank = 0 if ("HC-05" in name.upper() or "HC05" in name.upper()) else 1
        else:
            text = f"{port.device}  蓝牙设备（{tail}）"
            rank = 1
        return text, rank
    if "蓝牙" in desc:
        return f"{port.device}  本机蓝牙传入口·勿选", 3
    return f"{port.device}  {desc}".strip(), 2


# =============================================================================
# 主界面
# =============================================================================

class GroundStationApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("AEAI 小车地面站 · 遥测与点击导航")
        self.root.geometry("1240x910")
        self.root.minsize(1120, 860)
        self.root.configure(bg=COLORS["bg"])

        # 串口状态
        self.ser: Optional[serial.Serial] = None
        self.reader: Optional[SerialReader] = None
        self.rx_queue: "queue.Queue[Tuple[str, str]]" = queue.Queue()
        self.port_map: Dict[str, str] = {}
        self.current_device: Optional[str] = None
        self.telemetry_ok = False
        self.connect_time = 0.0
        self.no_telemetry_warned = False

        # 运动状态
        self.last_frame: Optional[TelemetryFrame] = None
        self.last_tick: Optional[int] = None
        self.frame_count = 0
        self.frame_times: Deque[float] = deque(maxlen=30)
        self.trail: List[Tuple[float, float]] = []
        self.target: Optional[Tuple[int, int]] = None
        self.hover_target: Optional[Tuple[int, int]] = None   # 十字标悬停预览坐标（与点击发送取整一致）
        self.last_command: Optional[str] = None

        # 地图几何（render 时更新）
        self.map_cx = 0.0
        self.map_cy = 0.0
        self.map_scale = 1.0
        self.map_ready = False
        self.view_half_cm = WORLD_HALF_CM

        # 显示坐标系：默认与固件里程计一致；重新建系后以小车当前位置为原点、车头为 +X
        self.frame_ox_cm = 0.0
        self.frame_oy_cm = 0.0
        self.frame_yaw_deg = 0.0
        self.frame_rebased = False

        # CSV 记录
        self.log_file = None
        self.log_writer = None
        self.log_path: Optional[Path] = None
        self.log_rows = 0

        # Tk 变量
        self.conn_status_var = tk.StringVar(value="未连接")
        self.cursor_var = tk.StringVar(value="十字标：移入地图预览")
        self.raw_var = tk.StringVar(value="--")
        self.stats_var = tk.StringVar(value="帧率 -- Hz · 已接收 0 帧")
        self.var_x = tk.StringVar(value="--")
        self.var_y = tk.StringVar(value="--")
        self.var_yaw = tk.StringVar(value="--")
        self.var_speed = tk.StringVar(value="--")
        self.var_speed_sub = tk.StringVar(value="平均 -- cm/s")
        self.var_att = tk.StringVar(value="--")
        self.var_mode = tk.StringVar(value="--")
        self.var_mode_sub = tk.StringVar(value="mode = --")
        self.var_target = tk.StringVar(value="目标：未设定")
        self.var_dist = tk.StringVar(value="距目标：--")
        self.var_last_cmd = tk.StringVar(value="最后指令：--")
        self.var_set_speed = tk.StringVar(value="设定速度：50%")
        self.var_log = tk.StringVar(value="CSV 记录：未开始")
        self.pose_hint_var = tk.StringVar(value="上电位置为 0")
        self.map_range_var = tk.StringVar(
            value=f"X 向前 ↑   Y 向左 ←   每格 {int(GRID_STEP_CM)} cm   范围 ±{int(WORLD_HALF_CM)} cm"
        )

        self._closing = False
        self._build_style()
        self._build_layout()
        self._refresh_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.bind("<F11>", self._toggle_fullscreen)
        self.root.bind("<Escape>", self._exit_fullscreen)
        self.root.after(33, self._tick_ui)

    # ------------------------------------------------------------------ UI 样式
    def _build_style(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure(
            "Dark.TCombobox",
            fieldbackground=COLORS["card"],
            background=COLORS["card"],
            foreground=COLORS["text"],
            arrowcolor=COLORS["text"],
            bordercolor=COLORS["border"],
            lightcolor=COLORS["card"],
            darkcolor=COLORS["card"],
            selectbackground=COLORS["card"],
            selectforeground=COLORS["text"],
            padding=5,
        )
        style.map(
            "Dark.TCombobox",
            fieldbackground=[("readonly", COLORS["card"]), ("disabled", COLORS["panel"])],
            foreground=[("readonly", COLORS["text"]), ("disabled", COLORS["dim"])],
            selectbackground=[("readonly", COLORS["card"])],
            selectforeground=[("readonly", COLORS["text"])],
            bordercolor=[("focus", COLORS["accent"])],
        )
        self.root.option_add("*TCombobox*Listbox.background", COLORS["card"])
        self.root.option_add("*TCombobox*Listbox.foreground", COLORS["text"])
        self.root.option_add("*TCombobox*Listbox.selectBackground", COLORS["accent"])
        self.root.option_add("*TCombobox*Listbox.selectForeground", COLORS["accent_dark"])
        self.root.option_add("*TCombobox*Listbox.font", (FONT_UI, 9))

    def _make_button(
        self,
        parent: tk.Widget,
        text: str,
        command,
        bg: Optional[str] = None,
        fg: Optional[str] = None,
        font_size: int = 10,
        padx: int = 12,
        pady: int = 6,
    ) -> tk.Button:
        bg = bg or COLORS["card"]
        fg = fg or COLORS["text"]
        btn = tk.Button(
            parent,
            text=text,
            command=command,
            bg=bg,
            fg=fg,
            activebackground=COLORS["card_hover"],
            activeforeground=COLORS["text"],
            relief="flat",
            bd=0,
            highlightthickness=0,
            cursor="hand2",
            font=(FONT_UI, font_size, "bold"),
            padx=padx,
            pady=pady,
        )
        return btn

    def _make_card(self, parent: tk.Widget, title: str) -> Tuple[tk.Frame, tk.Frame]:
        card = tk.Frame(parent, bg=COLORS["panel"], highlightbackground=COLORS["border"], highlightthickness=1)
        card.pack(fill="x", pady=(0, 10))
        head = tk.Frame(card, bg=COLORS["panel"])
        head.pack(fill="x", padx=14, pady=(8, 4))
        tk.Label(
            head,
            text=title,
            bg=COLORS["panel"],
            fg=COLORS["text"],
            font=(FONT_UI, 10, "bold"),
            anchor="w",
        ).pack(side="left")
        body = tk.Frame(card, bg=COLORS["panel"])
        body.pack(fill="x", padx=14, pady=(0, 10))
        return card, body

    def _build_metric_tile(
        self,
        parent: tk.Widget,
        row: int,
        col: int,
        caption: str,
        value_var: tk.StringVar,
        sub_var,
        value_color: str,
        value_font_size: int = 16,
    ) -> None:
        tile = tk.Frame(parent, bg=COLORS["card"], highlightbackground=COLORS["border"], highlightthickness=1)
        tile.grid(row=row, column=col, sticky="nsew", padx=(0, 8) if col == 0 else (0, 0), pady=(0, 7))
        tk.Label(
            tile, text=caption, bg=COLORS["card"], fg=COLORS["muted"],
            font=(FONT_UI, 8), anchor="w",
        ).pack(fill="x", padx=10, pady=(5, 0))
        tk.Label(
            tile, textvariable=value_var, bg=COLORS["card"], fg=value_color,
            font=(FONT_UI, value_font_size, "bold"), anchor="w",
        ).pack(fill="x", padx=10, pady=(0, 0))
        if isinstance(sub_var, tk.StringVar):
            sub_label = tk.Label(
                tile, textvariable=sub_var, bg=COLORS["card"], fg=COLORS["dim"],
                font=(FONT_UI, 8), anchor="w",
            )
        else:
            sub_label = tk.Label(
                tile, text=str(sub_var), bg=COLORS["card"], fg=COLORS["dim"],
                font=(FONT_UI, 8), anchor="w",
            )
        sub_label.pack(fill="x", padx=10, pady=(0, 5))

    # ------------------------------------------------------------------ 主布局
    def _build_layout(self) -> None:
        main = tk.Frame(self.root, bg=COLORS["bg"])
        main.pack(fill="both", expand=True, padx=14, pady=12)
        main.columnconfigure(0, weight=1)
        main.rowconfigure(0, weight=1)

        # ===== 左侧：地图 =====
        map_card = tk.Frame(main, bg=COLORS["panel"], highlightbackground=COLORS["border"], highlightthickness=1)
        map_card.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        map_card.rowconfigure(1, weight=1)
        map_card.columnconfigure(0, weight=1)

        map_head = tk.Frame(map_card, bg=COLORS["panel"])
        map_head.grid(row=0, column=0, sticky="ew", padx=16, pady=(10, 6))
        tk.Label(
            map_head, text="位置与运动轨迹（俯视图）", bg=COLORS["panel"], fg=COLORS["text"],
            font=(FONT_UI, 11, "bold"),
        ).pack(side="left")
        tk.Label(
            map_head, textvariable=self.map_range_var, bg=COLORS["panel"], fg=COLORS["muted"],
            font=(FONT_UI, 9),
        ).pack(side="right")

        self.canvas = tk.Canvas(map_card, bg=COLORS["map_bg"], highlightthickness=0, cursor="crosshair")
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=10, pady=(0, 6))
        self.canvas.bind("<Button-1>", self._on_map_click)
        self.canvas.bind("<Motion>", self._on_mouse_move)
        self.canvas.bind("<Leave>", self._on_mouse_leave)
        self.canvas.bind("<Configure>", lambda _event: self.render())

        map_foot = tk.Frame(map_card, bg=COLORS["panel"])
        map_foot.grid(row=2, column=0, sticky="ew", padx=16, pady=(0, 9))
        tk.Label(
            map_foot, text="点击地图任意位置：导航至十字标所在坐标（按当前显示系换算）", bg=COLORS["panel"],
            fg=COLORS["muted"], font=(FONT_UI, 9),
        ).pack(side="left")
        tk.Label(
            map_foot, textvariable=self.cursor_var, bg=COLORS["panel"], fg=COLORS["accent"],
            font=(FONT_UI, 9),
        ).pack(side="right")

        # ===== 右侧：控制面板 =====
        right = tk.Frame(main, bg=COLORS["bg"])
        right.grid(row=0, column=1, sticky="ns")
        # 用一个固定宽度的空占位保证面板宽度（不冻结高度，窗口变矮时内容仍按需布局）
        tk.Frame(right, bg=COLORS["bg"], width=396, height=1).pack(fill="x")

        # --- 串口连接 ---
        _, body = self._make_card(right, "串口连接（HC-05 蓝牙 SPP · 9600 8N1）")
        row = tk.Frame(body, bg=COLORS["panel"])
        row.pack(fill="x")
        self.port_combo = ttk.Combobox(row, state="readonly", style="Dark.TCombobox", width=26)
        self.port_combo.pack(side="left", fill="x", expand=True)
        self.refresh_btn = self._make_button(row, "刷新", self._refresh_ports, padx=10, pady=5, font_size=9)
        self.refresh_btn.pack(side="left", padx=(8, 0))
        self.connect_btn = self._make_button(
            row, "连接", self._toggle_connection, bg=COLORS["accent"], fg=COLORS["accent_dark"],
            padx=12, pady=5, font_size=9,
        )
        self.connect_btn.pack(side="left", padx=(6, 0))

        self.conn_status_label = tk.Label(
            body, textvariable=self.conn_status_var, bg=COLORS["panel"], fg=COLORS["muted"],
            font=(FONT_UI, 9), anchor="w",
        )
        self.conn_status_label.pack(fill="x", pady=(7, 0))
        tk.Label(
            body, text="提示：两个蓝牙 COM 口时优先选带“传出”的那个", bg=COLORS["panel"],
            fg=COLORS["dim"], font=(FONT_UI, 8), anchor="w", justify="left", wraplength=372,
        ).pack(fill="x", pady=(2, 0))

        # --- 实时遥测 ---
        _, body = self._make_card(right, "实时遥测")
        grid = tk.Frame(body, bg=COLORS["panel"])
        grid.pack(fill="x")
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)

        self._build_metric_tile(grid, 0, 0, "X 位置（cm，向前为正）", self.var_x, self.pose_hint_var, COLORS["accent"])
        self._build_metric_tile(grid, 0, 1, "Y 位置（cm，向左为正）", self.var_y, self.pose_hint_var, COLORS["accent"])
        self._build_metric_tile(grid, 1, 0, "航向 Yaw（°，逆时针为正）", self.var_yaw, "JY61P 相对航向", COLORS["green"])
        self._build_metric_tile(grid, 1, 1, "轮速 L | R（cm/s）", self.var_speed, self.var_speed_sub, COLORS["green"], 14)
        self._build_metric_tile(grid, 2, 0, "姿态 Roll | Pitch（°）", self.var_att, "来自 JY61P", COLORS["amber"], 14)
        self._build_metric_tile(grid, 2, 1, "当前运动模式", self.var_mode, self.var_mode_sub, COLORS["amber"], 15)

        # --- 点击导航 ---
        _, body = self._make_card(right, "点击导航与应急控制")
        tk.Label(
            body, textvariable=self.var_target, bg=COLORS["panel"], fg=COLORS["pink"],
            font=(FONT_UI, 9, "bold"), anchor="w",
        ).pack(fill="x")
        tk.Label(
            body, textvariable=self.var_dist, bg=COLORS["panel"], fg=COLORS["muted"],
            font=(FONT_UI, 9), anchor="w",
        ).pack(fill="x", pady=(2, 0))
        tk.Label(
            body, textvariable=self.var_last_cmd, bg=COLORS["panel"], fg=COLORS["muted"],
            font=(FONT_UI, 9), anchor="w",
        ).pack(fill="x", pady=(2, 8))

        act = tk.Frame(body, bg=COLORS["panel"])
        act.pack(fill="x")
        self.stop_btn = self._make_button(
            act, "急停 S", lambda: self._send_manual("S"), bg=COLORS["red"], fg="#190808",
            padx=14, pady=6, font_size=10,
        )
        self.stop_btn.pack(side="left")
        self.clear_btn = self._make_button(act, "清除轨迹", self._clear_trail, padx=12, pady=6, font_size=9)
        self.clear_btn.pack(side="left", padx=(8, 0))
        self.rebase_btn = self._make_button(act, "重新建系", self._rebase_to_car, padx=8, pady=6, font_size=9)
        self.rebase_btn.pack(side="left", padx=(6, 0))
        self.log_btn = self._make_button(act, "开始记录 CSV", self._toggle_logging, padx=10, pady=6, font_size=9)
        self.log_btn.pack(side="right")
        tk.Label(
            body, textvariable=self.var_log, bg=COLORS["panel"], fg=COLORS["dim"],
            font=(FONT_UI, 8), anchor="w", justify="left", wraplength=372,
        ).pack(fill="x", pady=(6, 0))

        manual = tk.Frame(body, bg=COLORS["panel"])
        manual.pack(fill="x", pady=(8, 0))
        tk.Label(manual, text="手动：", bg=COLORS["panel"], fg=COLORS["muted"], font=(FONT_UI, 9)).pack(side="left")
        for text, cmd in (("F 前进", "F"), ("B 后退", "B"), ("L 左转", "L"), ("R 右转", "R"), ("S 停", "S")):
            self._make_button(
                manual, text, lambda c=cmd: self._send_manual(c), padx=7, pady=4, font_size=8,
            ).pack(side="left", padx=(5, 0))

        # 速度设定行：点击按钮即向小车发送 V<百分比>，同时作用于手动 F/B/L/R 和导航 G（导航按 V50 比例缩放）
        speed_row = tk.Frame(body, bg=COLORS["panel"])
        speed_row.pack(fill="x", pady=(6, 0))
        tk.Label(speed_row, text="速度：", bg=COLORS["panel"], fg=COLORS["muted"], font=(FONT_UI, 9)).pack(side="left")
        for pct in (30, 50, 70, 100):
            self._make_button(
                speed_row, f"V{pct}", lambda p=pct: self._send_speed_percent(p), padx=8, pady=4, font_size=8,
            ).pack(side="left", padx=(5, 0))
        tk.Label(speed_row, textvariable=self.var_set_speed, bg=COLORS["panel"], fg=COLORS["green"], font=(FONT_UI, 8)).pack(side="left", padx=(8, 0))

        # --- 原始帧 ---
        _, body = self._make_card(right, "原始遥测帧")
        tk.Label(
            body, textvariable=self.raw_var, bg=COLORS["panel"], fg=COLORS["accent"],
            font=("Consolas", 8), anchor="w", justify="left", wraplength=372,
        ).pack(fill="x")
        tk.Label(
            body, textvariable=self.stats_var, bg=COLORS["panel"], fg=COLORS["muted"],
            font=(FONT_UI, 8), anchor="w",
        ).pack(fill="x", pady=(5, 0))

    # ------------------------------------------------------------------ 串口列表/连接
    def _refresh_ports(self) -> None:
        if self.ser is not None:
            return
        try:
            ports = list(list_ports.comports())
        except Exception:
            ports = []
        displays: List[str] = []
        self.port_map = {}
        best_label = None
        best_rank = 99
        # 按“最可能是 HC-05”排序后展示，避免误选耳机/本机传入口
        ranked = sorted(((_classify_port(p), p.device) for p in ports), key=lambda item: (item[0][1], item[1]))
        for (label, rank), _device in ranked:
            if label in self.port_map:
                continue
            displays.append(label)
            self.port_map[label] = _device
            if rank < best_rank:
                best_rank = rank
                best_label = label
        if not displays:
            self.port_combo.configure(values=("未发现串口（请先配对 HC-05）",))
            self.port_combo.set("未发现串口（请先配对 HC-05）")
            return
        self.port_combo.configure(values=displays)
        current = self.port_combo.get()
        if current in displays:
            self.port_combo.set(current)
        else:
            # 默认选最像 HC-05 的端口（带设备名的优先）
            self.port_combo.set(best_label or displays[0])

    def _toggle_connection(self) -> None:
        if self.ser is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        label = self.port_combo.get()
        device = self.port_map.get(label)
        if not device:
            self._set_conn_status("未找到可用串口，请刷新后重试", COLORS["red"])
            return
        try:
            ser = serial.Serial(port=device, baudrate=BAUD_RATE, timeout=0.05, write_timeout=0.5)
        except Exception as exc:
            self._set_conn_status(f"打开 {device} 失败：{exc}", COLORS["red"])
            return

        while True:
            try:
                self.rx_queue.get_nowait()
            except queue.Empty:
                break

        self._reset_session()
        self.ser = ser
        self.current_device = device
        self.telemetry_ok = False
        self.connect_time = time.time()
        self.no_telemetry_warned = False
        self.reader = SerialReader(ser, self.rx_queue)
        self.reader.start()

        self.connect_btn.configure(text="断开", bg=COLORS["red"], fg="#190808")
        self.port_combo.configure(state="disabled")
        self.refresh_btn.configure(state="disabled")
        if "勿选" in label:
            self._set_conn_status(
                f"已打开 {device}（本机传入口，收不到小车数据）→ 请断开改选 HC-05 那个端口",
                COLORS["red"],
            )
        else:
            self._set_conn_status(f"已连接 {device} · 等待遥测…", COLORS["accent"])

    def _disconnect(self, status_text: Optional[str] = None, status_color: Optional[str] = None) -> None:
        ser = self.ser
        reader = self.reader
        self.ser = None
        self.reader = None
        if reader is not None:
            reader.stop()
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        if reader is not None and reader.is_alive():
            reader.join(timeout=0.3)
        self.current_device = None
        if not self._closing:
            self.connect_btn.configure(text="连接", bg=COLORS["accent"], fg=COLORS["accent_dark"])
            try:
                self.port_combo.configure(state="readonly")
                self.refresh_btn.configure(state="normal")
            except tk.TclError:
                pass
            self._set_conn_status(status_text or "未连接", status_color or COLORS["muted"])

    def _set_conn_status(self, text: str, color: str) -> None:
        self.conn_status_var.set(text)
        self.conn_status_label.configure(fg=color)

    def _reset_session(self) -> None:
        self.last_frame = None
        self.last_tick = None
        self.frame_count = 0
        self.frame_times.clear()
        self.trail.clear()
        self.target = None
        self.hover_target = None
        self.last_command = None
        self.view_half_cm = WORLD_HALF_CM
        self.cursor_var.set("十字标：移入地图预览")
        self._reset_frame()
        self.var_x.set("--")
        self.var_y.set("--")
        self.var_yaw.set("--")
        self.var_speed.set("--")
        self.var_speed_sub.set("平均 -- cm/s")
        self.var_att.set("--")
        self.var_mode.set("--")
        self.var_mode_sub.set("mode = --")
        self.var_target.set("目标：未设定")
        self.var_dist.set("距目标：--")
        self.var_last_cmd.set("最后指令：--")
        self.var_set_speed.set("设定速度：50%")
        self.raw_var.set("--")
        self.stats_var.set("帧率 -- Hz · 已接收 0 帧")

    # ------------------------------------------------------------------ 指令发送
    def send_command(self, command: str) -> bool:
        if self.ser is None:
            self._set_conn_status("串口未连接，指令未发送", COLORS["red"])
            return False
        cmd = command.strip()
        if not cmd:
            return False
        try:
            self.ser.write((cmd + "\n").encode("ascii"))
        except Exception as exc:
            self._disconnect(f"发送失败：{exc}", COLORS["red"])
            return False
        self.last_command = cmd
        self.var_last_cmd.set(f"最后指令：{cmd}")
        return True

    def _send_manual(self, cmd: str) -> None:
        self.send_command(cmd)

    def _send_speed_percent(self, percent: int) -> None:
        percent = max(0, min(100, int(percent)))
        if self.send_command(f"V{percent}"):
            self.var_set_speed.set(f"设定速度：{percent}%")

    # ------------------------------------------------------------------ 地图交互与坐标系
    def _raw_pose_to_display(self, x_raw_cm: float, y_raw_cm: float, yaw_raw_deg: float = 0.0) -> Tuple[float, float, float]:
        """固件原始坐标 -> 当前地面站显示坐标。"""
        return raw_to_display_pose(
            x_raw_cm, y_raw_cm, yaw_raw_deg,
            self.frame_ox_cm, self.frame_oy_cm, self.frame_yaw_deg,
        )

    def _display_xy_to_raw(self, x_disp_cm: float, y_disp_cm: float) -> Tuple[float, float]:
        """当前地面站显示坐标 -> 固件原始坐标。"""
        return display_to_raw_xy(
            x_disp_cm, y_disp_cm,
            self.frame_ox_cm, self.frame_oy_cm, self.frame_yaw_deg,
        )

    def _display_pose_of(self, frame: TelemetryFrame) -> Tuple[float, float, float]:
        """取一帧遥测在显示坐标系下的 (X_cm, Y_cm, Yaw_deg)。"""
        return self._raw_pose_to_display(frame.x_mm / 10.0, frame.y_mm / 10.0, frame.yaw_deg)

    def _reset_frame(self) -> None:
        """恢复为固件原始里程计坐标系（上电起点为原点、上电朝向为 +X）。"""
        self.frame_ox_cm = 0.0
        self.frame_oy_cm = 0.0
        self.frame_yaw_deg = 0.0
        self.frame_rebased = False
        self.pose_hint_var.set("上电位置为 0")

    def _rebase_to_car(self) -> None:
        """重新建系：把小车当前位置设为原点，当前车头朝向设为 +X 轴。"""
        frame = self.last_frame
        if frame is None:
            if self.ser is not None:
                self._set_conn_status("无法重新建系：等待遥测数据…", COLORS["amber"])
            else:
                self._set_conn_status("无法重新建系：请先连接小车并收到遥测", COLORS["amber"])
            return

        old_ox, old_oy, old_yaw = self.frame_ox_cm, self.frame_oy_cm, self.frame_yaw_deg
        new_ox = frame.x_mm / 10.0
        new_oy = frame.y_mm / 10.0
        new_yaw = frame.yaw_deg

        # 轨迹与目标保持物理位置不变：旧显示坐标 -> 固件原始坐标 -> 新显示坐标
        new_trail: List[Tuple[float, float]] = []
        for px, py in self.trail:
            rx, ry = display_to_raw_xy(px, py, old_ox, old_oy, old_yaw)
            nx, ny, _ = raw_to_display_pose(rx, ry, 0.0, new_ox, new_oy, new_yaw)
            new_trail.append((nx, ny))
        self.trail = new_trail

        if self.target is not None:
            rx, ry = display_to_raw_xy(self.target[0], self.target[1], old_ox, old_oy, old_yaw)
            nx, ny, _ = raw_to_display_pose(rx, ry, 0.0, new_ox, new_oy, new_yaw)
            self.target = (nx, ny)
            self.var_target.set(f"目标：X={fmt_cm(nx)} cm（前）  Y={fmt_cm(ny)} cm（左）")

        self.frame_ox_cm = new_ox
        self.frame_oy_cm = new_oy
        self.frame_yaw_deg = new_yaw
        self.frame_rebased = True
        self.pose_hint_var.set("新系原点：车当前位置")
        self.hover_target = None
        self.cursor_var.set("十字标：移入地图预览")

        self._update_metrics(frame, time.time())
        self._update_target_distance(frame)
        self.render()

    def _on_mouse_move(self, event: tk.Event) -> None:
        if not self.map_ready:
            return
        x_cm_f, y_cm_f = screen_to_world(event.x, event.y, self.map_cx, self.map_cy, self.map_scale)
        half = self.view_half_cm
        if abs(x_cm_f) <= half and abs(y_cm_f) <= half:
            # 与点击发送使用相同的四舍五入，保证右上角“预计坐标”就是点击后会下发的显示坐标
            hx = int(round(x_cm_f))
            hy = int(round(y_cm_f))
            self.hover_target = (hx, hy)
            self.cursor_var.set(f"十字标 X={hx:+d} cm   Y={hy:+d} cm   （点击导航）")
        else:
            self.hover_target = None
            self.cursor_var.set("十字标：移入地图预览")

    def _on_mouse_leave(self, _event: tk.Event) -> None:
        """十字标移出地图后清除预计坐标预览。"""
        self.hover_target = None
        self.cursor_var.set("十字标：移入地图预览")

    def _on_map_click(self, event: tk.Event) -> None:
        if not self.map_ready:
            return
        x_cm_f, y_cm_f = screen_to_world(event.x, event.y, self.map_cx, self.map_cy, self.map_scale)
        half = self.view_half_cm
        if abs(x_cm_f) > half or abs(y_cm_f) > half:
            return
        x_cm = int(round(x_cm_f))
        y_cm = int(round(y_cm_f))
        self.target = (x_cm, y_cm)
        self.var_target.set(f"目标：X={x_cm} cm（前）  Y={y_cm} cm（左）")
        self._update_target_distance(self.last_frame)
        # 显示坐标按当前坐标系取整；下发给固件的 G 指令必须换算回固件原始坐标
        raw_x, raw_y = self._display_xy_to_raw(x_cm, y_cm)
        raw_x = int(round(raw_x))
        raw_y = int(round(raw_y))
        # 无论是否连接都发送；未连接时给出红色提示，鼠标点击仍会选中目标
        self.send_command(f"G,{raw_x},{raw_y}")
        self.render()

    def _clear_trail(self) -> None:
        self.trail.clear()
        self.target = None
        self.var_target.set("目标：未设定")
        self.var_dist.set("距目标：--")
        self.render()

    def _toggle_fullscreen(self, _event: tk.Event) -> None:
        self.root.attributes("-fullscreen", not bool(self.root.attributes("-fullscreen")))

    def _exit_fullscreen(self, _event: tk.Event) -> None:
        self.root.attributes("-fullscreen", False)

    # ------------------------------------------------------------------ 数据流处理
    def _tick_ui(self) -> None:
        if self._closing:
            return
        while True:
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                self._handle_line(payload)
            elif kind == "error":
                if self.ser is not None:
                    self._disconnect(f"串口断开：{payload}", COLORS["red"])
        if (
            self.ser is not None
            and not self.telemetry_ok
            and not self.no_telemetry_warned
            and time.time() - self.connect_time > 4.0
        ):
            self.no_telemetry_warned = True
            self._set_conn_status(
                f"已打开 {self.current_device}，4 秒无遥测：确认选的是 HC-05 端口、小车已上电、手机端已断开蓝牙",
                COLORS["red"],
            )
        self.render()
        self.root.after(33, self._tick_ui)

    def _handle_line(self, line: str) -> None:
        self.raw_var.set(line)
        frame = parse_telemetry_line(line)
        if frame is None:
            return

        now = time.time()
        # 检测小车重新上电：tick 回到较小值 -> 清空旧轨迹与目标
        if (
            self.last_tick is not None
            and self.last_tick > 1000
            and frame.tick_ms + 1000 < self.last_tick
        ):
            self.trail.clear()
            self.target = None
            self._reset_frame()
            self.var_target.set("目标：未设定（检测到小车重启）")
            self.var_dist.set("距目标：--")
            self._set_conn_status(f"已连接 {self.current_device or ''} · 小车已重启", COLORS["accent"])
        self.last_tick = frame.tick_ms
        self.last_frame = frame
        self.frame_count += 1
        self.frame_times.append(now)

        if self.ser is not None and not self.telemetry_ok:
            self.telemetry_ok = True
            self._set_conn_status(f"已连接 {self.current_device} · 遥测正常", COLORS["green"])

        disp_x, disp_y, _ = self._display_pose_of(frame)
        if not self.trail or math.hypot(disp_x - self.trail[-1][0], disp_y - self.trail[-1][1]) >= 0.4:
            self.trail.append((disp_x, disp_y))

        self._update_metrics(frame, now)
        self._update_target_distance(frame)
        self._log_frame(frame, now)

    def _update_metrics(self, frame: TelemetryFrame, now: float) -> None:
        x_cm, y_cm, yaw_deg = self._display_pose_of(frame)
        v_l = frame.v_left_mm_s / 10.0
        v_r = frame.v_right_mm_s / 10.0
        self.var_x.set(f"{x_cm:+.1f}")
        self.var_y.set(f"{y_cm:+.1f}")
        self.var_yaw.set(f"{yaw_deg:+.1f}")
        self.var_speed.set(f"{v_l:.1f} | {v_r:.1f}")
        self.var_speed_sub.set(f"平均 {(v_l + v_r) * 0.5:.1f} cm/s")
        if frame.roll_deg is not None and frame.pitch_deg is not None:
            self.var_att.set(f"{frame.roll_deg:+.1f} | {frame.pitch_deg:+.1f}")
        else:
            self.var_att.set("-- | --")
        self.var_mode.set(MODE_NAMES.get(frame.mode, f"未知({frame.mode})"))
        self.var_mode_sub.set(f"mode = {frame.mode}")

        if len(self.frame_times) >= 2:
            span = self.frame_times[-1] - self.frame_times[0]
            fps = (len(self.frame_times) - 1) / span if span > 0.01 else 0.0
            self.stats_var.set(f"帧率 {fps:.1f} Hz · 已接收 {self.frame_count} 帧")
        else:
            self.stats_var.set(f"帧率 -- Hz · 已接收 {self.frame_count} 帧")

    def _update_target_distance(self, frame: Optional[TelemetryFrame]) -> None:
        if self.target is None:
            self.var_dist.set("距目标：--")
            return
        if frame is None:
            self.var_dist.set("距目标：等待遥测…")
            return
        tx, ty = self.target
        car_x, car_y, _ = self._display_pose_of(frame)
        dx = tx - car_x
        dy = ty - car_y
        dist = math.hypot(dx, dy)
        suffix = "  （已到点附近）" if dist <= TARGET_TOLERANCE_CM else ""
        self.var_dist.set(f"距目标：{dist:.1f} cm{suffix}")

    # ------------------------------------------------------------------ 地图绘制
    def _calc_view_half(self, car_pose: Optional[Tuple[float, float, float]]) -> float:
        """计算地图半量程：默认 ±200cm；小车/目标/轨迹超出时按 50cm 网格向外扩大并留边距。"""
        max_abs = WORLD_HALF_CM
        if car_pose is not None:
            max_abs = max(max_abs, abs(car_pose[0]), abs(car_pose[1]))
        if self.target is not None:
            max_abs = max(max_abs, abs(self.target[0]), abs(self.target[1]))
        for px, py in self.trail:
            if abs(px) > max_abs:
                max_abs = abs(px)
            if abs(py) > max_abs:
                max_abs = abs(py)
        if max_abs <= WORLD_HALF_CM:
            return WORLD_HALF_CM
        return float(math.ceil((max_abs + 25.0) / GRID_STEP_CM) * GRID_STEP_CM)

    def render(self) -> None:
        if self._closing:
            return
        canvas = self.canvas
        w = canvas.winfo_width()
        h = canvas.winfo_height()
        if w < 40 or h < 40:
            return

        frame = self.last_frame
        car_disp: Optional[Tuple[float, float, float]] = None
        if frame is not None:
            car_disp = self._display_pose_of(frame)
        half = self._calc_view_half(car_disp)
        self.view_half_cm = half

        cx = w / 2.0
        cy = h / 2.0
        scale = min(w, h) / (2.0 * half)
        self.map_cx = cx
        self.map_cy = cy
        self.map_scale = scale
        self.map_ready = True

        range_text = f"X 向前 ↑   Y 向左 ←   每格 {int(GRID_STEP_CM)} cm   范围 ±{int(half)} cm"
        if self.frame_rebased:
            range_text += "   ·   坐标系：车体新系（原点=车，+X=车头）"
        self.map_range_var.set(range_text)

        canvas.delete("all")

        # 网格
        steps = int(round(half / GRID_STEP_CM))
        for k in range(-steps, steps + 1):
            val = k * GRID_STEP_CM
            sx = cx - val * scale
            sy = cy - val * scale
            color = COLORS["axis"] if k == 0 else COLORS["grid"]
            width = 2 if k == 0 else 1
            canvas.create_line(sx, 0, sx, h, fill=color, width=width)
            canvas.create_line(0, sy, w, sy, fill=color, width=width)

        # 网格数值标注：按当前量程自动选择不拥挤的主刻度间距（默认 ±200cm 时标 ±100）
        major = 100.0
        while major * scale < 72.0:
            major *= 2.0
        k_max = int(half // major)
        for k in range(-k_max, k_max + 1):
            if k == 0:
                continue
            val = k * major
            if abs(val) >= half - 0.1:
                continue
            sx = cx - val * scale
            sy = cy - val * scale
            canvas.create_text(sx, h - 12, text=f"Y={val:+.0f}", fill=COLORS["dim"], font=(FONT_UI, 8))
            canvas.create_text(30, sy, text=f"X={val:+.0f}", fill=COLORS["dim"], font=(FONT_UI, 8))

        # 起点
        canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, outline=COLORS["dim"], width=1)
        canvas.create_text(cx + 8, cy + 12, text="起点 (0,0)", anchor="nw", fill=COLORS["dim"], font=(FONT_UI, 8))

        # 轨迹
        if len(self.trail) >= 2:
            pts: List[float] = []
            for tx, ty in self.trail:
                sx, sy = world_to_screen(tx, ty, cx, cy, scale)
                pts.extend((sx, sy))
            canvas.create_line(*pts, fill=COLORS["trail"], width=2.6, capstyle=tk.ROUND, joinstyle=tk.ROUND)

        car_screen: Optional[Tuple[float, float]] = None
        if car_disp is not None:
            car_screen = world_to_screen(car_disp[0], car_disp[1], cx, cy, scale)

        # 十字标悬停预览：画在取整后的预计落点处，与右上角预计坐标同步
        if self.hover_target is not None:
            hx, hy = self.hover_target
            hsx, hsy = world_to_screen(hx, hy, cx, cy, scale)
            canvas.create_oval(
                hsx - 10, hsy - 10, hsx + 10, hsy + 10,
                outline=COLORS["accent"], dash=(2, 3), width=1,
            )
            canvas.create_line(hsx - 8, hsy, hsx + 8, hsy, fill=COLORS["accent"], width=1)
            canvas.create_line(hsx, hsy - 8, hsx, hsy + 8, fill=COLORS["accent"], width=1)

        # 目标点与容差圈
        if self.target is not None:
            tx, ty = self.target
            tsx, tsy = world_to_screen(tx, ty, cx, cy, scale)
            r = TARGET_TOLERANCE_CM * scale
            canvas.create_oval(
                tsx - r, tsy - r, tsx + r, tsy + r,
                outline=COLORS["target"], dash=(4, 3), width=1.6,
            )
            canvas.create_line(tsx - 9, tsy, tsx + 9, tsy, fill=COLORS["target"], width=2)
            canvas.create_line(tsx, tsy - 9, tsx, tsy + 9, fill=COLORS["target"], width=2)
            canvas.create_text(
                tsx, tsy - r - 10, text=f"目标 ({fmt_cm(tx)}, {fmt_cm(ty)}) cm", fill=COLORS["target"],
                font=(FONT_UI, 9, "bold"),
            )
            if car_screen is not None:
                canvas.create_line(
                    car_screen[0], car_screen[1], tsx, tsy,
                    fill=COLORS["line_to_target"], dash=(3, 4), width=1,
                )

        # 小车与航向箭头
        if frame is not None and car_screen is not None and car_disp is not None:
            sx, sy = car_screen
            yaw_rad = math.radians(car_disp[2])
            arrow_len = 30.0
            ex = sx - math.sin(yaw_rad) * arrow_len
            ey = sy - math.cos(yaw_rad) * arrow_len
            canvas.create_oval(sx - 12, sy - 12, sx + 12, sy + 12, outline="#4b6a8c", width=1)
            canvas.create_oval(sx - 5.5, sy - 5.5, sx + 5.5, sy + 5.5, fill=COLORS["car"], outline="#fff3c4")
            canvas.create_line(
                sx, sy, ex, ey, fill=COLORS["car"], width=3, arrow=tk.LAST, arrowshape=(10, 12, 5),
            )

        # 空状态/超时提示
        stale = False
        if frame is not None and self.frame_times:
            stale = (time.time() - self.frame_times[-1]) > 15.0
        if frame is None:
            if self.ser is not None:
                msg = "已连接串口，等待遥测帧…\n检查 HC-05 供电(5V)、TXD→PA3、RXD→PA2 与波特率 9600"
            else:
                msg = "未连接小车\n选择蓝牙串口（通常为“传出”COM 口）后点击“连接”\n点击地图任意位置即可发送导航指令"
            canvas.create_text(
                cx, cy - 30, text=msg, fill=COLORS["muted"], justify="center",
                font=(FONT_UI, 11),
            )
        elif stale and self.ser is not None:
            canvas.create_text(
                cx, 24, text="遥测超时：请检查小车电源 / 蓝牙连接", fill=COLORS["red"],
                font=(FONT_UI, 10, "bold"),
            )

        # 右上角信息框：同步显示十字标预计坐标（悬停预览）与当前导航目标
        if w >= 300 and h >= 160:
            box_w = 258.0
            box_h = 66.0
            x2 = w - 12.0
            y2 = 12.0 + box_h
            x1 = x2 - box_w
            y1 = 12.0
            canvas.create_rectangle(
                x1, y1, x2, y2, fill=COLORS["panel"], outline=COLORS["border"], width=1,
            )
            if self.hover_target is not None:
                hx, hy = self.hover_target
                canvas.create_text(
                    x1 + 10, y1 + 6, anchor="nw", fill=COLORS["accent"],
                    text=f"十字标预计  X={hx:+d} cm   Y={hy:+d} cm",
                    font=(FONT_UI, 9, "bold"),
                )
                canvas.create_text(
                    x1 + 10, y1 + 43, anchor="nw", fill=COLORS["dim"],
                    text="点击地图即导航至该预计坐标", font=(FONT_UI, 8),
                )
            else:
                canvas.create_text(
                    x1 + 10, y1 + 6, anchor="nw", fill=COLORS["muted"],
                    text="十字标预计  移入地图预览", font=(FONT_UI, 9, "bold"),
                )
                canvas.create_text(
                    x1 + 10, y1 + 43, anchor="nw", fill=COLORS["dim"],
                    text="移动十字标查看预计坐标", font=(FONT_UI, 8),
                )
            if self.target is not None:
                tx, ty = self.target
                canvas.create_text(
                    x1 + 10, y1 + 24, anchor="nw", fill=COLORS["pink"],
                    text=f"当前目标  X={fmt_cm(tx)} cm   Y={fmt_cm(ty)} cm", font=(FONT_UI, 9),
                )
            else:
                canvas.create_text(
                    x1 + 10, y1 + 24, anchor="nw", fill=COLORS["dim"],
                    text="当前目标  未设定", font=(FONT_UI, 9),
                )

    # ------------------------------------------------------------------ CSV 记录
    def _toggle_logging(self) -> None:
        if self.log_file is not None:
            self._stop_logging()
            return
        logs_dir = Path(__file__).resolve().parent / "logs"
        logs_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = logs_dir / f"telemetry_{datetime.now():%Y%m%d_%H%M%S}.csv"
        try:
            self.log_file = open(self.log_path, "w", newline="", encoding="utf-8-sig")
        except Exception as exc:
            self.log_file = None
            self.log_writer = None
            self.var_log.set(f"CSV 创建失败：{exc}")
            return
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow([
            "pc_time", "tick_ms", "x_cm", "y_cm", "yaw_deg", "roll_deg", "pitch_deg",
            "vL_cm_s", "vR_cm_s", "mode",
        ])
        self.log_file.flush()
        self.log_rows = 0
        self.log_btn.configure(text="停止记录", bg=COLORS["amber"], fg="#211500")
        self.var_log.set(f"正在记录：{self.log_path.name}（0 行）")

    def _log_frame(self, frame: TelemetryFrame, now: float) -> None:
        if self.log_writer is None or self.log_file is None:
            return
        try:
            self.log_writer.writerow([
                datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
                frame.tick_ms,
                f"{frame.x_mm / 10.0:.2f}",
                f"{frame.y_mm / 10.0:.2f}",
                f"{frame.yaw_deg:.2f}",
                "" if frame.roll_deg is None else f"{frame.roll_deg:.2f}",
                "" if frame.pitch_deg is None else f"{frame.pitch_deg:.2f}",
                f"{frame.v_left_mm_s / 10.0:.2f}",
                f"{frame.v_right_mm_s / 10.0:.2f}",
                frame.mode,
            ])
            self.log_rows += 1
            if self.log_rows % 10 == 0:
                self.log_file.flush()
                self.var_log.set(f"正在记录：{self.log_path.name}（{self.log_rows} 行）")
        except Exception as exc:
            self._stop_logging()
            self.var_log.set(f"CSV 写入失败：{exc}")

    def _stop_logging(self) -> None:
        if self.log_file is not None:
            try:
                self.log_file.flush()
                self.log_file.close()
            except Exception:
                pass
        self.log_file = None
        self.log_writer = None
        if self.log_path is not None:
            self.var_log.set(f"已保存：{self.log_path.name}（{self.log_rows} 行）")
        else:
            self.var_log.set("CSV 记录：未开始")
        if not self._closing:
            try:
                self.log_btn.configure(text="开始记录 CSV", bg=COLORS["card"], fg=COLORS["text"])
            except tk.TclError:
                pass

    # ------------------------------------------------------------------ 退出
    def on_close(self) -> None:
        self._closing = True
        try:
            self._disconnect()
        except Exception:
            pass
        try:
            self._stop_logging()
        except Exception:
            pass
        self.root.destroy()


# =============================================================================
# 入口与自检
# =============================================================================

def run_selftest() -> None:
    """不打开界面的协议/坐标换算自检。"""
    frame = parse_telemetry_line("$T,66595,1500,-250,4530,320,318,1,-85,42")
    assert frame is not None
    assert frame.tick_ms == 66595
    assert abs(frame.x_mm - 1500) < 1e-6 and abs(frame.y_mm + 250) < 1e-6
    assert abs(frame.yaw_deg - 45.30) < 1e-6
    assert frame.mode == 1
    assert frame.roll_deg is not None and abs(frame.roll_deg + 0.85) < 1e-6
    assert frame.pitch_deg is not None and abs(frame.pitch_deg - 0.42) < 1e-6

    legacy = parse_telemetry_line("$T,12345,1500,-250,4530,320,318,5")
    assert legacy is not None and legacy.roll_deg is None and legacy.mode == 5
    assert parse_telemetry_line("garbage") is None
    assert parse_telemetry_line("$T,1,2") is None

    cx, cy, scale = 350.0, 350.0, 1.75
    sx, sy = world_to_screen(100.0, 50.0, cx, cy, scale)
    x, y = screen_to_world(sx, sy, cx, cy, scale)
    assert abs(x - 100.0) < 1e-9 and abs(y - 50.0) < 1e-9

    # 重新建系坐标变换：旧系车在 (100,50) 朝 +Y，则正前方 50cm 在新系应为 (50,0)、原始坐标 (100,100)
    dx, dy, dyaw = raw_to_display_pose(100.0, 100.0, 110.0, 100.0, 50.0, 90.0)
    assert abs(dx - 50.0) < 1e-9 and abs(dy) < 1e-9 and abs(dyaw - 20.0) < 1e-9
    rx, ry = display_to_raw_xy(50.0, 0.0, 100.0, 50.0, 90.0)
    assert abs(rx - 100.0) < 1e-9 and abs(ry - 100.0) < 1e-9
    print("selftest OK")


def main() -> None:
    parser = argparse.ArgumentParser(description="AEAI 终轮考核小车地面站")
    parser.add_argument("--selftest", action="store_true", help="仅运行协议解析与坐标换算自检")
    args = parser.parse_args()

    if args.selftest:
        run_selftest()
        return

    root = tk.Tk()
    app = GroundStationApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

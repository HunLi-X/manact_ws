#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 NavGrasp Web Frontend — 本地开发预览服务器
================================================
零 ROS2 依赖，纯 Flask mock 后端，用于在本地（Windows/Mac/Linux）预览前端效果。

功能：
    ✓ 提供与 web_panel.py 完全兼容的所有 API（/api/state, /api/config, /api/cmd/*）
    ✓ 生成动画测试图（彩条滚动 + 时间戳）作为 /stream/raw 和 /stream/detection
    ✓ 模拟状态机切换（IDLE → WORKING → GRABBING → MENU → IDLE 循环演示）
    ✓ 配置数据保存在内存中，支持热更新

依赖：
    pip install flask pillow

运行：
    cd src/web_frontend
    python dev_server.py
    # 浏览器访问 http://localhost:8080

修改前端文件后：
    直接刷新浏览器即可（静态文件由 Flask 实时读取）
"""

import io
import json
import math
import os
import sys
import time
import threading
from collections import deque
from pathlib import Path

try:
    from flask import Flask, Response, request, jsonify, send_from_directory
except ImportError:
    print("ERROR: Flask 未安装，请运行: pip install flask", file=sys.stderr)
    sys.exit(1)

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("ERROR: Pillow 未安装，请运行: pip install pillow", file=sys.stderr)
    sys.exit(1)


# ======================================================================
# Mock 状态
# ======================================================================
class MockState:
    """模拟 WebPanelNode 的状态机 + 配置存储。"""

    # 默认配置（与后端 _CONFIG_SCHEMA 对应）
    DEFAULT_CONFIG = {
        "target_class_id": "chair",
        "use_depth_distance": True,
        "stop_distance": 0.5,
        "depth_sample_radius": 5,
        "lost_timeout": 2.0,
        "search_yaw_speed": 0.3,
        "turn_yaw_speed": 0.6,
        "turn_duration": 2.6,
        "side_step_speed": 0.2,
        "side_step_duration": 2.0,
        "step_yaw_speed": 0.3,
        "step_duration": 0.8,
        "camera_settle_time": 4.0,
        "max_consecutive_steps": 10,
        "align_center_tolerance": 0.08,
        "forward_speed": 0.2,
        "arrive_bbox_ratio": 0.45,
        "align_stable_time": 1.0,
        "stream_quality": 70,
    }

    CONFIG_SCHEMA = [
        {"key": k, "type": type(v).__name__, "desc": k.replace("_", " ")}
        for k, v in DEFAULT_CONFIG.items()
    ]

    def __init__(self) -> None:
        self.config = dict(self.DEFAULT_CONFIG)

        # 状态机状态
        self.state = "IDLE"
        self.target_u = None
        self.bbox_max = None
        self.distance = None
        self.det_count = 0
        self.fps = 25.0
        self.target_class = self.config["target_class_id"]

        # 日志环形缓冲
        self._log_lock = threading.Lock()
        self._logs = deque(maxlen=500)
        self._log_idx = 0

        # 手动控制
        self._manual_active = False
        self._manual_vx = 0.0
        self._manual_vyaw = 0.0

        # 上肢调试 mock 状态
        self._arm_debug_running = False

        # 姿态序列 mock 状态
        self._arm_poses_data = {
            "version": 1,
            "poses": {
                "reach_forward": {"name": "伸手接近", "angles": [-0.5, 0.6, -0.25, -0.45, -1.2, -0.5, -0.6, 0.25, -0.45, 1.2, 0.0, 0.0, 0.0]},
                "arms_up":       {"name": "抬起目标", "angles": [-0.7, 0.7, 0.0, 0.5, -0.8, -0.7, -0.7, 0.0, 0.5, 0.8, 0.0, 0.0, 0.0]},
                "pray":          {"name": "夹紧保持", "angles": [-0.7, -0.65, 0.23, 0.0, 1.2, -0.7, 0.65, -0.23, 0.0, -1.2, 0.0, 0.0, 0.0]},
                "wave":          {"name": "伸展下放", "angles": [-0.6, -0.58, 0.2, 0.05, 1.2, -0.6, 0.58, -0.2, 0.05, -1.2, 0.0, 0.0, 0.0]},
                "wave_body":     {"name": "自然下垂", "angles": [-0.7, 0.7, 0.0, 0.6, -0.8, -0.7, -0.7, 0.0, 0.6, 0.8, 0.0, 0.0, 0.0]},
                "leg_squat":     {"name": "蹲下姿态", "angles": [0.5,0.1,0.0,-1.0,0.3,0.0, 0.5,-0.1,0.0,-1.0,0.3,0.0, 0.0, 0,0,0,0,0, 0,0,0,0,0]},
                "leg_stand":     {"name": "站立姿态", "angles": [0,0,0,0,0,0, 0,0,0,0,0,0, 0.0, 0,0,0,0,0, 0,0,0,0,0]},
            },
            "sequences": {
                "armup":   [{"key": "reach_forward", "hold": 3.0}, {"key": "arms_up", "hold": 3.0}, {"key": "pray", "hold": 3.0}],
                "armdown": [{"key": "wave", "hold": 3.0}, {"key": "wave_body", "hold": 3.0}],
                "leg_squat": [{"key": "leg_squat", "hold": 1.0}],
                "leg_stand": [{"key": "leg_stand", "hold": 1.0}],
            },
        }
        self._arm_seq_running = False
        self._arm_seq_name = None

        # 相机驱动 mock 状态（保留兼容旧路由）
        self._camera_running = False
        self._camera_pid = None
        self._camera_start_time = 0.0
        self._camera_params = {
            "camera_namespace": "robot1",
            "camera_name": "D455_1",
            "align_depth.enable": "true",
        }
        self._camera_logs = deque(maxlen=200)

        # 通用进程注册表（camera / yolo / rgbd / yaw_align / loco_forward）
        self._processes = {
            "camera": {
                "name": "相机", "mode": "launch",
                "pkg": "realsense2_camera", "target": "rs_launch.py",
                "running": False, "pid": None, "start_time": 0.0,
                "params": dict(self._camera_params),
                "logs": deque(maxlen=200),
            },
            "yolo": {
                "name": "YOLO", "mode": "run",
                "pkg": "g1_yolo_nav_py", "target": "yolo_detector",
                "running": False, "pid": None, "start_time": 0.0,
                "params": {
                    "image_topic": "/D455_1/color/image_raw",
                    "conf_threshold": "0.5",
                },
                "logs": deque(maxlen=200),
            },
            "rgbd": {
                "name": "RGBD", "mode": "run",
                "pkg": "g1_yolo_nav_py", "target": "rgbd_capture",
                "running": False, "pid": None, "start_time": 0.0,
                "params": {
                    "color_topic": "/D455_1/color/image_raw",
                    "depth_topic": "/D455_1/depth/image_rect_raw",
                    "interval_sec": "5.0",
                    "duration_sec": "60.0",
                },
                "logs": deque(maxlen=200),
            },
            "yaw_align": {
                "name": "Yaw对齐", "mode": "run",
                "pkg": "g1_yolo_nav_py", "target": "yaw_align",
                "running": False, "pid": None, "start_time": 0.0,
                "params": {},
                "logs": deque(maxlen=200),
            },
            "loco_forward": {
                "name": "前进靠近", "mode": "run",
                "pkg": "g1_yolo_nav_py", "target": "loco_forward",
                "running": False, "pid": None, "start_time": 0.0,
                "params": {},
                "logs": deque(maxlen=200),
            },
        }

        # 一键执行流水线 mock 状态
        self._auto_pipeline_active = False
        self._auto_pipeline_step = ""

        self.append_log("[Mock] 本地预览服务器启动", "info")
        self.append_log(f"[Mock] 目标类别: {self.target_class}", "info")

    def append_log(self, msg: str, level: str = "info") -> None:
        with self._log_lock:
            self._log_idx += 1
            self._logs.append({"idx": self._log_idx, "msg": msg, "level": level})

    def snapshot(self, since_idx: int = 0) -> dict:
        with self._log_lock:
            new_logs = [l for l in self._logs if l["idx"] > since_idx]
            cur_idx = self._log_idx
        return {
            "state": self.state,
            "target_class": self.target_class,
            "target_u": self.target_u,
            "bbox_max": self.bbox_max,
            "distance": self.distance,
            "det_count": self.det_count,
            "fps": self.fps,
            "camera": self.process_status("camera"),
            "yolo":   self.process_status("yolo"),
            "rgbd":   self.process_status("rgbd"),
            "yaw_align":    self.process_status("yaw_align"),
            "loco_forward": self.process_status("loco_forward"),
            "auto_pipeline": {
                "active": self._auto_pipeline_active,
                "step": self._auto_pipeline_step,
            },
            "logs": new_logs,
            "log_idx": cur_idx,
            "mock": True,
        }

    # ---- 通用进程 mock ----
    def process_status(self, name: str) -> dict:
        p = self._processes.get(name)
        if p is None:
            return {"running": False, "pid": None, "uptime": 0.0, "params": {}}
        uptime = (time.time() - p["start_time"]) if p["running"] else 0.0
        return {
            "name": p["name"],
            "mode": p["mode"],
            "pkg": p["pkg"],
            "target": p["target"],
            "running": p["running"],
            "pid": p["pid"],
            "uptime": round(uptime, 1),
            "params": dict(p["params"]),
        }

    def process_recent_logs(self, name: str, n: int = 50) -> list:
        p = self._processes.get(name)
        if p is None:
            return []
        return list(p["logs"])[-n:]

    def process_start(self, name: str) -> dict:
        p = self._processes.get(name)
        if p is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        if p["running"]:
            return {"ok": True, "msg": f"已在运行 (pid={p['pid']})", "running": True}
        p["running"] = True
        p["pid"] = 90000 + hash(name) % 9000
        p["start_time"] = time.time()
        p["logs"].clear()
        if p["mode"] == "launch":
            cmd = f"ros2 launch {p['pkg']} {p['target']} " + " ".join(f"{k}:={v}" for k, v in p["params"].items())
        else:
            cmd = f"ros2 run {p['pkg']} {p['target']}"
            if p["params"]:
                cmd += " --ros-args " + " ".join(f"-p {k}:={v}" for k, v in p["params"].items())
        p["logs"].append(f"[launch] {cmd}")
        p["logs"].append(f"[INFO] [{p['target']}]: 节点已启动 (mock)")
        self.append_log(f"[Mock][{p['name']}] 启动: {cmd}", "info")
        return {"ok": True, "msg": f"已启动 (pid={p['pid']})", "running": True}

    def process_stop(self, name: str) -> dict:
        p = self._processes.get(name)
        if p is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        if not p["running"]:
            return {"ok": True, "msg": "未在运行", "running": False}
        p["running"] = False
        p["pid"] = None
        p["start_time"] = 0.0
        self.append_log(f"[Mock][{p['name']}] 已停止", "info")
        return {"ok": True, "msg": "已停止", "running": False}

    def process_set_params(self, name: str, params: dict) -> dict:
        p = self._processes.get(name)
        if p is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        if not isinstance(params, dict):
            return {"ok": False, "error": "params must be dict"}
        for k, v in params.items():
            p["params"][k] = str(v)
        # 同步相机参数到旧字段（向后兼容）
        if name == "camera":
            self._camera_params = dict(p["params"])
        self.append_log(f"[Mock][{p['name']}] 参数已更新: {params}", "info")
        return {"ok": True, "params": dict(p["params"])}

    # ---- 相机驱动 mock（兼容旧路由）----
    def camera_status(self) -> dict:
        return self.process_status("camera")

    def camera_recent_logs(self, n: int = 50) -> list:
        return self.process_recent_logs("camera", n)

    def camera_start(self) -> dict:
        return self.process_start("camera")

    def camera_stop(self) -> dict:
        return self.process_stop("camera")

    def camera_set_params(self, params: dict) -> dict:
        return self.process_set_params("camera", params)

    # ---- 配置 ----
    def get_config(self) -> dict:
        return dict(self.config)

    def set_config(self, updates: dict) -> dict:
        updated, skipped = [], []
        for k, v in updates.items():
            if k not in self.config:
                skipped.append({"key": k, "reason": "unknown key"})
                continue
            self.config[k] = v
            if k == "target_class_id":
                self.target_class = v
            updated.append({"key": k, "value": v})
        if updated:
            kv = ", ".join(f"{u['key']}={u['value']}" for u in updated)
            self.append_log(f"[配置] 已更新: {kv}", "info")
        return {"updated": updated, "skipped": skipped}

    # ---- 命令（仅记录日志）----
    def cmd_manual(self, vx, vy, vyaw):
        self._manual_vx = vx
        self._manual_vyaw = vyaw
        self._manual_active = abs(vx) > 1e-3 or abs(vyaw) > 1e-3
        self.append_log(f"[Mock] 手动: vx={vx:.2f} vyaw={vyaw:.2f}", "info")

    def cmd_stop(self):
        self._manual_active = False
        prev = self.state
        self.state = "IDLE"
        self.append_log(f"[Mock] {prev} → IDLE 停止", "info")

    def cmd_search(self):
        self.process_start("yolo")
        self.append_log("[Mock] YOLO 目标检测器已启动", "info")

    def cmd_grab(self):
        self.state = "GRABBING"
        self.append_log("[Mock] 执行 armup.py (模拟)", "info")
        # 2 秒后自动切 MENU
        threading.Timer(2.0, self._finish_grab).start()

    def _finish_grab(self):
        self.state = "MENU"
        self.append_log("[Mock] 抓取完成，可放下", "info")

    def cmd_put_down(self):
        self.append_log("[Mock] 执行 armdown.py (模拟)", "info")
        threading.Timer(1.5, self._finish_putdown).start()

    def _finish_putdown(self):
        self.state = "IDLE"
        self.append_log("[Mock] 放下完成，回到 IDLE", "info")

    def cmd_turn_put_down(self):
        self.append_log("[Mock] 右转 90° + 放下 (模拟)", "info")
        threading.Timer(3.0, self._finish_putdown).start()

    def cmd_left_put_down(self):
        v = self.config.get("side_step_speed", 0.2)
        t = self.config.get("side_step_duration", 2.0)
        self.append_log(f"[Mock] 向左侧移 {t:.1f}s @ {v:.2f}m/s + 放下 (模拟)", "info")
        threading.Timer(t + 1.5, self._finish_putdown).start()

    def cmd_squat(self):
        self.append_log("[Mock] 蹲下 (SQUAT=2)", "info")

    def cmd_stand_up(self):
        self.append_log("[Mock] 站起 (STAND_UP=4)", "info")

    # ---- 一键执行流水线 mock ----
    def cmd_auto_execute(self) -> dict:
        if self._auto_pipeline_active:
            return {"ok": False, "error": "流水线正在执行中"}
        self._auto_pipeline_active = True
        self._auto_pipeline_step = "YOLO目标检测"
        self.append_log("[Mock][流水线] Step 1/4: YOLO 目标检测", "info")
        threading.Thread(target=self._auto_pipeline_sim, daemon=True).start()
        return {"ok": True, "msg": "一键执行流水线已启动 (mock)"}

    def cmd_auto_full(self) -> dict:
        if self._auto_pipeline_active:
            return {"ok": False, "error": "流水线正在执行中"}
        self._auto_pipeline_active = True
        self._auto_pipeline_step = "YOLO目标检测"
        self.append_log("[Mock][流水线] 一键抓取放下全流程启动", "info")
        threading.Thread(target=self._auto_full_sim, daemon=True).start()
        return {"ok": True, "msg": "一键全流程已启动 (mock)"}

    def _auto_full_sim(self):
        """模拟全流程各阶段。"""
        try:
            steps = [
                ("YOLO目标检测", 3.0),
                ("Yaw对齐", 3.0),
                ("前进靠近", 3.0),
                ("armup抓取", 2.0),
                ("后退", 3.0),
                ("蹲下", 2.0),
                ("armdown放下", 3.0),
                ("站起", 3.0),
            ]
            for step_name, wait_sec in steps:
                if not self._auto_pipeline_active: return
                self._auto_pipeline_step = step_name
                self.append_log(f"[Mock][流水线] {step_name}...", "info")
                if wait_sec > 0:
                    for _ in range(int(wait_sec / 0.2)):
                        if not self._auto_pipeline_active: return
                        time.sleep(0.2)
            if self._auto_pipeline_active:
                self.state = "IDLE"
                self._auto_pipeline_active = False
                self.append_log("[Mock][流水线] 全流程完成！", "info")
        except Exception as e:
            self.append_log(f"[Mock][流水线] 异常: {e}", "error")
            self._auto_pipeline_active = False

    def cmd_auto_stop(self) -> dict:
        if not self._auto_pipeline_active:
            return {"ok": True, "msg": "流水线未在运行"}
        self._auto_pipeline_active = False
        self._auto_pipeline_step = "已停止"
        self.state = "IDLE"
        self.append_log("[Mock][流水线] 已停止", "info")
        return {"ok": True, "msg": "流水线已停止"}

    def _auto_pipeline_sim(self):
        """模拟流水线各阶段。"""
        try:
            steps = [
                ("YOLO目标检测", 3.0),
                ("Yaw对齐", 3.0),
                ("前进靠近", 3.0),
                ("armup抓取", 2.0),
                ("等待放下指令", 0.0),
            ]
            for step_name, wait_sec in steps:
                if not self._auto_pipeline_active:
                    return
                self._auto_pipeline_step = step_name
                self.append_log(f"[Mock][流水线] {step_name}...", "info")
                if wait_sec > 0:
                    for _ in range(int(wait_sec / 0.2)):
                        if not self._auto_pipeline_active:
                            return
                        time.sleep(0.2)
            # 完成后进入 MENU 状态
            if self._auto_pipeline_active:
                self.state = "MENU"
                self._auto_pipeline_active = False
                self.append_log("[Mock][流水线] 全部完成，等待放下指令", "info")
        except Exception as e:
            self._auto_pipeline_active = False
            self._auto_pipeline_step = f"异常: {e}"


# ======================================================================
# 后台状态模拟线程（每 0.2s 推进一次状态）
# ======================================================================
def state_simulator(mock: MockState) -> None:
    """模拟 WORKING 状态下检测变化。"""
    t = 0.0
    while True:
        time.sleep(0.2)
        t += 0.2

        if mock.state == "WORKING":
            # 模拟目标 u 从 0.2 → 0.5（对齐中），距离从 1.5m → 0.4m（接近中）
            phase = (t % 12.0) / 12.0
            if phase < 0.3:
                # 搜索阶段 — 无目标
                mock.target_u = None
                mock.bbox_max = None
                mock.distance = None
                mock.det_count = 0
            elif phase < 0.6:
                # 对齐阶段
                mock.target_u = 0.2 + (phase - 0.3) / 0.3 * 0.3
                mock.bbox_max = 0.15 + (phase - 0.3) / 0.3 * 0.08
                mock.distance = 1.5
                mock.det_count = 1
            else:
                # 接近阶段
                mock.target_u = 0.5 + math.sin(t * 2) * 0.02
                mock.bbox_max = 0.25 + (phase - 0.6) / 0.4 * 0.20
                mock.distance = max(0.35, 1.5 - (phase - 0.6) / 0.4 * 1.2)
                mock.det_count = 1
        elif mock.state == "IDLE":
            # 即使 IDLE 也显示一些偶发检测（模拟 YOLO 在跑）
            if int(t) % 3 == 0:
                mock.target_u = 0.4 + math.sin(t) * 0.1
                mock.bbox_max = 0.2
                mock.distance = 1.2
                mock.det_count = 1
            else:
                mock.target_u = None
                mock.bbox_max = None
                mock.distance = None
                mock.det_count = 0


# ======================================================================
# 动画测试图生成
# ======================================================================
def generate_test_frame(mock: MockState, mode: str, frame_idx: int) -> bytes:
    """生成测试图（彩条滚动 + 时间戳 + 状态文字）。"""
    w, h = 640, 480
    img = Image.new("RGB", (w, h), "#0F172A")
    draw = ImageDraw.Draw(img)

    # 滚动彩条
    colors = ["#0891B2", "#14B8A6", "#10B981", "#F59E0B", "#EF4444", "#3B82F6"]
    band_h = h // len(colors)
    offset = (frame_idx * 3) % band_h
    for i, c in enumerate(colors):
        y0 = i * band_h - offset
        draw.rectangle([0, y0, w, y0 + band_h + 2], fill=c)

    # 半透明覆盖黑层使文字清晰
    overlay = Image.new("RGBA", (w, h), (15, 23, 42, 140))
    img = Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB")
    draw = ImageDraw.Draw(img)

    # 文字：标题 + 状态
    try:
        # 尝试使用系统字体
        font_large = ImageFont.truetype("arial.ttf", 38)
        font_small = ImageFont.truetype("arial.ttf", 18)
        font_mono = ImageFont.truetype("consola.ttf", 14)
    except Exception:
        font_large = ImageFont.load_default()
        font_small = ImageFont.load_default()
        font_mono = ImageFont.load_default()

    tag = "DETECTION" if mode == "annotated" else "RAW STREAM"
    draw.text((20, 16), tag, font=font_small, fill="#5EEAD4")
    draw.text((20, 42), "G1 NavGrasp · Dev Preview", font=font_large, fill="white")

    # 状态信息
    info = [
        f"state       : {mock.state}",
        f"target      : {mock.target_class}",
        f"target_u    : {mock.target_u:.3f}" if mock.target_u is not None else "target_u    : —",
        f"distance    : {mock.distance:.2f} m" if mock.distance is not None else "distance    : —",
        f"det_count   : {mock.det_count}",
        f"fps (mock)  : {mock.fps:.1f}",
        f"frame       : #{frame_idx}",
        f"timestamp   : {time.strftime('%H:%M:%S')}",
    ]
    y = 160
    for line in info:
        draw.text((28, y), line, font=font_mono, fill="#CCFBF1")
        y += 22

    # 如果是 annotated 模式，画一个模拟的检测框
    if mode == "annotated" and mock.target_u is not None:
        cx = int(mock.target_u * w)
        cy = int(h * 0.6)
        box_w = int((mock.bbox_max or 0.2) * w)
        box_h = int((mock.bbox_max or 0.2) * h * 0.7)
        x1, y1 = cx - box_w // 2, cy - box_h // 2
        x2, y2 = cx + box_w // 2, cy + box_h // 2
        # 绿色检测框
        for i in range(3):
            draw.rectangle([x1 - i, y1 - i, x2 + i, y2 + i], outline="#10B981")
        # 中心十字（WORKING 状态）
        if mock.state == "WORKING":
            draw.line([(cx - 15, h // 2), (cx + 15, h // 2)], fill="#FBBF24", width=2)
            draw.line([(cx, h // 2 - 15), (cx, h // 2 + 15)], fill="#FBBF24", width=2)
        # 标签
        label = f"{mock.target_class} 95%"
        tw = 80
        draw.rectangle([x1, y1 - 22, x1 + tw, y1], fill="#10B981")
        draw.text((x1 + 4, y1 - 20), label, font=font_small, fill="white")

    # 底部提示条
    draw.rectangle([0, h - 30, w, h], fill="#0891B2")
    draw.text((20, h - 25), "Mock preview · No ROS2 required · python dev_server.py",
              font=font_small, fill="white")

    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=75)
    return buf.getvalue()


def mjpeg_generator(mock: MockState, mode: str):
    """MJPEG 流生成器。"""
    boundary = b"--frame"
    frame_idx = 0
    interval = 1.0 / 15  # 15 FPS
    while True:
        frame_idx += 1
        jpg = generate_test_frame(mock, mode, frame_idx)
        yield (
            boundary + b"\r\n"
            b"Content-Type: image/jpeg\r\n"
            b"Content-Length: " + str(len(jpg)).encode() + b"\r\n\r\n"
            + jpg + b"\r\n"
        )
        time.sleep(interval)


# ======================================================================
# Flask App
# ======================================================================
def create_app() -> Flask:
    # 前端目录 = 本文件所在目录
    frontend_dir = Path(__file__).resolve().parent
    if not (frontend_dir / "index.html").is_file():
        print(f"ERROR: 未找到 index.html，前端目录: {frontend_dir}", file=sys.stderr)
        sys.exit(1)

    mock = MockState()

    # 启动模拟后台
    sim_thread = threading.Thread(target=state_simulator, args=(mock,), daemon=True)
    sim_thread.start()

    app = Flask(__name__, static_folder=str(frontend_dir), static_url_path="/static")

    import logging
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    @app.route("/")
    def index():
        return send_from_directory(str(frontend_dir), "index.html")

    @app.route("/stream/raw")
    def stream_raw():
        return Response(mjpeg_generator(mock, "raw"),
                        mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/stream/detection")
    def stream_detection():
        return Response(mjpeg_generator(mock, "annotated"),
                        mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api/state")
    def api_state():
        since = int(request.args.get("since", 0))
        return jsonify(mock.snapshot(since))

    @app.route("/api/version")
    def api_version():
        # 版本由镜像 APP_VERSION 环境变量注入，本地裸跑没有则为 dev
        return jsonify({"version": os.environ.get("APP_VERSION") or "dev"})

    @app.route("/api/config", methods=["GET"])
    def api_config_get():
        return jsonify({
            "values": mock.get_config(),
            "schema": MockState.CONFIG_SCHEMA,
        })

    @app.route("/api/config", methods=["POST"])
    def api_config_set():
        data = request.get_json(force=True, silent=True) or {}
        result = mock.set_config(data)
        return jsonify({"ok": True, **result})

    def _cmd_wrap(fn):
        try:
            fn()
            return jsonify({"ok": True})
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/cmd/manual", methods=["POST"])
    def cmd_manual():
        data = request.get_json(force=True, silent=True) or {}
        return _cmd_wrap(lambda: mock.cmd_manual(
            float(data.get("vx", 0)),
            float(data.get("vy", 0)),
            float(data.get("vyaw", 0)),
        ))

    @app.route("/api/cmd/stop", methods=["POST"])
    def cmd_stop():
        return _cmd_wrap(mock.cmd_stop)

    @app.route("/api/cmd/search", methods=["POST"])
    def cmd_search():
        return _cmd_wrap(mock.cmd_search)

    @app.route("/api/cmd/grab", methods=["POST"])
    def cmd_grab():
        return _cmd_wrap(mock.cmd_grab)

    @app.route("/api/cmd/putdown", methods=["POST"])
    def cmd_putdown():
        return _cmd_wrap(mock.cmd_put_down)

    @app.route("/api/cmd/turn_putdown", methods=["POST"])
    def cmd_turn_putdown():
        return _cmd_wrap(mock.cmd_turn_put_down)

    @app.route("/api/cmd/left_putdown", methods=["POST"])
    def cmd_left_putdown():
        return _cmd_wrap(mock.cmd_left_put_down)

    @app.route("/api/cmd/squat", methods=["POST"])
    def cmd_squat():
        return _cmd_wrap(mock.cmd_squat)

    @app.route("/api/cmd/stand_up", methods=["POST"])
    def cmd_stand_up():
        return _cmd_wrap(mock.cmd_stand_up)

    @app.route("/api/cmd/auto_execute", methods=["POST"])
    def cmd_auto_execute():
        res = mock.cmd_auto_execute()
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/cmd/auto_full", methods=["POST"])
    def cmd_auto_full():
        res = mock.cmd_auto_full()
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/cmd/auto_stop", methods=["POST"])
    def cmd_auto_stop():
        res = mock.cmd_auto_stop()
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/cmd/auto_status", methods=["GET"])
    def cmd_auto_status():
        return jsonify({
            "active": mock._auto_pipeline_active,
            "step": mock._auto_pipeline_step,
        })

    # ---- 上肢调试 mock 路由 ----
    @app.route("/api/arm_debug/start", methods=["POST"])
    def api_arm_debug_start():
        mock._arm_debug_running = True
        return jsonify({"ok": True, "msg": "调试进程已启动 (mock)", "running": True})

    @app.route("/api/arm_debug/stop", methods=["POST"])
    def api_arm_debug_stop():
        mock._arm_debug_running = False
        return jsonify({"ok": True, "msg": "调试进程已停止 (mock)", "running": False})

    @app.route("/api/arm_debug/send", methods=["POST"])
    def api_arm_debug_send():
        data = request.get_json(force=True, silent=True) or {}
        angles = data.get("angles", [])
        return jsonify({"ok": True, "msg": f"指令已发送 (mock, {len(angles)} angles)"})

    @app.route("/api/arm_debug/status", methods=["GET"])
    def api_arm_debug_status():
        return jsonify({"running": mock._arm_debug_running, "pid": 12345 if mock._arm_debug_running else None})

    @app.route("/api/arm_debug/presets", methods=["GET"])
    def api_arm_debug_presets():
        presets = [
            {"key": "reach_forward", "name": "伸手接近", "angles": [-0.5,0.6,-0.25,-0.45,-1.2,-0.5,-0.6,0.25,-0.45,1.2,0.0,0.0,0.0]},
            {"key": "arms_up",       "name": "抬起目标", "angles": [-0.7,0.7,0.0,0.5,-0.8,-0.7,-0.7,0.0,0.5,0.8,0.0,0.0,0.0]},
            {"key": "pray",          "name": "夹紧保持", "angles": [-0.7,-0.65,0.23,0.0,1.2,-0.7,0.65,-0.23,0.0,-1.2,0.0,0.0,0.0]},
            {"key": "wave",          "name": "伸展下放", "angles": [-0.6,-0.58,0.2,0.05,1.2,-0.6,0.58,-0.2,0.05,-1.2,0.0,0.0,0.0]},
            {"key": "wave_body",     "name": "自然下垂", "angles": [-0.7,0.7,0.0,0.6,-0.8,-0.7,-0.7,0.0,0.6,0.8,0.0,0.0,0.0]},
            {"key": "leg_squat",     "name": "蹲下姿态", "angles": [0.5,0.1,0.0,-1.0,0.3,0.0, 0.5,-0.1,0.0,-1.0,0.3,0.0, 0.0, 0,0,0,0,0, 0,0,0,0,0]},
            {"key": "leg_stand",     "name": "站立姿态", "angles": [0,0,0,0,0,0, 0,0,0,0,0,0, 0.0, 0,0,0,0,0, 0,0,0,0,0]},
        ]
        return jsonify({"ok": True, "presets": presets})

    # ---- 姿态序列 mock 路由 ----
    @app.route("/api/arm_poses", methods=["GET"])
    def api_arm_poses_get():
        return jsonify(mock._arm_poses_data)

    @app.route("/api/arm_poses", methods=["POST"])
    def api_arm_poses_set():
        data = request.get_json(force=True, silent=True) or {}
        mock._arm_poses_data = data
        return jsonify({"ok": True})

    @app.route("/api/arm_poses/run/<sequence_name>", methods=["POST"])
    def api_arm_poses_run(sequence_name):
        if mock._arm_seq_running:
            return jsonify({"ok": False, "error": f"序列 {mock._arm_seq_name} 正在执行中"}), 400
        mock._arm_seq_running = True
        mock._arm_seq_name = sequence_name
        mock.append_log(f"[Mock] 执行 {sequence_name} 序列", "info")
        def _finish():
            mock._arm_seq_running = False
            mock.append_log(f"[Mock] {sequence_name} 序列完成", "info")
            mock._arm_seq_name = None
        threading.Timer(4.0, _finish).start()
        return jsonify({"ok": True, "msg": f"{sequence_name} 已启动 (mock)"})

    @app.route("/api/arm_poses/run/status", methods=["GET"])
    def api_arm_poses_run_status():
        return jsonify({"running": mock._arm_seq_running, "script": mock._arm_seq_name})

    # ---- 相机驱动 mock 路由 ----
    @app.route("/api/camera/start", methods=["POST"])
    def api_camera_start():
        res = mock.camera_start()
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/camera/stop", methods=["POST"])
    def api_camera_stop():
        res = mock.camera_stop()
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/camera/status", methods=["GET"])
    def api_camera_status():
        return jsonify({**mock.camera_status(), "logs": mock.camera_recent_logs(80)})

    @app.route("/api/camera/params", methods=["POST"])
    def api_camera_params():
        data = request.get_json(force=True, silent=True) or {}
        return jsonify(mock.camera_set_params(data))

    # ---- 通用进程路由（camera / yolo / rgbd）----
    @app.route("/api/process/<name>/start", methods=["POST"])
    def api_proc_start(name):
        res = mock.process_start(name)
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/process/<name>/stop", methods=["POST"])
    def api_proc_stop(name):
        res = mock.process_stop(name)
        return jsonify(res), 200 if res.get("ok") else 400

    @app.route("/api/process/<name>/status", methods=["GET"])
    def api_proc_status(name):
        if name not in mock._processes:
            return jsonify({"ok": False, "error": f"unknown process: {name}"}), 404
        return jsonify({**mock.process_status(name), "logs": mock.process_recent_logs(name, 80)})

    @app.route("/api/process/<name>/params", methods=["POST"])
    def api_proc_params(name):
        data = request.get_json(force=True, silent=True) or {}
        return jsonify(mock.process_set_params(name, data))

    # ---- 系统环境自动检测 mock ----
    @app.route("/api/env/detect", methods=["GET"])
    def api_env_detect():
        return jsonify({
            "network_interface": "eth0",
            "cyclonedds_home": "/home/zut_robot/unitree_ros2/cyclonedds_ws/install/cyclonedds",
            "sdk_python_path": "/home/zut_robot/unitree_sdk2_python",
            "arm_script_dir": "/home/zut_robot/manact_ws/src/g1_yolo_nav_py/arm",
            "python_executable": "/home/zut_robot/g1act_venv/bin/python",
            "virtual_env": "/home/zut_robot/g1act_venv",
        })

    # ---- 动作模仿 mock ----
    mock._mimic_running = False
    mock._mimic_start_time = 0
    mock._mimic_frames = [
        {"name": "抬起",     "image": "demo/frame_001.jpg"},
        {"name": "伸手接近", "image": "demo/frame_002.jpg"},
        {"name": "伸展下放", "image": "demo/frame_003.jpg"},
        {"name": "自然下垂", "image": "demo/frame_004.jpg"},
    ]

    @app.route("/api/mimic/list", methods=["GET"])
    def api_mimic_list():
        return jsonify({"motions": [
            {"file": "demo.json", "name": "多姿态展示演示", "frames": 4, "transition_time": 2.0, "loop": False},
        ]})

    @app.route("/api/mimic/start/<path:filename>", methods=["POST"])
    def api_mimic_start(filename):
        if mock._mimic_running:
            return jsonify({"ok": False, "error": "动作模仿正在执行中"}), 400
        import time as _t
        mock._mimic_running = True
        mock._mimic_start_time = _t.time()
        return jsonify({"ok": True, "msg": f"动作模仿已启动: {filename}"})

    @app.route("/api/mimic/stop", methods=["POST"])
    def api_mimic_stop():
        mock._mimic_running = False
        return jsonify({"ok": True})

    @app.route("/api/mimic/status", methods=["GET"])
    def api_mimic_status():
        if not mock._mimic_running:
            return jsonify({"running": False})
        import time as _t
        elapsed = _t.time() - mock._mimic_start_time
        total_time = 16.0  # 4 frames × (2s hold + 2s transition)
        total_progress = min(elapsed / total_time * 100, 100.0)
        frame_idx = min(int(elapsed / 4.0), 3)
        if total_progress >= 100:
            mock._mimic_running = False
            return jsonify({"running": False})
        frame = mock._mimic_frames[frame_idx]
        return jsonify({
            "running": True,
            "current_frame": frame_idx,
            "total_frames": 4,
            "progress": round((elapsed % 4.0) / 4.0 * 100, 1),
            "total_progress": round(total_progress, 1),
            "current_image": frame["image"],
            "current_name": frame["name"],
            "elapsed": round(elapsed, 1),
            "total_time": round(total_time, 1),
        })

    @app.route("/api/mimic/image/<path:img_path>", methods=["GET"])
    def api_mimic_image(img_path):
        """提供动作数据中的参考图片（mock：从 config/motion_data/ 目录读取）。"""
        # 从 g1_yolo_nav_py/config/motion_data/ 查找
        config_dir = Path(__file__).resolve().parent.parent / "g1_yolo_nav_py" / "config" / "motion_data"
        full_path = config_dir / img_path
        if full_path.is_file():
            return send_from_directory(str(full_path.parent), full_path.name)
        return "", 404

    # ---- TTS 语音播报 mock ----
    mock._tts_running = False

    @app.route("/api/tts/speak", methods=["POST"])
    def api_tts_speak():
        data = request.get_json(force=True, silent=True) or {}
        text = data.get("text", "").strip()
        if not text:
            return jsonify({"ok": False, "error": "文字不能为空"}), 400
        mock._tts_running = True
        print(f"  [TTS mock] 播报: {text}")
        return jsonify({"ok": True, "text": text})

    @app.route("/api/tts/stop", methods=["POST"])
    def api_tts_stop():
        mock._tts_running = False
        return jsonify({"ok": True})

    @app.route("/api/tts/status", methods=["GET"])
    def api_tts_status():
        return jsonify({"running": mock._tts_running})

    return app


# ======================================================================
# 主入口
# ======================================================================
def main():
    host = os.environ.get("DEV_HOST", "0.0.0.0")
    port = int(os.environ.get("DEV_PORT", "8080"))

    print("=" * 60)
    print("  G1 NavGrasp · 本地开发预览服务器")
    print("=" * 60)
    print(f"  前端目录: {Path(__file__).resolve().parent}")
    print(f"  访问地址: http://localhost:{port}")
    print(f"  网络地址: http://<your-ip>:{port}")
    print("  后端模式: Mock（无需 ROS2）")
    print("")
    print("  修改前端文件后刷新浏览器即可看到变化")
    print("  按 Ctrl+C 退出")
    print("=" * 60)

    app = create_app()
    try:
        app.run(host=host, port=port, threaded=True, debug=False, use_reloader=False)
    except KeyboardInterrupt:
        print("\n  已退出")


if __name__ == "__main__":
    main()

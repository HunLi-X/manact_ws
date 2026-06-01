#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 人形机器人动作模仿
=====================
基于 arm_multi_pose_demo.py 扩展，支持从 JSON 数据文件加载上肢 13 个电机姿态序列，
在姿态之间平滑切换，同时输出当前帧索引供前端同步播放图片流。

核心功能：
    1. 从 JSON 文件加载动作数据（多组姿态 + 图片路径 + 保持时间）
    2. 在姿态之间平滑插值过渡
    3. 通过 DDS 控制机器人上肢执行动作
    4. 通过 HTTP API 向前端同步当前帧状态（当前帧索引、进度、图片路径）
    5. 通过 stdin 行协议支持父进程控制（停止、查询状态）

动作数据文件格式（motion_data/*.json）：
    {
      "name": "挥手动作",
      "frames": [
        {
          "image": "motion_data/wave/frame_001.jpg",
          "angles": [-0.5, 0.6, -0.25, -0.45, -1.2, -0.5, -0.6, 0.25, -0.45, 1.2, 0.0, 0.0, 0.0],
          "hold": 2.0
        },
        ...
      ],
      "transition_time": 1.5,
      "loop": false
    }

运行方式：
    python3 arm_motion_mimic.py motion_data.json           # 自动检测网络接口
    python3 arm_motion_mimic.py motion_data.json eth0       # 指定网络接口

依赖：
    pip install unitree_sdk2py numpy
"""

import json
import math
import time
import sys
import os
import threading
from pathlib import Path
from typing import List, Optional, Dict, Any

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from arm_common import (
    BaseArmController, build_timeline, ARM_JOINTS, JOINT_LIMITS,
    G1JointIndex,
)


# ======================================================================
# 动作数据加载与验证
# ======================================================================
def load_motion_data(path: str) -> Dict[str, Any]:
    """加载动作数据文件。

    Args:
        path: JSON 文件路径
    Returns:
        解析后的动作数据字典
    Raises:
        FileNotFoundError: 文件不存在
        ValueError: 数据格式不合法
    """
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"动作数据文件不存在: {path}")

    with open(p, "r", encoding="utf-8") as f:
        data = json.load(f)

    # 基本验证
    if "frames" not in data or not isinstance(data["frames"], list):
        raise ValueError("动作数据必须包含 'frames' 数组")
    if len(data["frames"]) == 0:
        raise ValueError("frames 数组不能为空")

    for i, frame in enumerate(data["frames"]):
        if "angles" not in frame:
            raise ValueError(f"第 {i+1} 帧缺少 'angles' 字段")
        angles = frame["angles"]
        if not isinstance(angles, list) or len(angles) != 13:
            raise ValueError(
                f"第 {i+1} 帧 angles 必须是 13 个元素的数组（上肢13个电机），"
                f"当前长度: {len(angles)}"
            )

        # 角度限位检查
        for j, (angle, joint_idx) in enumerate(zip(angles, ARM_JOINTS)):
            lo, hi = JOINT_LIMITS.get(joint_idx, (-math.pi, math.pi))
            if angle < lo or angle > hi:
                print(
                    f"  [警告] 第 {i+1} 帧第 {j+1} 个电机角度 {angle:.3f} "
                    f"超出限位 [{lo:.1f}, {hi:.1f}]，将被裁剪"
                )

        # 默认保持时间
        if "hold" not in frame:
            frame["hold"] = 2.0

        # 默认图片路径
        if "image" not in frame:
            frame["image"] = ""

    # 默认过渡时间
    data.setdefault("transition_time", 2.0)
    data.setdefault("loop", False)
    data.setdefault("name", p.stem)

    return data


def motion_data_to_poses(data: Dict[str, Any]) -> list:
    """将动作数据转换为 BaseArmController 所需的 poses 列表格式。

    Args:
        data: 动作数据字典
    Returns:
        [(名称, 角度列表, 保持时间), ...]
    """
    poses = []
    for i, frame in enumerate(data["frames"]):
        name = frame.get("name", f"帧{i+1}")
        angles = list(frame["angles"])
        hold = float(frame.get("hold", 2.0))
        poses.append((name, angles, hold))
    return poses


# ======================================================================
# 动作模仿控制器
# ======================================================================
class MotionMimicController(BaseArmController):
    """G1 动作模仿控制器。

    在 BaseArmController 基础上增加：
    - 当前帧索引追踪
    - 帧状态 HTTP API
    - 循环执行支持
    - stdin 行协议控制
    """

    def __init__(self, poses: list, motion_data: Dict[str, Any],
                 transition_time: float = 3.0,
                 kp: float = 60.0, kd: float = 1.5) -> None:
        self.motion_data = motion_data
        self.current_frame_idx = 0
        self._frame_lock = threading.Lock()
        self._progress = 0.0
        self._running_event = threading.Event()
        self._stop_requested = False
        self._loop = motion_data.get("loop", False)

        super().__init__(poses, transition_time, kp, kd)

    def _build_timeline(self):
        """构建阶段时间表。"""
        self.timeline, self.total_time = build_timeline(
            self.poses, self.transition_time,
            include_init_zero=True, include_final_zero=True, include_release=True,
        )

    def _do_control_step(self) -> None:
        """重写控制步骤以追踪当前帧索引。"""
        with self._state_lock:
            if self.low_state is None:
                return

        self.time += self.control_dt

        if self.time >= self.total_time:
            self._on_complete()
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self.pub.Write(self.low_cmd)
            return

        for t_start, t_end, ptype, pdata in self.timeline:
            if t_start <= self.time < t_end:
                ratio = np.clip((self.time - t_start) / (t_end - t_start), 0.0, 1.0)
                current = self._get_current_joint_angles()

                if ptype == "init_zero":
                    target = [(1.0 - ratio) * c for c in current]
                    self._send_joint_cmd(target)
                    self._update_frame(0, ratio)

                elif ptype == "transition":
                    name, target_angles = pdata
                    target = [ratio * t + (1.0 - ratio) * c
                              for t, c in zip(target_angles, current)]
                    self._send_joint_cmd(target)
                    # 找到当前姿态索引
                    idx = self._find_pose_index(name)
                    if abs(self.time - t_start) < self.control_dt * 1.5:
                        self._update_frame(idx, 0.0)
                        self._log_pose(name)
                        # 输出帧信息供前端使用
                        self._print_frame_info(idx)

                elif ptype == "hold":
                    name, target_angles = pdata
                    self._send_joint_cmd(target_angles)
                    idx = self._find_pose_index(name)
                    self._update_frame(idx, ratio)

                elif ptype == "final_zero":
                    target = [(1.0 - ratio) * c for c in current]
                    self._send_joint_cmd(target)
                    if abs(self.time - t_start) < self.control_dt * 1.5:
                        print("\n  [归零]")

                elif ptype == "release":
                    enable = 1.0 - ratio
                    self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q = enable
                    self._send_joint_cmd(current, enable_sdk=False)
                    if abs(self.time - t_start) < self.control_dt * 1.5:
                        print("\n  [释放 arm_sdk]")

                break

        # 更新总进度
        self._progress = min(
            self.time / self.total_time * 100, 100.0
        ) if self.total_time > 0 else 0

        self.low_cmd.crc = self.crc.Crc(self.low_cmd)
        self.pub.Write(self.low_cmd)

    def _find_pose_index(self, name: str) -> int:
        """根据姿态名称查找索引。"""
        for i, (n, _, _) in enumerate(self.poses):
            if n == name:
                return i
        return self.current_frame_idx

    def _update_frame(self, idx: int, sub_progress: float) -> None:
        """更新当前帧索引和子进度。"""
        with self._frame_lock:
            self.current_frame_idx = idx
            self._progress = sub_progress

    def _print_frame_info(self, idx: int) -> None:
        """打印当前帧信息。"""
        frames = self.motion_data.get("frames", [])
        if 0 <= idx < len(frames):
            frame = frames[idx]
            image = frame.get("image", "")
            if image:
                print(f"  [帧{idx+1}] 图片: {image}")

    def _log_pose(self, name):
        """打印姿态切换信息。"""
        print(f"\n  >>> {name}")

    def _on_complete(self):
        """执行完毕，如需循环则重新开始。"""
        if self._loop and not self._stop_requested:
            print("\n  [循环] 重新开始动作序列...")
            self.time = 0.0
            return
        self.done = True
        self.low_cmd.motor_cmd[G1JointIndex.kNotUsedJoint].q = 0

    def request_stop(self):
        """请求停止（安全归零后停止）。"""
        self._stop_requested = True
        self._loop = False

    def get_status(self) -> Dict[str, Any]:
        """获取当前执行状态（供 HTTP API 使用）。"""
        with self._frame_lock:
            idx = self.current_frame_idx
            progress = self._progress
        frames = self.motion_data.get("frames", [])
        current_frame = frames[idx] if 0 <= idx < len(frames) else None
        total_frames = len(frames)
        return {
            "running": not self.done,
            "current_frame": idx,
            "total_frames": total_frames,
            "progress": round(progress, 1),
            "total_progress": round(
                min(self.time / self.total_time * 100, 100.0), 1
            ) if self.total_time > 0 else 0,
            "current_image": current_frame.get("image", "") if current_frame else "",
            "current_angles": current_frame.get("angles", []) if current_frame else [],
            "current_name": (
                current_frame.get("name", f"帧{idx+1}") if current_frame else ""
            ),
            "elapsed": round(self.time, 1),
            "total_time": round(self.total_time, 1),
        }


# ======================================================================
# HTTP 状态服务（轻量级，供前端轮询帧状态）
# ======================================================================
def start_status_server(controller: MotionMimicController, port: int = 8765):
    """启动一个轻量级 HTTP 服务，供前端轮询当前帧状态。

    API 端点：
        GET  /api/motion/status  — 返回当前帧状态 JSON
        GET  /api/motion/stop    — 请求停止

    Args:
        controller: MotionMimicController 实例
        port: 监听端口
    """
    try:
        from http.server import HTTPServer, BaseHTTPRequestHandler
        import urllib.parse
    except ImportError:
        print("  [警告] 无法启动状态 HTTP 服务（缺少 http.server）")
        return

    class StatusHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            path = urllib.parse.urlparse(self.path).path
            if path == "/api/motion/status":
                status = controller.get_status()
                body = json.dumps(status, ensure_ascii=False).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/motion/stop":
                controller.request_stop()
                body = json.dumps(
                    {"ok": True, "msg": "停止请求已发送"}
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, format, *args):
            pass  # 静默日志

    server = HTTPServer(("0.0.0.0", port), StatusHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    print(
        f"  [状态服务] HTTP 状态接口已启动: "
        f"http://0.0.0.0:{port}/api/motion/status"
    )
    return server


# ======================================================================
# stdin 行协议（供父进程 web_panel.py 控制）
# ======================================================================
def _stdin_reader(controller: MotionMimicController):
    """在后台线程中读取 stdin 命令。

    支持的命令（每行一个 JSON）：
        {"stop": true}        — 请求停止
        {"get_status": true}  — 向 stdout 输出当前状态 JSON
    """
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue

            if msg.get("stop"):
                controller.request_stop()
                print(json.dumps({"stopped": True}), flush=True)
                return

            if msg.get("get_status"):
                status = controller.get_status()
                print(json.dumps(status, ensure_ascii=False), flush=True)
    except (EOFError, KeyboardInterrupt):
        pass


# ======================================================================
# 主入口
# ======================================================================
def main():
    if len(sys.argv) < 2:
        print(
            "用法: python3 arm_motion_mimic.py <motion_data.json> "
            "[network_interface] [--loop] [--status-port 8765]"
        )
        print()
        print("动作数据文件格式:")
        print(json.dumps({
            "name": "挥手动作",
            "frames": [
                {
                    "image": "motion_data/wave/frame_001.jpg",
                    "angles": [0] * 13,
                    "hold": 2.0,
                    "name": "起始",
                },
                {
                    "image": "motion_data/wave/frame_002.jpg",
                    "angles": [0] * 13,
                    "hold": 2.0,
                    "name": "挥手",
                },
            ],
            "transition_time": 2.0,
            "loop": False,
        }, ensure_ascii=False, indent=2))
        sys.exit(1)

    data_path = sys.argv[1]
    iface = None
    loop = False
    status_port = 8765

    # 解析参数
    args = sys.argv[2:]
    i = 0
    while i < len(args):
        if args[i] == "--loop":
            loop = True
        elif args[i] == "--status-port" and i + 1 < len(args):
            status_port = int(args[i + 1])
            i += 1
        elif args[i].startswith("-"):
            print(f"未知参数: {args[i]}")
            sys.exit(1)
        else:
            iface = args[i]
        i += 1

    # 加载动作数据
    print(f"加载动作数据: {data_path}")
    try:
        motion_data = load_motion_data(data_path)
    except (FileNotFoundError, ValueError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        sys.exit(1)

    if loop:
        motion_data["loop"] = True

    n_frames = len(motion_data["frames"])
    transition_time = float(motion_data.get("transition_time", 2.0))
    print(f"  动作名称: {motion_data.get('name', '未命名')}")
    print(f"  帧数: {n_frames}")
    print(f"  过渡时间: {transition_time}s")
    print(f"  循环: {'是' if motion_data.get('loop') else '否'}")
    for i, frame in enumerate(motion_data["frames"]):
        img = frame.get("image", "")
        name = frame.get("name", f"帧{i+1}")
        hold = frame.get("hold", 2.0)
        print(f"    帧{i+1}: {name} (保持{hold}s) {f'图片:{img}' if img else ''}")

    # 转换为 poses 格式
    poses = motion_data_to_poses(motion_data)

    # 交互模式：如果 stdin 连接到终端则等待 Enter，否则直接启动
    if sys.stdin.isatty():
        input("按 Enter 继续启动机器人...")

    # DDS 初始化
    if iface:
        ChannelFactoryInitialize(0, iface)
    else:
        ChannelFactoryInitialize(0)

    # 创建控制器
    ctrl = MotionMimicController(
        poses, motion_data, transition_time=transition_time
    )
    ctrl.Init()
    ctrl.Start()

    # 启动状态 HTTP 服务
    status_server = start_status_server(ctrl, status_port)

    # 启动 stdin 读取线程（非交互模式由父进程控制）
    if not sys.stdin.isatty():
        stdin_thread = threading.Thread(
            target=_stdin_reader, args=(ctrl,), daemon=True
        )
        stdin_thread.start()

    # 主循环：显示进度
    start = time.time()
    while True:
        time.sleep(0.5)
        status = ctrl.get_status()
        total_progress = status["total_progress"]
        elapsed = time.time() - start
        frame_info = f"帧{status['current_frame']+1}/{status['total_frames']}"
        image_info = (
            f" 图片:{status['current_image']}"
            if status["current_image"] else ""
        )
        print(
            f"\r  进度: {total_progress:5.1f}%  {frame_info}  "
            f"({elapsed:.0f}s/{status['total_time']:.0f}s){image_info}",
            end="", flush=True,
        )

        if ctrl.done:
            total = time.time() - start
            print(
                f"\r  进度: 100.0%  完成  "
                f"({total:.0f}s/{ctrl.total_time:.0f}s)"
            )
            print("\n  Done!")
            break

    # 关闭状态服务
    if status_server:
        status_server.shutdown()


if __name__ == '__main__':
    main()

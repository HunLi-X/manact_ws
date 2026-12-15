#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 NavGrasp Web 控制面板 (Flask + MJPEG)
==========================================
基于 Flask 的 Web 前端，替代 tkinter 版 control_panel.py。

架构：
    ROS2 Node (rclpy.spin in thread)
        ↓ 订阅相机 / 检测
        ↓ 缓存最新帧 + 状态
    Flask App (main thread)
        ├── GET  /                       → 返回 HTML 页面
        ├── GET  /stream/raw             → MJPEG 原始图像流
        ├── GET  /stream/detection       → MJPEG 检测标注流
        ├── GET  /api/state              → JSON 当前状态（轮询）
        ├── POST /api/cmd/manual         → 手动运动（vx, vy, vyaw）
        ├── POST /api/cmd/stop           → 停止
        ├── POST /api/cmd/search         → 搜索目标
        ├── POST /api/cmd/grab           → 抓取
        ├── POST /api/cmd/putdown        → 放下
        ├── POST /api/cmd/turn_putdown   → 右转放下
        └── POST /api/cmd/left_putdown   → 左移放下

运行：
    ros2 run g1_yolo_nav_py web_panel
    # 浏览器访问 http://<机器人IP>:8080

依赖：
    pip install flask
"""

import os
import sys
import time
import signal
import shutil
import threading
import subprocess
import json
from pathlib import Path
from collections import deque
from typing import Optional, List

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose, BoundingBox2D
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory

try:
    from flask import Flask, Response, request, jsonify, send_from_directory
except ImportError:
    print("ERROR: Flask 未安装。请运行: pip install flask", file=sys.stderr)
    sys.exit(1)

# 不导入 unitree_sdk2py（避免 DDS 冲突），所有运动通过 SportClient
from g1_yolo_nav_py._grasp_state import GraspStateMachineMixin, GraspState
from g1_yolo_nav_py._dds_compat import get_venv_python, build_isolated_env
from g1_yolo_nav_py._vis_utils import draw_detections_on_frame

# 上肢调试：关节数常量（与 arm/arm_common.py 的 ARM_JOINTS 长度一致）
_ARM_JOINT_COUNT = 23  # 左腿6 + 右腿6 + 腰1 + 左臂5 + 右臂5 (23 DoF G1)


# ======================================================================
# 前端目录解析
# ======================================================================
def _resolve_frontend_dir() -> Path:
    """按优先级查找 web_frontend/ 目录：

    1. 环境变量 G1_WEB_FRONTEND_DIR（开发/手动覆盖）
    2. 安装目录：share/g1_yolo_nav_py/web_frontend/（colcon install 后）
    3. 开发源码树：src/web_frontend/（相对当前文件向上查找）

    Returns:
        web_frontend 目录的绝对路径。

    Raises:
        FileNotFoundError: 所有候选位置都没找到。
    """
    candidates = []

    env_dir = os.environ.get("G1_WEB_FRONTEND_DIR")
    if env_dir:
        candidates.append(Path(env_dir))

    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("g1_yolo_nav_py"))
        candidates.append(share / "web_frontend")
    except Exception:
        pass

    # 开发模式：从 src/g1_yolo_nav_py/g1_yolo_nav_py/web_panel.py 向上找 src/web_frontend
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / "web_frontend"
        if candidate.is_dir():
            candidates.append(candidate)
            break
        if parent.name == "src":
            candidates.append(parent / "web_frontend")
            break

    for c in candidates:
        if c and c.is_dir() and (c / "index.html").is_file():
            return c

    raise FileNotFoundError(
        f"未找到 web_frontend 目录。已查找: {[str(c) for c in candidates]}\n"
        f"请检查：1) colcon build 已完成  2) src/web_frontend/ 存在"
    )




# ======================================================================
# 通用进程启动器（相机 / YOLO / RGBD 复用同一套逻辑）
# ======================================================================
class ProcessLauncher:
    """通过 subprocess 管理 ROS2 节点 / launch 进程。

    支持两种命令模式：
        - mode='launch': ros2 launch <pkg> <launch_file> k1:=v1 k2:=v2 ...
        - mode='run':    ros2 run    <pkg> <executable> --ros-args -p k1:=v1 -p k2:=v2 ...

    特性：
        - 子进程在独立 process group（preexec_fn=os.setsid），便于完整 kill
        - 输出实时收集到环形缓冲（最近 200 行），供 status API 暴露
        - 重复 start 是幂等的（已运行则直接返回）
        - stop 先 SIGINT，超时后 SIGKILL
    """

    def __init__(
        self,
        name: str,                       # 显示名称，例如 "相机" / "YOLO" / "RGBD"
        mode: str = "launch",            # 'launch' or 'run'
        pkg: str = "",
        target: str = "",                # launch 文件名 或 可执行节点名
        params: Optional[dict] = None,
        log_callback=None,
    ):
        assert mode in ("launch", "run"), "mode must be 'launch' or 'run'"
        self._name = name
        self._mode = mode
        self._pkg = pkg
        self._target = target
        self._params: dict = dict(params or {})

        self._proc: Optional[subprocess.Popen] = None
        self._start_time: float = 0.0
        self._lock = threading.Lock()
        self._log_lines = deque(maxlen=200)
        self._log_thread: Optional[threading.Thread] = None
        self._on_log = log_callback or (lambda msg, level="info": None)

    # ---- 配置 ----
    def get_params(self) -> dict:
        return dict(self._params)

    def set_param(self, key: str, value) -> None:
        if not key:
            return
        self._params[key] = str(value)

    def set_params(self, params: dict) -> None:
        for k, v in (params or {}).items():
            self.set_param(k, v)

    def set_target(self, pkg: str = "", target: str = "") -> None:
        if pkg:
            self._pkg = pkg
        if target:
            self._target = target

    # ---- 状态 ----
    def is_running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def status(self) -> dict:
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            pid = self._proc.pid if (self._proc and running) else None
            uptime = (time.time() - self._start_time) if running else 0.0
            return {
                "name": self._name,
                "mode": self._mode,
                "pkg": self._pkg,
                "target": self._target,
                "running": running,
                "pid": pid,
                "uptime": round(uptime, 1),
                "params": dict(self._params),
            }

    def recent_logs(self, n: int = 50) -> List[str]:
        with self._lock:
            return list(self._log_lines)[-n:]

    # ---- 命令构建 ----
    def build_command(self) -> List[str]:
        if self._mode == "launch":
            cmd = ["ros2", "launch", self._pkg, self._target]
            for k, v in self._params.items():
                cmd.append(f"{k}:={v}")
        else:  # run
            cmd = ["ros2", "run", self._pkg, self._target]
            if self._params:
                cmd.append("--ros-args")
                for k, v in self._params.items():
                    cmd.extend(["-p", f"{k}:={v}"])
        return cmd

    # ---- 启动 / 停止 ----
    def start(self) -> dict:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return {"ok": True, "msg": f"已在运行 (pid={self._proc.pid})", "running": True}

            if shutil.which("ros2") is None:
                msg = "找不到 ros2 命令，请确认已 source ROS2 setup.bash"
                self._on_log(f"[{self._name}] {msg}", "error")
                return {"ok": False, "error": msg}

            cmd = self.build_command()
            self._on_log(f"[{self._name}] 启动: {' '.join(cmd)}", "info")
            try:
                preexec = os.setsid if hasattr(os, "setsid") else None
                self._proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    bufsize=1,
                    universal_newlines=True,
                    preexec_fn=preexec,
                )
                self._start_time = time.time()
                self._log_lines.clear()
            except Exception as e:
                self._proc = None
                self._on_log(f"[{self._name}] 启动失败: {e}", "error")
                return {"ok": False, "error": str(e)}

            self._log_thread = threading.Thread(
                target=self._read_output, args=(self._proc,), daemon=True,
            )
            self._log_thread.start()
            return {"ok": True, "msg": f"已启动 (pid={self._proc.pid})", "running": True}

    def stop(self, timeout: float = 5.0) -> dict:
        with self._lock:
            if self._proc is None or self._proc.poll() is not None:
                self._proc = None
                return {"ok": True, "msg": "未在运行", "running": False}
            proc = self._proc

        self._on_log(f"[{self._name}] 正在停止 (pid={proc.pid}) ...", "info")
        try:
            if hasattr(os, "killpg"):
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            else:
                proc.terminate()
        except (ProcessLookupError, OSError) as e:
            self._on_log(f"[{self._name}] 终止信号失败: {e}", "warn")

        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self._on_log(f"[{self._name}] SIGINT 超时，发送 SIGKILL", "warn")
            try:
                if hasattr(os, "killpg"):
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                else:
                    proc.kill()
                proc.wait(timeout=2.0)
            except Exception as e:
                self._on_log(f"[{self._name}] 强制终止失败: {e}", "error")

        with self._lock:
            self._proc = None
        self._on_log(f"[{self._name}] 已停止", "info")
        return {"ok": True, "msg": "已停止", "running": False}

    def _read_output(self, proc: subprocess.Popen) -> None:
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                line = line.rstrip()
                with self._lock:
                    self._log_lines.append(line)
        except Exception:
            pass
        finally:
            try:
                proc.stdout.close()
            except Exception:
                pass


# 兼容性别名（旧代码引用 CameraLauncher 仍可用）
CameraLauncher = ProcessLauncher




# ======================================================================
# ROS2 节点 + Flask 后端
# ======================================================================
class WebPanelNode(Node, GraspStateMachineMixin):
    """G1 Web 控制面板节点。"""

    def __init__(self) -> None:
        Node.__init__(self, "g1_web_panel_node")

        self.declare_parameter("image_topic", "/D455_1/color/image_raw")
        self.declare_parameter("http_host", "0.0.0.0")
        self.declare_parameter("http_port", 8080)
        self.declare_parameter("stream_width", 640)
        self.declare_parameter("stream_height", 480)
        self.declare_parameter("stream_quality", 70)  # JPEG 质量 1-100
        self.declare_parameter("stream_fps", 15.0)
        self.declare_parameter("use_direct_camera", False)  # 直连相机（OpenCV VideoCapture），不走 ROS
        self.declare_parameter("camera_device_index", 0)    # 摄像头设备索引（/dev/videoX 的 X）
        self.declare_parameter("yolo_model", "yolo_v11s_best.pt")  # 直连模式 YOLO 模型
        self.declare_parameter("yolo_conf", 0.25)                 # 置信度阈值
        self.declare_parameter("yolo_img_size", 640)              # 推理尺寸
        self.declare_parameter("yolo_skip", 3)                    # 每 N 帧推理 1 次

        p = lambda n: self.get_parameter(n).value
        self._img_topic = p("image_topic")
        self._http_host = p("http_host")
        self._http_port = int(p("http_port"))
        self._sw = int(p("stream_width"))
        self._sh = int(p("stream_height"))
        self._sq = max(1, min(100, int(p("stream_quality"))))
        self._stream_interval = 1.0 / max(1.0, float(p("stream_fps")))

        # network_interface 从 ROS 参数传递给 arm 脚本
        net_iface = self.get_parameter("network_interface").value if self.has_parameter("network_interface") else ""

        self._init_grasp_state(
            self,
            include_idle=True,
            start_state=GraspState.IDLE,
            network_interface=net_iface,
        )

        self._bridge = CvBridge()
        self._raw_image: Optional[np.ndarray] = None
        self._detections: Optional[Detection2DArray] = None
        self._det_count = 0
        self._fps = 0.0
        self._frame_count = 0
        self._fps_time = time.time()
        self._image_lock = threading.Lock()

        # 日志缓冲（需在其他 _log_info 调用之前初始化）
        self._log_lock = threading.Lock()
        self._logs = deque(maxlen=500)
        self._log_idx = 0

        # 相机数据源：自动探测 → 直连优先 → ROS 回退
        self._direct_camera_running = False
        self._direct_camera_failed = False
        self._use_direct = bool(p("use_direct_camera"))
        self._camera_device_index = int(p("camera_device_index"))
        self._camera_source = "unknown"  # "direct" | "ros" | "unknown"

        if self._use_direct:
            # 用户显式指定直连
            self._log_info(f"[相机] use_direct_camera=True，使用 OpenCV 直连 /dev/video{self._camera_device_index}（绕过 ROS）")
            self._camera_source = "direct"
            self._direct_camera_running = True
            threading.Thread(target=self._direct_camera_thread, daemon=True).start()
        elif self._probe_direct_camera():
            # 自动探测到直连相机
            self._camera_source = "direct"
            self._direct_camera_running = True
            threading.Thread(target=self._direct_camera_thread, daemon=True).start()
        else:
            # 回退到 ROS 订阅
            self._camera_source = "ros"
            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=5,
            )
            self.create_subscription(Image, self._img_topic, self._image_cb, sensor_qos)

        # 直连相机回退定时器：如果直连失败，自动切换到 ROS
        self._camera_fallback_timer = self.create_timer(3.0, self._check_camera_fallback)

        # 手动控制持续发布
        self._manual_vx = 0.0
        self._manual_vy = 0.0
        self._manual_vyaw = 0.0
        self._manual_active = False

        # 上肢调试进程（按需启动，不占用内存）
        self._arm_debug_proc: Optional[subprocess.Popen] = None

        # 姿态序列执行进程
        self._arm_seq_proc: Optional[subprocess.Popen] = None
        self._arm_seq_name: Optional[str] = None

        # 动作模仿子进程
        self._mimic_proc: Optional[subprocess.Popen] = None

        # TTS 语音播报子进程
        self._tts_proc: Optional[subprocess.Popen] = None

        # 状态机 tick 定时器（10Hz）
        self._tick_timer = self.create_timer(0.1, self._tick)

        # ----- 子进程启动器（相机 / YOLO / RGBD 共用 ProcessLauncher）-----
        # 相机驱动（ros2 launch realsense2_camera rs_launch.py）
        self.declare_parameter("camera_launch_pkg", "realsense2_camera")
        self.declare_parameter("camera_launch_file", "rs_launch.py")
        self.declare_parameter("camera_namespace", "robot1")
        self.declare_parameter("camera_name", "D455_1")
        self.declare_parameter("camera_align_depth", True)
        self._camera = ProcessLauncher(
            name="相机",
            mode="launch",
            pkg=self.get_parameter("camera_launch_pkg").value,
            target=self.get_parameter("camera_launch_file").value,
            params={
                "camera_namespace": self.get_parameter("camera_namespace").value,
                "camera_name": self.get_parameter("camera_name").value,
                "align_depth.enable": "true" if bool(self.get_parameter("camera_align_depth").value) else "false",
            },
            log_callback=self._append_log,
        )

        # YOLO 检测器（ros2 run g1_yolo_nav_py yolo_detector）
        self.declare_parameter("yolo_pkg", "g1_yolo_nav_py")
        self.declare_parameter("yolo_executable", "yolo_detector")
        self.declare_parameter("yolo_image_topic", "/D455_1/color/image_raw")
        self.declare_parameter("yolo_conf_threshold", 0.5)
        self._yolo = ProcessLauncher(
            name="YOLO",
            mode="run",
            pkg=self.get_parameter("yolo_pkg").value,
            target=self.get_parameter("yolo_executable").value,
            params={
                "image_topic": self.get_parameter("yolo_image_topic").value,
                "conf_threshold": str(float(self.get_parameter("yolo_conf_threshold").value)),
            },
            log_callback=self._append_log,
        )

        # RGBD 数据采集（ros2 run g1_yolo_nav_py rgbd_capture）
        self.declare_parameter("rgbd_pkg", "g1_yolo_nav_py")
        self.declare_parameter("rgbd_executable", "rgbd_capture")
        self.declare_parameter("rgbd_color_topic", "/D455_1/color/image_raw")
        self.declare_parameter("rgbd_depth_topic", "/D455_1/depth/image_rect_raw")
        self.declare_parameter("rgbd_interval_sec", 5.0)
        self.declare_parameter("rgbd_duration_sec", 60.0)
        self.declare_parameter("rgbd_output_dir", "")
        self._rgbd = ProcessLauncher(
            name="RGBD",
            mode="run",
            pkg=self.get_parameter("rgbd_pkg").value,
            target=self.get_parameter("rgbd_executable").value,
            params={
                "color_topic": self.get_parameter("rgbd_color_topic").value,
                "depth_topic": self.get_parameter("rgbd_depth_topic").value,
                "interval_sec": str(float(self.get_parameter("rgbd_interval_sec").value)),
                "duration_sec": str(float(self.get_parameter("rgbd_duration_sec").value)),
            },
            log_callback=self._append_log,
        )
        # 可选 output_dir：仅在用户显式配置时传递
        out_dir = self.get_parameter("rgbd_output_dir").value
        if out_dir:
            self._rgbd.set_param("output_dir", out_dir)

        # Yaw 对齐器（ros2 run g1_yolo_nav_py yaw_align）
        self._yaw_align = ProcessLauncher(
            name="Yaw对齐",
            mode="run",
            pkg="g1_yolo_nav_py",
            target="yaw_align",
            log_callback=self._append_log,
        )

        # 前进靠近（ros2 run g1_yolo_nav_py loco_forward）
        self._loco_forward = ProcessLauncher(
            name="前进靠近",
            mode="run",
            pkg="g1_yolo_nav_py",
            target="loco_forward",
            log_callback=self._append_log,
        )

        # 进程注册表（按 name 路由）
        self._processes = {
            "camera":       self._camera,
            "yolo":         self._yolo,
            "rgbd":         self._rgbd,
            "yaw_align":    self._yaw_align,
            "loco_forward": self._loco_forward,
        }

        # 一键执行流水线状态
        self._auto_pipeline_active = False
        self._auto_pipeline_step = ""  # 当前步骤描述
        self._auto_pipeline_thread: Optional[threading.Thread] = None
        # 全流程参数（热更新支持）
        self.backup_speed = float(self.get_parameter("backup_speed").value) if self.has_parameter("backup_speed") else 0.2
        self.backup_duration = float(self.get_parameter("backup_duration").value) if self.has_parameter("backup_duration") else 3.0

        self._log_info(f"Web 面板启动: http://{self._http_host}:{self._http_port}")
        self._log_info(f"目标类别: {self._gs_target_class}")
        self._log_info(f"图像话题: {self._img_topic}")

    # --- GraspStateMachineMixin 抽象方法实现 ---
    def _log_info(self, msg: str) -> None:
        self.get_logger().info(msg)
        self._append_log(msg, "info")

    def _log_error(self, msg: str) -> None:
        self.get_logger().error(msg)
        self._append_log(msg, "error")

    def _on_state_changed(self, old_state: GraspState, new_state: GraspState) -> None:
        self._append_log(f"[状态] {old_state.name} → {new_state.name}", "info")

    def _append_log(self, msg: str, level: str = "info") -> None:
        with self._log_lock:
            self._log_idx += 1
            self._logs.append({"idx": self._log_idx, "msg": msg, "level": level})

    # --- 相机自动探测 ---
    def _probe_direct_camera(self) -> bool:
        """探测是否可以通过 OpenCV VideoCapture 直连相机设备。

        依次尝试 /dev/video0 ~ /dev/video9，找到第一个能打开并读到帧的设备。
        """
        for idx in range(10):
            cap = cv2.VideoCapture(idx)
            if not cap.isOpened():
                cap.release()
                continue
            # 尝试读取一帧确认设备可用
            ret, frame = cap.read()
            cap.release()
            if ret and frame is not None:
                self._camera_device_index = idx
                h, w = frame.shape[:2]
                self._log_info(f"[相机] 自动探测到可用摄像头 /dev/video{idx} ({w}x{h})，使用直连模式")
                return True
        self._log_info("[相机] 未检测到可用摄像头设备，使用 ROS 驱动")
        return False

    def _check_camera_fallback(self) -> None:
        """定时检查直连相机状态，失败时回退到 ROS 订阅。"""
        if self._camera_source != "direct":
            self._camera_fallback_timer.cancel()
            return
        if self._direct_camera_failed or not self._direct_camera_running:
            self._log_info("[相机] 直连相机已停止，回退到 ROS 驱动")
            self._camera_source = "ros"
            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=5,
            )
            self.create_subscription(Image, self._img_topic, self._image_cb, sensor_qos)
            self._camera_fallback_timer.cancel()

    # --- 覆盖基类的 grab/putdown 以适配 Web（不需要 GUI 状态刷新）---
    def _gs_show_menu(self) -> None:
        """Web 版不弹终端菜单，通过 HTTP 请求驱动。"""
        self._append_log("[状态] 抓取完成，可通过 Web 面板选择放下", "info")

    # --- ROS2 回调 ---
    def _image_cb(self, msg: Image) -> None:
        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with self._image_lock:
                self._raw_image = img
                self._frame_count += 1
            now = time.time()
            elapsed = now - self._fps_time
            if elapsed >= 1.0:
                self._fps = self._frame_count / elapsed
                self._frame_count = 0
                self._fps_time = now
        except Exception as e:
            self._log_error(f"[图像] 转换失败: {e}")

    # --- 直连摄像头 + 内置 YOLO 推理（绕过 ROS，零外部节点）---
    def _init_direct_yolo(self) -> None:
        """加载 YOLO 模型。"""
        try:
            from ultralytics import YOLO
        except ImportError:
            self._log_error("[YOLO] ultralytics 未安装: pip install ultralytics")
            self._direct_yolo = None
            return
        model_rel = self.get_parameter("yolo_model").value
        if not os.path.isabs(model_rel):
            pkg_share = get_package_share_directory("g1_yolo_nav_py")
            model_path = os.path.join(pkg_share, "models", model_rel)
        else:
            model_path = model_rel
        self._direct_yolo = YOLO(model_path)
        self._yolo_skip = max(1, int(self.get_parameter("yolo_skip").value))
        self._yolo_conf = float(self.get_parameter("yolo_conf").value)
        self._yolo_size = int(self.get_parameter("yolo_img_size").value)
        cls = self._gs_target_class
        name_to_id = {v: k for k, v in self._direct_yolo.names.items()}
        self._yolo_class_ids = [int(name_to_id[cls])] if cls in name_to_id else None
        self._yolo_frame_cnt = 0
        self._log_info(f"[YOLO] 直连模式已加载: {model_rel} (target={cls}, skip={self._yolo_skip})")

    def _direct_camera_thread(self) -> None:
        """使用 OpenCV VideoCapture 直连摄像头，不依赖 pyrealsense2。"""
        self._init_direct_yolo()
        cap = cv2.VideoCapture(self._camera_device_index)
        if not cap.isOpened():
            self._log_error(f"[相机] 无法打开 /dev/video{self._camera_device_index}，回退到 ROS")
            self._direct_camera_failed = True
            self._direct_camera_running = False
            return
        # 尝试设置分辨率
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._sw)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._sh)
        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self._log_info(f"[相机] 直连摄像头 /dev/video{self._camera_device_index} + YOLO 已启动 ({actual_w}x{actual_h})")
        try:
            while self._direct_camera_running:
                ret, frame = cap.read()
                if not ret or frame is None:
                    # 读帧失败，等待重试
                    time.sleep(0.01)
                    continue
                img = frame
                with self._image_lock:
                    self._raw_image = img
                    self._frame_count += 1
                # FPS
                now = time.time()
                elapsed = now - self._fps_time
                if elapsed >= 1.0:
                    self._fps = self._frame_count / elapsed
                    self._frame_count = 0
                    self._fps_time = now
                # YOLO 推理（跳帧）
                if self._direct_yolo is not None:
                    self._yolo_frame_cnt += 1
                    if self._yolo_frame_cnt % self._yolo_skip == 0:
                        self._run_yolo_inference(img)
        except Exception as e:
            self._log_error(f"[相机] 直连异常: {e}")
            self._direct_camera_failed = True
        finally:
            self._direct_camera_running = False
            cap.release()

    def _run_yolo_inference(self, img: np.ndarray) -> None:
        """单帧 YOLO 推理，结果直接写入 self._detections（供状态机消费）。"""
        try:
            h, w = img.shape[:2]
            results = self._direct_yolo(
                img,
                conf=self._yolo_conf,
                classes=self._yolo_class_ids,
                imgsz=self._yolo_size,
                verbose=False,
            )
            det_array = Detection2DArray()
            if results and len(results) > 0:
                for box in results[0].boxes:
                    x1, y1, x2, y2 = box.xyxy[0].tolist()
                    cx = (x1 + x2) / 2.0 / w
                    cy = (y1 + y2) / 2.0 / h
                    det = Detection2D()
                    hyp = ObjectHypothesisWithPose()
                    hyp.id = self._direct_yolo.names[int(box.cls[0])]
                    hyp.score = float(box.conf[0])
                    bbox = BoundingBox2D()
                    bbox.center.x = cx
                    bbox.center.y = cy
                    bbox.size_x = (x2 - x1) / w
                    bbox.size_y = (y2 - y1) / h
                    det.bbox = bbox
                    det.results.append(hyp)
                    det_array.detections.append(det)
            self._detections = det_array
            self._det_count = len(det_array.detections)
            # 通知状态机
            self._gs_on_detection(det_array)
        except Exception as e:
            self._log_error(f"[YOLO] 推理异常: {e}")

    def _gs_on_detection(self, msg: Detection2DArray) -> None:
        self._detections = msg
        self._det_count = len(msg.detections)
        super()._gs_on_detection(msg)

    # --- 状态机 tick（含手动控制持续发布）---
    def _tick(self) -> None:
        if self._manual_active and self._gs_state in (GraspState.IDLE, GraspState.MENU):
            self._sport.move(vx=self._manual_vx, vy=self._manual_vy, vyaw=self._manual_vyaw)
        self._gs_tick()

    # --- 配置管理（热更新）---
    # 可热更新的参数映射：前端字段名 → (GraspStateMachineMixin 属性 / aligner / approach 的属性, 类型, 描述)
    _CONFIG_SCHEMA = {
        "target_class_id": ("_gs_target_class", str, "目标类别"),
        "use_depth_distance": ("_gs_use_depth", bool, "启用深度距离判断"),
        "stop_distance": ("_gs_stop_distance", float, "停止距离 (m)"),
        "depth_sample_radius": ("_gs_depth_radius", int, "深度采样半径"),
        "lost_timeout": ("_gs_lost_timeout", float, "目标丢失超时 (s)"),
        "search_yaw_speed": ("_gs_search_speed", float, "搜索旋转速度 (rad/s)"),
        "turn_yaw_speed": ("_gs_turn_speed", float, "转身速度 (rad/s)"),
        "turn_duration": ("_gs_turn_duration", float, "转身时长 (s)"),
        "side_step_speed": ("_gs_side_step_speed", float, "左移放下速度 (m/s)"),
        "side_step_duration": ("_gs_side_step_duration", float, "左移放下时长 (s)"),
        "backup_speed": ("backup_speed", float, "全流程后退速度 (m/s)"),
        "backup_duration": ("backup_duration", float, "全流程后退时长 (s)"),
        # StepAligner 属性
        "step_yaw_speed":       ("aligner.step_yaw_speed",      float, "每步旋转速度 (rad/s)"),
        "step_duration":        ("aligner.step_duration",       float, "每步持续时间 (s)"),
        "camera_settle_time":   ("aligner.camera_settle_time",  float, "相机等待时间 (s)"),
        "max_consecutive_steps":("aligner.max_consecutive_steps", int, "单次最大连续步数"),
        "align_center_tolerance": ("aligner.center_tolerance",  float, "对齐居中容差"),
        # ForwardApproach 属性
        "forward_speed":      ("approach.forward_speed",       float, "前进速度 (m/s)"),
        "arrive_bbox_ratio":  ("approach.arrive_bbox_ratio",   float, "到达 BBox 阈值（深度 fallback）"),
        "align_stable_time":  ("approach.align_stable_time",   float, "居中稳定时长 (s)"),
        # 相机
        "use_direct_camera": ("_use_direct", bool, "直连相机（OpenCV VideoCapture），重启生效"),
        "camera_device_index": ("_camera_device_index", int, "摄像头设备索引（/dev/videoX 的 X）"),
        # 流编码参数
        "stream_quality": ("_sq", int, "JPEG 质量 (1-100)"),
        # 全局参数：网络接口 + DDS 路径 + 脚本目录
        "network_interface": ("_gs_net_iface", str, "全局网络接口（DDS / SDK / arm 子进程共用，如 eth0）"),
        "cyclonedds_home":   ("_gs_cyclonedds_home", str, "CycloneDDS 安装目录（CYCLONEDDS_HOME 环境变量）"),
        "sdk_python_path":   ("_gs_sdk_python_path", str, "unitree_sdk2_python 目录（加入子进程 PYTHONPATH）"),
        "arm_script_dir":    ("_gs_arm_dir",   str, "arm 脚本目录（armup.py / armdown.py 所在目录）"),
    }

    def get_config(self) -> dict:
        """读取当前配置值。"""
        out = {}
        for key, (attr_path, typ, _desc) in self._CONFIG_SCHEMA.items():
            try:
                val = self._resolve_attr(attr_path)
                out[key] = val
            except Exception:
                out[key] = None
        return out

    def get_config_schema(self) -> list:
        """返回字段元数据，供前端渲染表单使用。"""
        return [
            {"key": k, "type": t.__name__, "desc": d}
            for k, (_, t, d) in self._CONFIG_SCHEMA.items()
        ]

    def set_config(self, updates: dict) -> dict:
        """批量更新配置。返回 {updated: [...], skipped: [...]}。"""
        updated, skipped = [], []
        for key, val in updates.items():
            if key not in self._CONFIG_SCHEMA:
                skipped.append({"key": key, "reason": "unknown key"})
                continue
            attr_path, typ, _desc = self._CONFIG_SCHEMA[key]
            try:
                cast = self._cast_value(val, typ)
                self._assign_attr(attr_path, cast)
                updated.append({"key": key, "value": cast})
            except Exception as e:
                skipped.append({"key": key, "reason": str(e)})

        if updated:
            kv = ", ".join(f"{u['key']}={u['value']}" for u in updated)
            self._log_info(f"[配置] 已更新: {kv}")
        return {"updated": updated, "skipped": skipped}

    def _resolve_attr(self, path: str):
        """按 'root.sub' 解析属性路径，root 是 aligner/approach 或 self 的属性。"""
        if "." in path:
            root_name, attr = path.split(".", 1)
            root_obj = {"aligner": self._gs_aligner, "approach": self._gs_approach}[root_name]
            return getattr(root_obj, attr)
        return getattr(self, path)

    def _assign_attr(self, path: str, value) -> None:
        if "." in path:
            root_name, attr = path.split(".", 1)
            root_obj = {"aligner": self._gs_aligner, "approach": self._gs_approach}[root_name]
            setattr(root_obj, attr, value)
        else:
            setattr(self, path, value)

    @staticmethod
    def _cast_value(val, typ):
        if typ is bool:
            if isinstance(val, bool):
                return val
            if isinstance(val, str):
                return val.strip().lower() in ("true", "1", "yes", "on")
            return bool(val)
        return typ(val)

    # --- MJPEG 编码帧（原始 / 标注）---
    def _encode_jpeg(self, frame: np.ndarray) -> Optional[bytes]:
        try:
            resized = cv2.resize(frame, (self._sw, self._sh), interpolation=cv2.INTER_LINEAR)
            ok, buf = cv2.imencode(".jpg", resized, [cv2.IMWRITE_JPEG_QUALITY, self._sq])
            if not ok:
                return None
            return buf.tobytes()
        except Exception:
            return None

    def get_raw_jpeg(self) -> Optional[bytes]:
        with self._image_lock:
            img = None if self._raw_image is None else self._raw_image.copy()
        if img is None:
            return None
        return self._encode_jpeg(img)

    def get_annotated_jpeg(self) -> Optional[bytes]:
        with self._image_lock:
            img = None if self._raw_image is None else self._raw_image.copy()
        if img is None:
            return None
        if self._detections is not None:
            img = draw_detections_on_frame(img, self._detections)
            # 叠加中心十字（目标 u 坐标）
            if self._gs_target_u is not None and self._gs_state == GraspState.WORKING:
                h, w = img.shape[:2]
                cx = int(self._gs_target_u * w)
                cy = h // 2
                cv2.line(img, (cx - 15, cy), (cx + 15, cy), (0, 255, 255), 2)
                cv2.line(img, (cx, cy - 15), (cx, cy + 15), (0, 255, 255), 2)
        return self._encode_jpeg(img)

    # --- 前端状态快照 ---
    def get_state_snapshot(self, since_idx: int = 0) -> dict:
        with self._log_lock:
            new_logs = [l for l in self._logs if l["idx"] > since_idx]
            cur_idx = self._log_idx

        bbox_max = max(self._gs_bbox_size_x, self._gs_bbox_size_y) if self._gs_target_u is not None else None
        return {
            "state": self._gs_state.name,
            "target_class": self._gs_target_class,
            "target_u": float(self._gs_target_u) if self._gs_target_u is not None else None,
            "bbox_max": float(bbox_max) if bbox_max is not None else None,
            "distance": float(self._gs_target_distance) if self._gs_target_distance is not None else None,
            "det_count": self._det_count,
            "fps": float(self._fps),
            "camera_source": self._camera_source,
            "camera": self._camera.status(),
            "yolo":   self._yolo.status(),
            "rgbd":   self._rgbd.status(),
            "yaw_align":    self._yaw_align.status(),
            "loco_forward": self._loco_forward.status(),
            "auto_pipeline": self.get_auto_pipeline_status(),
            "logs": new_logs,
            "log_idx": cur_idx,
        }

    # --- 命令接口（由 Flask 路由调用）---
    def cmd_manual(self, vx: float, vy: float, vyaw: float) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("任务执行中，请先停止")
        self._manual_vx = vx
        self._manual_vy = vy
        self._manual_vyaw = vyaw
        self._manual_active = True
        self._log_info(f"[手动] 持续运动: vx={vx:.2f} vy={vy:.2f} vyaw={vyaw:.2f}")

    def cmd_stop(self) -> None:
        self._manual_active = False
        self._manual_vx = self._manual_vy = self._manual_vyaw = 0.0
        self._auto_pipeline_active = False
        prev = self._gs_state
        self.gs_state = GraspState.IDLE
        self._sport.stop()
        self._gs_reset_detection()
        self._gs_aligner.reset()
        self._gs_approach.reset()
        self._log_info(f"[停止] {prev.name} → IDLE")

    def cmd_search(self) -> None:
        """开始搜索 — 仅启动 YOLO 目标检测器。"""
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        res = self._yolo.start()
        if res.get("ok"):
            self._log_info(f"[搜索] YOLO 目标检测器已启动")
        else:
            raise RuntimeError(res.get("error", "YOLO 启动失败"))

    def cmd_grab(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        self.gs_state = GraspState.GRABBING
        self._sport.stop()
        self._gs_run_grab()

    def cmd_put_down(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        self._auto_pipeline_active = False
        threading.Thread(target=self._gs_run_armdown, daemon=True).start()

    def cmd_turn_put_down(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        self._auto_pipeline_active = False
        threading.Thread(target=self._gs_do_turn_and_put_down, daemon=True).start()

    def cmd_left_put_down(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        self._auto_pipeline_active = False
        threading.Thread(target=self._gs_do_left_put_down, daemon=True).start()

    def cmd_squat(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            raise RuntimeError("请先停止当前任务")
        self._sport.stand_down()
        self._log_info("[手动] 蹲下 (SQUAT=2)")

    def cmd_stand_up(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            self._log_error("[手动] 站起失败: 请先停止当前任务")
            return
        self._sport.stand_up()
        self._log_info("[手动] 站起 (STAND_UP=4)，等待 4s...")
        time.sleep(4.0)
        self._sport.start_mode()
        self._log_info("[手动] 常规运控 (START=500)，等待 2s...")
        time.sleep(2.0)
        self._sport.walk_run()
        self._log_info("[手动] 走跑模式 (WALK_RUN=801)，等待 1s...")
        time.sleep(1.0)
        self._sport.continuous_gait()
        self._log_info("[手动] 连续步态 (CONTINUOUS_GAIT=1)，就绪")

    def cmd_leg_squat(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            self._log_error("[下肢] 蹲下失败: 请先停止当前任务")
            return
        self._run_leg_script("leg_squat.py")

    def cmd_leg_stand(self) -> None:
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            self._log_error("[下肢] 站起失败: 请先停止当前任务")
            return
        self._run_leg_script("leg_stand.py")

    def _run_leg_script(self, script_name: str) -> None:
        arm_dir = str(Path(self._gs_arm_dir))
        script = str(Path(arm_dir) / script_name)
        if not Path(script).exists():
            self._log_error(f"[下肢] {script_name} 不存在: {script}")
            return
        python = get_venv_python()
        args = [python, script]
        if sequence_name not in builtin:
            args.append(sequence_name)  # run_seq.py 的第一个参数是序列名
        if self._gs_net_iface:
            args.append(self._gs_net_iface)
        env = build_isolated_env(
            network_interface=self._gs_net_iface or "",
            cyclonedds_home=self._gs_cyclonedds_home or "",
            sdk_python_path=self._gs_sdk_python_path or "",
        )
        env["PYTHONPATH"] = arm_dir + ":" + env.get("PYTHONPATH", "")
        self._log_info(f"[下肢] 启动 {script_name} ...")
        try:
            proc = subprocess.run(
                args, input=b"\n",
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                timeout=60, cwd=arm_dir, env=env,
            )
            if proc.stdout:
                for line in proc.stdout.decode(errors="replace").splitlines()[-5:]:
                    if line.strip():
                        self._log_info(f"[{script_name}] {line.strip()}")
            self._log_info(f"[下肢] {script_name} 完成")
        except Exception as e:
            self._log_error(f"[下肢] {script_name} 异常: {e}")

    # ---- 一键执行流水线 ----
    def cmd_auto_execute(self) -> dict:
        """启动一键执行流水线：YOLO检测 → 对齐 → 靠近 → armup抓取 → 等待放下。"""
        return self._start_auto_pipeline(full_release=False)

    def _gs_run_armdown_direct(self) -> None:
        """同步执行 armdown.py（不启动新线程，调用者需自行处理线程）。"""
        self._gs_run_armdown()

    def cmd_auto_full(self) -> dict:
        """启动一键抓取放下全流程：搜→对齐→靠近→抓→后退→蹲→放→站。"""
        return self._start_auto_pipeline(full_release=True)

    def cmd_auto_direct(self) -> dict:
        """直连模式一键执行（抓取完成即停）。"""
        return self._start_auto_pipeline(full_release=False, direct=True)

    def cmd_auto_direct_full(self) -> dict:
        """直连模式一键抓取放下全流程（跳过 YOLO 子进程启动）。"""
        return self._start_auto_pipeline(full_release=True, direct=True)

    def _start_auto_pipeline(self, full_release: bool = False, direct: bool = False) -> dict:
        if self._auto_pipeline_active:
            return {"ok": False, "error": "流水线正在执行中"}
        if self._gs_state not in (GraspState.IDLE, GraspState.MENU):
            return {"ok": False, "error": "请先停止当前任务"}

        self._auto_pipeline_active = True
        self._auto_pipeline_step = "启动中"
        self._auto_pipeline_thread = threading.Thread(
            target=self._auto_pipeline_worker,
            args=(full_release, direct),
            daemon=True,
        )
        self._auto_pipeline_thread.start()
        return {"ok": True, "msg": "一键执行流水线已启动"}

    def cmd_auto_stop(self) -> dict:
        """停止一键执行流水线。"""
        if not self._auto_pipeline_active:
            return {"ok": True, "msg": "流水线未在运行"}
        self._auto_pipeline_active = False
        self._auto_pipeline_step = "已停止"
        # 停止 YOLO 子进程（状态机运动由 _auto_pipeline_worker 中检测到 active=False 后自行停止）
        yolo = self._processes.get("yolo")
        if yolo and yolo.is_running():
            yolo.stop(timeout=3.0)
        # 停止所有运动
        self._sport.stop()
        self._gs_reset_detection()
        self._gs_aligner.reset()
        self._gs_approach.reset()
        self.gs_state = GraspState.IDLE
        self._log_info("[流水线] 已停止")
        return {"ok": True, "msg": "流水线已停止"}

    def get_auto_pipeline_status(self) -> dict:
        return {
            "active": self._auto_pipeline_active,
            "step": self._auto_pipeline_step,
        }

    def _auto_pipeline_worker(self, full_release: bool = False, direct: bool = False) -> None:
        """一键执行流水线后台线程。

        使用 web_panel 内置的状态机（_gs_tick_working）驱动整个流程：
        YOLO检测 → 搜索旋转 → StepAligner对齐 → ForwardApproach接近 → armup抓取。
        若 full_release=True：自动执行 → 后退 → 蹲下 → armdown放下 → 站起全流程。
        若 direct=True：跳过 YOLO 子进程启动（依赖 _use_direct 模式的内置推理）。
        """
        # ── 辅助：分段 sleep，每 0.1s 检查一次取消标志 ──
        def _sleep_checked(total_sec: float) -> bool:
            """返回 True=正常结束，False=被取消"""
            for _ in range(int(total_sec * 10)):
                if not self._auto_pipeline_active:
                    return False
                time.sleep(0.1)
            return self._auto_pipeline_active

        try:
            # ── Step 1: 启动 YOLO 检测器 ──
            if direct:
                self._log_info("[流水线] 直连模式，跳过 YOLO 子进程启动（使用内置推理）")
                self._auto_pipeline_step = "等待相机稳定"
                if not _sleep_checked(3.0):
                    return
            else:
                self._auto_pipeline_step = "YOLO目标检测"
                self._log_info("[流水线] Step 1/5: 启动 YOLO 目标检测器...")
                res = self._yolo.start()
                if not res.get("ok"):
                    self._log_error(f"[流水线] YOLO 启动失败: {res.get('error', '')}")
                    self._auto_pipeline_step = "失败: YOLO启动失败"
                    self._auto_pipeline_active = False
                    return
                self._log_info("[流水线] YOLO 已启动，等待 3 秒稳定...")
                if not _sleep_checked(3.0):
                    return

            # ── Step 2: 进入 WORKING 状态，由 _gs_tick_working 驱动搜索+对齐+接近 ──
            self._auto_pipeline_step = "搜索目标"
            self._log_info("[流水线] Step 2/5: 启动搜索 → 对齐 → 靠近（状态机驱动）...")
            self._gs_reset_detection()
            self._gs_aligner.reset()
            self._gs_approach.reset()
            self.gs_state = GraspState.WORKING

            # 等待状态机完成 WORKING → GRABBING 转换（由 _gs_tick_working 触发）
            # 最长等待 120 秒
            wait_start = time.time()
            while self._gs_state == GraspState.WORKING:
                if not self._auto_pipeline_active:
                    self.gs_state = GraspState.IDLE
                    self._sport.stop()
                    return
                if time.time() - wait_start > 120.0:
                    self._log_error("[流水线] 搜索/对齐/靠近超时（120秒）")
                    self._auto_pipeline_step = "超时: 未找到目标"
                    self._gs_reset_detection()
                    self.gs_state = GraspState.IDLE
                    self._sport.stop()
                    self._auto_pipeline_active = False
                    return

                # 更新进度描述
                now = time.time()
                has_target = self._gs_target_u is not None and (
                    now - self._gs_last_detect_time < self._gs_lost_timeout
                )
                if not has_target:
                    self._auto_pipeline_step = "搜索目标（旋转中）"
                elif self._gs_target_distance is not None:
                    if self._gs_target_distance <= self._gs_stop_distance:
                        self._auto_pipeline_step = f"已到达（距离 {self._gs_target_distance:.2f}m）"
                    else:
                        self._auto_pipeline_step = (
                            f"靠近中（距离 {self._gs_target_distance:.2f}m, "
                            f"u={self._gs_target_u:.2f})"
                        )
                else:
                    self._auto_pipeline_step = "对齐中（等待深度数据）"
                time.sleep(0.3)

            # ── 检查是否真正到达了抓取阶段 ──
            if self._gs_state != GraspState.GRABBING:
                self._log_info("[流水线] 未到达抓取阶段（状态=" + self._gs_state.name + "），已停止")
                self.gs_state = GraspState.IDLE
                self._sport.stop()
                self._auto_pipeline_active = False
                return

            # ── Step 3: 抓取阶段（_gs_tick_working 已将状态设为 GRABBING 并调用了 _gs_run_grab）──
            self._auto_pipeline_step = "armup抓取"
            self._log_info("[流水线] Step 3/5: armup.py 抓取中...")

            # 等待 GRABBING → MENU（armup 子线程完成后设置）
            while self._gs_state == GraspState.GRABBING:
                if not self._auto_pipeline_active:
                    return
                time.sleep(0.5)

            # ── Step 4: 抓取完成，执行放下（全流程模式）──
            if full_release:
                self._auto_pipeline_step = "后退"
                self._log_info("[流水线] 抓取完成，后退中...")
                bv = abs(self.backup_speed)
                bt = max(0.5, self.backup_duration)
                self._sport.move(vx=-bv, duration=bt)
                if not _sleep_checked(bt + 0.5):
                    return

                self._auto_pipeline_step = "蹲下"
                self._log_info("[流水线] 蹲下 (SQUAT=2)...")
                self._sport.stand_down()
                if not _sleep_checked(4.0):
                    return

                self._auto_pipeline_step = "armdown放下"
                self._log_info("[流水线] 执行 armdown.py ...")
                self.gs_state = GraspState.IDLE
                self._gs_run_armdown_direct()
                if not self._auto_pipeline_active:
                    return

                self._auto_pipeline_step = "站起"
                self._log_info("[流水线] 站起 (STAND_UP=4)...")
                self._sport.stand_up()
                if not _sleep_checked(6.0):
                    return
                # 完整 FSM 恢复：START(500) → WALK_RUN(801) → CONTINUOUS_GAIT(1)
                self._sport.start_mode()
                if not _sleep_checked(2.0):
                    return
                self._sport.walk_run()
                if not _sleep_checked(1.0):
                    return
                self._sport.continuous_gait()
                time.sleep(1.0)

                self._auto_pipeline_step = "完成"
                self._log_info("[流水线] 全流程完成！")
                # 停止 YOLO 子进程
                yolo = self._processes.get("yolo")
                if yolo and yolo.is_running():
                    yolo.stop(timeout=3.0)
                self._auto_pipeline_active = False
                return

            # ── 交互模式：等待用户放下指令 ──
            self._auto_pipeline_step = "等待放下指令"
            self._log_info("[流水线] 抓取完成，等待放下指令...")

        except Exception as e:
            self._log_error(f"[流水线] 异常: {e}")
            self._auto_pipeline_step = f"异常: {e}"
            self._auto_pipeline_active = False
            try:
                self.gs_state = GraspState.IDLE
                self._sport.stop()
            except Exception:
                pass

    # ---- 上肢调试控制 ----
    def cmd_arm_debug_start(self) -> dict:
        """启动 arm_debug.py 子进程（按需启动，不占用内存）。"""
        if self._arm_debug_proc is not None and self._arm_debug_proc.poll() is None:
            return {"ok": True, "msg": "调试进程已在运行", "running": True}
        arm_dir = str(Path(self._gs_arm_dir))
        script = str(Path(arm_dir) / "arm_debug.py")
        if not Path(script).exists():
            return {"ok": False, "error": f"arm_debug.py 不存在: {script}"}
        python = get_venv_python()
        args = [python, script]
        if sequence_name not in builtin:
            args.append(sequence_name)  # run_seq.py 的第一个参数是序列名
        if self._gs_net_iface:
            args.append(self._gs_net_iface)
        env = build_isolated_env(
            network_interface=self._gs_net_iface or "",
            cyclonedds_home=self._gs_cyclonedds_home or "",
            sdk_python_path=self._gs_sdk_python_path or "",
        )
        # 把 arm 脚本目录也加入 PYTHONPATH，确保 from arm_common import 能找到
        env["PYTHONPATH"] = arm_dir + ":" + env.get("PYTHONPATH", "")
        self._log_info(f"[调试] 启动: {' '.join(args)} (cwd={arm_dir})")
        try:
            self._arm_debug_proc = subprocess.Popen(
                args,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=1,
                universal_newlines=True,
                cwd=arm_dir,
                env=env,
                preexec_fn=os.setsid if hasattr(os, "setsid") else None,
            )
            # 读取子进程输出到日志
            threading.Thread(
                target=self._read_arm_debug_output,
                args=(self._arm_debug_proc,),
                daemon=True,
            ).start()
            return {"ok": True, "msg": f"调试进程已启动 (pid={self._arm_debug_proc.pid})", "running": True}
        except Exception as e:
            self._log_error(f"[调试] 启动失败: {e}")
            return {"ok": False, "error": str(e)}

    def cmd_arm_debug_stop(self) -> dict:
        """停止 arm_debug.py 子进程（平滑归零 + 释放 arm_sdk）。"""
        if self._arm_debug_proc is None or self._arm_debug_proc.poll() is not None:
            self._arm_debug_proc = None
            return {"ok": True, "msg": "调试进程未在运行", "running": False}
        self._log_info("[调试] 发送停止指令...")
        try:
            self._arm_debug_proc.stdin.write(json.dumps({"stop": True}) + "\n")
            self._arm_debug_proc.stdin.flush()
        except Exception as e:
            self._log_error(f"[调试] 发送停止指令失败: {e}")
        # 等待归零完成（最多 10 秒）
        try:
            self._arm_debug_proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            self._log_info("[调试] 归零超时，强制终止", "warn")
            try:
                if hasattr(os, "killpg"):
                    os.killpg(os.getpgid(self._arm_debug_proc.pid), signal.SIGKILL)
                else:
                    self._arm_debug_proc.kill()
                self._arm_debug_proc.wait(timeout=2.0)
            except Exception as e:
                self._log_error(f"[调试] 强制终止失败: {e}")
        self._arm_debug_proc = None
        self._log_info("[调试] 已停止")
        return {"ok": True, "msg": "调试进程已停止", "running": False}

    def cmd_arm_debug_send(self, angles: list) -> dict:
        """发送目标角度到 arm_debug.py 子进程。"""
        if self._arm_debug_proc is None or self._arm_debug_proc.poll() is not None:
            return {"ok": False, "error": "调试进程未运行，请先启动"}
        if len(angles) != _ARM_JOINT_COUNT:
            return {"ok": False, "error": f"角度数量错误: 期望 {_ARM_JOINT_COUNT}，收到 {len(angles)}"}
        try:
            msg = json.dumps({"angles": [float(a) for a in angles]})
            self._arm_debug_proc.stdin.write(msg + "\n")
            self._arm_debug_proc.stdin.flush()
            return {"ok": True, "msg": "指令已发送"}
        except Exception as e:
            return {"ok": False, "error": str(e)}

    def _read_arm_debug_output(self, proc: subprocess.Popen) -> None:
        """读取 arm_debug.py 子进程输出到日志。"""
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                line = line.strip()
                if line:
                    self._append_log(f"[arm_debug] {line}", "info")
        except Exception:
            pass

    def get_arm_debug_status(self) -> dict:
        """获取 arm_debug 进程状态。"""
        if self._arm_debug_proc is None:
            return {"running": False, "pid": None}
        poll = self._arm_debug_proc.poll()
        if poll is not None:
            self._arm_debug_proc = None
            return {"running": False, "pid": None}
        return {"running": True, "pid": self._arm_debug_proc.pid}

    # ---- 姿态序列管理 ----
    def _resolve_arm_poses_path(self) -> Path:
        """返回 arm_poses.json 的路径。"""
        return Path(self._gs_arm_dir).parent / "config" / "arm_poses.json"

    def get_arm_poses(self) -> dict:
        """读取 arm_poses.json，不存在则返回内置默认值。"""
        config_path = self._resolve_arm_poses_path()
        try:
            data = json.loads(config_path.read_text(encoding="utf-8"))
            print(f"[arm_poses] 读取成功: {config_path} ({len(data.get('poses',{}))}个姿态)", flush=True)
            return data
        except Exception as e:
            print(f"[arm_poses] 读取失败({config_path}): {e}，使用内置默认值", flush=True)
            pass
        # 内置默认值
        return {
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

    def set_arm_poses(self, data: dict) -> dict:
        """验证并保存 arm_poses.json。"""
        if not isinstance(data, dict):
            return {"ok": False, "error": "请求体必须是 JSON 对象"}
        poses = data.get("poses")
        sequences = data.get("sequences")
        if not isinstance(poses, dict) or not isinstance(sequences, dict):
            return {"ok": False, "error": "缺少 poses 或 sequences 字段"}
        # 验证姿态
        for key, p in poses.items():
            if not isinstance(key, str) or not key:
                return {"ok": False, "error": f"姿态 key 无效: {key}"}
            if not isinstance(p, dict) or "angles" not in p:
                return {"ok": False, "error": f"姿态 {key} 缺少 angles"}
            n_angles = len(p["angles"])
            if n_angles not in (13, 23):
                return {"ok": False, "error": f"姿态 {key} 角度数量应为 13 或 23，实际 {n_angles}"}
        # 验证序列（所有序列，不仅是4个内置的）
        for seq_name, seq in sequences.items():
            if not isinstance(seq, list):
                return {"ok": False, "error": f"序列 {seq_name} 必须是数组"}
            for i, entry in enumerate(seq):
                if not isinstance(entry, dict) or "key" not in entry:
                    return {"ok": False, "error": f"序列 {seq_name}[{i}] 缺少 key"}
                if entry["key"] not in poses:
                    return {"ok": False, "error": f"序列 {seq_name}[{i}] 引用了不存在的姿态: {entry['key']}"}
                hold = entry.get("hold", 3.0)
                entry["hold"] = max(0.5, min(60.0, float(hold)))
        # 写入文件
        config_path = self._resolve_arm_poses_path()
        try:
            config_path.parent.mkdir(parents=True, exist_ok=True)
            config_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"[arm_poses] 写入成功: {config_path}", flush=True)
            return {"ok": True}
        except Exception as e:
            print(f"[arm_poses] 写入失败: {e}", flush=True)
            return {"ok": False, "error": str(e)}

    def cmd_arm_seq_run(self, sequence_name: str) -> dict:
        """执行 arm_poses.json 中的任意序列。内置序列用专有脚本，自定义用 run_seq.py。"""
        builtin = ("armup", "armdown", "leg_squat", "leg_stand")
        if self._arm_seq_proc is not None and self._arm_seq_proc.poll() is None:
            return {"ok": False, "error": f"序列 {self._arm_seq_name} 正在执行中"}
        arm_dir = Path(self._gs_arm_dir)
        if sequence_name in builtin:
            script = str(arm_dir / f"{sequence_name}.py")
        else:
            script = str(arm_dir / "run_seq.py")
            if not Path(script).exists():
                return {"ok": False, "error": f"run_seq.py 不存在: {script}"}
        python = get_venv_python()
        args = [python, script]
        if sequence_name not in builtin:
            args.append(sequence_name)  # run_seq.py 的第一个参数是序列名
        if self._gs_net_iface:
            args.append(self._gs_net_iface)
        env = build_isolated_env(
            network_interface=self._gs_net_iface or "",
            cyclonedds_home=self._gs_cyclonedds_home or "",
            sdk_python_path=self._gs_sdk_python_path or "",
        )
        env["PYTHONPATH"] = str(arm_dir) + ":" + env.get("PYTHONPATH", "")
        self._log_info(f"[序列] 启动 {sequence_name}.py ...")
        self._arm_seq_name = sequence_name
        try:
            self._arm_seq_proc = subprocess.Popen(
                args,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=1,
                universal_newlines=True,
                cwd=str(arm_dir),
                env=env,
                preexec_fn=os.setsid if hasattr(os, "setsid") else None,
            )
            threading.Thread(
                target=self._read_arm_seq_output,
                args=(self._arm_seq_proc, sequence_name),
                daemon=True,
            ).start()
            return {"ok": True, "msg": f"{sequence_name} 已启动 (pid={self._arm_seq_proc.pid})"}
        except Exception as e:
            self._log_error(f"[序列] 启动失败: {e}")
            self._arm_seq_proc = None
            self._arm_seq_name = None
            return {"ok": False, "error": str(e)}

    def _read_arm_seq_output(self, proc: subprocess.Popen, name: str) -> None:
        """读取姿态序列子进程输出到日志。"""
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                line = line.strip()
                if line:
                    self._append_log(f"[{name}] {line}", "info")
        except Exception:
            pass
        self._log_info(f"[{name}] 执行完成")
        self._arm_seq_proc = None
        self._arm_seq_name = None

    def get_arm_seq_status(self) -> dict:
        """获取姿态序列执行状态。"""
        if self._arm_seq_proc is None:
            return {"running": False, "script": None}
        poll = self._arm_seq_proc.poll()
        if poll is not None:
            self._arm_seq_proc = None
            self._arm_seq_name = None
            return {"running": False, "script": None}
        return {"running": True, "script": self._arm_seq_name, "pid": self._arm_seq_proc.pid}

    # ---- 相机驱动控制 ----
    def cmd_camera_start(self) -> dict:
        return self._camera.start()

    def cmd_camera_stop(self) -> dict:
        return self._camera.stop()

    def cmd_camera_set(self, params: dict) -> dict:
        """更新相机参数（仅在下次启动生效）。"""
        if not isinstance(params, dict):
            return {"ok": False, "error": "params must be dict"}
        for k, v in params.items():
            self._camera.set_param(k, v)
        self._log_info(f"[相机] 参数已更新: {params}")
        return {"ok": True, "params": self._camera.get_params()}

    # ---- 通用进程控制（按 name 路由：camera / yolo / rgbd）----
    def get_process(self, name: str) -> Optional[ProcessLauncher]:
        return self._processes.get(name)

    def cmd_process_start(self, name: str) -> dict:
        proc = self.get_process(name)
        if proc is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        return proc.start()

    def cmd_process_stop(self, name: str) -> dict:
        proc = self.get_process(name)
        if proc is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        return proc.stop()

    def cmd_process_set(self, name: str, params: dict) -> dict:
        proc = self.get_process(name)
        if proc is None:
            return {"ok": False, "error": f"unknown process: {name}"}
        if not isinstance(params, dict):
            return {"ok": False, "error": "params must be dict"}
        proc.set_params(params)
        self._log_info(f"[{proc._name}] 参数已更新: {params}")
        return {"ok": True, "params": proc.get_params()}

    # --- 生成 MJPEG 流（用于 Flask Response）---
    def mjpeg_generator(self, mode: str):
        """mode: 'raw' | 'annotated'"""
        getter = self.get_raw_jpeg if mode == "raw" else self.get_annotated_jpeg
        boundary = b"--frame"
        while True:
            jpg = getter()
            if jpg is not None:
                yield (
                    boundary + b"\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpg)).encode() + b"\r\n\r\n"
                    + jpg + b"\r\n"
                )
            time.sleep(self._stream_interval)

    def destroy_node(self) -> None:
        # 退出时清理所有子进程（相机 / YOLO / RGBD 等）
        for name, proc in self._processes.items():
            try:
                if proc.is_running():
                    proc.stop(timeout=3.0)
            except Exception:
                pass
        self._gs_destroy()
        super().destroy_node()


# ======================================================================
# Flask App 工厂
# ======================================================================
def create_app(node: WebPanelNode) -> Flask:
    frontend_dir = _resolve_frontend_dir()
    node.get_logger().info(f"[Web] 前端目录: {frontend_dir}")

    app = Flask(
        __name__,
        static_folder=str(frontend_dir),
        static_url_path="/static",
    )
    # 关闭 Flask 自身 log 的噪声
    import logging
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    @app.route("/")
    def index():
        return send_from_directory(str(frontend_dir), "index.html")

    @app.route("/stream/raw")
    def stream_raw():
        return Response(node.mjpeg_generator("raw"),
                        mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/stream/detection")
    def stream_det():
        return Response(node.mjpeg_generator("annotated"),
                        mimetype="multipart/x-mixed-replace; boundary=frame")

    @app.route("/api/state")
    def api_state():
        since = int(request.args.get("since", 0))
        return jsonify(node.get_state_snapshot(since))

    @app.route("/api/version")
    def api_version():
        # 版本由镜像 APP_VERSION 环境变量注入（CI 用 Tag 名注入）
        return jsonify({"version": os.environ.get("APP_VERSION") or "dev"})

    @app.route("/api/config", methods=["GET"])
    def api_config_get():
        return jsonify({
            "values": node.get_config(),
            "schema": node.get_config_schema(),
        })

    @app.route("/api/config", methods=["POST"])
    def api_config_set():
        data = request.get_json(force=True, silent=True) or {}
        result = node.set_config(data)
        return jsonify({"ok": True, **result})

    def _cmd_route(fn):
        try:
            fn()
            return jsonify({"ok": True})
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/cmd/manual", methods=["POST"])
    def cmd_manual():
        data = request.get_json(force=True, silent=True) or {}
        vx = float(data.get("vx", 0.0))
        vy = float(data.get("vy", 0.0))
        vyaw = float(data.get("vyaw", 0.0))
        # 速度钳位
        vx = max(-1.0, min(1.0, vx))
        vy = max(-0.5, min(0.5, vy))
        vyaw = max(-1.0, min(1.0, vyaw))
        return _cmd_route(lambda: node.cmd_manual(vx, vy, vyaw))

    @app.route("/api/cmd/stop", methods=["POST"])
    def cmd_stop():
        return _cmd_route(node.cmd_stop)

    @app.route("/api/cmd/search", methods=["POST"])
    def cmd_search():
        return _cmd_route(node.cmd_search)

    @app.route("/api/cmd/grab", methods=["POST"])
    def cmd_grab():
        return _cmd_route(node.cmd_grab)

    @app.route("/api/cmd/putdown", methods=["POST"])
    def cmd_putdown():
        return _cmd_route(node.cmd_put_down)

    @app.route("/api/cmd/turn_putdown", methods=["POST"])
    def cmd_turn_putdown():
        return _cmd_route(node.cmd_turn_put_down)

    @app.route("/api/cmd/left_putdown", methods=["POST"])
    def cmd_left_putdown():
        return _cmd_route(node.cmd_left_put_down)

    @app.route("/api/cmd/squat", methods=["POST"])
    def cmd_squat():
        return _cmd_route(node.cmd_squat)

    @app.route("/api/cmd/stand_up", methods=["POST"])
    def cmd_stand_up():
        threading.Thread(target=node.cmd_stand_up, daemon=True).start()
        return jsonify({"ok": True})

    @app.route("/api/cmd/leg_squat", methods=["POST"])
    def cmd_leg_squat():
        threading.Thread(target=node.cmd_leg_squat, daemon=True).start()
        return jsonify({"ok": True})

    @app.route("/api/cmd/leg_stand", methods=["POST"])
    def cmd_leg_stand():
        threading.Thread(target=node.cmd_leg_stand, daemon=True).start()
        return jsonify({"ok": True})

    @app.route("/api/cmd/auto_execute", methods=["POST"])
    def cmd_auto_execute():
        try:
            res = node.cmd_auto_execute()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/cmd/auto_full", methods=["POST"])
    def cmd_auto_full():
        try:
            res = node.cmd_auto_full()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/cmd/auto_direct", methods=["POST"])
    def cmd_auto_direct():
        try:
            res = node.cmd_auto_direct()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/cmd/auto_direct_full", methods=["POST"])
    def cmd_auto_direct_full():
        try:
            res = node.cmd_auto_direct_full()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/cmd/auto_stop", methods=["POST"])
    def cmd_auto_stop():
        try:
            res = node.cmd_auto_stop()
            return jsonify(res), 200
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/cmd/auto_status", methods=["GET"])
    def cmd_auto_status():
        return jsonify(node.get_auto_pipeline_status())

    # ---- 上肢调试 ----
    @app.route("/api/arm_debug/start", methods=["POST"])
    def api_arm_debug_start():
        try:
            return jsonify(node.cmd_arm_debug_start()), 200
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/arm_debug/stop", methods=["POST"])
    def api_arm_debug_stop():
        try:
            return jsonify(node.cmd_arm_debug_stop()), 200
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/arm_debug/send", methods=["POST"])
    def api_arm_debug_send():
        data = request.get_json(force=True, silent=True) or {}
        angles = data.get("angles", [])
        try:
            return jsonify(node.cmd_arm_debug_send(angles)), 200
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/arm_debug/status", methods=["GET"])
    def api_arm_debug_status():
        return jsonify(node.get_arm_debug_status())

    @app.route("/api/arm_debug/presets", methods=["GET"])
    def api_arm_debug_presets():
        """返回预设姿势列表（硬编码，不导入 arm_debug 避免加载 unitree_sdk2py）。"""
        # 与 arm_debug.py PRESETS 保持同步
        presets = [
            {"key": "reach_forward", "name": "伸手接近", "angles": [-0.5, 0.6, -0.25, -0.45, -1.2, -0.5, -0.6, 0.25, -0.45, 1.2, 0.0, 0.0, 0.0]},
            {"key": "arms_up",       "name": "抬起目标", "angles": [-0.7, 0.7, 0.0, 0.5, -0.8, -0.7, -0.7, 0.0, 0.5, 0.8, 0.0, 0.0, 0.0]},
            {"key": "pray",          "name": "夹紧保持", "angles": [-0.7, -0.65, 0.23, 0.0, 1.2, -0.7, 0.65, -0.23, 0.0, -1.2, 0.0, 0.0, 0.0]},
            {"key": "wave",          "name": "伸展下放", "angles": [-0.6, -0.58, 0.2, 0.05, 1.2, -0.6, 0.58, -0.2, 0.05, -1.2, 0.0, 0.0, 0.0]},
            {"key": "wave_body",     "name": "自然下垂", "angles": [-0.7, 0.7, 0.0, 0.6, -0.8, -0.7, -0.7, 0.0, 0.6, 0.8, 0.0, 0.0, 0.0]},
            {"key": "leg_squat",     "name": "蹲下姿态", "angles": [0.5,0.1,0.0,-1.0,0.3,0.0, 0.5,-0.1,0.0,-1.0,0.3,0.0, 0.0, 0.0,0.0,0.0,0.0,0.0, 0.0,0.0,0.0,0.0,0.0]},
            {"key": "leg_stand",     "name": "站立姿态", "angles": [0,0,0,0,0,0, 0,0,0,0,0,0, 0.0, 0,0,0,0,0, 0,0,0,0,0]},
        ]
        return jsonify({"ok": True, "presets": presets})

    # ---- 姿态序列管理 ----
    @app.route("/api/arm_poses", methods=["GET"])
    def api_arm_poses_get():
        return jsonify(node.get_arm_poses())

    @app.route("/api/arm_poses", methods=["POST"])
    def api_arm_poses_set():
        data = request.get_json(force=True, silent=True) or {}
        print(f"[arm_poses] POST 接收: poses={len(data.get('poses',{}))}个, seqs={list(data.get('sequences',{}).keys())}", flush=True)
        res = node.set_arm_poses(data)
        if not res.get("ok"):
            print(f"[arm_poses] 保存失败: {res.get('error')}", flush=True)
        else:
            print(f"[arm_poses] 保存成功: {node._resolve_arm_poses_path()}", flush=True)
        code = 200 if res.get("ok") else 400
        return jsonify(res), code

    @app.route("/api/arm_poses/run/<sequence_name>", methods=["POST"])
    def api_arm_poses_run(sequence_name):
        try:
            res = node.cmd_arm_seq_run(sequence_name)
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/arm_poses/run/status", methods=["GET"])
    def api_arm_poses_run_status():
        return jsonify(node.get_arm_seq_status())

    # ---- 相机驱动 ----
    @app.route("/api/camera/start", methods=["POST"])
    def api_camera_start():
        try:
            res = node.cmd_camera_start()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/camera/stop", methods=["POST"])
    def api_camera_stop():
        try:
            res = node.cmd_camera_stop()
            code = 200 if res.get("ok") else 400
            return jsonify(res), code
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/camera/status", methods=["GET"])
    def api_camera_status():
        return jsonify({
            **node._camera.status(),
            "logs": node._camera.recent_logs(80),
        })

    @app.route("/api/camera/params", methods=["POST"])
    def api_camera_params():
        data = request.get_json(force=True, silent=True) or {}
        return jsonify(node.cmd_camera_set(data))

    # ---- 通用进程控制（camera / yolo / rgbd）----
    @app.route("/api/process/<name>/start", methods=["POST"])
    def api_proc_start(name):
        try:
            res = node.cmd_process_start(name)
            return jsonify(res), 200 if res.get("ok") else 400
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/process/<name>/stop", methods=["POST"])
    def api_proc_stop(name):
        try:
            res = node.cmd_process_stop(name)
            return jsonify(res), 200 if res.get("ok") else 400
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 400

    @app.route("/api/process/<name>/status", methods=["GET"])
    def api_proc_status(name):
        proc = node.get_process(name)
        if proc is None:
            return jsonify({"ok": False, "error": f"unknown process: {name}"}), 404
        return jsonify({**proc.status(), "logs": proc.recent_logs(80)})

    @app.route("/api/process/<name>/params", methods=["POST"])
    def api_proc_params(name):
        data = request.get_json(force=True, silent=True) or {}
        return jsonify(node.cmd_process_set(name, data))

    # ---- 系统环境自动检测 ----
    @app.route("/api/env/detect", methods=["GET"])
    def api_env_detect():
        """返回自动检测到的环境路径（供前端显示 placeholder / 填入表单）。"""
        from g1_yolo_nav_py._dds_compat import auto_detect_cyclonedds, auto_detect_sdk_path
        return jsonify({
            "network_interface": node._gs_net_iface or "",
            "cyclonedds_home":   node._gs_cyclonedds_home or auto_detect_cyclonedds(),
            "sdk_python_path":   node._gs_sdk_python_path or auto_detect_sdk_path(),
            "arm_script_dir":    node._gs_arm_dir or "",
            "python_executable": get_venv_python(),
            "virtual_env":       os.environ.get("VIRTUAL_ENV", ""),
        })

    # ---- 动作模仿 ----
    @app.route("/api/mimic/list", methods=["GET"])
    def api_mimic_list():
        """列出 config/motion_data/ 下可用的动作数据文件。"""
        # 搜索多个候选目录：install 目录、开发源码目录
        pkg_root = Path(node._gs_arm_dir).parent
        candidates = [
            pkg_root / "config" / "motion_data",  # install 或开发源码
        ]
        # 开发源码树：从 arm/ 向上找 src/g1_yolo_nav_py/config/motion_data
        arm_here = Path(node._gs_arm_dir).resolve()
        for _ in range(5):
            cand = arm_here / "config" / "motion_data"
            if cand.is_dir():
                candidates.append(cand)
                break
            arm_here = arm_here.parent

        motion_dir = None
        for c in candidates:
            if c.is_dir():
                motion_dir = c
                break

        motions = []
        if motion_dir and motion_dir.is_dir():
            for f in sorted(motion_dir.glob("*.json")):
                try:
                    data = json.loads(f.read_text(encoding="utf-8"))
                    motions.append({
                        "file": f.name,
                        "name": data.get("name", f.stem),
                        "frames": len(data.get("frames", [])),
                        "transition_time": data.get("transition_time", 2.0),
                        "loop": data.get("loop", False),
                    })
                except Exception:
                    motions.append({"file": f.name, "name": f.stem, "frames": 0,
                                    "transition_time": 2.0, "loop": False})
        return jsonify({"motions": motions})

    @app.route("/api/mimic/start/<path:filename>", methods=["POST"])
    def api_mimic_start(filename):
        if node._mimic_proc is not None and node._mimic_proc.poll() is None:
            return jsonify({"ok": False, "error": "动作模仿正在执行中"}), 400

        # 查找 motion_data 目录（与 api_mimic_list 相同逻辑）
        pkg_root = Path(node._gs_arm_dir).parent
        motion_dir = pkg_root / "config" / "motion_data"
        if not motion_dir.is_dir():
            # 开发源码树回退
            arm_here = Path(node._gs_arm_dir).resolve()
            for _ in range(5):
                cand = arm_here / "config" / "motion_data"
                if cand.is_dir():
                    motion_dir = cand
                    break
                arm_here = arm_here.parent

        data_path = motion_dir / filename
        if not data_path.is_file():
            return jsonify({"ok": False, "error": f"文件不存在: {filename}"}), 400

        arm_dir = Path(node._gs_arm_dir)
        script = str(arm_dir / "arm_motion_mimic.py")
        if not Path(script).is_file():
            return jsonify({"ok": False, "error": f"脚本不存在: {script}"}), 400

        python = get_venv_python()
        env = build_isolated_env()
        args = [python, script, str(data_path)]
        if node._gs_net_iface:
            args.append(node._gs_net_iface)

        # 循环参数
        loop = request.args.get("loop", "").lower() in ("true", "1", "yes")
        if loop:
            args.append("--loop")

        try:
            node._mimic_proc = subprocess.Popen(
                args,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                env=env,
                cwd=str(arm_dir),
            )
            threading.Thread(
                target=node._read_arm_debug_output,
                args=(node._mimic_proc,),
                daemon=True,
            ).start()
            node._append_log(f"[mimic] 启动动作模仿: {filename} (pid={node._mimic_proc.pid})")
            return jsonify({"ok": True, "msg": f"动作模仿已启动: {filename}"})
        except Exception as e:
            return jsonify({"ok": False, "error": str(e)}), 500

    @app.route("/api/mimic/stop", methods=["POST"])
    def api_mimic_stop():
        if node._mimic_proc is not None and node._mimic_proc.poll() is None:
            try:
                node._mimic_proc.stdin.write(b'{"stop":true}\n')
                node._mimic_proc.stdin.flush()
            except Exception:
                node._mimic_proc.terminate()
            node._append_log("[mimic] 已发送停止请求")
        return jsonify({"ok": True})

    @app.route("/api/mimic/status", methods=["GET"])
    def api_mimic_status():
        if node._mimic_proc is None:
            return jsonify({"running": False})
        poll = node._mimic_proc.poll()
        if poll is not None:
            node._mimic_proc = None
            return jsonify({"running": False})
        # 尝试从子进程 stdout 获取状态（arm_motion_mimic 的 HTTP API 在 8765 端口）
        try:
            import urllib.request
            resp = urllib.request.urlopen("http://127.0.0.1:8765/api/motion/status", timeout=1)
            status = json.loads(resp.read().decode("utf-8"))
            return jsonify(status)
        except Exception:
            return jsonify({"running": True, "current_frame": 0, "total_frames": 0,
                           "progress": 0, "total_progress": 0, "current_image": ""})

    @app.route("/api/mimic/image/<path:img_path>", methods=["GET"])
    def api_mimic_image(img_path):
        """提供动作数据中的参考图片。"""
        # img_path 是相对于 config/ 目录的路径（如 motion_data/demo/frame_001.jpg）
        pkg_root = Path(node._gs_arm_dir).parent
        full_path = pkg_root / "config" / img_path
        if full_path.is_file():
            return send_from_directory(str(full_path.parent), full_path.name)
        # 开发源码树回退
        arm_here = Path(node._gs_arm_dir).resolve()
        for _ in range(5):
            cand = arm_here / "config" / img_path
            if cand.is_file():
                return send_from_directory(str(cand.parent), cand.name)
            arm_here = arm_here.parent
            return send_from_directory(str(full_path.parent), full_path.name)
        return "", 404

    # ---- TTS 语音播报 ----
    @app.route("/api/tts/speak", methods=["POST"])
    def api_tts_speak():
        """播报文字：启动 TTS 子进程（如未启动）并通过 stdin 发送文字。"""
        data = request.get_json(force=True, silent=True) or {}
        text = data.get("text", "").strip()
        if not text:
            return jsonify({"ok": False, "error": "文字不能为空"}), 400
        volume = data.get("volume", 85)

        # 启动 TTS 子进程（懒启动，首次播报时创建）
        if node._tts_proc is None or node._tts_proc.poll() is not None:
            arm_dir = Path(node._gs_arm_dir)
            script = str(arm_dir / "tts_speak.py")
            if not Path(script).is_file():
                return jsonify({"ok": False, "error": f"脚本不存在: {script}"}), 400

            python = get_venv_python()
            env = build_isolated_env()
            args = [python, script]
            if node._gs_net_iface:
                args.append(node._gs_net_iface)

            try:
                node._tts_proc = subprocess.Popen(
                    args,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    env=env,
                    cwd=str(arm_dir),
                )
                threading.Thread(
                    target=node._read_arm_debug_output,
                    args=(node._tts_proc,),
                    daemon=True,
                ).start()
                node._append_log(f"[tts] TTS 服务已启动 (pid={node._tts_proc.pid})")
                # 等待就绪
                time.sleep(0.5)
            except Exception as e:
                return jsonify({"ok": False, "error": str(e)}), 500

        # 通过 stdin 发送播报命令
        try:
            cmd = json.dumps({"text": text, "volume": int(volume)}, ensure_ascii=False)
            node._tts_proc.stdin.write((cmd + "\n").encode("utf-8"))
            node._tts_proc.stdin.flush()
            node._append_log(f"[tts] 播报: {text[:30]}")
            return jsonify({"ok": True, "text": text})
        except Exception as e:
            node._tts_proc = None
            return jsonify({"ok": False, "error": f"发送失败: {e}"}), 500

    @app.route("/api/tts/stop", methods=["POST"])
    def api_tts_stop():
        """停止 TTS 子进程。"""
        if node._tts_proc is not None and node._tts_proc.poll() is None:
            try:
                node._tts_proc.stdin.write(b'{"stop":true}\n')
                node._tts_proc.stdin.flush()
            except Exception:
                node._tts_proc.terminate()
            node._tts_proc = None
            node._append_log("[tts] TTS 服务已停止")
        return jsonify({"ok": True})

    @app.route("/api/tts/status", methods=["GET"])
    def api_tts_status():
        if node._tts_proc is None:
            return jsonify({"running": False})
        poll = node._tts_proc.poll()
        if poll is not None:
            node._tts_proc = None
            return jsonify({"running": False})
        return jsonify({"running": True, "pid": node._tts_proc.pid})

    return app


# ======================================================================
# 主入口
# ======================================================================
def main(args=None):
    """启动 ROS2 节点 + Flask 服务器。

    ROS2 spin 在后台线程，Flask 在主线程（threaded=True 以支持 MJPEG 并发）。
    """
    rclpy.init(args=args)
    node = WebPanelNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = create_app(node)
    try:
        # threaded=True 让 MJPEG 流和 API 请求并发处理
        app.run(
            host=node._http_host,
            port=node._http_port,
            threaded=True,
            debug=False,
            use_reloader=False,
        )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

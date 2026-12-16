# syntax=docker/dockerfile:1

# =============================================================================
# G1 NavGrasp 容器镜像
#
# 两个 target：
#   mock   — 纯 Flask 前端预览（零 ROS2 依赖），可独立运行
#   robot  — 真机完整环境（ROS2 Foxy + 视觉 + unitree SDK），需映射宿主机硬件
#
# 构建：
#   docker build --target mock   -t g1-navgrasp:mock .
#   docker build --target robot  -t g1-navgrasp:robot .
# 运行见 README「容器化 / 制品」与 docker-compose.yml。
# =============================================================================

ARG ROS_IMAGE=osrf/ros:foxy-desktop
# 版本号由 CI 通过 --build-arg APP_VERSION=<Tag 去掉 v> 注入，源码里不写版本数字
ARG APP_VERSION=dev

# ---------- 阶段 1：前端 mock（轻量，零 ROS2） ----------
FROM python:3.8-slim AS mock

ARG APP_VERSION
ENV PYTHONUNBUFFERED=1 \
    DEV_HOST=0.0.0.0 \
    DEV_PORT=8080 \
    APP_VERSION=${APP_VERSION}

WORKDIR /app
COPY requirements.txt ./
RUN pip install --no-cache-dir flask pillow

COPY src/web_frontend ./web_frontend
EXPOSE 8080
CMD ["python", "web_frontend/dev_server.py"]

# ---------- 阶段 2：真机完整环境 ----------
FROM ${ROS_IMAGE} AS robot

ARG APP_VERSION
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    APP_VERSION=${APP_VERSION}

WORKDIR /root/g1act_ws/manact_ws

# ROS2 / 视觉 / DDS 系统依赖。unitree_sdk2py 由宿主机挂载（非 PyPI 包）。
# RealSense 内核驱动需在宿主机安装（容器共享内核，DKMS 装了无效）；
# ros-foxy-realsense2-camera 已提供运行时库，无需 Intel 官方源里的 librealsense2-dev/dkms。
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-colcon-common-extensions \
        ros-foxy-vision-msgs \
        ros-foxy-cv-bridge \
        ros-foxy-realsense2-camera \
        ros-foxy-nav2-bringup \
        python3-opencv \
        python3-numpy \
        unzip \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt ./
# Ultralytics 的默认依赖会拉 CUDA 版 PyTorch（torch + 约 2.6GB 的 nvidia-* 库），
# 但容器不映射 NVIDIA GPU，这套库完全用不上，是镜像膨胀到 3.9G 的主因。
# 先从 CPU 专用源锁定 CPU 版，下一步装 requirements.txt 时依赖已满足，不会再拉 CUDA 版。
RUN pip3 install --no-cache-dir --timeout 120 --retries 10 \
        --index-url https://download.pytorch.org/whl/cpu \
        torch==2.4.1+cpu torchvision==0.19.1+cpu
RUN pip3 install --no-cache-dir --timeout 120 --retries 10 -r requirements.txt

# 项目源码；模型权重 (*.pt) 被 .gitignore 排除，需在运行时挂载。
COPY src ./src

# 可选：unitree_sdk2py 不在 PyPI 上，用构建参数从本地目录拷贝进镜像。
#   docker build --target robot --build-arg UNITREE_SDK2PY_SRC=/path/to/unitree_sdk2py ...
# 不传则运行时挂载宿主机的 SDK 目录（见 docker-compose.yml）。
ARG UNITREE_SDK2PY_SRC=
RUN if [ -n "${UNITREE_SDK2PY_SRC}" ]; then \
        cp -r "${UNITREE_SDK2PY_SRC}" /root/unitree_sdk2py && \
        pip3 install --no-cache-dir /root/unitree_sdk2py; \
    else \
        echo "unitree_sdk2py not baked in; mount it at runtime via PYTHONPATH"; \
    fi

# 编译 ROS2 包（失败不阻断镜像构建，便于在无目标架构的 CI 上出镜像）。
RUN colcon build --packages-select g1_yolo_nav_py || \
    echo "WARNING: colcon build failed; re-run inside container on target hardware"

EXPOSE 8080
# 真机运行必须映射：--network host、RealSense USB、DDS 网卡与模型目录。
# 示例见 docker-compose.yml 与 README。
CMD ["/bin/bash", "-lc", "source /opt/ros/foxy/setup.bash && source install/setup.bash && ros2 run g1_yolo_nav_py web_panel"]

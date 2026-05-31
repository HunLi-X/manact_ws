#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 通用序列执行器 (run_seq.py)
=====================================
从 arm_poses.json 读取指定序列并执行。

运行：
    python3 run_seq.py my_custom_seq       # 执行 sequences.my_custom_seq
    python3 run_seq.py my_custom_seq eth0  # 指定网络接口
"""

import json
import time
import sys
from pathlib import Path

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from arm_common import BaseArmController, build_timeline


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 run_seq.py <sequence_name> [network_interface]")
        sys.exit(1)

    seq_name = sys.argv[1]
    config_path = Path(__file__).resolve().parent.parent / "config" / "arm_poses.json"

    try:
        data = json.loads(config_path.read_text(encoding="utf-8"))
        poses = data["poses"]
        seq = data["sequences"][seq_name]
    except KeyError:
        print(f"ERROR: 序列 '{seq_name}' 未找到", file=sys.stderr)
        sys.exit(1)
    except Exception as e:
        print(f"ERROR: 读取 arm_poses.json 失败: {e}", file=sys.stderr)
        sys.exit(1)

    sequence = []
    for entry in seq:
        p = poses[entry["key"]]
        sequence.append((p["name"], list(p["angles"]), float(entry.get("hold", 3.0))))

    print(f"执行序列: {seq_name}")
    for name, _, hold in sequence:
        print(f"  {name} ({hold}s)")

    # DDS 初始化
    iface = sys.argv[2] if len(sys.argv) > 2 else None
    if iface:
        ChannelFactoryInitialize(0, iface)
    else:
        ChannelFactoryInitialize(0)

    class SeqController(BaseArmController):
        def _build_timeline(self):
            self.timeline, self.total_time = build_timeline(
                self.poses, self.transition_time,
                include_init_zero=True, include_final_zero=False, include_release=True,
            )

    ctrl = SeqController(sequence, transition_time=3.0)
    ctrl.Init()
    ctrl.Start()

    start = time.time()
    while not ctrl.done:
        time.sleep(1)

    total = time.time() - start
    print(f"  序列完成 ({total:.0f}s)")


if __name__ == '__main__':
    main()

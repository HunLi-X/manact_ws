#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 下肢站起控制 (leg_stand) — 低层 DDS 控制
=============================================
通过 rt/lowcmd 通道控制 12 个腿关节平滑恢复到站立位置。
"""

import time
import sys
import threading

import numpy as np

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelFactoryInitialize
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.utils.thread import RecurrentThread
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient

LEG_JOINTS  = [0,1,2,3,4,5, 6,7,8,9,10,11]
WAIST_JOINTS = [12]
ARM_JOINTS   = [15,16,17,18,19, 22,23,24,25,26]
ALL_JOINTS   = LEG_JOINTS + WAIST_JOINTS + ARM_JOINTS

Kp = [60,60,60,100,40,40, 60,60,60,100,40,40, 60, 40,40,40,40,40, 40,40,40,40,40]
Kd = [1,1,1,2,1,1, 1,1,1,2,1,1, 1, 1,1,1,1,1, 1,1,1,1,1]

G1_NUM_MOTOR = len(ALL_JOINTS)


def _pose_stand():
    """站立姿态 — 腿归零。"""
    return [0.0] * len(LEG_JOINTS)


class LegControl:
    def __init__(self, target_leg_angles: list, duration: float = 3.0):
        self._target = list(target_leg_angles)
        self._duration = duration
        self._dt = 0.02
        self._time = 0.0
        self._lock = threading.Lock()
        self.low_cmd = unitree_hg_msg_dds__LowCmd_()
        self.low_state = None
        self.crc = CRC()
        self._mode_machine = 0
        self._mode_ready = threading.Event()
        self.done = False

    def init(self):
        ms = MotionSwitcherClient()
        ms.SetTimeout(5.0)
        ms.Init()
        status, result = ms.CheckMode()
        print(f"[leg] MotionSwitcher: status={status}, mode={result}", file=sys.stderr)
        mode_name = result.get('name', '')
        while mode_name:
            ms.ReleaseMode()
            time.sleep(1)
            status, result = ms.CheckMode()
            mode_name = result.get('name', '')

        self._pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        self._pub.Init()
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._on_state, 10)

    def start(self):
        self._thread = RecurrentThread(interval=self._dt, target=self._tick, name="leg")
        t0 = time.time()
        while not self._mode_ready.is_set():
            if time.time() - t0 > 10.0:
                raise TimeoutError("未收到 mode_machine")
            time.sleep(0.1)
        self._thread.Start()

    def _on_state(self, msg: LowState_):
        with self._lock:
            self.low_state = msg
        if not self._mode_ready.is_set():
            self._mode_machine = msg.mode_machine
            self._mode_ready.set()

    def _tick(self):
        with self._lock:
            state = self.low_state
        if state is None:
            return

        self._time += self._dt
        ratio = np.clip(self._time / self._duration, 0.0, 1.0)

        for idx, j in enumerate(ALL_JOINTS):
            cur = float(state.motor_state[j].q)
            if j in LEG_JOINTS:
                leg_i = LEG_JOINTS.index(j)
                tgt = self._target[leg_i]
            else:
                tgt = cur
            self.low_cmd.motor_cmd[j].mode = 1
            self.low_cmd.motor_cmd[j].tau = 0.0
            self.low_cmd.motor_cmd[j].q = cur + ratio * (tgt - cur)
            self.low_cmd.motor_cmd[j].dq = 0.0
            self.low_cmd.motor_cmd[j].kp = Kp[idx]
            self.low_cmd.motor_cmd[j].kd = Kd[idx]

        self.low_cmd.mode_pr = 0
        self.low_cmd.mode_machine = self._mode_machine
        self.low_cmd.crc = self.crc.Crc(self.low_cmd)
        self._pub.Write(self.low_cmd)

        if self._time >= self._duration * 1.2:
            for j in ALL_JOINTS:
                self.low_cmd.motor_cmd[j].kp = 0.0
                self.low_cmd.motor_cmd[j].kd = 0.0
                self.low_cmd.motor_cmd[j].mode = 0
            self.low_cmd.crc = self.crc.Crc(self.low_cmd)
            self._pub.Write(self.low_cmd)
            self.done = True


if __name__ == '__main__':
    print("WARNING: 确保机器人周围无障碍物，有人监护!")
    if sys.stdin.isatty():
        input("按 Enter 开始站起...")

    if len(sys.argv) > 1:
        ChannelFactoryInitialize(0, sys.argv[1])
    else:
        ChannelFactoryInitialize(0)

    ctrl = LegControl(_pose_stand(), duration=3.0)
    ctrl.init()
    ctrl.start()

    while not ctrl.done:
        time.sleep(1)
    print("  站起完成")

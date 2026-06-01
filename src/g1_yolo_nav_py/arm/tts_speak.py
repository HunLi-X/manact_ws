#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 TTS 语音播报 (tts_speak.py)
=================================
通过 stdin 接收 JSON 命令，调用 AudioClient.TtsMaker 播报文字。

stdin 协议（每行一个 JSON）：
    {"text": "你好", "volume": 85}   — 播报文字，volume 可选（0-100）
    {"set_volume": 80}               — 设置音量
    {"stop": true}                   — 退出

运行：
    python3 tts_speak.py           # 自动检测网络接口
    python3 tts_speak.py eth0      # 指定网络接口
"""

import json
import time
import sys

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else None
    if iface:
        ChannelFactoryInitialize(0, iface)
    else:
        ChannelFactoryInitialize(0)

    audio = AudioClient()
    audio.SetTimeout(10.0)
    audio.Init()

    print("[tts] 就绪", flush=True)

    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue

        if msg.get("stop"):
            print(json.dumps({"stopped": True}), flush=True)
            return

        if "set_volume" in msg:
            vol = int(msg["set_volume"])
            audio.SetVolume(vol)
            print(json.dumps({"ok": True, "volume": vol}), flush=True)
            continue

        text = msg.get("text", "").strip()
        if not text:
            continue

        vol = msg.get("volume")
        if vol is not None:
            audio.SetVolume(int(vol))

        audio.TtsMaker(text, 0)
        print(json.dumps({"ok": True, "text": text}), flush=True)


if __name__ == "__main__":
    main()

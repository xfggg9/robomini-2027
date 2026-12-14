#!/usr/bin/env python3
"""STM32 麦轮串口 v2 主机测试工具（帧：$LEN,PAYLOAD*CRC8\\r\\n）。

用法示例：
  python3 uart_control.py --port /dev/ttyUSB0 --version
  python3 uart_control.py --port /dev/ttyUSB0 --mv 136 0 0
  python3 uart_control.py --port /dev/ttyUSB0 --mv 136 0 0 --repeat 20 --rate 20
  python3 uart_control.py --port /dev/ttyUSB0 --stop
  python3 uart_control.py --port /dev/ttyUSB0 --w 200 200 200 200
"""
from __future__ import annotations

import argparse
import sys
import time

import serial


def crc8_ccitt(data: bytes) -> int:
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(payload: str) -> bytes:
    body = payload.encode("ascii")
    n = len(body)
    return f"${n},{payload}*{crc8_ccitt(body):02X}\r\n".encode("ascii")


def read_response(port: serial.Serial, timeout: float = 0.3) -> bytes:
    deadline = time.time() + timeout
    out = bytearray()
    while time.time() < deadline:
        n = port.in_waiting
        if n:
            out.extend(port.read(n))
            deadline = time.time() + 0.05
        else:
            time.sleep(0.005)
    return bytes(out)


def main() -> int:
    p = argparse.ArgumentParser(description="STM32 麦轮串口 v2 测试")
    p.add_argument("--port", required=True, help="如 /dev/ttyUSB0（HC-05 配对后的 rfcomm 也可）")
    p.add_argument("--baud", type=int, default=9600)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--version", action="store_true")
    g.add_argument("--ping", action="store_true")
    g.add_argument("--stop", action="store_true")
    g.add_argument("--mv", nargs=3, type=int, metavar=("VX_MM_S", "VY_MM_S", "WZ_MRAD_S"))
    g.add_argument("--w", nargs=4, type=int, metavar=("FL", "FR", "RL", "RR"),
                   help="轮速 -1000..1000，统一轮序 FL,FR,RL,RR")
    p.add_argument("--repeat", type=int, default=1, help="MV 重复次数（建议 20Hz 发送）")
    p.add_argument("--rate", type=float, default=20.0, help="MV 发送频率 Hz")
    p.add_argument("--timeout", type=float, default=0.3, help="读回复超时 s")
    a = p.parse_args()

    if a.version:
        payload = "V"
    elif a.ping:
        payload = "P"
    elif a.stop:
        payload = "S"
    elif a.mv:
        payload = "MV,%d,%d,%d" % tuple(a.mv)
    else:
        payload = "W,%d,%d,%d,%d" % tuple(a.w)

    try:
        with serial.Serial(a.port, a.baud, timeout=0.1) as port:
            time.sleep(0.15)
            port.reset_input_buffer()
            repeats = a.repeat if a.mv else 1
            for i in range(repeats):
                port.write(frame(payload))
                port.flush()
                resp = read_response(port, a.timeout)
                print(f"TX {payload} -> {resp!r}")
                if i + 1 < repeats:
                    time.sleep(1.0 / max(1.0, a.rate))
            if a.mv:
                # 测试结束自动松手：发 S 立即制动
                port.write(frame("S"))
                print(f"TX S -> {read_response(port, a.timeout)!r}")
    except serial.SerialException as exc:
        print(f"串口错误: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

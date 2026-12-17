#!/usr/bin/env python3
"""STM32 麦轮串口 v2 主机测试工具（帧：$LEN,PAYLOAD*CRC8\\r\\n）。

串口 9600 8N1 下建议持续发送频率 ≤20 Hz（MV 帧约 19 B；W 帧更长），
固件 100 ms 无命令会自动短路制动。``--repeat`` 仅用于 MV 测试：按 ``1/rate``
固定周期发送，不逐帧阻塞等待回复；结束时发 ``S`` 并读取最终回复。

用法示例：
  python3 uart_control.py --port /dev/ttyUSB0 --version
  python3 uart_control.py --port /dev/ttyUSB0 --mv 136 0 0
  python3 uart_control.py --port /dev/ttyUSB0 --mv 100 0 0 --repeat 20 --rate 20
  python3 uart_control.py --port /dev/ttyUSB0 --stop
  python3 uart_control.py --port /dev/ttyUSB0 --w 200 200 200 200
"""
from __future__ import annotations

import argparse
import sys
import time

try:
    import serial
except ImportError:  # 允许 --help 和文档 CRC 测试在无 pyserial 环境运行
    serial = None  # type: ignore[assignment]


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


def drain_available(port: serial.Serial) -> bytes:
    """非阻塞读取当前已到达的字节；绝不等待静默。"""
    out = bytearray()
    while True:
        n = port.in_waiting
        if not n:
            break
        out.extend(port.read(n))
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
    p.add_argument("--repeat", type=int, default=1,
                   help="MV 重复次数（仅 --mv 生效；按 --rate 固定周期发送）")
    p.add_argument("--rate", type=float, default=20.0,
                   help="MV 发送频率 Hz（9600 8N1 下建议 ≤20）")
    p.add_argument("--timeout", type=float, default=0.3, help="读回复超时 s")
    a = p.parse_args()
    if serial is None:
        print("需要 pyserial：pip install pyserial", file=sys.stderr)
        return 2

    is_mv = a.mv is not None
    if a.version:
        payload = "V"
    elif a.ping:
        payload = "P"
    elif a.stop:
        payload = "S"
    elif is_mv:
        payload = "MV,%d,%d,%d" % tuple(a.mv)
    else:
        payload = "W,%d,%d,%d,%d" % tuple(a.w)

    try:
        with serial.Serial(a.port, a.baud, timeout=0.1) as port:
            time.sleep(0.15)
            port.reset_input_buffer()
            if is_mv:
                repeats = max(1, int(a.repeat))
                rate = max(1.0, float(a.rate))
                period = 1.0 / rate
                print(f"TX {payload} x{repeats} @ {rate:.1f} Hz (fixed period {period * 1000:.1f} ms)")
                stream_rx = bytearray()
                next_t = time.monotonic()
                for _ in range(repeats):
                    port.write(frame(payload))
                    port.flush()
                    # 非阻塞排水：避免每帧等 50 ms 静默导致实际频率掉到 ~7–9 Hz。
                    stream_rx += drain_available(port)
                    next_t += period
                    delay = next_t - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    else:
                        next_t = time.monotonic()
                stream_rx += drain_available(port)
                if stream_rx:
                    print(f"RX stream: {len(stream_rx)} B (non-blocking drain) -> {bytes(stream_rx)!r}")
                # 测试结束自动松手：发 S 立即制动；最终回复在这里统一读取。
                port.write(frame("S"))
                port.flush()
                print(f"TX S -> {read_response(port, a.timeout)!r}")
            else:
                if a.repeat != 1:
                    print("提示: --repeat 仅对 --mv 生效", file=sys.stderr)
                port.write(frame(payload))
                port.flush()
                resp = read_response(port, a.timeout)
                print(f"TX {payload} -> {resp!r}")
    except serial.SerialException as exc:
        print(f"串口错误: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

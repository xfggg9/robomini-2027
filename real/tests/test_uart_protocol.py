"""串口 v2 帧与文档示例 CRC 回归测试（不需要 pyserial / STM32 硬件）。

直接加载 ``real/stm32f407/tools/uart_control.py`` 的 ``crc8_ccitt``/``frame``，
保证工具与文档示例（以及固件协议定义）保持同一套 CRC-8/CCITT。
"""

from __future__ import annotations

import importlib.util
import re
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[2]
_TOOL = _REPO_ROOT / "real/stm32f407/tools/uart_control.py"


def _load_tool():
    spec = importlib.util.spec_from_file_location("uart_control_under_test", _TOOL)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


TOOL = _load_tool()
_FRAME_RE = re.compile(r"\$([0-9]+),([^*\r\n`]+)\*([0-9A-Fa-f]{2})")


def test_frame_examples():
    assert TOOL.frame("V") == b"$1,V*A5\r\n"
    assert TOOL.frame("S") == b"$1,S*BE\r\n"
    assert TOOL.frame("MV,136,0,0") == b"$10,MV,136,0,0*9F\r\n"
    assert TOOL.frame("MV,100,0,0") == b"$10,MV,100,0,0*AF\r\n"
    assert TOOL.frame("W,200,200,200,200") == b"$17,W,200,200,200,200*3D\r\n"
    assert TOOL.frame("W,-200,200,200,-200") == b"$19,W,-200,200,200,-200*40\r\n"


def test_doc_frame_examples_have_valid_len_and_crc():
    problems: list[str] = []
    checked = 0
    for doc in sorted((_REPO_ROOT / "real").rglob("*.md")):
        text = doc.read_text(encoding="utf-8")
        for match in _FRAME_RE.finditer(text):
            length, payload, crc = match.groups()
            if len(payload) != int(length):
                problems.append(f"{doc}: LEN {length} != {len(payload)} for {payload!r}")
                continue
            expected = TOOL.crc8_ccitt(payload.encode("ascii"))
            if int(crc, 16) != expected:
                problems.append(f"{doc}: {match.group(0)!r} expected CRC {expected:02X}")
            checked += 1
    assert not problems, "\n".join(problems)
    assert checked >= 10, f"只扫描到 {checked} 个帧示例，检查文档是否被移动/改写"

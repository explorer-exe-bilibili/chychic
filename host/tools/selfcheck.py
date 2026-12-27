#!/usr/bin/env python3
"""部署自检：在目标机上跑一遍，确认代码和依赖都在。

    python3 tools/selfcheck.py

退出码 0 表示全部通过。部署脚本会调它，也可以手动跑。
手机 chroot 里和笔记本上都能跑——笔记本上 cv2 缺失只算警告，不算失败。
"""

from __future__ import annotations

import sys
import traceback
from pathlib import Path

# tools/ 下的脚本要能 import 到上一层的模块
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

FAILED: list[str] = []
WARNED: list[str] = []


def ok(msg: str) -> None:
    print(f"  OK    {msg}")


def fail(msg: str, detail: str = "") -> None:
    print(f"  FAIL  {msg}" + (f"  {detail}" if detail else ""))
    FAILED.append(msg)


def warn(msg: str, detail: str = "") -> None:
    print(f"  WARN  {msg}" + (f"  {detail}" if detail else ""))
    WARNED.append(msg)


def main() -> int:
    print(f"python {sys.version.split()[0]}  {sys.platform}")

    # ---- 纯逻辑模块：缺一个就跑不起来 ----
    print("\n[模块]")
    try:
        import protocol  # noqa: F401

        ok("protocol")
    except Exception as exc:  # noqa: BLE001
        fail("protocol", repr(exc))

    # line_follow / pid 是 STM32 固件 C 模块（stm32/app/Inc），host 侧已无同名
    # Python 模块；精简代码删掉旧 host 文件后不应再把它们当作 host 必检项。
    for name in ("link", "mcu", "params", "imu"):
        try:
            __import__(name)
            ok(name)
        except Exception as exc:  # noqa: BLE001
            fail(name, repr(exc))

    # ---- 协议关键点：版本对不上说明推的是旧代码 ----
    print("\n[协议]")
    try:
        import protocol as p

        checks = {
            "CMD_LF_SPEED": (p.CMD_LF_SPEED, 0x18),
            "FB_LIFT_STATE": (p.FB_LIFT_STATE, 0x82),
        }
        for key, (got, want) in checks.items():
            if got == want:
                ok(f"{key} = 0x{got:02X}")
            else:
                fail(key, f"期望 0x{want:02X}，实际 0x{got:02X}")

        frame = p.encode_lf_speed(150.0, 1)
        if frame[3] == 0x18 and len(frame) == 11:
            ok("encode_lf_speed 帧格式正确")
        else:
            fail("encode_lf_speed 帧格式", frame.hex(" "))
    except Exception:  # noqa: BLE001
        fail("协议自检", traceback.format_exc(limit=1).strip())

    # ---- 硬件相关：手机上有，笔记本上可能没有 ----
    print("\n[依赖]")
    try:
        import cv2

        ok(f"cv2 {cv2.__version__}")
    except Exception as exc:  # noqa: BLE001
        warn("cv2 缺失（视觉不可用，只能跑遥控和循迹）", repr(exc))

    try:
        import numpy

        ok(f"numpy {numpy.__version__}")
    except Exception as exc:  # noqa: BLE001
        warn("numpy 缺失", repr(exc))

    try:
        import serial

        ok(f"pyserial {serial.__version__}")
    except Exception as exc:  # noqa: BLE001
        warn("pyserial 缺失（--port android 走 socket 不需要它）", repr(exc))

    # ---- 视觉包能不能整体 import ----
    print("\n[视觉]")
    try:
        from vision import BlockDetector, RingDetector

        det = BlockDetector()
        rd = RingDetector()
        ok(f"BlockDetector {len(det.colors)} 色 / RingDetector")
        del rd
    except Exception as exc:  # noqa: BLE001
        warn("vision 包不可用", repr(exc))

    # 检测开关模块：视觉线程按它决定每帧跑哪几项（默认只开 qr）
    try:
        from vision import detect_config

        on = [name for name, value in detect_config.snapshot().items() if value]
        ok(f"detect_config 默认开 {'/'.join(on) or '无'}")
    except Exception as exc:  # noqa: BLE001
        warn("detect_config 不可用（视觉检测开关失效）", repr(exc))

    # ---- 汇总 ----
    print()
    if FAILED:
        print(f"失败 {len(FAILED)} 项：" + "、".join(FAILED))
        return 1
    if WARNED:
        print(f"通过，{len(WARNED)} 项警告（不影响纯循迹/遥控）")
    else:
        print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

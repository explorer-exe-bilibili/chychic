#!/usr/bin/env python3
"""align_three 的无硬件回归测试。

覆盖几类曾经出过问题的姿态：
  1. 横向+航向同时偏，两个误差符号相反、加权和会互相抵消；
  2. 对称居中，应该正常到位；
  3. 近距离铲子挡住，只剩一个环，但已经够近；
  4. B 区只看到一个物料（visible_all=False）。

    python3 tools/test_align.py

退出码 0 = 全部通过。
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

# tools/ 下的脚本要能 import 到上一层的模块
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import api


class FakeCtl:
    """只实现 align_three 用到的控制器接口。"""

    def __init__(self, rings=None, blocks=None) -> None:
        self.rings = rings or []
        self.blocks = blocks or []
        self.calls: list[tuple[float, float]] = []
        self._enc = 0

    def running(self) -> bool:
        return True

    def snapshot(self) -> dict:
        return {
            "w": 1280,
            "h": 720,
            "rings": [dict(r) for r in self.rings],
            "blocks": [dict(b) for b in self.blocks],
            "tags": [],
        }

    def go(self, v: float, w: float) -> None:
        self.calls.append((float(v), float(w)))
        # 让 go_mm 的编码器闭环在假控制器里也能走完
        self._enc += int(abs(float(v)) * 0.10 * 7357.9)

    def halt(self) -> None:
        pass

    def set_note(self, text: str) -> None:
        pass

    def enc(self) -> tuple[int, int]:
        return (self._enc, self._enc)

    def yaw(self) -> tuple[float, float]:
        return (0.0, 1e9)


def ring(number: int, offset: float, radius: float = 130.0, dist=None) -> dict:
    return {
        "number": number,
        "cx": 640.0 + offset * 640.0,
        "cy": 300.0,
        "radius": radius,
        "circles": 7,
        "score": 0.9,
        "offset": offset,
        "dist": dist,
    }


def block(color: str, offset: float, bottom: float = 500.0) -> dict:
    return {
        "color": color,
        "cx": 640.0 + offset * 640.0,
        "cy": 380.0,
        "width": 160.0,
        "height": 120.0,
        "area": 19200.0,
        "fill": 0.8,
        "offset": offset,
        "bottom": bottom,
    }


def main() -> int:
    failures: list[str] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        print(("PASS  " if ok else "FAIL  ") + name + (("  " + detail) if detail else ""))
        if not ok:
            failures.append(name)

    # 1. 图中 pose：-0.61 / -0.01 / +0.43
    ctl = FakeCtl([ring(1, -0.61), ring(2, -0.01), ring(3, 0.43)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.4
    )
    check("横向+航向抵消 pose 不应判到位", not bool(res), f"reason={res.reason}")
    check(
        "够近但没对准不能往前顶",
        all(v <= 1e-9 for v, w in ctl.calls),
    )
    check(
        "横向偏差应先原地反打",
        any(abs(v) < 1e-9 and abs(w) > 1e-6 for v, w in ctl.calls),
        f"calls={ctl.calls[:4]}",
    )
    check(
        "反打后应直着退",
        any(v < 0 and abs(w) < 1e-9 for v, w in ctl.calls),
        f"calls={ctl.calls[:4]}",
    )
    check(
        "退完应转回原航向",
        any(abs(v) < 1e-9 and w < -1e-6 for v, w in ctl.calls),
        f"calls={ctl.calls[-6:]}",
    )

    # 2. 对称居中
    ctl = FakeCtl([ring(1, -0.30), ring(2, 0.0), ring(3, 0.30)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.6
    )
    check("对称居中应到位", bool(res), f"reason={res.reason}")

    # 3. 近距离只剩一个环，但已经够近
    ctl = FakeCtl([ring(2, 0.0)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.6
    )
    check("近距离单环居中应停", bool(res), f"reason={res.reason}")

    # 4. B 区单物料（visible_all=False）
    ctl = FakeCtl(blocks=[block("green", 0.0)])
    api.bind(ctl)
    res = api.align_three(
        "material", near=0.5, visible_all=False, center_tol=0.03, timeout=0.6
    )
    check("B 区单物料应到位", bool(res), f"reason={res.reason}")

    print()
    if failures:
        print(f"失败 {len(failures)} 项：" + "、".join(failures))
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

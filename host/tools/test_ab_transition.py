"""A→B 循迹过弯门控（track_until_turn）与 B 区物料防地面误检单元测试。

运行方式：
    python tools/test_ab_transition.py
"""

from __future__ import annotations

import inspect
import math
import sys
from pathlib import Path

HOST = Path(__file__).resolve().parents[1]
if str(HOST) not in sys.path:
    sys.path.insert(0, str(HOST))

import api  # noqa: E402
import mission  # noqa: E402
import params  # noqa: E402
from vision import detect_config  # noqa: E402


class _StepController:
    """按轮询拍数推进编码器、陀螺仪和视觉快照的无硬件测试桩。"""

    def __init__(self, enc_fn=None, yaw_fn=None, snap_fn=None) -> None:
        self._enc_fn = enc_fn or (lambda step: (0, 0))
        self._yaw_fn = yaw_fn or (lambda step: 0.0)
        self._snap_fn = snap_fn or (lambda step: {"blocks": [], "w": 1280, "h": 720, "age": 0.0})
        self.step = 0
        self.track_calls: list[float | None] = []
        self.halt_calls = 0
        self.notes: list[str] = []

    def running(self) -> bool:
        self.step += 1
        return True

    def set_note(self, text: str) -> None:
        self.notes.append(str(text))

    def track(self, speed_mm_s: float | None = None) -> None:
        self.track_calls.append(speed_mm_s)

    def halt(self) -> None:
        self.halt_calls += 1

    def go(self, v: float, w: float = 0.0) -> None:
        return None

    def enc(self) -> tuple[int, int]:
        return self._enc_fn(self.step)

    def yaw(self) -> tuple[float, float]:
        return float(self._yaw_fn(self.step)), 0.0

    def yaw_ready(self, max_age: float = 0.3) -> bool:
        return True

    def snapshot(self) -> dict:
        return self._snap_fn(self.step)


def _ticks_from_mm_deg(mm: float, deg_left: float) -> tuple[int, int]:
    """把净前进距离（mm）和净左转角（度）换算成左右轮编码器计数。"""
    avg_ticks = float(mm) * params.TICKS_PER_METER / 1000.0
    diff_ticks = math.radians(float(deg_left)) * params.TICKS_PER_METER * params.WHEEL_BASE
    enc_l = int(round(avg_ticks - 0.5 * diff_ticks))
    enc_r = int(round(avg_ticks + 0.5 * diff_ticks))
    return enc_l, enc_r


def test_straight_wiggle_cancels_out_then_curve_triggers() -> None:
    """直道上反复左右纠偏（±12°）正负抵消不触发，进入 90° 右弯达 70° 才触发。"""
    # 前 12 拍在直道上前行 400mm 并大幅左右摆动 ±12°；之后 12 拍平稳右转至 -90°
    def enc_fn(step: int) -> tuple[int, int]:
        if step <= 1:
            return (0, 0)
        if step <= 13:
            mm = (step - 1) * 35.0
            wiggle = 12.0 if (step % 2 == 0) else -12.0
            return _ticks_from_mm_deg(mm, wiggle)
        k = step - 13
        mm = 420.0 + k * 40.0
        deg = -min(95.0, k * 10.0)
        return _ticks_from_mm_deg(mm, deg)

    ctl = _StepController(enc_fn=enc_fn)
    api.bind(ctl)
    got_deg, moved = api.track_until_turn(
        deg=70.0, direction="right", min_mm=250.0, max_mm=1300.0,
        after_mm=0.0, timeout=5.0, gyro=False, stop_after=False,
    )
    assert got_deg >= 70.0, f"应达到 70° 右转，实际 {got_deg:.1f}°"
    assert 600.0 <= moved <= 900.0, f"应在弯道内触发而非直道提前触发，实际 {moved:.0f}mm"
    assert ctl.halt_calls == 0, "stop_after=False 时不应停车"
    assert len(ctl.track_calls) == 1, "应下发一次 track()"


def test_min_mm_and_after_mm() -> None:
    """验证 min_mm 防止起步误触发，以及过弯后 after_mm 额外里程控制。"""
    def enc_fn(step: int) -> tuple[int, int]:
        if step <= 1:
            return (0, 0)
        # 一开始就给足 -80°，模拟起步抖动；里程每拍 +50mm
        mm = (step - 1) * 50.0
        return _ticks_from_mm_deg(mm, -80.0)

    ctl = _StepController(enc_fn=enc_fn)
    api.bind(ctl)
    got_deg, moved = api.track_until_turn(
        deg=70.0, direction="right", min_mm=250.0, max_mm=1300.0,
        after_mm=150.0, timeout=5.0, gyro=False, stop_after=True,
    )
    assert got_deg >= 70.0
    assert moved >= 400.0 - 5.0, f"应至少走满 min_mm(250)+after_mm(150)=400mm，实际 {moved:.0f}mm"
    assert ctl.halt_calls == 1, "stop_after=True 时结束应停车"


def test_max_mm_fallback() -> None:
    """验证极端打滑未测到足够转角时，到达 max_mm 会安全退出且不继续执行 after_mm。"""
    def enc_fn(step: int) -> tuple[int, int]:
        if step <= 1:
            return (0, 0)
        return _ticks_from_mm_deg((step - 1) * 100.0, -20.0)

    ctl = _StepController(enc_fn=enc_fn)
    api.bind(ctl)
    got_deg, moved = api.track_until_turn(
        deg=70.0, direction="right", min_mm=250.0, max_mm=900.0,
        after_mm=300.0, timeout=5.0, gyro=False,
    )
    assert got_deg < 70.0
    assert 895.0 <= moved <= 1010.0, f"应在 max_mm=900 处兜底退出，实际 {moved:.0f}mm"


def test_gyro_mode() -> None:
    """验证 gyro=True 时使用 yaw_deg 净转角判断过弯。"""
    def enc_fn(step: int) -> tuple[int, int]:
        return _ticks_from_mm_deg(max(0, step - 1) * 80.0, 0.0)

    def yaw_fn(step: int) -> float:
        # 编码器直行打滑显示 0°，但陀螺真实右转到 -75°
        return 10.0 - max(0, step - 1) * 15.0

    ctl = _StepController(enc_fn=enc_fn, yaw_fn=yaw_fn)
    api.bind(ctl)
    got_deg, moved = api.track_until_turn(
        deg=70.0, direction="right", min_mm=250.0, max_mm=1300.0,
        timeout=5.0, gyro=True,
    )
    assert got_deg >= 70.0, f"陀螺模式应达标，实际 {got_deg:.1f}°"
    assert moved >= 250.0


def test_wait_material_filters_blue_floor() -> None:
    """验证 wait_material 的 max_width 与 min_aspect 能过滤蓝色地面，同时放行真实哑铃物料。"""
    # 前 4 帧只有超宽/扁平的蓝色地面，后 5 帧出现真实竖长深蓝哑铃物料
    wide_floor = {
        "color": "darkblue", "cx": 640.0, "cy": 260.0,
        "width": 460, "height": 220, "area": 95000, "fill": 0.94,
        "offset": 0.0, "bottom": 370.0,
    }
    flat_strip = {
        "color": "darkblue", "cx": 500.0, "cy": 260.0,
        "width": 180, "height": 70, "area": 11000, "fill": 0.87,
        "offset": -0.22, "bottom": 295.0,
    }
    real_dumbbell = {
        "color": "darkblue", "cx": 260.0, "cy": 210.0,
        "width": 110, "height": 175, "area": 15000, "fill": 0.78,
        "offset": -0.59, "bottom": 297.5,
    }

    def snap_fn(step: int) -> dict:
        if step <= 4:
            return {"blocks": [wide_floor, flat_strip], "w": 1280, "h": 720, "age": 0.0}
        return {"blocks": [wide_floor, flat_strip, real_dumbbell], "w": 1280, "h": 720, "age": 0.0}

    ctl = _StepController(snap_fn=snap_fn)
    api.bind(ctl)
    hit = api.wait_material(
        ("green", "darkblue", "lightblue"),
        within_mm=340, min_width=0.02, max_width=0.25, min_aspect=0.60,
        seen=3, timeout=3.0,
    )
    assert hit is not None, "真实深蓝物料应被正常检出"
    assert hit["width"] == 110 and hit["height"] == 175, f"应命中真实物料而非蓝地面，得到 {hit}"


def test_mission_wiring() -> None:
    """确认 start_a 已移除固定 wait(7)，且 start_all 使用 track_until_turn 过渡到 B 区。"""
    src_a = inspect.getsource(mission.start_a)
    src_all = inspect.getsource(mission.start_all)
    src_b = inspect.getsource(mission.start_b)
    assert "wait(7)" not in src_a, "start_a 中不应再保留不安全的固定 wait(7)"
    assert "track_until_turn(" in src_all, "start_all 应使用 track_until_turn 过渡 A→B"
    assert "max_width=" in src_b and "min_aspect=" in src_b, "start_b 寻料应启用防蓝地面几何过滤"
    # 确保未直接碰 detect_config
    assert "detect_config" not in src_all and "detect_config" not in src_a
    detect_config.enable_only("qr")


def main() -> int:
    tests = [
        ("直道左右微调抵消 + 90°弯触发", test_straight_wiggle_cancels_out_then_curve_triggers),
        ("min_mm 防误触 + after_mm 补距", test_min_mm_and_after_mm),
        ("max_mm 里程兜底退出", test_max_mm_fallback),
        ("gyro=True 陀螺净转角模式", test_gyro_mode),
        ("wait_material 过滤蓝色地面放行真物料", test_wait_material_filters_blue_floor),
        ("mission A→B 接线检查", test_mission_wiring),
    ]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"[PASS] {name}")
        except Exception as exc:  # noqa: BLE001
            failed += 1
            print(f"[FAIL] {name}: {type(exc).__name__}: {exc}")
    print(f"\n共 {len(tests)} 项，失败 {failed} 项")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())

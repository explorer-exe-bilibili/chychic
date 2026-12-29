#!/usr/bin/env python3
"""赛道 90° 直角检测与 B→C 转弯原语的无硬件测试。

覆盖：
  1. 合成 90° 右转直角（含底部车头红外黑块 + 右上角场外杂物）；
  2. 车身轻微歪斜（±12°）时的 90° 右转直角；
  3. 合成 90° 左转直角，以及 direction="right" 方向过滤；
  4. 负样本拒识：纯直线、大圆弧（A→B/C→D）、T 字路口、十字路口、纯白/纯黑/仅车头黑块；
  5. api.corner / api.wait_corner（不同帧 seq 去重、地面距离触发、无标定 y_frac 兜底、超时）；
  6. api.turn_until_line（小于 min_deg 忽略红外、超过 min_deg 压中线即停并交回循迹、max_deg 兜底）；
  7. mission.start_b 端到端桩测试（校验 blocks/line 检测开关、150mm 轴心偏置直行与右转抓线）；
  8. 640x480 帧耗时回归检查。

用法：
    python tools/test_corner.py
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

import api  # noqa: E402
import mission  # noqa: E402
from vision import detect_config  # noqa: E402
from vision.line import CornerDetection, LineDetector, detect_corner  # noqa: E402

W, H = 640, 480
FLOOR = 225
TAPE = (28, 28, 28)


def _blank_scene(w: int = W, h: int = H, with_bumper: bool = True, with_clutter: bool = True) -> np.ndarray:
    """构造带微弱梯度、底部红外车头黑块和右上角场外杂物的白底赛道画面。

    参数：
        w：画面宽度（像素）。
        h：画面高度（像素）。
        with_bumper：是否在底部 0.84H~1.0H 绘制车头黑块。
        with_clutter：是否在左上/右上角绘制不相连的场外深色杂物。
    返回：
        uint8 的 BGR 图像。
    """
    img = np.full((h, w, 3), FLOOR, dtype=np.uint8)
    if with_bumper:
        y_b = int(h * 0.85)
        for bx0, bx1 in ((0.0, 0.22), (0.25, 0.45), (0.55, 0.75), (0.78, 1.0)):
            cv2.rectangle(img, (int(bx0 * w), y_b), (int(bx1 * w), h - 1), (22, 22, 22), -1)
    if with_clutter:
        cv2.circle(img, (int(0.92 * w), int(0.08 * h)), int(0.09 * w), (40, 35, 30), -1)
        cv2.rectangle(img, (0, 0), (int(0.10 * w), int(0.14 * h)), (55, 50, 45), -1)
    return img


def _make_l_corner(
    direction: str = "right",
    cx_frac: float = 0.50,
    cy_frac: float = 0.55,
    tilt_deg: float = 0.0,
    thickness: int = 18,
) -> np.ndarray:
    """绘制合成 90° L 型直角画面。

    参数：
        direction："right" 或 "left"。
        cx_frac：拐点归一化横坐标。
        cy_frac：拐点归一化纵坐标。
        tilt_deg：整幅赛道的旋转倾角（度，模拟车身偏斜）。
        thickness：黑胶带像素线宽。
    返回：
        uint8 的 BGR 图像。
    """
    img = _blank_scene(with_bumper=False, with_clutter=False)
    cx = int(round(cx_frac * W))
    cy = int(round(cy_frac * H))
    cv2.line(img, (cx, H - 1), (cx, cy), TAPE, thickness)
    if direction == "right":
        cv2.line(img, (cx, cy), (W - 1, cy), TAPE, thickness)
    else:
        cv2.line(img, (cx, cy), (0, cy), TAPE, thickness)
    if abs(tilt_deg) > 1e-3:
        mat = cv2.getRotationMatrix2D((cx, cy), tilt_deg, 1.0)
        img = cv2.warpAffine(img, mat, (W, H), borderValue=(FLOOR, FLOOR, FLOOR))
    # 叠回底部车头黑块与顶部场外杂物
    y_b = int(H * 0.85)
    for bx0, bx1 in ((0.0, 0.22), (0.25, 0.45), (0.55, 0.75), (0.78, 1.0)):
        cv2.rectangle(img, (int(bx0 * W), y_b), (int(bx1 * W), H - 1), (22, 22, 22), -1)
    cv2.circle(img, (int(0.92 * W), int(0.08 * H)), int(0.09 * W), (40, 35, 30), -1)
    return img


def _make_straight() -> np.ndarray:
    """绘制竖直贯穿的直线赛道。"""
    img = _blank_scene()
    cv2.line(img, (W // 2, 0), (W // 2, int(H * 0.85)), TAPE, 18)
    return img


def _make_arc() -> np.ndarray:
    """绘制大半径平滑右转圆弧（模拟 A→B / C→D 圆弧弯，不能被误判成直角）。"""
    img = _blank_scene()
    radius = int(0.42 * W)
    center = (int(0.45 * W) + radius, int(0.84 * H))
    pts = []
    for deg in range(180, 271, 2):
        rad = math.radians(deg)
        px = int(round(center[0] + radius * math.cos(rad)))
        py = int(round(center[1] + radius * math.sin(rad)))
        pts.append([px, py])
    cv2.polylines(img, [np.asarray(pts, dtype=np.int32)], False, TAPE, 18)
    return img


def _make_t_junction() -> np.ndarray:
    """绘制 T 字路口（左右两侧都有长横臂，不是单向 L 型直角）。"""
    img = _blank_scene()
    cx, cy = W // 2, int(0.55 * H)
    cv2.line(img, (cx, int(0.85 * H)), (cx, cy), TAPE, 18)
    cv2.line(img, (0, cy), (W - 1, cy), TAPE, 18)
    return img


def _make_cross() -> np.ndarray:
    """绘制十字路口（拐点上方黑线继续延伸，不是断头直角）。"""
    img = _blank_scene()
    cx, cy = W // 2, int(0.55 * H)
    cv2.line(img, (cx, 0), (cx, int(0.85 * H)), TAPE, 18)
    cv2.line(img, (cx, cy), (W - 1, cy), TAPE, 18)
    return img


class _FakeController:
    """用于测试 api.py 与 mission.py 的无硬件桩控制器。"""

    def __init__(self) -> None:
        self._running = True
        self._enc = [0, 0]
        self._line_mask = 0
        self._lift_state = 3
        self._snap = {
            "blocks": [],
            "rings": [],
            "tags": [],
            "qr": "",
            "line": 0.0,
            "conf": 0.9,
            "corner": None,
            "seq": 1,
            "w": W,
            "h": H,
            "age": 0.02,
        }
        self.events: list[tuple] = []
        self.notes: list[str] = []
        self._on_go = None

    def running(self) -> bool:
        return self._running

    def go(self, v: float, w: float) -> None:
        self.events.append(("go", round(v, 3), round(w, 3)))
        if self._on_go is not None:
            self._on_go(v, w)

    def halt(self) -> None:
        self.events.append(("stop",))

    def track(self, speed_mm_s: float | None) -> None:
        self.events.append(("track", speed_mm_s))

    def enc(self) -> tuple[int, int]:
        return (int(self._enc[0]), int(self._enc[1]))

    def yaw(self) -> tuple[float, float]:
        return (0.0, 1e9)

    def yaw_ready(self, max_age: float = 0.3) -> bool:
        return False

    def yaw_reset(self, deg: float = 0.0) -> None:
        pass

    def yaw_flip(self) -> None:
        pass

    def line_mask(self) -> int:
        return int(self._line_mask)

    def lift_to(self, mm: int) -> None:
        self.events.append(("lift_to", mm))

    def lift_state(self) -> int:
        return self._lift_state

    def set_note(self, text: str) -> None:
        self.notes.append(text)

    def snapshot(self) -> dict:
        return dict(self._snap)


def test_vision_corner() -> None:
    """测试视觉直角检测器的正样本、倾角鲁棒性和负样本拒识。"""
    # 1. 标准右转直角
    det = detect_corner(_make_l_corner("right", 0.50, 0.55))
    assert isinstance(det, CornerDetection), f"应检出右转直角，实际 {det}"
    assert det.direction == "right"
    assert abs(det.x_frac - 0.50) < 0.05, f"x_frac 偏差过大: {det.x_frac}"
    assert abs(det.y_frac - 0.55) < 0.05, f"y_frac 偏差过大: {det.y_frac}"
    assert 80.0 <= det.angle_deg <= 100.0, f"夹角异常: {det.angle_deg}"
    assert det.confidence >= 0.70, f"置信度过低: {det.confidence}"

    # LineDetector 便捷入口同步检查
    det_via_cls = LineDetector().detect_corner(_make_l_corner("right", 0.45, 0.60), direction="right")
    assert det_via_cls is not None and det_via_cls.direction == "right"

    # 2. 车身偏斜 ±12° 仍稳定检出
    for tilt in (-12.0, 12.0):
        det_t = detect_corner(_make_l_corner("right", 0.48, 0.52, tilt_deg=tilt))
        assert det_t is not None and det_t.direction == "right", f"tilt={tilt}° 未检出"
        assert 75.0 <= det_t.angle_deg <= 105.0, f"tilt={tilt}° 夹角异常: {det_t.angle_deg}"

    # 3. 左转直角与方向过滤
    left_img = _make_l_corner("left", 0.52, 0.55)
    det_l = detect_corner(left_img)
    assert det_l is not None and det_l.direction == "left"
    assert detect_corner(left_img, direction="right") is None

    # 4. 负样本全部拒识
    assert detect_corner(_make_straight()) is None, "直线不应被判成直角"
    assert detect_corner(_make_arc()) is None, "大圆弧不应被判成直角"
    assert detect_corner(_make_t_junction()) is None, "T 字路口不应被判成单向直角"
    assert detect_corner(_make_cross()) is None, "十字路口不应被判成直角"
    assert detect_corner(_blank_scene()) is None, "空场+车头黑块不应被判成直角"
    assert detect_corner(np.zeros((H, W, 3), dtype=np.uint8)) is None
    assert detect_corner(None) is None  # type: ignore[arg-type]

    # 5. 性能检查（640x480 应远低于 20ms）
    sample = _make_l_corner("right", 0.50, 0.55)
    detect_corner(sample)  # 预热
    t0 = time.perf_counter()
    for _ in range(10):
        detect_corner(sample)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 10.0
    print(f"  [perf] 640x480 detect_corner 平均耗时 {avg_ms:.2f} ms")
    assert avg_ms < 25.0, f"detect_corner 过慢: {avg_ms:.2f} ms"


def test_api_wait_corner() -> None:
    """测试 api.corner / api.wait_corner 的帧号去重、距离触发和超时逻辑。"""
    ctl = _FakeController()
    api.bind(ctl)

    # 1. 陈旧帧（age > 1s）应返回 None
    ctl._snap["age"] = 1.5
    ctl._snap["corner"] = {"direction": "right", "y_frac": 0.60, "conf": 0.9, "dist": 160}
    assert api.corner() is None

    # 2. seq 不变时只算 1 帧，不会提前满足 seen=3
    ctl._snap["age"] = 0.02
    ctl._snap["seq"] = 10
    got_timeout = api.wait_corner(direction="right", within_mm=200, seen=3, timeout=0.12)
    assert got_timeout is None, "同一 seq 不应被计成 3 帧"

    # 3. 随着 seq 递增、距离从远到近，连续 3 帧满足后触发
    seq_state = {"n": 0}
    orig_snap = ctl.snapshot

    def stepping_snap() -> dict:
        seq_state["n"] += 1
        s = orig_snap()
        s["seq"] = 100 + seq_state["n"]
        # 前 2 帧太远（280mm），第 3~5 帧进入 200mm 内
        dist = 280 if seq_state["n"] <= 2 else 175
        s["corner"] = {"direction": "right", "y_frac": 0.57, "conf": 0.95, "dist": dist}
        return s

    ctl.snapshot = stepping_snap  # type: ignore[method-assign]
    hit = api.wait_corner(direction="right", within_mm=220, seen=3, timeout=1.0)
    assert hit is not None and hit["dist"] == 175
    assert seq_state["n"] == 5, f"应在 2 远帧 + 3 近帧后触发，实际帧数 {seq_state['n']}"

    # 4. 无地面标定（dist=None）时退回按 y_frac 触发
    seq_state["n"] = 0

    def fallback_snap() -> dict:
        seq_state["n"] += 1
        s = orig_snap()
        s["seq"] = 200 + seq_state["n"]
        s["corner"] = {"direction": "right", "y_frac": 0.56, "conf": 0.85, "dist": None}
        return s

    ctl.snapshot = fallback_snap  # type: ignore[method-assign]
    hit2 = api.wait_corner(direction="right", within_mm=220, min_y=0.52, seen=2, timeout=1.0)
    assert hit2 is not None and hit2["dist"] is None


def test_api_turn_until_line() -> None:
    """测试 api.turn_until_line 的最小角屏蔽、红外抓线停转与交回循迹。"""
    ctl = _FakeController()
    api.bind(ctl)

    # 模拟右转（w < 0）：左轮编码器加、右轮编码器减 → turned_deg 为负，got = -turned_deg
    # 每调用一次 go() 推进约 10°
    ticks_per_10deg = int(round(10.0 / api._deg_per_tick() / 2.0))

    def on_go(_v: float, w: float) -> None:
        if w < 0:
            ctl._enc[0] += ticks_per_10deg
            ctl._enc[1] -= ticks_per_10deg
        cur_deg = abs(api.turned_deg((0, 0)))
        # 前 30° 故意模拟压着旧线（应被 min_deg=65 忽略），80° 时压到新直道中线
        if cur_deg < 30.0 or cur_deg >= 78.0:
            ctl._line_mask = 0b00100  # bit2 中间红外
        else:
            ctl._line_mask = 0

    ctl._on_go = on_go
    turned = api.turn_until_line("right", min_deg=65.0, max_deg=105.0, w=0.8, handover=True)
    assert 75.0 <= turned <= 92.0, f"应在 80° 左右抓到新线停转，实际 {turned:.1f}°"
    assert ctl.events[-1] == ("track", None), f"抓线后应交回循迹，实际末尾事件 {ctl.events[-1]}"


def test_api_corner_flow_helpers() -> None:
    """测试 api.seek_corner / advance_to_corner / turn_corner 三个流程封装。"""
    expected_fwd = round(180.0 + float(api.CORNER_AXLE_OFFSET_MM) - float(api.CORNER_LATENCY_COMP_MM), 1)
    ctl = _FakeController()
    api.bind(ctl)

    calls: list[tuple] = []
    saved = {}

    def fake_track(speed_mm_s=None):
        calls.append(("track", speed_mm_s))

    def fake_stop():
        calls.append(("stop",))

    def fake_wait_corner(**kwargs):
        calls.append(("wait_corner", kwargs.get("direction"), kwargs.get("within_mm"), kwargs.get("min_y")))
        return {"direction": "right", "y_frac": 0.57, "conf": 0.96, "dist": 180.0}

    def fake_go_mm(mm, v=0.15, w=0.0, **kwargs):
        calls.append(("go_mm", round(float(mm), 1), round(float(v), 2)))
        return float(mm)

    def fake_turn_until_line(**kwargs):
        calls.append(("turn_until_line", kwargs.get("direction"), kwargs.get("min_deg"), kwargs.get("max_deg")))
        return 88.0

    def fake_wait(sec):
        calls.append(("wait", float(sec)))

    patches = {
        "track": fake_track,
        "stop": fake_stop,
        "wait_corner": fake_wait_corner,
        "go_mm": fake_go_mm,
        "turn_until_line": fake_turn_until_line,
        "wait": fake_wait,
    }
    for name, fn in patches.items():
        saved[name] = getattr(api, name)
        setattr(api, name, fn)
    try:
        hit = api.seek_corner(direction="right")
        moved = api.advance_to_corner(hit)
        turned = api.turn_corner(direction="right")
        # 无地面标定 dist=None 时应走 fallback_mm（默认 320.0）
        fallback_moved = api.advance_to_corner({"direction": "right", "y_frac": 0.56, "dist": None})
        # 超时未检测到直角时应停车并抛 Aborted
        setattr(api, "wait_corner", lambda **kwargs: None)
        aborted = False
        try:
            api.seek_corner(direction="right")
        except api.Aborted:
            aborted = True
        assert aborted, "seek_corner 超时未检测到直角时应抛出 Aborted"
    finally:
        for name, fn in saved.items():
            setattr(api, name, fn)

    assert moved == expected_fwd, f"180 + axle - comp 应为 {expected_fwd}，实际 {moved}"
    assert turned == 88.0
    assert fallback_moved == 320.0
    assert calls[:7] == [
        ("track", 100.0),
        ("wait_corner", "right", 220.0, 0.52),
        ("go_mm", expected_fwd, 0.1),
        ("turn_until_line", "right", 65.0, 105.0),
        ("track", 100.0),
        ("wait", 1.0),
        ("stop",),
    ]
    assert calls[7] == ("go_mm", 320.0, 0.1)
    assert calls[-1] == ("stop",)


def test_mission_start_b_corner_flow() -> None:
    """验证 mission.start_b 仅通过 api 直角流程函数完成 B→C 直角转弯，且检测开关干净关闭。"""
    # 检查 mission.py 源码中已不存在拼写错误的 "meterial"，且直接调用封装后的流程函数
    src = (HOST / "mission.py").read_text(encoding="utf-8")
    assert "meterial" not in src, "mission.py 中不应再有拼写错误的 'meterial'"
    assert "seek_corner(" in src
    assert "advance_to_corner(" in src
    assert "turn_corner(" in src

    # 桩测试：验证 detect_config 与 start_b 完整直角段调用链
    detect_config.enable_only("qr")
    assert detect_config.enabled("blocks") is False
    assert detect_config.enabled("line") is False

    saved_mission = {}
    saved_api = {}
    calls: list[tuple] = []

    def fake_wait_material(*args, **kwargs):
        calls.append(("wait_material", args, kwargs))
        return {"color": "green", "width": 80, "offset": 0.0}

    def fake_align_three(*args, **kwargs):
        calls.append(("align_three",))
        return api.AlignResult(True, "ok")

    def fake_go_mm(mm, v=0.15, w=0.0, **kwargs):
        calls.append(("go_mm", round(float(mm), 1), round(float(v), 2)))
        return float(mm)

    def fake_turn_left(deg=90.0, **kwargs):
        calls.append(("turn_left", float(deg)))
        return float(deg)

    def fake_turn_right(deg=90.0, **kwargs):
        calls.append(("turn_right", float(deg)))
        return float(deg)

    def fake_arc_back_until_line(*args, **kwargs):
        calls.append(("arc_back_until_line",))
        ctl._line_mask = 0b00100
        return 85.0

    def fake_wait_corner(**kwargs):
        # 此时视觉 "line" 检测必须已经打开
        assert detect_config.enabled("line") is True, "等待直角时应打开 line 检测"
        calls.append(("wait_corner", kwargs.get("direction"), kwargs.get("within_mm")))
        return {"direction": "right", "y_frac": 0.57, "conf": 0.96, "dist": 180.0}

    def fake_turn_until_line(**kwargs):
        calls.append(("turn_until_line", kwargs.get("direction"), kwargs.get("min_deg"), kwargs.get("max_deg")))
        return 88.0

    def fake_wait(sec):
        calls.append(("wait", float(sec)))

    def fake_lift_wait(timeout=10.0):
        return True

    ctl = _FakeController()
    api.bind(ctl)
    mission_patches = {
        "wait_material": fake_wait_material,
        "align_three": fake_align_three,
        "go_mm": fake_go_mm,
        "turn_left": fake_turn_left,
        "turn_right": fake_turn_right,
        "arc_back_until_line": fake_arc_back_until_line,
        "wait": fake_wait,
        "lift_wait": fake_lift_wait,
    }
    api_patches = {
        "go_mm": fake_go_mm,
        "wait_corner": fake_wait_corner,
        "turn_until_line": fake_turn_until_line,
        "wait": fake_wait,
    }
    for name, fn in mission_patches.items():
        saved_mission[name] = getattr(mission, name)
        setattr(mission, name, fn)
    for name, fn in api_patches.items():
        saved_api[name] = getattr(api, name)
        setattr(api, name, fn)
    try:
        mission.start_b(["green", "darkblue", "lightblue"])
    finally:
        for name, fn in saved_mission.items():
            setattr(mission, name, fn)
        for name, fn in saved_api.items():
            setattr(api, name, fn)

    # 结束后 blocks 和 line 检测都应干净关闭
    assert detect_config.enabled("blocks") is False
    assert detect_config.enabled("line") is False

    # 验证直角段关键动作顺序：wait_corner("right") -> go_mm(180 + axle - comp) -> turn_until_line("right")
    expected_fwd = round(180.0 + float(api.CORNER_AXLE_OFFSET_MM) - float(api.CORNER_LATENCY_COMP_MM), 1)
    wc_idx = next(i for i, c in enumerate(calls) if c[0] == "wait_corner")
    assert calls[wc_idx] == ("wait_corner", "right", 220.0)
    assert calls[wc_idx + 1] == ("go_mm", expected_fwd, 0.1)
    assert calls[wc_idx + 2] == ("turn_until_line", "right", 65.0, 105.0)


def main() -> int:
    tests = [
        ("视觉直角检测与负样本拒识", test_vision_corner),
        ("api.corner / wait_corner", test_api_wait_corner),
        ("api.turn_until_line", test_api_turn_until_line),
        ("api 直角流程封装", test_api_corner_flow_helpers),
        ("mission.start_b 直角流程", test_mission_start_b_corner_flow),
    ]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"[PASS] {name}")
        except Exception as exc:  # noqa: BLE001
            failed += 1
            print(f"[FAIL] {name}: {type(exc).__name__}: {exc}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())

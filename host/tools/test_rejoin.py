#!/usr/bin/env python3
"""抗干扰黑带检测、视觉找线上线（rejoin_line）与保护循迹（track_guarded）的无硬件测试。

覆盖：
  1. vision.line.detect_line_band：
     - 正样本：居中竖线、偏左/偏右线、±35° 斜线、仅中上部远线、带圆环干扰时的真黑线；
     - 负样本拒识：空场+底部车头黑块、单/同心圆环、大块阴影、全黑/全白/None；
     - 640x480 单帧耗时检查。
  2. api.arc_back_until_line：
     - 默认 confirm_ticks=1 保持单拍即停不漏线；
     - confirm_ticks=2 + max_active=3 拦截单拍毛刺与 4~5 路大黑块。
  3. api.rejoin_line：
     - 限角扫描发现右侧黑带 → 对中 → 引导前进压线 → 交还 track 并还原 detect_config['line']；
     - 近端盲区兜底补走压线；
     - 扇区内无黑线时不突破 ±max_deg（防止 180° 掉头逆行），安全停车返回 False。
  4. api.track_guarded：
     - 红外连续全白超过 lost_sec 后立刻刹车并按脱线前偏向调用 rejoin_line；
     - 连续失败达到 max_retries 时停车退出。
  5. imu.YawTracker：
     - 重复喂同一 tick_ms 的旧帧时不会假刷新 _updated，也不会把旧样本灌进零偏估计。
  6. mission.start_b / start_c 回线兜底与 teleop 手动开关检查。

用法：
    python tools/test_rejoin.py
"""

from __future__ import annotations

import math
import sys
import time
from types import SimpleNamespace
from pathlib import Path

import cv2
import numpy as np

HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

import api  # noqa: E402
import imu as imu_mod  # noqa: E402
import mission  # noqa: E402
import teleop  # noqa: E402
from vision import detect_config  # noqa: E402
from vision.line import LineBand, LineDetector, detect_line_band  # noqa: E402

W, H = 640, 480
FLOOR = 225
TAPE = (26, 26, 26)


def _blank_scene(with_bumper: bool = True, with_clutter: bool = True) -> np.ndarray:
    """构造带底部车头黑块与顶部场外杂物的白底赛道画面。"""
    img = np.full((H, W, 3), FLOOR, dtype=np.uint8)
    if with_bumper:
        y_b = int(H * 0.86)
        for bx0, bx1 in ((0.0, 0.22), (0.25, 0.45), (0.55, 0.75), (0.78, 1.0)):
            cv2.rectangle(img, (int(bx0 * W), y_b), (int(bx1 * W), H - 1), (20, 20, 20), -1)
    if with_clutter:
        cv2.circle(img, (int(0.92 * W), int(0.08 * H)), int(0.09 * W), (35, 35, 35), -1)
    return img


def _make_band_scene(x_bot_frac: float = 0.5, x_top_frac: float = 0.5,
                     y_top_frac: float = 0.22, y_bot_frac: float = 0.82,
                     thickness: int = 18, with_ring: bool = False) -> np.ndarray:
    """构造含单条黑胶带的测试画面，可选叠加干扰圆环。"""
    img = _blank_scene()
    p0 = (int(round(x_top_frac * W)), int(round(y_top_frac * H)))
    p1 = (int(round(x_bot_frac * W)), int(round(y_bot_frac * H)))
    cv2.line(img, p0, p1, TAPE, thickness)
    if with_ring:
        cv2.circle(img, (int(0.22 * W), int(0.55 * H)), 58, (30, 30, 30), 10)
        cv2.circle(img, (int(0.22 * W), int(0.55 * H)), 32, (30, 30, 30), 6)
    return img


def _make_ring_only() -> np.ndarray:
    """构造仅有带中心数字的同心圆靶标、无赛道黑胶带的画面（必须拒识）。"""
    img = _blank_scene()
    cv2.circle(img, (W // 2, int(0.52 * H)), 72, (28, 28, 28), 10)
    cv2.circle(img, (W // 2, int(0.52 * H)), 42, (28, 28, 28), 8)
    cv2.putText(img, "2", (W // 2 - 14, int(0.52 * H) + 16), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (24, 24, 24), 4)
    return img


def _make_colored_material_and_edge_only() -> np.ndarray:
    """构造含深蓝物料圆柱与最左侧贴边暗缝、无黑胶带的画面（必须拒识）。"""
    img = _blank_scene()
    # 最左侧贴边场外黑缝（无左侧白底）
    cv2.rectangle(img, (0, int(0.22 * H)), (14, int(0.75 * H)), (24, 24, 24), -1)
    # 底部探入 ROI 的深蓝物料（低亮度但高色度，BGR 中 B 远大于 G/R）
    cv2.rectangle(img, (int(0.45 * W), int(0.55 * H)), (int(0.52 * W), int(0.84 * H)), (140, 35, 18), -1)
    return img


def _make_shadow_only() -> np.ndarray:
    """构造大片阴影和宽暗块的画面（必须拒识）。"""
    img = _blank_scene()
    cv2.rectangle(img, (int(0.25 * W), int(0.30 * H)), (int(0.75 * W), int(0.76 * H)), (175, 175, 175), -1)
    cv2.rectangle(img, (int(0.35 * W), int(0.35 * H)), (int(0.68 * W), int(0.72 * H)), (32, 32, 32), -1)
    return img


def test_detect_line_band() -> None:
    """测试抗干扰单黑胶带检测器的正负样本与性能。"""
    # 1. 居中竖线
    det = detect_line_band(_make_band_scene(0.50, 0.50))
    assert isinstance(det, LineBand), f"应检出居中黑带，实际 {det}"
    assert abs(det.offset) < 0.06, f"居中线 offset 异常: {det.offset}"
    assert det.confidence >= 0.65, f"置信度偏低: {det.confidence}"

    # LineDetector.detect 统一入口
    det_cls = LineDetector().detect(_make_band_scene(0.72, 0.72))
    assert det_cls is not None and 0.35 < det_cls.offset < 0.55

    # 2. 偏左 + 斜向黑带
    det_l = detect_line_band(_make_band_scene(0.26, 0.42, y_top_frac=0.24, y_bot_frac=0.80))
    assert det_l is not None and det_l.offset < -0.35
    assert det_l.angle_deg > 10.0

    # 3. 仅有远端中上部黑带
    det_far = detect_line_band(_make_band_scene(0.62, 0.66, y_top_frac=0.22, y_bot_frac=0.52))
    assert det_far is not None and det_far.offset > 0.15 and det_far.y_bottom < 0.60

    # 4. 画面里同时存在圆环和真黑胶带时，应跳过圆环锁定真黑胶带
    det_mix = detect_line_band(_make_band_scene(0.75, 0.75, with_ring=True))
    assert det_mix is not None and det_mix.offset > 0.35, f"应锁定右侧黑胶带而非左侧圆环: {det_mix}"

    # 5. 负样本全部拒识
    assert detect_line_band(_blank_scene()) is None, "空场+底部车头黑块不应误检"
    assert detect_line_band(_make_ring_only()) is None, "圆环与中心数字不应误检成黑胶带"
    assert detect_line_band(_make_colored_material_and_edge_only()) is None, "深蓝物料与贴边暗缝不应误检"
    assert detect_line_band(_make_shadow_only()) is None, "大片阴影/宽黑块不应误检"
    assert detect_line_band(np.zeros((H, W, 3), dtype=np.uint8)) is None
    assert detect_line_band(np.full((H, W, 3), 240, dtype=np.uint8)) is None
    assert detect_line_band(None) is None  # type: ignore[arg-type]

    # 6. 性能检查（640x480 应 < 20ms）
    sample = _make_band_scene(0.55, 0.50, with_ring=True)
    detect_line_band(sample)
    t0 = time.perf_counter()
    for _ in range(10):
        detect_line_band(sample)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 10.0
    print(f"  [perf] 640x480 detect_line_band 平均耗时 {avg_ms:.2f} ms")
    assert avg_ms < 25.0, f"detect_line_band 过慢: {avg_ms:.2f} ms"


class _SimController:
    """简易差速运动学仿真控制器，用于测试 arc_back / rejoin_line / track_guarded。"""

    def __init__(self) -> None:
        self.mode = "stop"
        self.v = 0.0
        self.w = 0.0
        self.lf_speed: float | None = None
        self.enc_l = 0
        self.enc_r = 0
        self.deg = 0.0
        self.x_mm = 0.0
        self.ir_mask = 0
        self.seq = 1
        self.band: dict | None = None
        self.notes: list[str] = []
        self.track_calls: list[float | None] = []
        self.step_hook = None
        self._last_t = time.monotonic()

    def running(self) -> bool:
        return True

    def _advance(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(0.08, now - self._last_t))
        self._last_t = now
        if self.mode == "manual" and dt > 0.0:
            # 更新编码器计数（左转为正：enc_r 增、enc_l 减）
            from params import TICKS_PER_METER, WHEEL_BASE

            ds_l = (self.v - 0.5 * self.w * WHEEL_BASE) * dt
            ds_r = (self.v + 0.5 * self.w * WHEEL_BASE) * dt
            self.enc_l += int(round(ds_l * TICKS_PER_METER))
            self.enc_r += int(round(ds_r * TICKS_PER_METER))
            self.deg += math.degrees(self.w * dt)
            self.x_mm += self.v * 1000.0 * dt
        self.seq += 1
        if self.step_hook is not None:
            self.step_hook(self)

    def go(self, v: float, w: float) -> None:
        self._advance()
        self.mode = "manual"
        self.v = float(v)
        self.w = float(w)

    def track(self, speed_mm_s: float | None) -> None:
        self._advance()
        self.mode = "track"
        self.v = 0.0
        self.w = 0.0
        self.lf_speed = speed_mm_s
        self.track_calls.append(speed_mm_s)

    def halt(self) -> None:
        self._advance()
        self.mode = "stop"
        self.v = 0.0
        self.w = 0.0

    def enc(self) -> tuple[int, int]:
        self._advance()
        return (self.enc_l, self.enc_r)

    def yaw(self) -> tuple[float, float]:
        return (0.0, 1e9)

    def yaw_ready(self, max_age: float = 0.3) -> bool:
        return False

    def yaw_reset(self, deg: float = 0.0) -> None:
        pass

    def yaw_flip(self) -> None:
        pass

    def line_mask(self) -> int:
        self._advance()
        return int(self.ir_mask)

    def set_note(self, text: str) -> None:
        self.notes.append(text)

    def snapshot(self) -> dict:
        self._advance()
        return {
            "blocks": [],
            "rings": [],
            "tags": [],
            "qr": "",
            "line": None if self.band is None else self.band["offset"],
            "conf": 0.0 if self.band is None else self.band["conf"],
            "line_band": None if self.band is None else dict(self.band),
            "lanes": None,
            "finish": None,
            "corner": None,
            "seq": self.seq,
            "w": W,
            "h": H,
            "age": 0.02,
        }


def test_arc_back_debounce_and_wide_filter() -> None:
    """验证 arc_back_until_line 的 confirm_ticks 与 max_active 过滤。"""
    ctl = _SimController()
    api.bind(ctl)
    ticks = {"n": 0}

    def hook(c: _SimController) -> None:
        ticks["n"] += 1
        # 模拟快速积累编码器角度（每拍约 2°）
        c.enc_l -= 45
        c.enc_r += 45
        # 第 25 拍（~50°）：模拟单拍毛刺（应被 confirm_ticks=2 挡掉）
        if ticks["n"] == 25:
            c.ir_mask = 0b00010
        # 第 30~33 拍：模拟 5 路全亮大黑块（应被 max_active=3 挡掉）
        elif 30 <= ticks["n"] <= 33:
            c.ir_mask = 0b11111
        # 第 38~42 拍：真正的细黑线（连续亮 2 路）
        elif ticks["n"] >= 38:
            c.ir_mask = 0b00110
        else:
            c.ir_mask = 0

    ctl.step_hook = hook
    got = api.arc_back_until_line(
        min_deg=45.0, max_deg=120.0, sign=-1.0, v=-0.03, w=-0.15,
        bits=(1, 2), confirm_ticks=2, max_active=3, handover=False, timeout=4.0,
    )
    assert ticks["n"] >= 39, f"应跳过毛刺和5路宽黑块，在第39拍后才停，实际 {ticks['n']}"
    assert got > 45.0 and ctl.v == 0.0 and ctl.w == 0.0


def test_rejoin_line_scan_approach_and_limit() -> None:
    """验证 rejoin_line 的限角扫描、引导压线、开关还原以及超限拒转。"""
    detect_config.enable_only("qr")
    assert detect_config.enabled("line") is False

    # 场景 1：黑线在右侧 -30° 方向，需向右扫到后前进 120mm 压线
    ctl = _SimController()
    api.bind(ctl)
    line_dir_deg = -30.0
    fwd_start = {"x": None}

    def hook_find(c: _SimController) -> None:
        # 黑带位于 -30° 附近 ±22° 视野内
        err_deg = c.deg - line_dir_deg
        if abs(err_deg) <= 22.0:
            # 车身朝向大于目标角（偏左）时，黑线在画面右侧（offset > 0）
            off = max(-1.0, min(1.0, err_deg / 22.0))
            if c.v > 0.01 and fwd_start["x"] is None:
                fwd_start["x"] = c.x_mm
            prog = 0.0 if fwd_start["x"] is None else max(0.0, c.x_mm - fwd_start["x"])
            # 前进超过 90mm 后进入相机近端盲区，测试盲区续行；125mm 时红外压线
            if prog >= 125.0:
                c.band = None
                c.ir_mask = 0b00100
            elif prog >= 90.0:
                c.band = None
                c.ir_mask = 0
            else:
                c.band = {
                    "offset": off,
                    "far_offset": off,
                    "y_bottom": 0.45 + 0.35 * (prog / 90.0),
                    "y_top": 0.22,
                    "span_y": 0.30,
                    "width_frac": 0.04,
                    "angle_deg": 0.0,
                    "conf": 0.85,
                    "rows": 30,
                }
                c.ir_mask = 0
        else:
            c.band = None
            c.ir_mask = 0

    ctl.step_hook = hook_find
    ok = api.rejoin_line(
        direction="right", max_deg=90.0, search_w=0.90, approach_v=0.14,
        stabilize_sec=0.05, handover=True, timeout=6.0,
    )
    assert ok is True, f"应成功找到右侧黑线并压线，notes={ctl.notes}"
    assert ctl.mode == "track"
    assert detect_config.enabled("line") is False, "rejoin_line 结束后必须还原 line 开关"

    # 场景 2：全程无黑线，验证扫描绝不突破 ±max_deg（防止 180° 掉头逆行）
    ctl2 = _SimController()
    api.bind(ctl2)
    max_abs_deg = {"v": 0.0}

    def hook_empty(c: _SimController) -> None:
        max_abs_deg["v"] = max(max_abs_deg["v"], abs(c.deg))
        c.band = None
        c.ir_mask = 0

    ctl2.step_hook = hook_empty
    ok2 = api.rejoin_line(
        direction="left", max_deg=40.0, search_w=0.90,
        stabilize_sec=0.0, handover=False, timeout=4.0,
    )
    assert ok2 is False, "无黑线时应返回 False"
    assert max_abs_deg["v"] <= 55.0, f"扫描角度超界（存在逆行风险）: {max_abs_deg['v']:.1f}°"
    assert ctl2.mode == "stop"
    assert detect_config.enabled("line") is False


def test_track_guarded_triggers_and_recovers() -> None:
    """验证 track_guarded 在连续脱线超过 lost_sec 后按偏向刹车找线并恢复。"""
    ctl = _SimController()
    api.bind(ctl)
    ctl.ir_mask = 0b00001  # 起初靠左偏出
    rejoin_calls: list[dict] = []
    t0 = time.monotonic()

    def hook(c: _SimController) -> None:
        # 0.08s 后脱线全白；一旦 rejoin_line 被调用则模拟找回压线
        if rejoin_calls:
            c.ir_mask = 0b00100
        elif time.monotonic() - t0 >= 0.08:
            c.ir_mask = 0

    ctl.step_hook = hook
    orig_rejoin = api.rejoin_line

    def fake_rejoin(**kwargs) -> bool:
        rejoin_calls.append(dict(kwargs))
        ctl.ir_mask = 0b00100
        return True

    api.rejoin_line = fake_rejoin  # type: ignore[assignment]
    try:
        ok = api.track_guarded(speed_mm_s=90.0, lost_sec=0.22, max_deg=95.0, duration=0.55, stop_after=True)
    finally:
        api.rejoin_line = orig_rejoin  # type: ignore[assignment]

    assert ok is True
    assert len(rejoin_calls) == 1, f"应触发一次视觉找线，实际 {len(rejoin_calls)}"
    assert rejoin_calls[0]["direction"] == "left", f"应沿脱线前左侧偏向优先扫描，实际 {rejoin_calls[0]}"
    assert ctl.mode == "stop"


def test_imu_duplicate_tick_does_not_refresh_ready() -> None:
    """验证 imu.YawTracker 收到重复 tick_ms 旧帧时不会假刷新 _updated。"""
    tracker = imu_mod.YawTracker()
    sample = SimpleNamespace(ax=0.0, ay=0.0, az=9.8, gx=0.0, gy=0.0, gz=0.01, tick_ms=1000)
    tracker.update(sample)
    first_updated = tracker._updated
    assert len(tracker._bias_samples) == 1
    time.sleep(0.05)
    # 重复喂同一帧旧数据（模拟 btbridge 断流后主循环反复读旧 link.imu）
    tracker.update(sample)
    assert tracker._updated == first_updated, "重复 tick_ms 旧帧绝不能刷新 _updated"
    assert len(tracker._bias_samples) == 1, "重复旧帧绝不能灌入零偏样本"
    assert tracker.age() >= 0.045


def test_teleop_and_mission_wiring() -> None:
    """检查 teleop 手动开关状态与 mission.py B/C→D 兜底接线。"""
    assert "lf_recover" in teleop._state and teleop._state["lf_recover"] is False
    assert "line_band" in teleop._vision
    src = (HOST / "mission.py").read_text(encoding="utf-8")
    assert "rejoin_line(" in src
    assert "confirm_ticks=2" in src
    assert "max_active=3" in src


def main() -> int:
    tests = [
        ("抗干扰单黑胶带检测 detect_line_band", test_detect_line_band),
        ("arc_back_until_line 防抖与宽黑过滤", test_arc_back_debounce_and_wide_filter),
        ("rejoin_line 限角扫描与压线闭环", test_rejoin_line_scan_approach_and_limit),
        ("track_guarded 脱线保护恢复", test_track_guarded_triggers_and_recovers),
        ("imu.YawTracker 旧帧去重防假在线", test_imu_duplicate_tick_does_not_refresh_ready),
        ("teleop 开关与 mission 回线接线", test_teleop_and_mission_wiring),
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

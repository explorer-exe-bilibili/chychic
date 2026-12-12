#!/usr/bin/env python3
"""双边车道边界检测（vision.line.detect_dual_lanes）的无硬件测试。

用合成图验证 D 区中期考核要的几件事：

  1. 白底 + 两条透视斜线：左右边界都要检出来，center 居中、width 合理，
     左右点都是原始帧坐标、≥20 个、按 y 有序（供 /demo 的 canvas 画折线）；
  2. 只画一条线：只给一侧，center/width 为 None，该侧沿线的点照常保留；
  3. 车道整体偏在画面一侧：靠连续跟踪保持左右身份，仍要分出左右；
  4. 正中一根很宽的线：不能把它同时当成左右两条（间距太小只算单边）；
  5. 合成 S 形双黑带：左右都要跟住，参考行取的是黑色带内侧沿，
     中心随弯曲变化，每侧 ≥20 个曲线点；
  6. 合成连续 S（先左后右）：整条车道跨过画面中线时仍不换边、不丢一侧；
  7. 画面中间叠加白色竖线：不能把旧网页的白色中心线当成车道边界；
  8. 纯白、纯黑、纯噪声：不崩、不出 NaN，返回 None 或单边都算通过；
  9. 其它分辨率 / 非法输入：640x480、320x240、None、ROI 倒置都不崩；
 10. 绘制函数：返回副本、不改原图、左绿右青、写了 L / R；
 11. 顺带回归一下 LineDetector，确认原有单线检测没被改坏；
 12. 用户 D 区截图：裁剪摄像头画面做一次真实回归，必须左右都出、
     width 在 0.15~0.70、每侧 ≥20 点，并且 teleop._strict_lanes 通过；
     检测器用自适应参考行（0.90H 向上找最靠底部且间距合规的行），不再
     固定 0.92H，也不把边界外推到画面外；
 13. 1280x720 计时，直线和 S 弯都要求最快一次 < 20 ms。

    python3 tools/test_lanes.py

退出码 0 = 全部通过，1 = 有失败项。
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

# tools/ 下的脚本要能 import 到上一层的模块（vision 包在 host/ 下）
HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

from vision.line import (  # noqa: E402
    DualLane,
    LineDetector,
    detect_dual_lanes,
    draw_dual_lanes,
)

W, H = 1280, 720          # 测试用的默认分辨率
FLOOR = 232               # 合成图地面亮度（近白）
DARK = (30, 30, 30)       # 合成图车道线颜色（BGR，深灰近黑）
GREEN = (0, 255, 0)       # 绘制左线用的绿色（BGR）
CYAN = (255, 255, 0)      # 绘制右线用的青色（BGR）


def make_scene(
    w: int = W,
    h: int = H,
    left: bool = True,
    right: bool = True,
    thick_center: bool = False,
    offset: float = 0.0,
    seed: int = 1,
) -> np.ndarray:
    """画一张"车载相机看车道线"的合成图（直线、透视张开）。

    透视模型：两条线从消失点 (w/2, 0.25h) 向下张开，参考行 0.92h 处
    各离开画面中心约 0.20w，即带中心归一化 x ≈ ±0.40、width ≈ 0.40。
    线宽随距离变粗（近处约 25 像素，远处 2~3 像素），和真实透视一致。

    参数：
        w, h：图像宽高（像素）。
        left：是否画左侧车道线。
        right：是否画右侧车道线。
        thick_center：是否在正中间额外画一根很宽的线（测"粗线不当双边"）。
        offset：整条车道在画面里的横向偏移，单位是画面宽度（0.1 = 右移 0.1W），
                用来模拟车没有停在车道正中的情况。
        seed：随机种子，控制地面亮度噪声。
    返回：
        (h, w, 3) 的 uint8 BGR 图像。
    """
    rng = np.random.default_rng(seed)
    img = np.full((h, w, 3), FLOOR, np.uint8)
    # 地面加一点亮度噪声，别让检测器只在绝对干净的图上才灵
    noise = rng.normal(0.0, 3.0, (h, w, 1)).astype(np.int16)
    img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    vp_y = 0.25 * h                                  # 消失点纵坐标
    t_ref = (0.92 - 0.25) * h                        # 参考行到消失点的距离
    k = 0.20 * w / t_ref                             # 每像素纵向对应的横向偏移
    for y in range(int(0.30 * h), h):
        t = y - vp_y
        half_w = max(1.0, 0.030 * t * (w / 1280.0))  # 线宽随距离变粗
        for on, sign in ((left, -1.0), (right, 1.0)):
            if not on:
                continue
            x = 0.5 * w + offset * w + sign * k * t
            x0 = int(max(0, min(w - 1, round(x - half_w))))
            x1 = int(max(x0, min(w - 1, round(x + half_w))))
            img[y, x0:x1 + 1] = DARK

    if thick_center:
        # 正中一根很宽的线：算法不应该把它拆成左右两条
        half_w = max(2, int(0.035 * w))
        cx = w // 2
        img[int(0.30 * h):, max(0, cx - half_w):min(w, cx + half_w)] = DARK
    return img


def make_s_curve_scene(
    w: int = W,
    h: int = H,
    mode: str = "s",
    amp: float = 0.13,
    offset: float = 0.0,
    seed: int = 1,
    white_line: bool = False,
) -> tuple[np.ndarray, dict[str, float]]:
    """画一张左右两条黑色带一起弯曲的合成图，并给出参考行真值。

    透视设计基准与 make_scene 一致：0.92h 处左右带中心各离车道中心
    0.20w，带本身也随距离变粗；真值则给在检测器的 0.90h 起点，此时
    half_lane 按同一透视比例缩放。不同 mode 控制整条车道怎么弯：

        "s"  三次 S 形：从 ROI 顶部到画面底部横向单调地由左往右弯，
             0.90h 处中心偏右（幅度由 amp 决定）；
        "ss" 连续 S：一个完整正弦周期，先左后右，0.90h 处中心偏左。

    参数：
        w, h：图像宽高（像素）。
        mode：弯曲形状，"s"（单 S）或 "ss"（连续 S）。
        amp：车道中心的横向摆幅，单位是画面宽度。
        offset：整条车道额外的横向偏移，单位是画面宽度。
        seed：随机种子，控制地面亮度噪声。
        white_line：是否在画面正中间叠加一条 2 像素宽的白色竖线，
                    模拟旧网页 canvas 的中心线。
    返回：
        (图, 真值字典)。真值字典的键（单位都是原始像素，y 为行号）：
        y_ref、left_center、right_center、left_inner、right_inner、
        width、center；其中 inner 是靠近车道内侧的带沿。真值给在
        y_ref=0.90h，和检测器的自适应参考行起点一致。
    """
    rng = np.random.default_rng(seed)
    img = np.full((h, w, 3), FLOOR, np.uint8)
    noise = rng.normal(0.0, 3.0, (h, w, 1)).astype(np.int16)
    img = np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    vp_y = 0.25 * h
    ref_span = (0.92 - 0.25) * h

    def shift_at(row: float) -> float:
        """返回某一行的车道中心横向偏移（像素）。

        参数：
            row：行号（可以不是整数）。
        返回：
            相对画面中心线的横向偏移（像素，正 = 向右）。
        """
        u = (row - 0.45 * h) / (0.53 * h)
        u = min(max(u, 0.0), 1.0)
        if mode == "s":
            return amp * w * ((2.0 * u - 1.0) ** 3)
        if mode == "ss":
            return amp * w * float(np.sin(2.0 * np.pi * u))
        raise ValueError(f"未知的 mode：{mode!r}")

    for y in range(int(0.28 * h), h):
        cx = 0.5 * w + offset * w + shift_at(y)
        half_lane = 0.20 * w * max(0.0, (y - vp_y) / ref_span)
        band_half = max(1.0, 0.030 * (y - vp_y) * (w / 1280.0))
        for sign in (-1.0, 1.0):
            x = cx + sign * half_lane
            x0 = int(max(0, min(w - 1, round(x - band_half))))
            x1 = int(max(x0, min(w - 1, round(x + band_half))))
            img[y, x0:x1 + 1] = DARK

    if white_line:
        # 旧网页叠加的白色中心竖线：只盖住画面中间 2 像素
        cx_line = w // 2
        img[:, max(0, cx_line - 1):min(w, cx_line + 1)] = 255

    # 检测器约定在 0.90H 起步、向上自适应选参考行；合成图在 0.90H 处
    # 左右都有完整黑带、间距也合格，因此真值给在 0.90H。
    y_ref = 0.90 * h
    cx_ref = 0.5 * w + offset * w + shift_at(y_ref)
    half_lane = 0.20 * w * max(0.0, (y_ref - vp_y) / ref_span)
    band_half = max(1.0, 0.030 * (y_ref - vp_y) * (w / 1280.0))
    left_center = cx_ref - half_lane
    right_center = cx_ref + half_lane
    left_inner = left_center + band_half
    right_inner = right_center - band_half
    truth = {
        "y_ref": float(y_ref),
        "left_center": float(left_center),
        "right_center": float(right_center),
        "left_inner": float(left_inner),
        "right_inner": float(right_inner),
        "width": float((right_inner - left_inner) / w),
        "center": float(((left_inner + right_inner) * 0.5 - 0.5 * w) / (0.5 * w)),
    }
    return img, truth


def to_gray(frame: np.ndarray) -> np.ndarray:
    """把 BGR 图转成灰度图（只用 numpy，不额外依赖 cv2 的转换函数）。

    参数：
        frame：形状 (h, w, 3) 的 BGR 图。
    返回：
        形状 (h, w) 的 uint8 灰度图。
    """
    return frame.astype(np.float32).mean(axis=2).astype(np.uint8)


def count_color(frame: np.ndarray, color: tuple[int, int, int]) -> int:
    """数画面里严格等于某个 BGR 颜色的像素个数。

    参数：
        frame：BGR 图像。
        color：目标颜色 (B, G, R)。
    返回：
        匹配的像素个数。
    """
    return int(
        np.count_nonzero(
            (frame[:, :, 0] == color[0])
            & (frame[:, :, 1] == color[1])
            & (frame[:, :, 2] == color[2])
        )
    )


def describe(lane: DualLane | None) -> str:
    """把检测结果压成一行，失败时方便看实际值。"""
    if lane is None:
        return "lane=None"

    def fmt(value: float | None, spec: str) -> str:
        return "--" if value is None else format(value, spec)

    return (
        f"L={fmt(lane.left, '+.3f')} R={fmt(lane.right, '+.3f')} "
        f"C={fmt(lane.center, '+.3f')} W={fmt(lane.width, '.3f')} "
        f"conf={lane.confidence:.3f} rows={lane.rows}"
    )


def finite_lane(lane: DualLane | None) -> bool:
    """检查结果的数值字段都是有限值，并且落在约定范围里。

    参数：
        lane：detect_dual_lanes 的返回值，可以是 None。
    返回：
        True = 数值合法（None 也算合法，表示没检到）。
    """
    if lane is None:
        return True
    numbers = (lane.left, lane.right, lane.center, lane.width, lane.confidence)
    if any(value is not None and not np.isfinite(value) for value in numbers):
        return False
    for value in (lane.left, lane.right, lane.center):
        if value is not None and not (-1.0 <= value <= 1.0):
            return False
    if lane.width is not None and not (0.0 <= lane.width <= 1.0):
        return False
    if not (0.0 <= lane.confidence <= 1.0):
        return False
    if lane.rows < 0:
        return False
    return True


def points_in_frame(lane: DualLane, w: int, h: int) -> bool:
    """检查 left_pts / right_pts 里的点都是画面内的像素坐标。

    参数：
        lane：检测结果。
        w, h：画面宽高。
    返回：
        True = 所有点都在 [0, w) x [0, h) 内。
    """
    for pts in (lane.left_pts, lane.right_pts):
        for x, y in pts:
            if not (0.0 <= x < w and 0.0 <= y < h):
                return False
    return True


def section_ok(
    pts: tuple[tuple[float, float], ...],
    w: int,
    h: int,
    roi_top: float = 0.45,
    roi_bottom: float = 0.98,
) -> tuple[bool, str]:
    """检查一侧的点能不能直接当折线画。

    要求：至少 20 个点；都是原始帧像素坐标（不是 ROI 内坐标）；按 y 从小到大
    排列；覆盖 ROI 的上下两段，远近不同的行都有点。

    参数：
        pts：DualLane 的 left_pts 或 right_pts。
        w, h：原始帧宽高。
        roi_top, roi_bottom：检测时的 ROI 比例，用来确认 y 是原始帧行号。
    返回：
        (是否合格, 说明文字)。
    """
    if len(pts) < 20:
        return False, f"n={len(pts)} < 20"
    y0 = round(h * roi_top)
    y1 = round(h * roi_bottom)
    ys = [y for _, y in pts]
    in_frame = all(0.0 <= x < w and 0.0 <= y < h for x, y in pts)
    in_roi = all(y0 - 1 <= y <= y1 + 1 for y in ys)
    ordered = all(ys[i] <= ys[i + 1] for i in range(len(ys) - 1))
    span_ok = (max(ys) - min(ys)) >= 0.20 * (y1 - y0)
    mid = 0.5 * (y0 + y1)
    near = sum(1 for y in ys if y > mid)
    far = len(ys) - near
    ok = in_frame and in_roi and ordered and span_ok and near >= 3 and far >= 3
    detail = (
        f"n={len(pts)} y={min(ys):.0f}..{max(ys):.0f} 近/远={near}/{far} "
        f"画面内={in_frame} 有序={ordered}"
    )
    return ok, detail


def side_x_at(pts: tuple[tuple[float, float], ...], y: float) -> float | None:
    """在某一侧曲线点上按 y 线性插值，求该行的 x。

    参数：
        pts：left_pts 或 right_pts，按 y 升序。
        y：目标行号。
    返回：
        插值横坐标；y 超出点集覆盖范围时返回 None。
    """
    if len(pts) < 2:
        return None
    ys = np.asarray([p[1] for p in pts], dtype=np.float64)
    xs = np.asarray([p[0] for p in pts], dtype=np.float64)
    if y < float(ys.min()) or y > float(ys.max()):
        return None
    return float(np.interp(y, ys, xs))


def lane_mid_at(lane: DualLane, y: float, w: int) -> float | None:
    """求某一行的左右边界中点，归一化到 [-1, 1]。

    参数：
        lane：双边检测结果。
        y：目标行号。
        w：画面宽度。
    返回：
        中点归一化 x；该行任一边界不可用时返回 None。
    """
    left_x = side_x_at(lane.left_pts, y)
    right_x = side_x_at(lane.right_pts, y)
    if left_x is None or right_x is None:
        return None
    return float(((left_x + right_x) * 0.5 - 0.5 * w) / (0.5 * w))


def norm_x(x: float, w: int) -> float:
    """把画面像素横坐标归一化到 [-1, 1]（0 = 画面中心）。

    参数：
        x：原始帧像素横坐标。
        w：画面宽度。
    返回：
        归一化横坐标。
    """
    return float((x - 0.5 * w) / (0.5 * w))


def main() -> int:
    failures: list[str] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        """打一行 PASS/FAIL；失败时把名字记下来，最后统一汇总。"""
        print(("PASS  " if ok else "FAIL  ") + name + (("  " + detail) if detail else ""))
        if not ok:
            failures.append(name)

    print(f"合成图 {W}x{H}，测试 vision.line.detect_dual_lanes / draw_dual_lanes\n")

    # ---- 1. 双边：左右两条线都要检出来 --------------------------------
    scene = make_scene()
    before = scene.copy()
    lane = detect_dual_lanes(scene)
    dual = lane is not None and lane.left is not None and lane.right is not None
    check("双边：左右两条线都检到", dual, describe(lane))
    check("双边：输入画面没被修改", np.array_equal(before, scene))
    if dual:
        check(
            "双边：left/right 在 ±0.40 附近",
            abs(lane.left + 0.40) <= 0.06 and abs(lane.right - 0.40) <= 0.06,
            f"left={lane.left:+.3f} right={lane.right:+.3f}",
        )
        check(
            "双边：center 在中间",
            lane.center is not None and abs(lane.center) <= 0.03,
            f"center={lane.center:+.3f}",
        )
        check(
            "双边：width 合理",
            lane.width is not None and 0.34 <= lane.width <= 0.46,
            f"width={lane.width:.3f}",
        )
        check("双边：confidence 足够高", lane.confidence >= 0.6, f"conf={lane.confidence:.3f}")
        check("双边：参与拟合的行数够多", lane.rows >= 60, f"rows={lane.rows}")
        check("双边：内点都在画面里", points_in_frame(lane, W, H))
        check(
            "双边：左线点在左半、右线点在右半",
            all(x < W / 2 for x, _ in lane.left_pts)
            and all(x > W / 2 for x, _ in lane.right_pts),
            f"left_pts={len(lane.left_pts)} right_pts={len(lane.right_pts)}",
        )
        left_ok, left_detail = section_ok(lane.left_pts, W, H)
        right_ok, right_detail = section_ok(lane.right_pts, W, H)
        check(
            "双边：左右点可直接画折线（原始帧坐标、≥20 点、远近都有）",
            left_ok and right_ok,
            f"left[{left_detail}] right[{right_detail}]",
        )
    check("双边：数值没有 NaN/越界", finite_lane(lane))

    # ---- 2. 单边：只画一条线，只给一侧 --------------------------------
    only_left = detect_dual_lanes(make_scene(left=True, right=False))
    check(
        "单边(左)：只给左侧，center/width 为 None",
        only_left is not None
        and only_left.left is not None
        and only_left.right is None
        and only_left.center is None
        and only_left.width is None,
        describe(only_left),
    )
    check(
        "单边(左)：位置仍在 -0.40 附近",
        only_left is not None
        and only_left.left is not None
        and abs(only_left.left + 0.40) <= 0.06,
        describe(only_left),
    )
    left_pts_ok, left_pts_detail = (
        section_ok(only_left.left_pts, W, H) if only_left is not None else (False, "lane=None")
    )
    check("单边(左)：保留该侧沿线的点（≥20，原始帧坐标）", left_pts_ok, left_pts_detail)

    only_right = detect_dual_lanes(make_scene(left=False, right=True))
    check(
        "单边(右)：只给右侧，center/width 为 None",
        only_right is not None
        and only_right.right is not None
        and only_right.left is None
        and only_right.center is None
        and only_right.width is None,
        describe(only_right),
    )
    check(
        "单边(右)：位置仍在 +0.40 附近",
        only_right is not None
        and only_right.right is not None
        and abs(only_right.right - 0.40) <= 0.06,
        describe(only_right),
    )
    right_pts_ok, right_pts_detail = (
        section_ok(only_right.right_pts, W, H) if only_right is not None else (False, "lane=None")
    )
    check("单边(右)：保留该侧沿线的点（≥20，原始帧坐标）", right_pts_ok, right_pts_detail)

    # ---- 3. 车道偏在画面一侧：仍要能分出左右 --------------------------
    off = detect_dual_lanes(make_scene(offset=0.10))
    check(
        "偏置：车道整体右移 0.1W 仍能分出左右",
        off is not None
        and off.left is not None
        and off.right is not None
        and abs(off.left + 0.20) <= 0.06
        and abs(off.right - 0.60) <= 0.06,
        describe(off),
    )

    # ---- 4. 正中粗线：不能算成双边 ------------------------------------
    wide = detect_dual_lanes(make_scene(left=False, right=False, thick_center=True))
    check(
        "粗线：间距太小只算单边，不算双边",
        wide is None or wide.left is None or wide.right is None,
        describe(wide),
    )
    check("粗线：数值没有 NaN/越界", finite_lane(wide))

    # 通用约束：凡是给出的一侧，都必须带够沿线的点，不能只给参考行一个点
    points_invariant = True
    for item in (lane, only_left, only_right, off, wide):
        if item is None:
            continue
        if item.left is not None and len(item.left_pts) < 20:
            points_invariant = False
        if item.right is not None and len(item.right_pts) < 20:
            points_invariant = False
    check("通用：凡给出的一侧都带 ≥20 个沿线点", points_invariant)

    # ---- 5. 合成 S 形弯：左右同向弯曲的黑色带 -------------------------
    s_scene, s_truth = make_s_curve_scene(mode="s")
    s_before = s_scene.copy()
    s_lane = detect_dual_lanes(s_scene)
    s_dual = s_lane is not None and s_lane.left is not None and s_lane.right is not None
    check("S 弯：左右两条边界都跟踪到", s_dual, describe(s_lane))
    check("S 弯：输入画面没被修改", np.array_equal(s_before, s_scene))
    if s_dual:
        check(
            "S 弯：每侧至少 20 个曲线点",
            len(s_lane.left_pts) >= 20 and len(s_lane.right_pts) >= 20,
            f"left_pts={len(s_lane.left_pts)} right_pts={len(s_lane.right_pts)}",
        )
        check(
            "S 弯：参考行宽度 0.15~0.70",
            s_lane.width is not None and 0.15 <= s_lane.width <= 0.70,
            f"width={s_lane.width:.3f} 真值={s_truth['width']:.3f}",
        )
        check(
            "S 弯：取的是黑色带内侧沿（比带中心更靠近车道中心）",
            s_lane.left > norm_x(s_truth["left_center"], W)
            and s_lane.right < norm_x(s_truth["right_center"], W),
            f"L={s_lane.left:+.3f}/{norm_x(s_truth['left_center'], W):+.3f} "
            f"R={s_lane.right:+.3f}/{norm_x(s_truth['right_center'], W):+.3f}",
        )
        check(
            "S 弯：参考行 x 与真实内侧沿误差 <= 0.04",
            abs(s_lane.left - norm_x(s_truth["left_inner"], W)) <= 0.04
            and abs(s_lane.right - norm_x(s_truth["right_inner"], W)) <= 0.04,
            f"L={s_lane.left:+.3f}/{norm_x(s_truth['left_inner'], W):+.3f} "
            f"R={s_lane.right:+.3f}/{norm_x(s_truth['right_inner'], W):+.3f}",
        )
        mid_mid = lane_mid_at(s_lane, 0.65 * H, W)
        check(
            "S 弯：中心随弯曲变化（0.65H 与参考行差 >= 0.05）",
            mid_mid is not None
            and s_lane.center is not None
            and abs(mid_mid - s_lane.center) >= 0.05,
            f"0.65H={mid_mid:+.3f} 参考行={s_lane.center:+.3f}",
        )
        s_left_ok, s_left_detail = section_ok(s_lane.left_pts, W, H)
        s_right_ok, s_right_detail = section_ok(s_lane.right_pts, W, H)
        check(
            "S 弯：左右点可直接画折线（原始帧坐标、≥20 点）",
            s_left_ok and s_right_ok,
            f"left[{s_left_detail}] right[{s_right_detail}]",
        )
    check("S 弯：数值没有 NaN/越界", finite_lane(s_lane))

    # ---- 6. 连续 S（先左后右）：整条车道跨过画面中线 -------------------
    ss_scene, ss_truth = make_s_curve_scene(mode="ss")
    ss_lane = detect_dual_lanes(ss_scene)
    ss_dual = ss_lane is not None and ss_lane.left is not None and ss_lane.right is not None
    check("连续 S：左右两条边界都跟踪到", ss_dual, describe(ss_lane))
    if ss_dual:
        check(
            "连续 S：每侧至少 20 个曲线点",
            len(ss_lane.left_pts) >= 20 and len(ss_lane.right_pts) >= 20,
            f"left_pts={len(ss_lane.left_pts)} right_pts={len(ss_lane.right_pts)}",
        )
        check(
            "连续 S：参考行宽度 0.15~0.70",
            ss_lane.width is not None and 0.15 <= ss_lane.width <= 0.70,
            f"width={ss_lane.width:.3f} 真值={ss_truth['width']:.3f}",
        )
        check(
            "连续 S：参考行 x 与真实内侧沿误差 <= 0.04",
            abs(ss_lane.left - norm_x(ss_truth["left_inner"], W)) <= 0.04
            and abs(ss_lane.right - norm_x(ss_truth["right_inner"], W)) <= 0.04,
            f"L={ss_lane.left:+.3f}/{norm_x(ss_truth['left_inner'], W):+.3f} "
            f"R={ss_lane.right:+.3f}/{norm_x(ss_truth['right_inner'], W):+.3f}",
        )
        mid_mid = lane_mid_at(ss_lane, 0.65 * H, W)
        check(
            "连续 S：中心随弯曲变化（0.65H 与参考行差 >= 0.15）",
            mid_mid is not None
            and ss_lane.center is not None
            and abs(mid_mid - ss_lane.center) >= 0.15,
            f"0.65H={mid_mid:+.3f} 参考行={ss_lane.center:+.3f}",
        )
        ss_left_ok, ss_left_detail = section_ok(ss_lane.left_pts, W, H)
        ss_right_ok, ss_right_detail = section_ok(ss_lane.right_pts, W, H)
        check(
            "连续 S：左右点可直接画折线（原始帧坐标、≥20 点）",
            ss_left_ok and ss_right_ok,
            f"left[{ss_left_detail}] right[{ss_right_detail}]",
        )
    check("连续 S：数值没有 NaN/越界", finite_lane(ss_lane))

    # 更强的连续 S：整条车道摆幅 0.20W，左边界内侧沿在画面中线右边时，
    # 按画面中线硬分左右的算法会把左边界认成右边界；这里必须仍保持左右身份。
    ss20_scene, ss20_truth = make_s_curve_scene(mode="ss", amp=0.20)
    ss20_lane = detect_dual_lanes(ss20_scene)
    ss20_dual = (
        ss20_lane is not None
        and ss20_lane.left is not None
        and ss20_lane.right is not None
    )
    check("连续 S 大摆幅：左右两条边界都跟踪到", ss20_dual, describe(ss20_lane))
    if ss20_dual:
        y_probe = 0.65 * H
        left_x = side_x_at(ss20_lane.left_pts, y_probe)
        check(
            "连续 S 大摆幅：左边界跨过画面中线时仍保持左侧身份",
            left_x is not None and left_x > W / 2,
            f"0.65H 左边界 x={left_x:.1f} 画面中线={W / 2:.1f}",
        )
        check(
            "连续 S 大摆幅：参考行 x 与真实内侧沿误差 <= 0.04",
            abs(ss20_lane.left - norm_x(ss20_truth["left_inner"], W)) <= 0.04
            and abs(ss20_lane.right - norm_x(ss20_truth["right_inner"], W)) <= 0.04,
            f"L={ss20_lane.left:+.3f}/{norm_x(ss20_truth['left_inner'], W):+.3f} "
            f"R={ss20_lane.right:+.3f}/{norm_x(ss20_truth['right_inner'], W):+.3f}",
        )
        check(
            "连续 S 大摆幅：每侧至少 20 个曲线点",
            len(ss20_lane.left_pts) >= 20 and len(ss20_lane.right_pts) >= 20,
            f"left_pts={len(ss20_lane.left_pts)} right_pts={len(ss20_lane.right_pts)}",
        )

    # ---- 7. 白色中心竖线：旧网页叠加不能干扰检测 -----------------------
    lined_scene = scene.copy()
    lined_scene[:, W // 2 - 1:W // 2 + 1] = 255
    lined_lane = detect_dual_lanes(lined_scene)
    lined_dual = (
        lined_lane is not None
        and lined_lane.left is not None
        and lined_lane.right is not None
    )
    check("白线：叠加白色中心竖线后仍检出双边", lined_dual, describe(lined_lane))
    if dual and lined_dual:
        check(
            "白线：白色中心竖线没有被当成车道边界",
            abs(lined_lane.left - lane.left) <= 0.02
            and abs(lined_lane.right - lane.right) <= 0.02
            and lined_lane.width is not None
            and lane.width is not None
            and abs(lined_lane.width - lane.width) <= 0.02,
            f"无白线 L={lane.left:+.3f} R={lane.right:+.3f} W={lane.width:.3f}；"
            f"有白线 L={lined_lane.left:+.3f} R={lined_lane.right:+.3f} W={lined_lane.width:.3f}",
        )

    # ---- 8. 空白 / 纯噪声：不崩，None 或单边都算过 ---------------------
    white = detect_dual_lanes(np.full((H, W, 3), 255, np.uint8))
    black = detect_dual_lanes(np.zeros((H, W, 3), np.uint8))
    check("空白：纯白图返回 None", white is None, describe(white))
    check("空白：纯黑图返回 None", black is None, describe(black))

    noise_ok = True
    noise_detail = []
    for seed in range(6):
        rng = np.random.default_rng(seed)
        noise = rng.integers(0, 256, (H, W, 3), dtype=np.uint8)
        try:
            got = detect_dual_lanes(noise)
        except Exception as exc:                      # 崩了就算失败
            noise_ok = False
            noise_detail.append(f"seed{seed}: 异常 {exc!r}")
            continue
        if not finite_lane(got):
            noise_ok = False
            noise_detail.append(f"seed{seed}: 数值非法 {describe(got)}")
        else:
            noise_detail.append(f"seed{seed}: {'None' if got is None else '单边/双边'}")
    check(
        "噪声：6 组纯噪声不崩、不出 NaN",
        noise_ok,
        "；".join(noise_detail),
    )

    # ---- 9. 其它分辨率和非法输入 --------------------------------------
    small = detect_dual_lanes(make_scene(w=640, h=480))
    check(
        "640x480：同样能检出双边",
        small is not None and small.left is not None and small.right is not None,
        describe(small),
    )
    tiny = detect_dual_lanes(make_scene(w=320, h=240))
    check("320x240：不崩，数值合法", finite_lane(tiny), describe(tiny))
    check("非法输入：None/8x8/ROI 倒置都返回 None",
          detect_dual_lanes(None) is None
          and detect_dual_lanes(np.zeros((8, 8, 3), np.uint8)) is None
          and detect_dual_lanes(scene, roi_top=0.9, roi_bottom=0.2) is None)
    gray_lane = detect_dual_lanes(to_gray(scene))
    check(
        "灰度输入：也能检出双边",
        gray_lane is not None and gray_lane.left is not None and gray_lane.right is not None,
        describe(gray_lane),
    )
    roi_lane = detect_dual_lanes(scene, roi_top=0.50, roi_bottom=0.95)
    check(
        "换 ROI：roi_top=0.50 / roi_bottom=0.95 仍能检出双边",
        roi_lane is not None and roi_lane.left is not None and roi_lane.right is not None,
        describe(roi_lane),
    )

    # ---- 10. 绘制：副本、配色、L/R ------------------------------------
    if dual:
        drawn = draw_dual_lanes(scene, lane)
        check(
            "绘制：尺寸/类型不变",
            drawn.shape == scene.shape and drawn.dtype == np.uint8,
            f"shape={drawn.shape}",
        )
        check("绘制：返回的是副本，不改原图", not np.shares_memory(drawn, scene)
              and np.array_equal(scene, before))
        green_px = count_color(drawn, GREEN)
        cyan_px = count_color(drawn, CYAN)
        check(
            "绘制：左线绿色、右线青色",
            green_px > 0 and cyan_px > 0,
            f"green={green_px} cyan={cyan_px}",
        )
        check("绘制：画面有变化", not np.array_equal(drawn, scene))

    plain = draw_dual_lanes(scene, None)
    check(
        "绘制：lane=None 原样返回副本",
        plain.shape == scene.shape
        and np.array_equal(plain, scene)
        and not np.shares_memory(plain, scene),
    )
    gray_drawn = draw_dual_lanes(to_gray(scene), lane)
    check(
        "绘制：灰度输入也能画成 BGR",
        gray_drawn.ndim == 3 and gray_drawn.shape[2] == 3 and gray_drawn.shape[:2] == (H, W),
        f"shape={gray_drawn.shape}",
    )

    # ---- 11. 原有单线检测不能被改坏 -----------------------------------
    det = LineDetector().detect(scene)
    check(
        "回归：LineDetector 仍能出结果且数值合法",
        det is not None
        and np.isfinite(det.offset)
        and np.isfinite(det.curve)
        and -1.0 <= det.offset <= 1.0
        and -1.0 <= det.curve <= 1.0
        and 0.0 <= det.confidence <= 1.0
        and det.rows > 0,
        f"offset={det.offset:+.3f} conf={det.confidence:.2f} rows={det.rows}" if det else "None",
    )

    # ---- 12. 用户 D 区截图：真实画面回归 -------------------------------
    shot_path = HOST / "logs" / "ring_lab" / "user_d_s.jpg"
    if shot_path.is_file():
        try:
            import cv2

            shot = cv2.imread(str(shot_path))
        except Exception as exc:                      # 缺 cv2 就跳过
            shot = None
            print(f"  SKIP  真实截图读取失败：{exc!r}")
        if shot is None:
            print("  SKIP  真实截图读不出来（不影响其它测试）")
        else:
            # 页面截图 1080x2400，摄像头画面大约在 x=60..1020、y=380..950；
            # 画面里的白色中心竖线是旧网页叠加，直接按原样喂给检测器。
            crop = shot[380:950, 60:1021]
            real_lane = detect_dual_lanes(crop)
            real_dual = (
                real_lane is not None
                and real_lane.left is not None
                and real_lane.right is not None
            )
            check("真实截图：左右两条边界都输出", real_dual, describe(real_lane))
            if real_lane is not None:
                check(
                    "真实截图：参考行 width 在 0.15~0.70",
                    real_lane.width is not None and 0.15 <= real_lane.width <= 0.70,
                    f"width={real_lane.width:.4f}"
                    if real_lane.width is not None
                    else "width=--",
                )
                check(
                    "真实截图：left/right 都在 [-0.98, 0.98]",
                    real_lane.left is not None
                    and real_lane.right is not None
                    and -0.98 <= real_lane.left <= 0.98
                    and -0.98 <= real_lane.right <= 0.98,
                    f"L={real_lane.left:+.4f} R={real_lane.right:+.4f}"
                    if real_lane.left is not None and real_lane.right is not None
                    else describe(real_lane),
                )
                check(
                    "真实截图：每侧至少 20 个曲线点",
                    len(real_lane.left_pts) >= 20 and len(real_lane.right_pts) >= 20,
                    f"left_pts={len(real_lane.left_pts)} right_pts={len(real_lane.right_pts)}",
                )
                check(
                    "真实截图：左右曲线点都在画面内且按 y 有序",
                    points_in_frame(real_lane, crop.shape[1], crop.shape[0])
                    and all(
                        real_lane.left_pts[i][1] <= real_lane.left_pts[i + 1][1]
                        for i in range(len(real_lane.left_pts) - 1)
                    )
                    and all(
                        real_lane.right_pts[i][1] <= real_lane.right_pts[i + 1][1]
                        for i in range(len(real_lane.right_pts) - 1)
                    ),
                    f"left_pts={len(real_lane.left_pts)} right_pts={len(real_lane.right_pts)}",
                )
                try:
                    import teleop

                    strict_ok = teleop._strict_lanes(real_lane) is not None
                    strict_detail = "通过" if strict_ok else f"拒绝 {describe(real_lane)}"
                except Exception as exc:              # teleop 不可用也不能漏测
                    strict_ok = False
                    strict_detail = f"teleop 导入/调用失败：{exc!r}"
                check("真实截图：严格模式通过（teleop._strict_lanes）", strict_ok, strict_detail)
                check("真实截图：数值没有 NaN/越界", finite_lane(real_lane))
                print(
                    "  实拍报告："
                    f"左线={format(real_lane.left, '+.4f') if real_lane.left is not None else '--'}，"
                    f"右线={format(real_lane.right, '+.4f') if real_lane.right is not None else '--'}，"
                    f"左/右点数={len(real_lane.left_pts)}/{len(real_lane.right_pts)}，"
                    f"width={'--' if real_lane.width is None else format(real_lane.width, '.4f')}，"
                    f"center={'--' if real_lane.center is None else format(real_lane.center, '+.4f')}，"
                    f"conf={real_lane.confidence:.3f} rows={real_lane.rows}"
                )
    else:
        print(f"  SKIP  没有 {shot_path}（不影响其它测试）")

    # ---- 12b. 实拍带底部车体保险杠遮挡的 D 区画面回归 ------------------
    bumper_path = HOST / "logs" / "ring_lab" / "pc_d_live_bumper.jpg"
    if bumper_path.is_file():
        try:
            import cv2
            import teleop

            bumper_img = cv2.imread(str(bumper_path))
        except Exception:
            bumper_img = None
        if bumper_img is not None:
            bumper_1280 = cv2.resize(bumper_img, (1280, 720), interpolation=cv2.INTER_LINEAR)
            b_lane = detect_dual_lanes(bumper_1280)
            b_dual = (
                b_lane is not None
                and b_lane.left is not None
                and b_lane.right is not None
            )
            check("实拍车体遮挡D区：左右两条边界都输出", b_dual, describe(b_lane))
            if b_lane is not None:
                check(
                    "实拍车体遮挡D区：严格模式通过（teleop._strict_lanes）",
                    teleop._strict_lanes(b_lane) is not None,
                    describe(b_lane),
                )
                check(
                    "实拍车体遮挡D区：左右点均 >=20 且在车体上方",
                    len(b_lane.left_pts) >= 20
                    and len(b_lane.right_pts) >= 20
                    and b_lane.left_pts[-1][1] < 0.85 * 720
                    and b_lane.right_pts[-1][1] < 0.85 * 720,
                    f"lpts={len(b_lane.left_pts)} rpts={len(b_lane.right_pts)}",
                )

    # ---- 13. 计时：1280x720 目标 < 20 ms ------------------------------
    times: list[float] = []
    for _ in range(5):                                # 预热，别把首次 import 算进去
        detect_dual_lanes(scene)
    for _ in range(30):
        start = time.perf_counter()
        detect_dual_lanes(scene)
        times.append((time.perf_counter() - start) * 1000.0)
    times.sort()
    mean_ms = float(np.mean(times))
    median_ms = times[len(times) // 2]
    # 判据用"最快一次"：机器上别的进程抢 CPU 时，单次耗时会整体抬高，
    # 最快的一次最接近算法本身的成本；median/mean 一并打出来供参考
    check(
        "计时：1280x720 直线最快一次 < 20 ms",
        times[0] < 20.0,
        f"min={times[0]:.2f}ms median={median_ms:.2f}ms "
        f"mean={mean_ms:.2f}ms max={times[-1]:.2f}ms",
    )

    s_times: list[float] = []
    for _ in range(5):
        detect_dual_lanes(s_scene)
    for _ in range(30):
        start = time.perf_counter()
        detect_dual_lanes(s_scene)
        s_times.append((time.perf_counter() - start) * 1000.0)
    s_times.sort()
    check(
        "计时：1280x720 S 弯最快一次 < 20 ms",
        s_times[0] < 20.0,
        f"min={s_times[0]:.2f}ms median={s_times[len(s_times) // 2]:.2f}ms "
        f"mean={float(np.mean(s_times)):.2f}ms max={s_times[-1]:.2f}ms",
    )

    # ---- 14. 剧本双线循迹 api.lanes() / api.follow_lanes() + snapshot ----
    import math
    import api
    import teleop as _teleop

    # 14a) MissionLink.snapshot() 透传 lanes 字典
    prev_lanes = _teleop._vision.get("lanes")
    try:
        _teleop._vision["lanes"] = lane
        ml = _teleop.MissionLink(None)
        msnap = ml.snapshot()
        check(
            "MissionLink.snapshot 透传 lanes 字段",
            isinstance(msnap.get("lanes"), dict)
            and msnap["lanes"]["left"] is not None
            and msnap["lanes"]["right"] is not None,
            str(msnap.get("lanes", {}) and {k: msnap["lanes"][k] for k in ("left", "right", "center", "width")}),
        )
    finally:
        _teleop._vision["lanes"] = prev_lanes

    # 14b) 闭环 S 弯 + 单边丢线宽度记忆 + until_ir 停止
    class LaneSimCtl:
        """2D 双边 S 弯车道仿真（车沿着 x_center(y) = 120*sin(y/260) 开 800mm）。"""

        def __init__(self, drop_right_band: tuple[float, float] = (300.0, 480.0), ir_at_y: float | None = None):
            self.x = 60.0        # 故意偏右 60mm 起步
            self.y = 0.0
            self.phi = 0.0
            self.el = 0.0
            self.er = 0.0
            self.dt = 0.02
            self.drop_band = drop_right_band
            self.ir_at_y = ir_at_y
            self.max_err_after_150 = 0.0
            self.tracked = False

        @staticmethod
        def track_x(y_mm: float) -> float:
            return 120.0 * math.sin(y_mm / 260.0)

        def running(self) -> bool:
            return True

        def halt(self) -> None:
            pass

        def set_note(self, text: str) -> None:
            pass

        def track(self, speed_mm_s=None) -> None:
            self.tracked = True

        def enc(self) -> tuple[int, int]:
            return (int(self.el), int(self.er))

        def yaw(self) -> tuple[float, float]:
            return (math.degrees(-self.phi), 0.01)

        def line_mask(self) -> int:
            if self.ir_at_y is not None and self.y >= self.ir_at_y:
                return 0b00100
            return 0

        def go(self, v: float, w: float) -> None:
            v_mm = float(v) * 1000.0
            self.x += v_mm * math.sin(self.phi) * self.dt
            self.y += v_mm * math.cos(self.phi) * self.dt
            self.phi -= float(w) * self.dt
            ds = v_mm * self.dt
            self.el += ds * 7.3579
            self.er += ds * 7.3579
            if self.y >= 150.0:
                self.max_err_after_150 = max(
                    self.max_err_after_150, abs(self.x - self.track_x(self.y))
                )

        def snapshot(self) -> dict:
            # 把前方 200mm（近）和 420mm（远）两处赛道中心投影到归一化坐标
            half_w_mm = 160.0
            cp, sp = math.cos(self.phi), math.sin(self.phi)

            def proj(look_mm: float, side_dx: float) -> float:
                wy = self.y + look_mm
                wx = self.track_x(wy) + side_dx
                dx, dy = wx - self.x, wy - self.y
                xr = dx * cp - dy * sp
                yr = max(80.0, dx * sp + dy * cp)
                return max(-1.2, min(1.2, 1.15 * xr / yr))

            near_l = proj(220.0, -half_w_mm)
            near_r = proj(220.0, +half_w_mm)
            far_l = proj(420.0, -half_w_mm)
            far_r = proj(420.0, +half_w_mm)
            drop_r = self.drop_band[0] <= self.y <= self.drop_band[1]
            lpts = [[640.0 * (1.0 + far_l + (near_l - far_l) * i / 7.0), 260.0 + i * 45.0] for i in range(8)]
            rpts = [] if drop_r else [
                [640.0 * (1.0 + far_r + (near_r - far_r) * i / 7.0), 260.0 + i * 45.0] for i in range(8)
            ]
            lane_d = {
                "left": near_l,
                "right": None if drop_r else near_r,
                "center": None if drop_r else 0.5 * (near_l + near_r),
                "width": None if drop_r else 0.5 * (near_r - near_l),
                "confidence": 0.85,
                "rows": 80,
                "left_pts": lpts,
                "right_pts": rpts,
            }
            return {
                "w": 1280, "h": 720, "blocks": [], "rings": [], "tags": [],
                "line": None, "conf": 0.0, "lanes": lane_d, "qr": "", "seq": 1, "age": 0.01,
            }

    orig_sleep = api.time.sleep
    orig_mono = api.time.monotonic
    sim_t = [0.0]
    try:
        api.time.sleep = lambda dt: sim_t.__setitem__(0, sim_t[0] + dt)
        api.time.monotonic = lambda: sim_t[0]

        sctl = LaneSimCtl()
        api.bind(sctl)
        check("api.lanes() 返回当前双线字典", api.lanes() is not None and api.lanes()["rows"] == 80)
        moved = api.follow_lanes(mm=800.0, v=0.10, k=1.2, lookahead=0.35)
        check(
            "api.follow_lanes S弯+单边丢线闭环收敛",
            moved >= 790.0 and sctl.max_err_after_150 < 45.0,
            f"moved={moved:.0f}mm max_lat_err={sctl.max_err_after_150:.1f}mm",
        )

        sim_t[0] = 0.0
        sctl_ir = LaneSimCtl(ir_at_y=300.0)
        api.bind(sctl_ir)
        moved_ir = api.follow_lanes(until_ir=True, min_mm=100.0, then_track=True, v=0.10)
        check(
            "api.follow_lanes until_ir 压线即停并切回 track()",
            280.0 <= moved_ir <= 360.0 and sctl_ir.tracked,
            f"moved={moved_ir:.0f}mm tracked={sctl_ir.tracked}",
        )

        # 14c) wait_lanes 忽略单边/前几帧，连续看到双边且满足 require_ir_lost 时返回
        class EntryCtl:
            def __init__(self):
                self.n = 0
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): pass
            def line_mask(self): return 0b00100 if self.n < 5 else 0
            def snapshot(self):
                self.n += 1
                if self.n <= 2:
                    ln_d = {"left": -0.4, "right": None, "center": None, "width": None, "confidence": 0.85, "rows": 50}
                else:
                    ln_d = {"left": -0.5, "right": 0.5, "center": 0.0, "width": 0.5, "confidence": 0.90, "rows": 80}
                return {"w": 1280, "h": 720, "blocks": [], "rings": [], "tags": [],
                        "line": None, "conf": 0.0, "lanes": ln_d, "qr": "", "seq": self.n, "age": 0.01}

        sim_t[0] = 0.0
        ectl = EntryCtl()
        api.bind(ectl)
        got_ln = api.wait_lanes(seen=3, require_ir_lost=True, timeout=2.0)
        check(
            "api.wait_lanes 单边忽略+脱红外后连续3帧双边触发",
            got_ln is not None and ectl.n == 7,
            f"n={ectl.n} got={bool(got_ln)}",
        )

        # 14d) C→D 圆弧防误触发：未曾见到双边线时，即使红外脱线+单边黑线也不能误触发
        class ArcFalseCtl:
            def __init__(self):
                self.n = 0
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): pass
            def line_mask(self): return 0  # 模拟弯道短暂五路全脱红外
            def snapshot(self):
                self.n += 1
                ln_d = {"left": -0.6, "right": None, "center": None, "width": None, "confidence": 0.90, "rows": 60}
                return {"w": 1280, "h": 720, "blocks": [], "rings": [], "tags": [],
                        "line": None, "conf": 0.0, "lanes": ln_d, "qr": "", "seq": self.n, "age": 0.01}

        sim_t[0] = 0.0
        afctl = ArcFalseCtl()
        api.bind(afctl)
        got_false = api.wait_lanes(seen=3, require_ir_lost=True, timeout=0.3)
        check(
            "api.wait_lanes 未见双边线时，圆弧脱红外+单边不误触发",
            got_false is None,
            f"got={got_false}",
        )

        # 14e) 先见到双边线后，入口宽展瞬间报单边+脱红外仍能立刻切入
        class DualThenSingleCtl:
            def __init__(self):
                self.n = 0
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): pass
            def line_mask(self): return 0b00100 if self.n <= 2 else 0
            def snapshot(self):
                self.n += 1
                if self.n <= 2:
                    ln_d = {"left": -0.5, "right": 0.5, "center": 0.0, "width": 0.5, "confidence": 0.85, "rows": 70}
                else:
                    ln_d = {"left": -0.7, "right": None, "center": None, "width": None, "confidence": 0.85, "rows": 60}
                return {"w": 1280, "h": 720, "blocks": [], "rings": [], "tags": [],
                        "line": None, "conf": 0.0, "lanes": ln_d, "qr": "", "seq": self.n, "age": 0.01}

        sim_t[0] = 0.0
        dsctl = DualThenSingleCtl()
        api.bind(dsctl)
        got_ds = api.wait_lanes(seen=3, require_ir_lost=True, timeout=1.0)
        check(
            "api.wait_lanes 先见双边后脱红外+单边可无缝接管",
            got_ds is not None and dsctl.n == 5,
            f"n={dsctl.n} got={bool(got_ds)}",
        )

        # 14f) lift_wait 防旧 state==3 竞态 + 未设零快速报错
        class LiftRaceCtl:
            def __init__(self):
                self.step = 0
                self.cmd_target = None
                self.notes = []
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): self.notes.append(s)
            def lift_to(self, mm): self.cmd_target = mm
            def lift_info(self):
                self.step += 1
                # 前 3 拍模拟下位机仍是上一次 lift_to(50) 残留的 state==3
                if self.step <= 3:
                    return {"state": 3, "pos": 50.0, "target": 50, "referenced": True, "fault": 0, "cmd_target": self.cmd_target}
                if self.step <= 6:
                    return {"state": 2, "pos": 25.0, "target": 0, "referenced": True, "fault": 0, "cmd_target": self.cmd_target}
                return {"state": 3, "pos": 0.5, "target": 0, "referenced": True, "fault": 0, "cmd_target": self.cmd_target}

        sim_t[0] = 0.0
        lctl = LiftRaceCtl()
        api.bind(lctl)
        api.lift_to(0)
        ok_lift = api.lift_wait(timeout=2.0)
        check(
            "api.lift_wait 忽略残留旧 state==3，真正到新目标才返回",
            ok_lift and lctl.step == 7,
            f"ok={ok_lift} step={lctl.step}",
        )

        # 14g) wait_block max_offset 过滤赛道边沿已推走的方块
        class BlockOffCtl:
            def __init__(self):
                self.n = 0
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): pass
            def snapshot(self):
                self.n += 1
                blks = [{"color": "yellow", "cx": 1200.0, "cy": 400.0, "width": 200, "height": 200, "offset": 0.88, "bottom": 500}]
                if self.n >= 3:
                    blks.append({"color": "red", "cx": 640.0, "cy": 400.0, "width": 180, "height": 180, "offset": 0.05, "bottom": 490})
                return {"w": 1280, "h": 720, "blocks": blks, "rings": [], "tags": [],
                        "line": None, "conf": 0.0, "lanes": None, "qr": "", "seq": self.n, "age": 0.01}

        sim_t[0] = 0.0
        bctl = BlockOffCtl()
        api.bind(bctl)
        blk = api.wait_block("red", "yellow", min_width=0.10, max_offset=0.65, seen=2, timeout=1.0)
        check(
            "api.wait_block max_offset 过滤边沿旧方块，锁定中线新方块",
            blk is not None and blk["color"] == "red" and bctl.n == 4,
            f"blk={blk and blk['color']} n={bctl.n}",
        )

        # 14h) MissionLink.track() 限幅与无参恢复默认速度
        ml_spd = _teleop.MissionLink(None, default_lf_speed=200.0)
        ml_spd.track(5.0)
        spd_clamped = ml_spd._lf_speed
        ml_spd.track(None)
        spd_reset = ml_spd._lf_speed
        check(
            "MissionLink.track 限幅 20~400 且无参恢复默认速度",
            spd_clamped == 20.0 and spd_reset == 200.0,
            f"clamped={spd_clamped} reset={spd_reset}",
        )

        # 14i) detect_finish_zone 在纯赛道图不误检，在蓝区图准确给出 offset/top_y
        from vision.line import detect_finish_zone

        fz_none = detect_finish_zone(scene)
        blue_img = np.full((360, 640, 3), 235, dtype=np.uint8)
        # 在偏左区域画一个蓝色启停框（BGR=(220, 120, 10) -> H≈103, S≈243）
        blue_img[120:280, 120:360] = (220, 120, 10)
        fz_hit = detect_finish_zone(blue_img)
        check(
            "detect_finish_zone 纯双线不误检、偏左蓝框准确检出",
            fz_none is None
            and fz_hit is not None
            and -0.35 <= fz_hit.offset <= -0.15
            and 0.30 <= fz_hit.top_y <= 0.38
            and 0.72 <= fz_hit.bottom_y <= 0.82,
            f"none={fz_none} hit={fz_hit}",
        )

        # 14j) enter_finish_zone 闭环向左对中并按远边 top_y + far_dist 精准落座
        class FinishSimCtl:
            def __init__(self):
                self.x = 70.0   # 车初始偏右 70mm（蓝框在左）
                self.y = 0.0    # 0 = 铲子距蓝框远边 280mm
                self.phi = 0.0
                self.el = 0.0
                self.er = 0.0
                self.dt = 0.02
                self.stopped = False

            def running(self): return True
            def halt(self): self.stopped = True
            def set_note(self, s): pass
            def enc(self): return (int(self.el), int(self.er))
            def yaw(self): return (math.degrees(-self.phi), 0.01)
            def line_mask(self): return 0

            def go(self, v, w):
                v_mm = float(v) * 1000.0
                self.x += v_mm * math.sin(self.phi) * self.dt
                self.y += v_mm * math.cos(self.phi) * self.dt
                self.phi -= float(w) * self.dt
                ds = v_mm * self.dt
                self.el += ds * 7.3579
                self.er += ds * 7.3579

            def snapshot(self):
                # 蓝框中心在 x=0，远边在 y=280mm
                far_d = 280.0 - self.y
                if far_d < 70.0:
                    fz_d = None
                else:
                    # 近似反推 top_y（250mm->0.39, 125mm->0.72）
                    top_y = max(0.05, min(0.84, 1.05 - far_d / 380.0))
                    # 蓝框中心相对车头的归一化横向偏移
                    cp, sp = math.cos(self.phi), math.sin(self.phi)
                    dx = 0.0 - self.x
                    dy = max(80.0, far_d - 60.0)
                    xr = dx * cp - dy * sp
                    off = max(-1.0, min(1.0, 1.15 * xr / dy))
                    fz_d = {
                        "offset": off,
                        "top_y": top_y,
                        "bottom_y": 0.84,
                        "area_frac": 0.25,
                        "width_frac": 0.50,
                        "far_dist": round(far_d),
                    }
                return {"w": 1280, "h": 720, "blocks": [], "rings": [], "tags": [],
                        "line": None, "conf": 0.0, "lanes": None, "finish": fz_d,
                        "qr": "", "seq": 1, "age": 0.01}

        sim_t[0] = 0.0
        fctl = FinishSimCtl()
        api.bind(fctl)
        f_moved = api.enter_finish_zone(v=0.09, extra_mm=120.0)
        check(
            "api.enter_finish_zone 蓝区偏左时纠偏对中并精准停在远边内侧",
            230.0 <= f_moved <= 300.0 and abs(fctl.x) < 35.0 and fctl.stopped,
            f"moved={f_moved:.0f}mm final_x={fctl.x:+.1f}mm far_remain={280.0 - fctl.y:.0f}mm",
        )
    finally:
        api.time.sleep = orig_sleep
        api.time.monotonic = orig_mono

    print()
    if failures:
        print(f"失败 {len(failures)} 项：" + "、".join(failures))
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

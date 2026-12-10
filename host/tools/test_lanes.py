#!/usr/bin/env python3
"""双边车道线检测（vision.line.detect_dual_lanes）的无硬件测试。

用合成图验证 D 区中期考核要的几件事：

  1. 白底 + 两条透视斜线：左右都要检出来，center 居中、width 合理，
     左右点都是原始帧坐标、≥10 个、按 y 有序（供 /demo 的 canvas 画折线）；
  2. 只画一条线：只给一侧，center/width 为 None，该侧沿线的点照常保留；
  3. 车道整体偏在画面一侧：按"离哪条拟合线近"重新分组，仍要分出左右；
  4. 正中一根很宽的线：不能把它同时当成左右两条（间距太小只算单边）；
  5. 纯白、纯黑、纯噪声：不崩、不出 NaN，返回 None 或单边都算通过；
  6. 其它分辨率 / 非法输入：640x480、320x240、None、ROI 倒置都不崩；
  7. 绘制函数：返回副本、不改原图、左绿右青、写了 L / R；
  8. 顺带回归一下 LineDetector，确认原有单线检测没被改坏；
  9. 1280x720 计时，目标 < 20 ms。

    python3 tools/test_lanes.py

退出码 0 = 全部通过，1 = 有失败项。
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

# tools/ 下的脚本要能 import 到上一层的模块（vision 包在 host/ 下）
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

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
    """画一张"车载相机看车道线"的合成图。

    透视模型：两条线从消失点 (w/2, 0.25h) 向下张开，参考行 0.92h 处
    各离开画面中心约 0.20w，即归一化 x ≈ ±0.40、width ≈ 0.40。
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

    要求：至少 10 个点；都是原始帧像素坐标（不是 ROI 内坐标）；按 y 从小到大
    排列；覆盖 ROI 的上下两段，远近不同的行都有点。

    参数：
        pts：DualLane 的 left_pts 或 right_pts。
        w, h：原始帧宽高。
        roi_top, roi_bottom：检测时的 ROI 比例，用来确认 y 是原始帧行号。
    返回：
        (是否合格, 说明文字)。
    """
    if len(pts) < 10:
        return False, f"n={len(pts)} < 10"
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
            "双边：左右点可直接画折线（原始帧坐标、≥10 点、远近都有）",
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
    check("单边(左)：保留该侧沿线的点（≥10，原始帧坐标）", left_pts_ok, left_pts_detail)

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
    check("单边(右)：保留该侧沿线的点（≥10，原始帧坐标）", right_pts_ok, right_pts_detail)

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
        if item.left is not None and len(item.left_pts) < 10:
            points_invariant = False
        if item.right is not None and len(item.right_pts) < 10:
            points_invariant = False
    check("通用：凡给出的一侧都带 ≥10 个沿线点", points_invariant)

    # ---- 5. 空白 / 纯噪声：不崩，None 或单边都算过 ---------------------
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

    # ---- 6. 其它分辨率和非法输入 --------------------------------------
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

    # ---- 7. 绘制：副本、配色、L/R -------------------------------------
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

    # ---- 8. 原有单线检测不能被改坏 -------------------------------------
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

    # ---- 9. 计时：1280x720 目标 < 20 ms --------------------------------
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
        "计时：1280x720 最快一次 < 20 ms",
        times[0] < 20.0,
        f"min={times[0]:.2f}ms median={median_ms:.2f}ms "
        f"mean={mean_ms:.2f}ms max={times[-1]:.2f}ms",
    )

    print()
    if failures:
        print(f"失败 {len(failures)} 项：" + "、".join(failures))
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

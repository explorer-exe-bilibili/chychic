# -*- coding: utf-8 -*-
"""C 区圆环检测的合成测试与实拍截图抽查。

为什么要有这个脚本
    rings.py 的新算法靠“数字锚点 + 三点几何 + 环带验证”，只用真实截图没法
    系统验证（截图带网页叠加、被浏览器缩放过，而且没有真值）。这里用
    OpenCV/numpy 造一块白底物料盘：三个靶标、外圈直径 95mm、中心间距 150mm，
    每个靶标画 6~8 道带波浪/虚线的同心环，中心用 putText 画 1/2/3；再做
    透视 warp、模糊、噪声、亮度渐变和底部黑布遮挡，拿“已知圆心”当真值。

两种用法
    python host/tools/test_rings.py
        跑合成场景（3 个距离 x 3 个透视 + 低对比度 + 底部遮挡 + 数字被挡 +
        空盘 + 无数字回退 + 时序保持），再跑负样本（1280x720 纯噪声 6 个种子、
        随机纹理 3 个种子，全部必须 0 检出），打印 PASS/FAIL、中心误差、
        半径误差和耗时；有失败时退出码 1。

    python host/tools/test_rings.py --images
        读 host/logs/ring_shots/ 下六张 WebUI 截图和 host/logs/target_crop.png，
        先用颜色掩掉蓝/红/绿调试叠加再 inpaint（只用于这些脏图，检测器本身
        不做颜色处理），打印每张的检出数量/中心/半径/编号，方便定性判断。

注意
    截图被浏览器缩放过、又叠了调试线，不能当真值训练/调参；只做定性检查。
"""

from __future__ import annotations

import argparse
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

# 让 python host/tools/test_rings.py 能直接 import host/vision
HOST_DIR = Path(__file__).resolve().parents[1]
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from vision.rings import (  # noqa: E402
    RING_NUMBERS,
    RING_OUTER_RADIUS_MM,
    RingDetector,
    draw,
)

# ------------------------------------------------------------------ 物料盘规格
#: 物料盘实际尺寸（毫米）：规则示意图写 580x150，这里画 520x150 留边。
PLATE_WIDTH_MM = 520.0
PLATE_HEIGHT_MM = 150.0
#: 三个靶标中心在盘面上的位置（毫米），间距 150mm、横排居中。
TARGET_X_MM = (110.0, 260.0, 410.0)
TARGET_Y_MM = 75.0
#: 数字高度（毫米）：实测约等于外圈直径的 1/3，取 32mm。
DIGIT_HEIGHT_MM = 32.0
#: 每个靶标的环数（6~8 道）。
RING_COUNTS = (6, 7, 8)
#: 画盘时每毫米多少像素（只影响正视图清晰度，透视后还会缩）。
PLATE_PX_PER_MM = 2.0


def _ensure_utf8_stdout() -> None:
    """把 stdout 切成 UTF-8，避免 Windows 控制台把中文写成乱码。"""
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:  # noqa: BLE001
        pass


# ====================================================================== 合成盘面
def _ring_polyline(
    center: tuple[float, float], radius: float, phase: float, samples: int = 240
) -> list[tuple[int, int]]:
    """生成一道“手绘波浪环”的多边形点（像素）。

    参数
    ----
    center : 圆心（像素）
    radius : 基准半径（像素）
    phase  : 波浪相位，让每个靶标的环不重样
    samples: 一圈采样多少个点

    返回
    ----
    取整后的 (x, y) 列表，可以直接交给 cv2.polylines。
    """
    angles = np.linspace(0.0, 2.0 * np.pi, samples, endpoint=False)
    wobble = 1.0 + 0.018 * np.sin(3.0 * angles + phase) + 0.009 * np.sin(
        7.0 * angles + 0.7 * phase
    )
    xs = center[0] + radius * wobble * np.cos(angles)
    ys = center[1] + radius * wobble * np.sin(angles)
    return [(int(round(x)), int(round(y))) for x, y in zip(xs, ys)]


def _draw_ring(
    plate: np.ndarray,
    center: tuple[float, float],
    radius: float,
    thickness: int,
    phase: float,
    dashed: bool,
) -> None:
    """在盘面上画一道环；dashed=True 时画成断续的短弧。

    参数
    ----
    plate     : 盘面图（BGR，原地修改）
    center    : 圆心（像素）
    radius    : 半径（像素）
    thickness : 线宽（像素）
    phase     : 波浪相位
    dashed    : 是否画虚线
    """
    points = _ring_polyline(center, radius, phase)
    color = (28, 28, 28)
    if not dashed:
        cv2.polylines(
            plate, [np.asarray(points, np.int32)], True, color,
            thickness, cv2.LINE_AA,
        )
        return
    step = 6
    for start in range(0, len(points), step):
        if (start // step) % 3 == 1:
            continue  # 空一段，形成虚线
        segment = points[start:start + step + 1]
        if len(segment) < 2:
            continue
        cv2.polylines(
            plate, [np.asarray(segment, np.int32)], False, color,
            thickness, cv2.LINE_AA,
        )


def make_plate(
    px_per_mm: float = PLATE_PX_PER_MM,
    seed: int = 0,
    empty: bool = False,
    draw_digits: bool = True,
) -> tuple[np.ndarray, np.ndarray]:
    """画一块正视图的物料盘（白底 + 三个靶标 + 数字 1/2/3）。

    参数
    ----
    px_per_mm  : 每毫米像素数（2.0 时盘面 1040x300）
    seed       : 随机种子（纸面噪声、波浪相位）
    empty      : True = 空盘（不画靶标，只留纸面）
    draw_digits: False = 只画环、不画数字，用来单独验证“环组回退”路径

    返回
    ----
    (盘面 BGR 图, 三个靶标中心在盘面上的像素坐标 shape=(3,2))
    """
    rng = np.random.default_rng(seed)
    width = int(round(PLATE_WIDTH_MM * px_per_mm))
    height = int(round(PLATE_HEIGHT_MM * px_per_mm))
    # 白纸：整体 236，加一点横向渐变和噪声，避免“纯白”这种不真实输入
    plate = np.full((height, width, 3), 236, np.uint8)
    row_gradient = np.linspace(-5.0, 5.0, height, dtype=np.float32)[:, None, None]
    col_gradient = np.linspace(-4.0, 4.0, width, dtype=np.float32)[None, :, None]
    texture = rng.normal(0.0, 1.8, (height, width, 1)).astype(np.float32)
    plate = np.clip(
        plate.astype(np.float32) + row_gradient + col_gradient + texture, 0, 255
    ).astype(np.uint8)
    cv2.rectangle(plate, (1, 1), (width - 2, height - 2), (205, 205, 205), 1)

    centers = np.asarray(
        [
            (TARGET_X_MM[0] * px_per_mm, TARGET_Y_MM * px_per_mm),
            (TARGET_X_MM[1] * px_per_mm, TARGET_Y_MM * px_per_mm),
            (TARGET_X_MM[2] * px_per_mm, TARGET_Y_MM * px_per_mm),
        ],
        np.float32,
    )
    if empty:
        # 空盘上留几处很浅的污渍，检验检测器不会把纸面纹理当靶标
        for _ in range(6):
            cx = int(rng.integers(20, width - 20))
            cy = int(rng.integers(20, height - 20))
            cv2.circle(plate, (cx, cy), int(rng.integers(2, 6)), (205, 205, 205), -1)
        return plate, centers

    outer_radius = RING_OUTER_RADIUS_MM * px_per_mm
    line_width = max(1, int(round(0.8 * px_per_mm)))
    digit_height = DIGIT_HEIGHT_MM * px_per_mm
    for index, center in enumerate(centers):
        ring_count = RING_COUNTS[index % len(RING_COUNTS)]
        # 6~8 道环均布在 0.5R~1.0R 之间（内圈留出印数字的空地）
        fractions = np.linspace(0.50, 1.0, ring_count)
        for ring_index, fraction in enumerate(fractions):
            _draw_ring(
                plate,
                (float(center[0]), float(center[1])),
                float(outer_radius * fraction),
                line_width,
                phase=0.9 * index + 1.7 * ring_index,
                dashed=(ring_index + index) % 4 == 2,
            )
        if not draw_digits:
            continue
        # 中心数字：先把字画在小画布上量出“墨水”外框，再让墨水中心对准靶标中心。
        # 不能直接用 getTextSize 的框居中：Hershey 字号的框含上伸空隙，基线对齐会
        # 让数字整体偏下（实测偏 7 个像素），真值就对不上了。
        text = str(RING_NUMBERS[index])
        font = cv2.FONT_HERSHEY_SIMPLEX
        thickness = max(1, int(round(0.11 * digit_height)))
        (probe_w, probe_h), _ = cv2.getTextSize(text, font, 1.0, thickness)
        scale = digit_height / float(max(probe_h, 1))
        (text_w, text_h), _ = cv2.getTextSize(text, font, scale, thickness)
        margin = thickness + 4
        canvas = np.zeros((text_h + 2 * margin, text_w + 2 * margin), np.uint8)
        cv2.putText(
            canvas, text, (margin, margin + text_h), font, scale, 255,
            thickness, cv2.LINE_AA,
        )
        ys, xs = np.nonzero(canvas)
        ink_cx = (float(xs.min()) + float(xs.max())) * 0.5
        ink_cy = (float(ys.min()) + float(ys.max())) * 0.5
        origin = (
            int(round(center[0] - ink_cx + margin)),
            int(round(center[1] - ink_cy + margin + text_h)),
        )
        cv2.putText(
            plate, text, origin, font, scale, (24, 24, 24),
            thickness, cv2.LINE_AA,
        )
    return plate, centers


# ====================================================================== 场景渲染
def _rotate_points(points: np.ndarray, angle_deg: float) -> np.ndarray:
    """把一组点绕质心旋转（图像坐标，角度按逆时针为正的视觉方向）。

    参数
    ----
    points    : shape=(N,2) 的点
    angle_deg : 旋转角度（度）

    返回
    ----
    旋转后的点（float32）。
    """
    radians = np.deg2rad(angle_deg)
    cos = float(np.cos(radians))
    sin = float(np.sin(radians))
    rotation = np.asarray([[cos, -sin], [sin, cos]], np.float32)
    center = points.mean(axis=0)
    return ((points - center) @ rotation.T + center).astype(np.float32)


def _make_ground(
    size: tuple[int, int], rng: np.random.Generator
) -> np.ndarray:
    """造一块深色地面（上亮下暗 + 噪声 + 几个浅色斑点）。

    参数
    ----
    size : (高, 宽)
    rng  : 随机数发生器

    返回
    ----
    BGR 地面图。
    """
    height, width = size
    ramp = np.linspace(1.00, 0.55, height, dtype=np.float32)[:, None, None]
    base = np.asarray([108.0, 104.0, 98.0], np.float32)[None, None, :] * ramp
    noise = rng.normal(0.0, 7.0, (height, width, 1)).astype(np.float32)
    ground = np.clip(base + noise, 0, 255).astype(np.uint8)
    for _ in range(25):
        cx = int(rng.integers(0, width))
        cy = int(rng.integers(0, height))
        radius = int(rng.integers(3, 18))
        shade = int(rng.integers(-18, 10))
        cv2.circle(
            ground, (cx, cy), radius,
            tuple(int(np.clip(channel + shade, 0, 255)) for channel in (95, 92, 88)),
            -1,
        )
    return ground


def _hide_digit_patch(
    frame: np.ndarray,
    homography: np.ndarray,
    center_plate: np.ndarray,
    digit_height_px: float,
) -> None:
    """用一块黑布盖住某个靶标的数字（原地修改）。

    参数
    ----
    frame           : 相机画面（BGR）
    homography      : 盘面 -> 画面的单应
    center_plate    : 靶标中心在盘面上的坐标（像素）
    digit_height_px : 数字在盘面上的高度（像素）
    """
    half = 0.85 * digit_height_px
    corners = np.asarray(
        [
            [center_plate[0] - half, center_plate[1] - half],
            [center_plate[0] + half, center_plate[1] - half],
            [center_plate[0] + half, center_plate[1] + half],
            [center_plate[0] - half, center_plate[1] + half],
        ],
        np.float32,
    )
    warped = cv2.perspectiveTransform(corners.reshape(-1, 1, 2), homography)
    cv2.fillPoly(frame, [np.round(warped).astype(np.int32)], (14, 14, 14))


def render_scene(
    plate_px: int = 800,
    persp: float = 0.70,
    angle_deg: float = 0.0,
    contrast: float = 1.0,
    noise_std: float = 4.0,
    blur: int = 3,
    occlude_bottom: float = 0.0,
    hide_digit: int | None = None,
    no_digits: bool = False,
    empty: bool = False,
    seed: int = 0,
    size: tuple[int, int] = (720, 1280),
) -> tuple[np.ndarray, dict]:
    """生成一张合成相机画面和对应真值。

    参数
    ----
    plate_px      : 盘面近边在画面里的宽度（像素），控制远近/尺度
    persp         : 远边/近边宽度比，0.6 附近透视强、0.85 附近接近正视
    angle_deg     : 盘面在画面里绕质心的旋转角（度）
    contrast      : 全局对比度（1.0 正常，0.35 低对比度）
    noise_std     : 高斯噪声标准差
    blur          : 高斯模糊核边长（奇数，1 = 不模糊）
    occlude_bottom: 黑布从盘面底边往上盖多少（占盘面高度的比例）
    hide_digit    : 盖住第几个靶标的数字（0/1/2）；None = 不盖
    no_digits     : True = 只画环不画数字（逼检测器走环组回退）
    empty         : True = 空盘
    seed          : 随机种子
    size          : (高, 宽)

    返回
    ----
    (frame_bgr, truth)：
    truth 里有 centers（三个真值圆心，float32 (3,2)）、spacing（真值平均间距）、
    radius（外圈半径的近似真值，像素）。
    """
    height, width = size
    rng = np.random.default_rng(seed)
    plate, centers_plate = make_plate(
        seed=seed, empty=empty, draw_digits=not no_digits
    )

    # 近边宽 plate_px，远边宽 plate_px*persp，高度按盘面比例和俯角压一压
    near_width = float(plate_px)
    far_width = float(plate_px) * float(persp)
    plate_height = float(plate_px) * (PLATE_HEIGHT_MM / PLATE_WIDTH_MM) * 0.9
    center_x = width * 0.5 + float(rng.uniform(-20.0, 20.0))
    near_y = height * 0.86
    far_y = near_y - plate_height
    corners = np.asarray(
        [
            [center_x - far_width * 0.5, far_y],
            [center_x + far_width * 0.5, far_y],
            [center_x + near_width * 0.5, near_y],
            [center_x - near_width * 0.5, near_y],
        ],
        np.float32,
    )
    if abs(angle_deg) > 1e-3:
        corners = _rotate_points(corners, angle_deg)
    plate_pixel_width = PLATE_WIDTH_MM * PLATE_PX_PER_MM
    plate_pixel_height = PLATE_HEIGHT_MM * PLATE_PX_PER_MM
    source = np.asarray(
        [
            [0.0, 0.0],
            [plate_pixel_width, 0.0],
            [plate_pixel_width, plate_pixel_height],
            [0.0, plate_pixel_height],
        ],
        np.float32,
    )
    homography = cv2.getPerspectiveTransform(source, corners)

    warped = cv2.warpPerspective(plate, homography, (width, height))
    mask = cv2.warpPerspective(
        np.full(plate.shape[:2], 255, np.uint8), homography, (width, height)
    )
    mask_float = cv2.GaussianBlur(mask.astype(np.float32) / 255.0, (3, 3), 0)
    ground = _make_ground(size, rng)
    frame = (
        ground.astype(np.float32) * (1.0 - mask_float)[:, :, None]
        + warped.astype(np.float32) * mask_float[:, :, None]
    )

    # 底部黑布（真实 C 区地面就是黑布）；occlude_bottom>0 时往上盖住部分盘面
    cloth_top = near_y + 6.0
    if occlude_bottom > 0.0:
        cloth_top = near_y - float(occlude_bottom) * plate_height
    jagged = []
    xs = np.linspace(0, width - 1, 9)
    for index, x in enumerate(xs):
        jagged.append([int(round(x)), int(round(cloth_top + (index % 3) * 3 - 3))])
    polygon = np.asarray(
        jagged + [[width - 1, height - 1], [0, height - 1]], np.int32
    )
    cv2.fillPoly(frame, [polygon], (12, 12, 12))

    if hide_digit is not None and not empty:
        _hide_digit_patch(
            frame,
            homography,
            centers_plate[int(hide_digit)],
            DIGIT_HEIGHT_MM * PLATE_PX_PER_MM,
        )

    # 亮度渐变（模拟镜头暗角）、模糊、对比度、噪声
    ramp_x = np.linspace(0.90, 1.08, width, dtype=np.float32)[None, :, None]
    frame = np.clip(frame * ramp_x, 0, 255)
    if blur > 1:
        frame = cv2.GaussianBlur(
            frame.astype(np.uint8), (blur, blur), 0
        ).astype(np.float32)
    frame = frame * float(contrast) + (1.0 - float(contrast)) * 128.0
    frame = frame + rng.normal(0.0, noise_std, (height, width, 1)).astype(np.float32)
    frame = np.clip(frame, 0, 255).astype(np.uint8)

    centers = cv2.perspectiveTransform(
        centers_plate.reshape(-1, 1, 2).astype(np.float32), homography
    ).reshape(-1, 2)
    centers = centers.astype(np.float32)
    spacing = float(
        (
            float(np.hypot(*(centers[1] - centers[0])))
            + float(np.hypot(*(centers[2] - centers[1])))
        )
        * 0.5
    )
    # 外圈半径真值：把盘面外圈采样一圈、透视变换到画面，取到圆心距离的中位数
    radius_truth = 0.0
    if not empty:
        angles = np.linspace(0.0, 2.0 * np.pi, 32, endpoint=False)
        ring_points = np.stack((np.cos(angles), np.sin(angles)), axis=1)
        plate_radius = RING_OUTER_RADIUS_MM * PLATE_PX_PER_MM
        per_target = []
        for index, center in enumerate(centers):
            circle = (
                centers_plate[index][None, :] + plate_radius * ring_points
            ).astype(np.float32)
            warped_circle = cv2.perspectiveTransform(
                circle.reshape(-1, 1, 2), homography
            ).reshape(-1, 2)
            distances = np.hypot(
                warped_circle[:, 0] - center[0], warped_circle[:, 1] - center[1]
            )
            per_target.append(float(np.median(distances)))
        radius_truth = float(np.mean(per_target))
    truth = {
        "centers": centers,
        "spacing": spacing,
        "radius": radius_truth,
        "empty": bool(empty),
    }
    return frame, truth


# ====================================================================== 合成用例
def _synthetic_cases() -> list[dict]:
    """列出所有合成场景的参数和期望。

    返回
    ----
    list[dict]：name 场景名、params 传给 render_scene 的额外参数、
    expect_count 期望个数、expect_numbered 是否要求 1/2/3 编号。
    """
    cases: list[dict] = []
    distances = (("近", 980), ("中", 760), ("远", 560))
    perspectives = (("俯角小", 0.82), ("俯角中", 0.70), ("俯角大", 0.58))
    angles = (0.0, -3.5, 4.0)
    for distance_index, (distance_name, plate_px) in enumerate(distances):
        for persp_index, (persp_name, persp) in enumerate(perspectives):
            cases.append(
                {
                    "name": f"{distance_name}距/{persp_name}",
                    "seed": 100 + distance_index * 10 + persp_index,
                    "params": {
                        "plate_px": plate_px,
                        "persp": persp,
                        "angle_deg": angles[(distance_index + persp_index) % 3],
                        "noise_std": 4.0,
                    },
                    "expect_count": 3,
                    "expect_numbered": True,
                }
            )
    cases.append(
        {
            "name": "空盘（无靶标）",
            "seed": 7,
            "params": {"plate_px": 760, "persp": 0.70, "empty": True},
            "expect_count": 0,
            "expect_numbered": False,
        }
    )
    cases.append(
        {
            "name": "低对比度",
            "seed": 11,
            "params": {
                "plate_px": 760,
                "persp": 0.70,
                "contrast": 0.35,
                "noise_std": 5.0,
            },
            "expect_count": 3,
            "expect_numbered": True,
        }
    )
    cases.append(
        {
            "name": "底部黑布遮住下沿",
            "seed": 12,
            "params": {
                "plate_px": 860,
                "persp": 0.66,
                "occlude_bottom": 0.24,
                "angle_deg": 2.0,
            },
            "expect_count": 3,
            "expect_numbered": True,
        }
    )
    cases.append(
        {
            "name": "中间数字被黑布挡住",
            "seed": 13,
            "params": {"plate_px": 800, "persp": 0.70, "hide_digit": 1},
            "expect_count": None,  # 最多 2 个；2 号被挡不能报 #2，可未编号或认出 #1/#3
            "expect_numbered": False,
            "max_count": 2,
            "allowed_numbers": {0, 1, 3},
        }
    )
    cases.append(
        {
            "name": "旋转+较强噪声",
            "seed": 14,
            "params": {
                "plate_px": 720,
                "persp": 0.74,
                "angle_deg": 7.0,
                "noise_std": 9.0,
            },
            "expect_count": 3,
            "expect_numbered": True,
        }
    )
    cases.append(
        {
            "name": "无数字（环组回退）",
            "seed": 15,
            "params": {
                "plate_px": 820,
                "persp": 0.70,
                "angle_deg": 1.2,
                "no_digits": True,
            },
            "expect_count": 3,
            "expect_numbered": True,
        }
    )
    return cases


def _case_rings_ok(
    rings: list, truth: dict, case: dict
) -> tuple[bool, str, float]:
    """检查一个场景的检出结果是否满足期望。

    参数
    ----
    rings : detect() 的返回值
    truth : render_scene() 的真值
    case  : _synthetic_cases() 里的一项

    返回
    ----
    (是否通过, 说明文字, 最大中心误差占 spacing 的比例)
    """
    count = len(rings)
    expect_count = case.get("expect_count")
    max_count = case.get("max_count")
    expect_numbered = bool(case.get("expect_numbered"))
    no_numbers = bool(case.get("no_numbers"))
    allowed_numbers = case.get("allowed_numbers")

    if expect_count is not None and count != expect_count:
        return False, f"检出 {count} 个，期望 {expect_count} 个", 0.0
    if max_count is not None and count > max_count:
        return False, f"检出 {count} 个，最多只能 {max_count} 个", 0.0
    if no_numbers and any(ring.number != 0 for ring in rings):
        numbers = [ring.number for ring in rings]
        return False, f"数字被挡住了还在编号 {numbers}", 0.0
    if allowed_numbers is not None and any(ring.number not in allowed_numbers for ring in rings):
        numbers = [ring.number for ring in rings]
        return False, f"被挡编号混入结果 {numbers}", 0.0
    if expect_numbered:
        numbers = [ring.number for ring in rings]
        if numbers != list(RING_NUMBERS):
            return False, f"编号 {numbers}，期望 {list(RING_NUMBERS)}", 0.0

    # 部分目标（number=0）不检查中心误差：被挡住时少了一个，按序号对齐没意义
    if not expect_numbered:
        if count == 0:
            return True, "0 个（符合预期）", 0.0
        return True, "部分目标（未编号，数量/编号符合预期）", 0.0

    # 中心误差：按从左到右的顺序和真值一一对应
    truth_centers = np.asarray(truth["centers"], np.float32)
    order = np.argsort(truth_centers[:, 0])
    truth_centers = truth_centers[order]
    if count == 0:
        return True, "0 个（符合预期）", 0.0
    errors = []
    for index, ring in enumerate(rings[: len(truth_centers)]):
        error = float(
            np.hypot(ring.cx - truth_centers[index][0], ring.cy - truth_centers[index][1])
        )
        errors.append(error)
    max_error = max(errors) if errors else 0.0
    ratio = max_error / max(float(truth["spacing"]), 1e-6)
    if expect_numbered and ratio > 0.08:
        return False, f"中心误差 {max_error:.1f}px = {ratio:.3f}*spacing > 0.08", ratio
    return True, f"中心误差 max={max_error:.1f}px ({ratio:.3f}*spacing)", ratio


# ====================================================================== 负样本
def make_noise_frame(seed: int, size: tuple[int, int] = (720, 1280)) -> np.ndarray:
    """造一帧纯随机噪声（负样本：里面没有任何靶标）。

    参数
    ----
    seed : 随机种子
    size : (高, 宽)

    返回
    ----
    BGR 噪声图。
    """
    height, width = size
    rng = np.random.default_rng(seed)
    return rng.integers(0, 256, (height, width, 3), dtype=np.uint8)


def make_texture_frame(seed: int, size: tuple[int, int] = (720, 1280)) -> np.ndarray:
    """造一帧随机色块/纹理 + 底部黑边（负样本：模拟地面、杂物和车体）。

    参数
    ----
    seed : 随机种子
    size : (高, 宽)

    返回
    ----
    BGR 纹理图（没有任何环/数字）。
    """
    height, width = size
    rng = np.random.default_rng(seed)
    # 低频底色：先画一张小图再放大，得到“地面”那种大块明暗
    base = rng.integers(35, 150, (9, 16, 3), dtype=np.uint8)
    frame = cv2.resize(base, (width, height), interpolation=cv2.INTER_CUBIC)
    frame = np.clip(
        frame.astype(np.int16)
        + rng.integers(-18, 18, (height, width, 1), dtype=np.int16),
        0,
        255,
    ).astype(np.uint8)
    # 随机色块：大小、位置、亮度都不固定，避免凑成“三个一排”
    for _ in range(35):
        x0 = int(rng.integers(-80, width))
        y0 = int(rng.integers(-40, height))
        bw = int(rng.integers(20, 240))
        bh = int(rng.integers(15, 160))
        gray = int(rng.integers(10, 245))
        cv2.rectangle(
            frame,
            (x0, y0),
            (x0 + bw, y0 + bh),
            (gray, gray, gray),
            int(rng.integers(-1, 3)),
        )
    # 随机圆/线：地面斑点和划线
    for _ in range(25):
        center = (int(rng.integers(0, width)), int(rng.integers(0, height)))
        radius = int(rng.integers(3, 45))
        gray = int(rng.integers(10, 230))
        cv2.circle(
            frame, center, radius, (gray, gray, gray),
            int(rng.integers(1, 4)), cv2.LINE_AA,
        )
    for _ in range(10):
        start = (int(rng.integers(0, width)), int(rng.integers(0, height)))
        end = (int(rng.integers(0, width)), int(rng.integers(0, height)))
        gray = int(rng.integers(20, 200))
        cv2.line(frame, start, end, (gray, gray, gray), int(rng.integers(1, 5)))
    # 底部黑边（车体/黑布）
    cv2.rectangle(
        frame, (0, int(height * 0.88)), (width, height), (8, 8, 8), -1
    )
    return frame


def _run_negative_check() -> tuple[bool, str, float]:
    """跑负样本：1280x720 纯噪声 6 个种子 + 随机纹理 3 个种子，必须 0 个。

    返回
    ----
    (是否全部为 0 检出, 说明文字, 噪声帧平均耗时毫秒)
    """
    failures: list[str] = []
    noise_times: list[float] = []
    # 预热一次 OpenCV/检测器的惰性初始化，别把首次开销算进噪声计时
    RingDetector().detect(make_noise_frame(999))
    for seed in range(6):
        frame = make_noise_frame(seed)
        detector = RingDetector()
        start = time.perf_counter()
        rings = detector.detect(frame)
        noise_times.append((time.perf_counter() - start) * 1000.0)
        if rings:
            failures.append(f"噪声 seed {seed} 检出 {len(rings)} 个")
    for seed in (100, 101, 102):
        frame = make_texture_frame(seed)
        detector = RingDetector()
        rings = detector.detect(frame)
        if rings:
            failures.append(f"纹理 seed {seed} 检出 {len(rings)} 个")
    mean_time = float(np.mean(noise_times)) if noise_times else 0.0
    if failures:
        return False, "、".join(failures), mean_time
    return True, "噪声 6/6、纹理 3/3 均 0 个", mean_time


def _run_temporal_check() -> tuple[bool, str]:
    """检查“只看到一两个时短暂保持上一帧 triple”的时序逻辑。

    返回
    ----
    (是否通过, 说明文字)
    """
    frame, _ = render_scene(seed=21, plate_px=820, persp=0.68, angle_deg=1.5)
    hidden, _ = render_scene(
        seed=21, plate_px=820, persp=0.68, angle_deg=1.5, hide_digit=1
    )
    detector = RingDetector()
    first = detector.detect(frame)
    if len(first) != 3 or [ring.number for ring in first] != list(RING_NUMBERS):
        return False, f"初始帧没检出三个编号目标（{len(first)} 个）"
    held = detector.detect(hidden)
    if len(held) != 3 or [ring.number for ring in held] != list(RING_NUMBERS):
        return False, f"数字被挡的那一帧没有保持上一帧 triple（{len(held)} 个）"
    time.sleep(0.32)  # 超过默认 hold_seconds=0.25
    expired = detector.detect(hidden)
    if len(expired) > 2 or any(ring.number == 2 for ring in expired):
        return False, f"hold 过期后还在返回被挡的 3 环/2 号（{[r.number for r in expired]}）"
    return True, f"保持 3 个 -> 过期后 {len(expired)} 个（{[r.number for r in expired]}）"


def run_synthetic() -> int:
    """跑全部合成场景，打印 PASS/FAIL 和汇总。

    返回
    ----
    0 = 全部通过；1 = 有失败。
    """
    cases = _synthetic_cases()
    failures: list[str] = []
    errors: list[float] = []
    radius_errors: list[float] = []
    times: list[float] = []
    print("=== 合成场景 ===")
    for case in cases:
        params = dict(case["params"])
        seed = int(case["seed"])
        frame, truth = render_scene(seed=seed, **params)
        detector = RingDetector()
        # 预热一次（第一次调用会带上 OpenCV 的惰性初始化开销）
        detector.detect(frame)
        detector = RingDetector()
        start = time.perf_counter()
        rings = detector.detect(frame)
        elapsed_ms = (time.perf_counter() - start) * 1000.0
        times.append(elapsed_ms)

        passed, detail, ratio = _case_rings_ok(rings, truth, case)
        if ratio > 0:
            errors.append(ratio)
        if rings and case.get("expect_numbered") and truth["radius"] > 0:
            radius_errors.append(
                float(
                    np.mean(
                        [
                            abs(ring.radius - truth["radius"]) / truth["radius"]
                            for ring in rings
                        ]
                    )
                )
            )
        if not passed:
            failures.append(case["name"])
        tag = "PASS" if passed else "FAIL"
        centers = " ".join(f"({ring.cx:.0f},{ring.cy:.0f})" for ring in rings)
        print(
            f"[{tag}] {case['name']:<18} {len(rings)} 个 "
            f"编号={[ring.number for ring in rings]} {detail} "
            f"{elapsed_ms:5.1f}ms  {centers}"
        )
        if not passed:
            print(
                f"       mode={detector.last_debug.get('mode')} "
                f"digits={len(detector.last_debug.get('digit_candidates', []))}"
            )

    temporal_ok, temporal_detail = _run_temporal_check()
    if not temporal_ok:
        failures.append("时序保持")

    negative_ok, negative_detail, noise_ms = _run_negative_check()
    if not negative_ok:
        failures.append("负样本")

    print()
    print("=== 汇总 ===")
    case_names = {case["name"] for case in cases}
    passed_count = len(cases) - len(
        [name for name in failures if name in case_names]
    )
    print(f"合成场景通过 {passed_count}/{len(cases)}")
    if errors:
        print(
            "中心误差（占真值 spacing）: 平均 "
            f"{float(np.mean(errors)):.4f} / 最大 {float(np.max(errors)):.4f}"
            "（阈值 0.08）"
        )
    if radius_errors:
        print(
            "外圈半径误差（相对真值）: 平均 "
            f"{float(np.mean(radius_errors)) * 100:.1f}% / 最大 "
            f"{float(np.max(radius_errors)) * 100:.1f}%"
        )
    if times:
        times_array = np.asarray(times)
        print(
            "单帧耗时: 平均 "
            f"{float(times_array.mean()):.1f}ms / 中位 "
            f"{float(np.median(times_array)):.1f}ms / P95 "
            f"{float(np.percentile(times_array, 95)):.1f}ms"
        )
    print(f"时序保持: {'PASS' if temporal_ok else 'FAIL'}（{temporal_detail}）")
    print(
        f"负样本: {'PASS' if negative_ok else 'FAIL'}（{negative_detail}；"
        f"1280x720 噪声平均 {noise_ms:.1f}ms）"
    )
    if failures:
        print("失败: " + "、".join(failures))
        return 1
    print("全部通过")
    return 0


# ====================================================================== 实拍抽查
#: 六张 WebUI 截图 + 一张单靶标特写（工作区内的副本，避免依赖外部路径）。
SHOT_NAMES = (
    "shot_222836.png",
    "shot_223643.png",
    "shot_223726.png",
    "shot_224817.png",
    "shot_230544.png",
    "shot_232106.png",
)


def _load_bgr(path: Path) -> np.ndarray | None:
    """读图（用 np.fromfile，Windows 中文路径也能读）。

    参数
    ----
    path : 图片路径

    返回
    ----
    BGR 图；读不到返回 None。
    """
    if not path.exists():
        return None
    data = np.fromfile(str(path), dtype=np.uint8)
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def strip_overlay(frame_bgr: np.ndarray) -> tuple[np.ndarray, int]:
    """把 WebUI 叠加的蓝/红/绿调试线掩掉并 inpaint。

    只用于调参时的脏图：detector 本身**不做**颜色掩膜，真机画面里没有这些
    叠加线。蓝圈/蓝字是 B 通道明显高于 R；绿字是 G 明显高于 B；红点是 R
    明显高于 G/B。

    参数
    ----
    frame_bgr : 带叠加线的截图（BGR）

    返回
    ----
    (清理后的图, 掩掉的像素数)
    """
    blue, green, red = cv2.split(frame_bgr.astype(np.int16))
    mask = (
        ((blue - red > 40) & (blue > 90))
        | ((green - red > 50) & (green - blue > 20))
        | ((red - np.maximum(green, blue)) > 50)
    ).astype(np.uint8)
    if not mask.any():
        return frame_bgr, 0
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    cleaned = cv2.inpaint(frame_bgr, mask * 255, 3, cv2.INPAINT_TELEA)
    return cleaned, int(mask.sum())


def run_images() -> int:
    """读六张截图 + target_crop，打印检出结果，方便定性判断。

    返回
    ----
    0（这里不做通过/失败判定；截图被浏览器缩放过，不能当真值）。
    """
    shot_dir = HOST_DIR / "logs" / "ring_shots"
    paths = [(name, shot_dir / name) for name in SHOT_NAMES]
    paths.append(("target_crop.png", HOST_DIR / "logs" / "target_crop.png"))
    out_dir = Path(tempfile.gettempdir()) / "ring_test_images"
    out_dir.mkdir(parents=True, exist_ok=True)

    print("=== 实拍截图抽查（带叠加线，已掩色 + inpaint，仅定性） ===")
    for name, path in paths:
        frame = _load_bgr(path)
        if frame is None:
            print(f"[MISS] {name} 读不到：{path}")
            continue
        cleaned, masked_pixels = strip_overlay(frame)
        detector = RingDetector()
        start = time.perf_counter()
        rings = detector.detect(cleaned)
        elapsed_ms = (time.perf_counter() - start) * 1000.0
        debug = detector.last_debug
        print()
        print(
            f"{name} {frame.shape[1]}x{frame.shape[0]} "
            f"掩色 {masked_pixels}px {elapsed_ms:.1f}ms "
            f"mode={debug.get('mode')} 数字候选={len(debug.get('digit_candidates', []))}"
        )
        if not rings:
            print("  检出 0 个")
        for ring in rings:
            tag = f"#{ring.number}" if ring.number else "#?"
            print(
                f"  {tag:<2} 中心=({ring.cx:7.1f},{ring.cy:7.1f}) "
                f"半径={ring.radius:6.1f} 环数={ring.circles:2d} 置信={ring.score:.2f}"
            )
        annotated = draw(cleaned, rings)
        cv2.imwrite(str(out_dir / name), annotated)
    print()
    print(f"标注图已写到：{out_dir}")
    return 0


def main() -> int:
    """命令行入口：默认跑合成测试，--images 跑截图抽查。

    返回
    ----
    退出码：0 = 通过；1 = 合成测试有失败。
    """
    _ensure_utf8_stdout()
    parser = argparse.ArgumentParser(description="C 区圆环检测合成测试 / 截图抽查")
    parser.add_argument(
        "--images", action="store_true", help="改为跑六张截图 + target_crop 的定性抽查"
    )
    args = parser.parse_args()
    if args.images:
        return run_images()
    return run_synthetic()


if __name__ == "__main__":
    raise SystemExit(main())

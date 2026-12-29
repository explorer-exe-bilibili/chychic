"""赛道黑线检测：抗干扰单黑胶带找线、90° L 型直角拐点、D 区双边车道线。

单黑线统一使用 :func:`detect_line_band`（先裁 ROI 缩至 320px 宽，结合宽度过滤、
圆环分叉行拒识、左右双侧亮白底对比度与低色度无彩色校验），用于脱线回线与
Web 状态栏展示；90° 直角与双边车道分别由 :func:`detect_corner` 和
:func:`detect_dual_lanes` 独立实现。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


class LineDetector:
    """赛道黑线与直角弯统一视觉检测入口。

    参数：
        roi_top：黑带检测区域顶沿（画面高度比例，默认 0.20）。
        roi_bottom：黑带检测区域底沿（画面高度比例，默认 0.84，避开底部车头黑块）。
        threshold：黑胶带绝对灰度上限（默认 120）。
        max_work_width：内部工作图最大宽度（默认 320）。
    """

    def __init__(
        self,
        roi_top: float = 0.20,
        roi_bottom: float = 0.84,
        threshold: int = 120,
        max_work_width: int = 320,
    ) -> None:
        self.roi_top = roi_top
        self.roi_bottom = roi_bottom
        self.threshold = threshold
        self.max_work_width = max_work_width

    def detect(self, frame_bgr: np.ndarray) -> "LineBand | None":
        """检测画面中的抗干扰单黑胶带（用于脱线找线与状态栏展示）。

        参数：
            frame_bgr：原始 BGR（或灰度）图像。
        返回：
            LineBand | None：检出有效黑胶带时返回结果，否则返回 None。
        """
        return detect_line_band(
            frame_bgr,
            roi_top=self.roi_top,
            roi_bottom=self.roi_bottom,
            threshold=self.threshold,
            max_work_width=self.max_work_width,
        )

    def detect_corner(
        self,
        frame_bgr: np.ndarray,
        direction: str | None = None,
    ) -> "CornerDetection | None":
        """检测画面前方的 90° 直角转弯（L 型拐角）。

        参数：
            frame_bgr：原始 BGR（或灰度）图像。
            direction：限定方向，"right"、"left" 或 None（左右都检测）。
        返回：
            CornerDetection | None：检测到有效直角拐点时返回结果，否则返回 None。
        """
        return detect_corner(frame_bgr, direction=direction)


# ---------------------------------------------------------------------------
# 直角转弯（L 型拐角）检测（B 区 → C 区 90° 右转）
# ---------------------------------------------------------------------------
#
# 处理流程：
#   1. 裁剪有效 ROI（默认 0.15H~0.80H），避开底部车头红外黑块和顶部场外边缘；
#   2. 灰度高斯滤波 → 自适应阈值 + 相对白底对比度门限 → 形态学开闭运算；
#   3. 在 ROI 下沿寻找宽度符合 18mm 黑胶带的竖直主干，只保留与其连通的连通域
#      （直接屏蔽白布外杂物/影子）；
#   4. 对连通域做主干与横臂分解：
#      - 下方存在近竖直黑线主干，拟合主干直线 x = a_s * y + b_s；
#      - 在主干左侧或右侧出现连续且较长的近水平折臂，拟合横臂直线 y = a_a * x + b_a；
#      - 求两线交点 (x_c, y_c)，校验：
#          a) 夹角在 [65°, 115°] 之间（接近直角）；
#          b) 交点 (x_c, y_c) 落在黑线连通域上（把直角与 A→B/C→D 大圆弧彻底分开）；
#          c) 交点正上方（主干延长线方向）为干净白底（排除直线和十字/T 路口）；
#          d) 另一侧无同等长度横臂（排除 T 路口）。


#: 直角检测默认 ROI 顶沿（画面高度比例，避开场地外边缘）
_CORNER_ROI_TOP = 0.15
#: 直角检测默认 ROI 底沿（画面高度比例，避开底部车头红外模块黑块）
_CORNER_ROI_BOTTOM = 0.80
#: 底部主干黑带的允许宽度占画面宽度的比例区间
_CORNER_STEM_MIN_W_RATIO = 0.008
_CORNER_STEM_MAX_W_RATIO = 0.14
#: 底部主干中心允许出现的归一化横坐标范围（0~1）
_CORNER_STEM_X_MIN = 0.15
_CORNER_STEM_X_MAX = 0.85
#: 水平折臂向目标侧伸出的最小长度（画面宽度比例）
_CORNER_MIN_ARM_RATIO = 0.18
#: 水平折臂沿横向的最小列覆盖率（避免零散噪点拼出假横臂）
_CORNER_MIN_ARM_COVERAGE = 0.72
#: 主干和横臂各自允许偏离竖直/水平的最大斜率 |dx/dy| 或 |dy/dx|（约 29°）
_CORNER_MAX_SLOPE = 0.55
#: 主干与横臂夹角允许范围（度）
_CORNER_ANGLE_MIN_DEG = 65.0
_CORNER_ANGLE_MAX_DEG = 115.0
#: 拐点正上方断头检测区的最大暗像素占比
_CORNER_MAX_HEAD_DARK = 0.10


@dataclass(frozen=True)
class CornerDetection:
    """赛道 90° 直角拐角检测结果（detect_corner 的返回值）。

    字段说明：
        direction  拐弯方向，"right" 表示向右 90° 转弯，"left" 表示向左 90° 转弯
        x          拐点在原始帧中的像素横坐标
        y          拐点在原始帧中的像素纵坐标
        x_frac     拐点归一化横坐标，范围 [0, 1]（0 最左，1 最右）
        y_frac     拐点归一化纵坐标，范围 [0, 1]（0 最顶，1 最底）
        offset     拐点相对画面中线的横向偏移，范围 [-1, 1]（正=右侧）
        angle_deg  竖直主干与水平折臂的夹角（度，理想直角为 90°）
        arm_ratio  水平折臂向目标侧伸出的长度占画面宽度的比例
        confidence 综合置信度，范围 [0, 1]
    """

    direction: str
    x: float
    y: float
    x_frac: float
    y_frac: float
    offset: float
    angle_deg: float
    arm_ratio: float
    confidence: float


def _corner_binary_mask(roi_gray: np.ndarray, threshold: int) -> np.ndarray:
    """将 ROI 灰度图二值化为高对比度黑线掩膜（255=黑线，0=白底）。

    同时要求局部自适应比周边暗、且绝对灰度明显低于白底参考亮度，
    避免地面柔光阴影或反光产生大片假黑块。

    参数：
        roi_gray：裁剪后的 ROI 单通道 uint8 灰度图。
        threshold：黑线绝对灰度上限（0~255）。
    返回：
        uint8 二值掩膜，形状与 roi_gray 相同。
    """
    import cv2

    rh, w = roi_gray.shape[:2]
    blur = cv2.GaussianBlur(roi_gray, (3, 3), 0)
    # 窗口宽度取画面宽度的约 10%（奇数且至少 31px），大于黑胶带宽度防止胶带中心被掏空
    block_size = max(31, int(round(w * 0.10)) | 1)
    if block_size >= min(rh, w):
        block_size = max(3, (min(rh, w) - 1) | 1)
    mask_adapt = cv2.adaptiveThreshold(
        blur, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block_size, 16
    )
    # 用 70 分位灰度估计白底亮度，即使画面里有暗物块也不会把白底拉低
    floor_ref = float(np.percentile(blur, 70))
    dark_cap = min(float(threshold), max(45.0, 0.72 * floor_ref))
    min_drop = max(22.0, 0.18 * floor_ref)
    dark_limit = min(dark_cap, floor_ref - min_drop)
    mask_dark = (blur.astype(np.float32) <= dark_limit).astype(np.uint8) * 255

    mask = cv2.bitwise_and(mask_adapt, mask_dark)
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _find_runs(row_bool: np.ndarray) -> list[tuple[int, int]]:
    """找出单行布尔数组中所有连续 True 区间 [(起点 x, 终点 x 含), ...]。

    参数：
        row_bool：一维布尔数组，长度等于画面宽度。
    返回：
        按从左到右排列的 (x_start, x_end) 列表。
    """
    xs = np.flatnonzero(row_bool)
    if xs.size == 0:
        return []
    cuts = np.flatnonzero(np.diff(xs) > 1) + 1
    starts = np.concatenate(([0], cuts)) if cuts.size else np.array([0], dtype=xs.dtype)
    ends = np.concatenate((starts[1:] - 1, [xs.size - 1]))
    return [(int(xs[s]), int(xs[e])) for s, e in zip(starts, ends)]


def _select_stem_component(mask: np.ndarray) -> tuple[np.ndarray, float] | None:
    """从 ROI 底部寻找循迹竖直主干，并返回其连通域掩膜和估计线宽。

    只保留与底部黑线相连的连通域，彻底屏蔽场地外上方杂物和孤立阴影。

    参数：
        mask：ROI 二值黑线掩膜（255=黑线）。
    返回：
        (comp_mask, stem_width_px) 或 None；comp_mask 为布尔数组。
    """
    import cv2

    rh, w = mask.shape[:2]
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if num_labels <= 1:
        return None

    min_run_w = max(3.0, _CORNER_STEM_MIN_W_RATIO * w)
    max_run_w = max(min_run_w + 2.0, _CORNER_STEM_MAX_W_RATIO * w)
    x_min_ok = _CORNER_STEM_X_MIN * w
    x_max_ok = _CORNER_STEM_X_MAX * w

    # 扫描 ROI 最底部 14% 区域（至少 6 行），寻找贴底进入的黑线主干
    band_h = max(6, int(round(rh * 0.14)))
    seed_start = max(0, rh - band_h)
    label_hits: dict[int, list[tuple[float, float]]] = {}

    for r in range(seed_start, rh):
        runs = _find_runs(mask[r] > 0)
        for x0, x1 in runs:
            run_w = float(x1 - x0 + 1)
            if run_w < min_run_w or run_w > max_run_w:
                continue
            cx = 0.5 * (x0 + x1)
            if cx < x_min_ok or cx > x_max_ok:
                continue
            lbl = int(labels[r, int(round(cx))])
            if lbl <= 0:
                continue
            label_hits.setdefault(lbl, []).append((cx, run_w))

    if not label_hits:
        return None

    min_hits = max(3, band_h // 3)
    best_lbl = -1
    best_score = float("inf")
    best_w = 0.0
    half_w = 0.5 * w
    for lbl, entries in label_hits.items():
        if len(entries) < min_hits:
            continue
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < max(40, int(0.002 * rh * w)):
            continue
        med_cx = float(np.median([e[0] for e in entries]))
        med_w = float(np.median([e[1] for e in entries]))
        # 越靠近画面中线、在底部行出现越稳定，代价越小
        score = abs(med_cx - half_w) / max(1.0, half_w) - 0.15 * (len(entries) / max(1, band_h))
        if score < best_score:
            best_score = score
            best_lbl = lbl
            best_w = med_w

    if best_lbl <= 0:
        return None
    return (labels == best_lbl), best_w


def _fit_line_robust(u: np.ndarray, v: np.ndarray) -> tuple[float, float, float] | None:
    """对二维点集 (u, v) 做一阶直线鲁棒拟合 v = slope * u + intercept。

    先做最小二乘，再剔除残差偏大的离群点后重拟合一次，减小拐角圆角或噪点影响。

    参数：
        u：自变量坐标一维数组。
        v：因变量坐标一维数组。
    返回：
        (slope, intercept, rms) 或 None（点数不足或自变量无跨度时）。
    """
    if u.size < 4 or float(np.ptp(u)) < 2.0:
        return None
    slope, intercept = np.polyfit(u, v, 1)
    resid = np.abs(v - (slope * u + intercept))
    med_r = float(np.median(resid))
    keep = resid <= max(3.0, 2.5 * med_r)
    if int(np.count_nonzero(keep)) >= 4 and float(np.ptp(u[keep])) >= 2.0:
        slope, intercept = np.polyfit(u[keep], v[keep], 1)
        resid = np.abs(v[keep] - (slope * u[keep] + intercept))
    rms = float(np.sqrt(np.mean(resid * resid)))
    return float(slope), float(intercept), rms


def _extract_stem_fit(
    comp_mask: np.ndarray, stem_w: float, w: int
) -> tuple[float, float, int, int] | None:
    """沿连通域自底向上跟踪竖直主干并拟合主干直线 x = a_s * y + b_s。

    参数：
        comp_mask：连通域布尔掩膜（形状 rh x w）。
        stem_w：底部测得的典型黑线宽度（像素）。
        w：画面宽度（像素）。
    返回：
        (a_s, b_s, stem_top_r, stem_bot_r) 或 None；其中 r 为 ROI 内行号。
    """
    rh = comp_mask.shape[0]
    max_narrow_w = max(2.4 * stem_w, 0.11 * w)
    track_tol = max(1.8 * stem_w, 0.05 * w)

    stem_xs: list[float] = []
    stem_ys: list[float] = []
    cur_cx: float | None = None
    miss = 0

    for r in range(rh - 1, -1, -1):
        runs = _find_runs(comp_mask[r])
        if not runs:
            if cur_cx is not None:
                miss += 1
                if miss >= 3:
                    break
            continue

        # 找宽度仍属于窄竖线的那一段；若最靠近主干的那一段已经突然变宽，说明到了水平横臂
        best_run = None
        best_dist = float("inf")
        for x0, x1 in runs:
            cx = 0.5 * (x0 + x1)
            dist = abs(cx - (0.5 * w if cur_cx is None else cur_cx))
            if dist < best_dist:
                best_dist = dist
                best_run = (x0, x1, cx)

        if best_run is None:
            break
        x0, x1, cx = best_run
        run_w = float(x1 - x0 + 1)

        if cur_cx is None:
            if run_w <= max_narrow_w:
                cur_cx = cx
                stem_xs.append(cx)
                stem_ys.append(float(r))
            continue

        # 本行最贴近主干的黑段大幅拉宽 → 已触及水平折臂下沿，停止主干收集
        if run_w > max_narrow_w:
            break
        if abs(cx - cur_cx) > track_tol:
            miss += 1
            if miss >= 3:
                break
            continue

        miss = 0
        cur_cx = 0.65 * cur_cx + 0.35 * cx
        stem_xs.append(cx)
        stem_ys.append(float(r))

    min_stem_rows = max(5, int(round(rh * 0.06)))
    if len(stem_ys) < min_stem_rows:
        return None

    u = np.asarray(stem_ys, dtype=np.float64)
    v = np.asarray(stem_xs, dtype=np.float64)
    fit = _fit_line_robust(u, v)
    if fit is None:
        return None
    a_s, b_s, rms = fit
    if abs(a_s) > _CORNER_MAX_SLOPE or rms > max(4.0, 0.025 * w):
        return None
    return a_s, b_s, int(min(stem_ys)), int(max(stem_ys))


def _evaluate_arm(
    comp_mask: np.ndarray,
    side: str,
    a_s: float,
    b_s: float,
    stem_w: float,
    w: int,
    full_h: int,
) -> dict | None:
    """评估主干某一侧（左/右）是否存在符合直角的连续水平折臂。

    参数：
        comp_mask：连通域布尔掩膜（形状 rh x w）。
        side：待检测侧，"right" 或 "left"。
        a_s：主干直线斜率 dx/dy。
        b_s：主干直线截距 x(0)。
        stem_w：估计黑线宽度（像素）。
        w：画面宽度（像素）。
        full_h：原始画面高度（像素）。
    返回：
        字典（含 arm_ratio / coverage / a_a / b_a / rms / x_c / y_c / angle_deg）或 None。
    """
    rh = comp_mask.shape[0]
    ys_all, xs_all = np.nonzero(comp_mask)
    if xs_all.size == 0:
        return None

    # 筛选落在主干对应一侧之外的像素作为折臂候选
    margin = max(0.8 * stem_w, 4.0)
    x_stem_at_y = a_s * ys_all.astype(np.float64) + b_s
    if side == "right":
        sel = xs_all.astype(np.float64) > (x_stem_at_y + margin)
    else:
        sel = xs_all.astype(np.float64) < (x_stem_at_y - margin)

    arm_xs = xs_all[sel]
    arm_ys = ys_all[sel]
    if arm_xs.size < max(20, int(0.05 * w)):
        return None

    x_lo = int(arm_xs.min())
    x_hi = int(arm_xs.max())
    span_px = float(x_hi - x_lo + 1)
    # 加上从主干中心到折臂起点的 margin，得到相对主干的真实伸出长度
    arm_ratio = (span_px + margin) / float(max(1, w))
    if arm_ratio < _CORNER_MIN_ARM_RATIO:
        return None

    # 按列统计折臂的纵坐标中位数和竖向厚度，检验连续性与线条粗细
    col_xs: list[float] = []
    col_ys: list[float] = []
    col_hs: list[float] = []
    max_arm_thick = max(3.5 * stem_w, 0.14 * full_h)

    # 使用排序后的索引按列分组，避免逐列全图扫描
    order = np.argsort(arm_xs, kind="mergesort")
    s_xs = arm_xs[order]
    s_ys = arm_ys[order]
    uniq_x, idx_start, counts = np.unique(s_xs, return_index=True, return_counts=True)
    coverage = float(uniq_x.size) / max(1.0, span_px)
    if coverage < _CORNER_MIN_ARM_COVERAGE:
        return None

    for ux, st, cnt in zip(uniq_x, idx_start, counts):
        col_slice = s_ys[st : st + cnt]
        thick = float(col_slice.max() - col_slice.min() + 1)
        if thick > max_arm_thick:
            continue
        col_xs.append(float(ux))
        col_ys.append(float(np.median(col_slice)))
        col_hs.append(thick)

    if len(col_xs) < max(12, int(0.12 * w)):
        return None
    if float(np.median(col_hs)) > max_arm_thick * 0.85:
        return None

    fit = _fit_line_robust(np.asarray(col_xs, dtype=np.float64), np.asarray(col_ys, dtype=np.float64))
    if fit is None:
        return None
    a_a, b_a, rms = fit
    if abs(a_a) > _CORNER_MAX_SLOPE or rms > max(4.5, 0.03 * full_h):
        return None

    # 求主干 x = a_s * y + b_s 与横臂 y = a_a * x + b_a 的精确交点
    denom = 1.0 - a_s * a_a
    if abs(denom) < 1e-4:
        return None
    y_c = (a_a * b_s + b_a) / denom
    x_c = a_s * y_c + b_s
    if not (0.0 <= x_c < w and 0.0 <= y_c < rh):
        return None

    # 计算主干向下向量 (a_s, 1) 与折臂向外向量 (+1/+a_a 或 -1/-a_a) 的夹角
    vs_x, vs_y = a_s, 1.0
    va_x, va_y = (1.0, a_a) if side == "right" else (-1.0, -a_a)
    dot = vs_x * va_x + vs_y * va_y
    n_s = float(np.hypot(vs_x, vs_y))
    n_a = float(np.hypot(va_x, va_y))
    cos_val = float(np.clip(dot / max(1e-6, n_s * n_a), -1.0, 1.0))
    angle_deg = float(np.degrees(np.arccos(cos_val)))
    if not (_CORNER_ANGLE_MIN_DEG <= angle_deg <= _CORNER_ANGLE_MAX_DEG):
        return None

    return {
        "side": side,
        "arm_ratio": arm_ratio,
        "coverage": coverage,
        "a_a": a_a,
        "b_a": b_a,
        "rms": rms,
        "x_c": x_c,
        "y_c": y_c,
        "angle_deg": angle_deg,
        "arm_thick": float(np.median(col_hs)),
    }


def detect_corner(
    frame_bgr: np.ndarray,
    direction: str | None = None,
    roi_top: float = _CORNER_ROI_TOP,
    roi_bottom: float = _CORNER_ROI_BOTTOM,
    threshold: int = 120,
    min_arm_ratio: float = _CORNER_MIN_ARM_RATIO,
    max_work_width: int = 640,
) -> CornerDetection | None:
    """检测画面前方的赛道 90° 直角转弯（L 型拐角）。

    与常规循迹线检测的区别：只提取从底部进入的黑线连通域，要求下方有竖直主干、
    拐点处单侧伸出连续水平折臂、夹角接近 90°、交点落在黑线上（区分大圆弧），
    且拐点正上方为干净白底（区分直线与十字/T 路口）。

    参数：
        frame_bgr：输入 BGR（或灰度）图像。
        direction：限定方向，"right"、"left" 或 None（左右都检测）。
        roi_top：检测区域顶沿（画面高度比例，默认 0.15）。
        roi_bottom：检测区域底沿（画面高度比例，默认 0.80，避开底部车头黑块）。
        threshold：黑线绝对灰度上限（默认 120）。
        min_arm_ratio：水平折臂相对画面宽度的最小伸出比例（默认 0.18）。
        max_work_width：内部检测工作图最大宽度（默认 640，1280×720 自动缩至 640×360 提速 3~4 倍）。
    返回：
        CornerDetection | None：检测到符合条件的直角时返回拐点详情，否则返回 None。
    """
    gray = _as_gray(frame_bgr)
    if gray is None:
        return None
    orig_h, orig_w = gray.shape[:2]
    if orig_h < 40 or orig_w < 40:
        return None

    if max_work_width > 0 and orig_w > max_work_width:
        import cv2

        scale_x = orig_w / float(max_work_width)
        work_h = max(40, int(round(orig_h / scale_x)))
        gray = cv2.resize(gray, (max_work_width, work_h), interpolation=cv2.INTER_AREA)
        scale_y = orig_h / float(work_h)
    else:
        scale_x = 1.0
        scale_y = 1.0

    full_h, w = gray.shape[:2]

    y0 = int(np.clip(round(full_h * float(roi_top)), 0, full_h - 10))
    y1 = int(np.clip(round(full_h * float(roi_bottom)), y0 + 10, full_h))
    roi_gray = gray[y0:y1, :]
    rh = roi_gray.shape[0]

    mask = _corner_binary_mask(roi_gray, threshold=int(threshold))
    seeded = _select_stem_component(mask)
    if seeded is None:
        return None
    comp_mask, stem_w = seeded

    stem_fit = _extract_stem_fit(comp_mask, stem_w, w)
    if stem_fit is None:
        return None
    a_s, b_s, _stem_top, _stem_bot = stem_fit

    cand_right = _evaluate_arm(comp_mask, "right", a_s, b_s, stem_w, w, full_h)
    cand_left = _evaluate_arm(comp_mask, "left", a_s, b_s, stem_w, w, full_h)

    # 两侧同时伸出长横臂 → T 字路口，不是单向 L 型直角
    if cand_right is not None and cand_left is not None:
        return None

    want = None if direction is None else str(direction).strip().lower()
    cand = None
    if want == "right":
        cand = cand_right
    elif want == "left":
        cand = cand_left
    else:
        cand = cand_right if cand_right is not None else cand_left

    if cand is None or cand["arm_ratio"] < float(min_arm_ratio):
        return None

    x_c = float(cand["x_c"])
    y_c = float(cand["y_c"])
    arm_thick = float(cand["arm_thick"])

    # 1. 顶点实心校验：真正的直角拐点 (x_c, y_c) 必须压在黑线连通域上；
    #    大圆弧的切线交点落在弧线外侧纯白地面上，会被这一步直接滤除。
    v_rad = int(max(stem_w * 1.1, arm_thick * 0.9, 0.03 * w))
    vx0 = max(0, int(round(x_c)) - v_rad)
    vx1 = min(w, int(round(x_c)) + v_rad + 1)
    vy0 = max(0, int(round(y_c)) - v_rad)
    vy1 = min(rh, int(round(y_c)) + v_rad + 1)
    if not np.any(comp_mask[vy0:vy1, vx0:vx1]):
        return None

    # 2. 上方断头校验：拐点正上方（沿主干延伸方向）必须是干净白底。
    #    同时检查原始二值掩膜 mask，防止断成两截的直线蒙混过关。
    head_gap = int(max(arm_thick * 0.9, stem_w * 0.9, 4.0))
    head_bot = int(round(y_c)) - head_gap
    head_h = max(8, int(round(0.10 * rh)))
    if head_bot < 4:
        # 拐点贴在 ROI 顶沿，上方没有足够白底可验证，等车再开近一点再判
        return None
    head_top = max(0, head_bot - head_h)
    head_half_w = int(max(1.2 * stem_w, 0.035 * w))
    dark_cnt = 0
    total_cnt = 0
    for r in range(head_top, head_bot):
        x_ext = int(round(a_s * r + b_s))
        hx0 = max(0, x_ext - head_half_w)
        hx1 = min(w, x_ext + head_half_w + 1)
        if hx1 <= hx0:
            continue
        dark_cnt += int(np.count_nonzero(mask[r, hx0:hx1]))
        total_cnt += (hx1 - hx0)
    if total_cnt <= 0 or (dark_cnt / float(total_cnt)) > _CORNER_MAX_HEAD_DARK:
        return None

    # 3. 综合置信度：横臂长度、连续覆盖率、直角贴近度共同打分
    arm_score = float(np.clip(cand["arm_ratio"] / 0.35, 0.0, 1.0))
    cov_score = float(np.clip((cand["coverage"] - 0.60) / 0.35, 0.0, 1.0))
    ang_score = float(np.clip(1.0 - abs(cand["angle_deg"] - 90.0) / 30.0, 0.0, 1.0))
    conf = float(np.clip(0.45 * arm_score + 0.30 * cov_score + 0.25 * ang_score, 0.0, 1.0))

    full_x = x_c * scale_x
    full_y = (float(y0) + y_c) * scale_y
    half_w = 0.5 * float(orig_w)
    return CornerDetection(
        direction=str(cand["side"]),
        x=full_x,
        y=full_y,
        x_frac=float(np.clip(full_x / float(orig_w), 0.0, 1.0)),
        y_frac=float(np.clip(full_y / float(orig_h), 0.0, 1.0)),
        offset=float(np.clip((full_x - half_w) / max(1.0, half_w), -1.0, 1.0)),
        angle_deg=float(cand["angle_deg"]),
        arm_ratio=float(cand["arm_ratio"]),
        confidence=conf,
    )


# ---------------------------------------------------------------------------
# 抗干扰单黑带检测（视觉找线 / 回线引导：区分黑胶带与圆环/阴影/车头黑块）
# ---------------------------------------------------------------------------
#
# 核心校验：
#   1. ROI 避开底部车头黑块（0.20H~0.84H）与顶部场外杂物，先裁 ROI 缩至 320px 宽；
#   2. 同时满足局部自适应偏暗与相对白底明显偏暗；
#   3. 逐行单暗段宽度落在黑胶带合理区间（0.018W~0.15W），且多段分叉行占比低
#      （直接拒识圆环——圆环横切大部分行会出现左右两段分离暗弧）；
#   4. 具有足够纵向/几何长度、左右双侧亮白底对比度与低色度无彩色特征。

#: 黑带找线默认 ROI 顶沿与底沿（画面高度比例，避开顶部场外和底部车头黑块）
_BAND_ROI_TOP = 0.20
_BAND_ROI_BOTTOM = 0.84
#: 黑胶带中位宽度占画面宽度的允许区间（单行允许远端透视缩窄至 0.007W，整条中位需 >= 0.014W）
_BAND_SINGLE_MIN_W = 0.014
_BAND_SINGLE_MAX_W = 0.15
#: 同一连通域允许出现 >=2 段分离暗行的最大比例（大于该值多为圆环/分叉杂物）
_BAND_MAX_SPLIT_RATIO = 0.28
#: 黑带左右双侧白底相对黑带内部的最小灰度差（双侧校验同时滤除贴边场外黑地板）
_BAND_MIN_CONTRAST = 24.0
#: 黑胶带内部允许的最大色度（max(B,G,R)-min(B,G,R)），滤除深蓝/绿色物料等彩色暗物
_BAND_MAX_CHROMA = 45.0


@dataclass(frozen=True)
class LineBand:
    """抗干扰单黑胶带检测结果（detect_line_band 的返回值）。

    字段说明：
        offset      黑带近端（底部 25% 行中位数）相对画面中线的横向偏移，[-1, 1]，正=右侧
        far_offset  黑带远端（顶部 25% 行中位数）相对画面中线的横向偏移，[-1, 1]，正=右侧
        y_bottom    黑带最靠底部像素的归一化纵坐标，[0, 1]（越大说明黑线离车越近）
        y_top       黑带最靠顶部像素的归一化纵坐标，[0, 1]
        span_y      黑带纵向跨度（y_bottom - y_top），[0, 1]
        width_frac  黑带中位像素宽度占画面宽度的比例，(0, 1)
        angle_deg   黑带自近向远相对竖直向上的偏角（度，正=向右倾，负=向左倾）
        confidence  综合置信度，[0, 1]
        rows        参与统计的有效单带采样行数
    """

    offset: float
    far_offset: float
    y_bottom: float
    y_top: float
    span_y: float
    width_frac: float
    angle_deg: float
    confidence: float
    rows: int

    @property
    def curve(self) -> float:
        """远端相对近端的横向偏移差（[-1, 1]，正=向右弯），供状态栏与分析脚本读取。"""
        return float(np.clip(self.far_offset - self.offset, -1.0, 1.0))


def detect_line_band(
    frame_bgr: np.ndarray,
    roi_top: float = _BAND_ROI_TOP,
    roi_bottom: float = _BAND_ROI_BOTTOM,
    threshold: int = 120,
    min_w_ratio: float = _BAND_SINGLE_MIN_W,
    max_w_ratio: float = _BAND_SINGLE_MAX_W,
    max_work_width: int = 320,
) -> LineBand | None:
    """检测画面中用于视觉回线的连续黑胶带（抗圆环、数字、彩色物料、贴边暗区与阴影干扰）。

    针对手机 ARM 算力优化：先裁剪 ROI 再单次缩放到 320px 宽，单帧耗时 ~1ms（电脑）/ ~3~5ms（手机）。

    参数：
        frame_bgr：输入 BGR（或灰度）图像。
        roi_top：检测区域顶沿（画面高度比例，默认 0.20）。
        roi_bottom：检测区域底沿（画面高度比例，默认 0.84，避开底部车头黑块）。
        threshold：黑线绝对灰度上限（默认 120）。
        min_w_ratio：允许的最小黑带宽度占画面宽度比例（默认 0.018）。
        max_w_ratio：允许的最大黑带宽度占画面宽度比例（默认 0.15）。
        max_work_width：内部工作图最大宽度（默认 320，精度与 640 一致且提速 4~5 倍）。
    返回：
        LineBand | None：检出最可信的黑胶带，未检出时返回 None。
    """
    import cv2

    if frame_bgr is None or not isinstance(frame_bgr, np.ndarray) or frame_bgr.size == 0:
        return None
    orig_h, orig_w = frame_bgr.shape[:2]
    if orig_h < 40 or orig_w < 40:
        return None

    # 先在原图上按比例裁出 ROI，避免对上下非 ROI 区域做无谓的缩放和色彩转换
    orig_y0 = int(np.clip(round(orig_h * float(roi_top)), 0, orig_h - 10))
    orig_y1 = int(np.clip(round(orig_h * float(roi_bottom)), orig_y0 + 10, orig_h))
    roi_src = frame_bgr[orig_y0:orig_y1, :]

    if max_work_width > 0 and orig_w > max_work_width:
        scale_x = orig_w / float(max_work_width)
        work_rh = max(24, int(round(roi_src.shape[0] / scale_x)))
        roi_work = cv2.resize(roi_src, (max_work_width, work_rh), interpolation=cv2.INTER_AREA)
    else:
        roi_work = roi_src

    if roi_work.ndim == 3 and roi_work.shape[2] >= 3:
        roi_bgr: np.ndarray | None = roi_work[:, :, :3]
        if roi_bgr.dtype != np.uint8:
            roi_bgr = np.clip(roi_bgr, 0, 255).astype(np.uint8)
        roi_gray = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    else:
        roi_bgr = None
        roi_gray = _as_gray(roi_work)
        if roi_gray is None:
            return None

    rh, w = roi_gray.shape[:2]
    roi_span_norm = max(1e-3, float(orig_y1 - orig_y0) / float(orig_h))
    roi_top_norm = float(orig_y0) / float(orig_h)
    # 隔行隔列采样估计白底 70 分位亮度，速度快 4 倍且误差 < 1 灰度级
    floor_ref = float(np.percentile(roi_gray[::2, ::2], 70))
    if floor_ref < 60.0:
        # 整幅画面过暗（纯黑/镜头被遮），不输出假黑线
        return None

    mask = _corner_binary_mask(roi_gray, threshold=int(threshold))
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if num_labels <= 1:
        return None

    min_area = max(30, int(0.0025 * rh * w))
    # 单行下限允许透视远端变细（如 0.006W），整条黑带再按 min_w_ratio 校验中位宽度
    row_min_w = max(2.0, min(0.006, 0.5 * float(min_w_ratio)) * w)
    max_run_w = max(row_min_w + 2.0, float(max_w_ratio) * w)
    min_valid_rows = max(6, int(round(0.11 * rh)))
    min_geom_len = max(24.0, 0.24 * float(min(rh, w)))
    min_span_y = 0.12
    half_w = 0.5 * float(w)

    best_score = -1.0
    best_band: LineBand | None = None

    for lbl in range(1, num_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        if area < min_area or area > int(0.30 * rh * w):
            continue
        bx = int(stats[lbl, cv2.CC_STAT_LEFT])
        by = int(stats[lbl, cv2.CC_STAT_TOP])
        bw = int(stats[lbl, cv2.CC_STAT_WIDTH])
        bh = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        # 过滤过扁过短（如圆环数字 1/2/3、水磨石斑点）
        if bh < min_valid_rows and bw < int(min_geom_len):
            continue

        # 仅在该连通域外接框内抽样扫描（最多 ~28 行，兼顾精度与手机端极速）
        sub_lbl = labels[by : by + bh, bx : bx + bw]
        row_step = max(1, bh // 28)
        min_sampled_valid = max(5, int(round(min_valid_rows / float(row_step))))
        total_nonempty = 0
        split_rows = 0
        valid_xs: list[float] = []
        valid_ys: list[float] = []
        valid_ws: list[float] = []
        band_luma_list: list[float] = []
        left_luma_list: list[float] = []
        right_luma_list: list[float] = []
        sample_rows_gx: list[tuple[int, int, int]] = []

        for lr in range(0, bh, row_step):
            row_bool = sub_lbl[lr] == lbl
            runs = _find_runs(row_bool)
            if not runs:
                continue
            total_nonempty += 1
            if len(runs) >= 2:
                split_rows += 1
                continue
            rx0, rx1 = runs[0]
            run_w = float(rx1 - rx0 + 1)
            if run_w < row_min_w or run_w > max_run_w:
                continue
            gx0 = bx + rx0
            gx1 = bx + rx1
            gy = by + lr
            valid_xs.append(0.5 * (gx0 + gx1))
            valid_ys.append(float(gy))
            valid_ws.append(run_w)
            sample_rows_gx.append((gy, gx0, gx1))

            row_g = roi_gray[gy]
            band_luma_list.append(float(row_g[gx0 : gx1 + 1].mean()))
            # 分别采集左右两侧邻近白底亮度（双侧校验，滤除贴边场外黑缝）
            pad = max(4, int(round(0.9 * run_w)))
            if gx0 - 3 >= 0:
                left_slice = row_g[max(0, gx0 - pad - 3) : max(1, gx0 - 1)]
                if left_slice.size >= 2:
                    left_luma_list.append(float(left_slice.mean()))
            if gx1 + 3 < w:
                right_slice = row_g[min(w - 1, gx1 + 2) : min(w, gx1 + pad + 4)]
                if right_slice.size >= 2:
                    right_luma_list.append(float(right_slice.mean()))

        if total_nonempty < min_sampled_valid:
            continue
        # 圆环/U形/大块杂物横切常出现 >=2 段，直接拒识
        split_ratio = float(split_rows) / float(total_nonempty)
        if split_ratio > _BAND_MAX_SPLIT_RATIO:
            continue
        valid_ratio = float(len(valid_ys)) / float(total_nonempty)
        if len(valid_ys) < min_sampled_valid or valid_ratio < 0.62:
            continue

        xs_arr = np.asarray(valid_xs, dtype=np.float64)
        ys_arr = np.asarray(valid_ys, dtype=np.float64)
        geom_len = float(np.hypot(float(xs_arr.max() - xs_arr.min()), float(ys_arr.max() - ys_arr.min())))
        if geom_len < min_geom_len:
            continue

        # 线性度检验：黑胶带应近似一条平滑直线/缓弯，剔除扭曲杂斑与门框角落
        fit = _fit_line_robust(ys_arr, xs_arr)
        if fit is None:
            continue
        _slope, _intercept, rms = fit
        med_w = float(np.median(valid_ws))
        if med_w < float(min_w_ratio) * w:
            continue
        if rms > max(4.5, 1.20 * med_w, 0.04 * w):
            continue

        # 双侧亮白底对比度检验：必须左右两侧都有足够有效白底，先于色度检验提前剪枝
        min_side_rows = max(3, len(valid_ys) // 2)
        if len(left_luma_list) < min_side_rows or len(right_luma_list) < min_side_rows:
            continue
        left_mean = float(np.median(left_luma_list))
        right_mean = float(np.median(right_luma_list))
        band_mean = float(np.median(band_luma_list))
        min_side_luma = min(left_mean, right_mean)
        contrast = min_side_luma - band_mean
        if contrast < _BAND_MIN_CONTRAST or min_side_luma < 0.68 * floor_ref:
            continue

        # 无彩色检验（对通过几何与白底校验的极少数候选做左/中/右三点采样，
        # 防止带黑顶孔的深蓝/绿色物料仅采中心孔洞绕过色度过滤）
        if roi_bgr is not None and sample_rows_gx:
            c_step = max(1, len(sample_rows_gx) // 8)
            pts_y: list[int] = []
            pts_x: list[int] = []
            for gy_s, gx0_s, gx1_s in sample_rows_gx[::c_step]:
                span_x = gx1_s - gx0_s
                for px in (gx0_s + span_x // 4, (gx0_s + gx1_s) // 2, gx1_s - span_x // 4):
                    pts_y.append(gy_s)
                    pts_x.append(px)
            pix = roi_bgr[pts_y, pts_x].astype(np.int16)
            # 取 75 分位色度：只要物料侧壁带明显色彩就会被拦截，黑胶带整条均为无彩色
            p75_chroma = float(np.percentile(pix.max(axis=1) - pix.min(axis=1), 75))
            if p75_chroma > _BAND_MAX_CHROMA:
                continue

        # 按 y 从小到大（远到近）提取远端与近端横向偏移
        n_pts = xs_arr.size
        k_end = max(2, n_pts // 4)
        far_cx = float(np.median(xs_arr[:k_end]))
        near_cx = float(np.median(xs_arr[-k_end:]))
        far_y = float(np.median(ys_arr[:k_end]))
        near_y = float(np.median(ys_arr[-k_end:]))

        offset = float(np.clip((near_cx - half_w) / max(1.0, half_w), -1.0, 1.0))
        far_offset = float(np.clip((far_cx - half_w) / max(1.0, half_w), -1.0, 1.0))
        y_top_norm = float(np.clip(roi_top_norm + (float(ys_arr[0]) / float(rh)) * roi_span_norm, 0.0, 1.0))
        y_bot_norm = float(np.clip(roi_top_norm + (float(ys_arr[-1]) / float(rh)) * roi_span_norm, 0.0, 1.0))
        span_y = max(0.0, y_bot_norm - y_top_norm)
        if span_y < min_span_y and geom_len < 0.35 * float(w):
            continue
        angle_deg = float(np.degrees(np.arctan2(far_cx - near_cx, max(1.0, near_y - far_y))))

        len_score = float(np.clip(geom_len / (0.45 * float(rh)), 0.0, 1.0))
        contrast_score = float(np.clip((contrast - _BAND_MIN_CONTRAST) / 65.0, 0.0, 1.0))
        clean_score = float(np.clip(valid_ratio * (1.0 - split_ratio), 0.0, 1.0))
        conf = float(np.clip(0.45 * len_score + 0.30 * contrast_score + 0.25 * clean_score, 0.0, 1.0))

        # 选优：优先选置信度高、靠近车头底部、居中且长的黑带
        near_bonus = float(np.clip((y_bot_norm - roi_top) / max(0.1, roi_bottom - roi_top), 0.0, 1.0))
        center_bonus = 1.0 - min(1.0, abs(offset))
        score = 0.45 * conf + 0.35 * near_bonus + 0.20 * center_bonus
        if score > best_score:
            best_score = score
            best_band = LineBand(
                offset=offset,
                far_offset=far_offset,
                y_bottom=y_bot_norm,
                y_top=y_top_norm,
                span_y=span_y,
                width_frac=float(med_w / float(w)),
                angle_deg=angle_deg,
                confidence=conf,
                rows=len(valid_ys),
            )

    return best_band


# ---------------------------------------------------------------------------
# 双边车道线检测（D 区：车在左右两条黑色车道边界之间行驶）
# ---------------------------------------------------------------------------
#
# LineDetector 只回答"唯一一条循迹线在画面哪儿"；D 区比赛要求车在两条
# 黑色车道边界之间、不能压线，所以这里单独实现一套双边界检测。两套逻辑
# 互不影响，LineDetector.detect 的行为保持原样。
#
# 处理流程：
#   灰度 → 3x3 高斯 → 自适应 Canny（阈值跟着 ROI 中位亮度走）
#   → 逐行把相邻的 Canny 边缘两两配对，夹在中间且明显比两侧暗的区段
#     视为一条黑色粗带的横截面
#   → 黑色带靠近车道内侧的那条沿才是"车不能压"的边界：左带取右沿、
#     右带取左沿
#   → 从 0.90H 附近播种，向远处、向近处逐行跟踪左右两条边界；每一行只
#     接受预测位置附近、并且左右间距合理的候选，S 弯的横向变化和短时
#     遮挡都能跟住
#   → 每侧对跟踪点做二次/三次鲁棒曲线拟合（迭代剔除残差外点），并在可见
#     纵向范围内采样成折线点
#   → 跟踪结束后在 0.90H~0.55H 内从下往上找参考行：左右都有跟踪内点、
#     left/right 都在 [-0.98, 0.98]、间距落在 0.15~0.70W（留 0.01 余量），
#     取最靠底部的一行；这些行都不满足时才回退到单边
#   → 内点比例、行覆盖、左右连续性、参考行间距一起给出置信度
#
# 为什么不再按画面中线分左右：连续 S 弯里整条车道会整体左摆/右摆，左边界
# 的内侧沿可能跑到画面中线右边，硬分会把同一侧拆到两边。这里从参考行
# 连续跟踪并保持"左边界 < 右边界"的间距约束来维持左右身份。
#
# 网页叠加的白色细竖线不会形成"中间暗、两侧亮"的黑色带，边缘配对时会被
# 极性检查直接丢掉，不需要额外遮挡。

# 参考行搜索的起点：从这个高度开始向上（行号变小）找
_REF_SEARCH_TOP_RATIO = 0.90
# 参考行搜索的下界（画面高度比例）。从 0.90H 向上搜索，允许退到 ROI 顶沿，
# 覆盖实车近处黑边间距略超 0.70W、需要在 0.45~0.55H 处取参考行的场景；
# 0.65~0.90H 的行仍天然优先。
_REF_SEARCH_BOTTOM_RATIO = 0.15
# 候选参考行附近必须有跟踪内点（画面高度比例），证明这一行不是纯外推
_REF_ROW_TOL_RATIO = 0.02
# 参考行 left/right 的归一化范围，严格模式要求落在 [-0.98, 0.98]
_REF_X_LIMIT = 0.98
# 选参考行时给严格模式的 0.70W 上限留一点余量，避免刚好贴着边界
_REF_WIDTH_MARGIN = 0.01
# 严格模式要求 rows >= 30；双边结果必须满足，否则退化为单边
_MIN_DUAL_ROWS = 30
# 严格模式要求 confidence >= 0.55；双边结果必须满足
_MIN_DUAL_CONFIDENCE = 0.55
# 单侧最少跟踪点：少于这个数就不做曲线拟合
_MIN_SIDE_POINTS = 12
# 单侧最终输出点数：考核页 canvas 要求每侧至少 20 个点
_MIN_OUT_POINTS = 20
# 单侧输出点上限：太多点对 canvas 没意义，还会增加 JSON 体积
_MAX_OUT_POINTS = 80
# 输出点沿 y 的采样间隔（像素）；按可见纵向跨度自动夹在 20~80 个点之间
_OUT_POINT_STEP = 4.0
# 黑色带宽度占画面宽度的比例范围：太窄是噪点，太宽是车体/大块阴影
_BAND_MIN_RATIO = 0.004
_BAND_MAX_RATIO = 0.16
# 从参考行播种时，左右两条边界的间距范围（画面宽度比例）
_SEED_GAP_MIN_RATIO = 0.12
_SEED_GAP_MAX_RATIO = 0.84
# 播种时只接受宽度不超过这个比例的黑带，避免把底部车体保险杠宽黑块当成车道边界
_SEED_BAND_MAX_RATIO = 0.095
_SEED_SINGLE_MAX_RATIO = 0.09
# 整行暗像素占比超过这个值通常是底部车体黑块，不作为播种行
_BUMPER_DARK_FRAC = 0.42
# 跟踪时允许的左右间距范围：透视会让近处间距明显变大，比参考行宽松
_TRACK_GAP_MIN_RATIO = 0.06
_TRACK_GAP_MAX_RATIO = 0.94
# 最终双边宽度必须落在参考行的这个区间内（画面宽度比例）
_WIDTH_MIN_RATIO = 0.15
_WIDTH_MAX_RATIO = 0.70
# 逐行匹配容差占画面宽度的比例；S 弯越急，靠斜率预测补足
_TOL_RATIO = 0.026
# 跟踪速度的物理上限（x 像素 / y 像素）和平滑系数（实车弯道斜率可达 0.7~1.0）
_VEL_CLIP = 1.2
_VEL_SMOOTH = 0.35
# 左右间距变化速度的平滑系数
_GAP_SMOOTH = 0.4
# 允许连续丢多少行（ROI 高度比例）；超过就认为这一侧断了
_MISS_RATIO = 0.06
# 鲁棒拟合：内点比例下限、残差 RMS 上限、纵向跨度下限
_MIN_INLIER_RATIO = 0.40
_MAX_RMS_RATIO = 0.02
_MIN_SPAN_RATIO = 0.18
# 跟踪点分段时允许的最大纵向断档（画面高度比例）；车体造成的远距离
# 断档会把同一侧拆成两段，只保留最长的一段，避免两段拼出假曲线
_SEGMENT_GAP_RATIO = 0.10


@dataclass(frozen=True)
class DualLane:
    """双边车道边界检测结果（detect_dual_lanes 的返回值）。

    坐标统一归一化：0 = 画面中心，-1 = 画面最左，+1 = 画面最右，分母是
    画面宽度的一半。所以 left=-0.40、right=+0.40 表示左右边界各离开中心
    0.40，此时 width = 0.40（间距 / 画面宽度）。这里的 left/right 是黑色
    粗带靠近车道内侧的那条沿（车不能压的边界），不是粗带中心。

    字段说明：
        left       自适应参考行上左侧边界内侧沿的归一化 x。参考行在
                   0.90H~0.55H 内从下往上搜索，取最靠底部且满足双边
                   间距/范围约束的一行；只有单边证据时为 None
        right      自适应参考行上右侧边界内侧沿的归一化 x，含义同 left
        center     (left + right) / 2；双边都有才给，否则 None
        width      参考行左右边界间距 / 画面宽度，0~1；
                   双边都有且落在 0.15~0.70 才给，否则 None。选参考行时
                   内部会留 0.01 余量（即选行上限 0.69），避免贴边
        confidence 综合置信度 0~1（内点比例 + 行覆盖 + 连续性 + 间距加权）
        rows       参与拟合的采样行数（左右两侧内点行号的并集）
        left_pts   左侧边界曲线的原始帧像素坐标 (x, y)，按 y 从小到大排列；
                   至少 20 个点，覆盖曲线可见范围，可以直接连成折线画到画面上
        right_pts  右侧边界曲线的原始帧像素坐标 (x, y)，含义同 left_pts
    """

    left: float | None
    right: float | None
    center: float | None
    width: float | None
    confidence: float
    rows: int
    left_pts: tuple[tuple[float, float], ...] = ()
    right_pts: tuple[tuple[float, float], ...] = ()
    # 上半画面中距（0.28H~ROI顶边）前瞻车道中心（-1..1），供 D 区急弯提前压弯；无前瞻时为 None
    lookahead: float | None = None


def _as_gray(frame_bgr: np.ndarray) -> np.ndarray | None:
    """把输入画面统一转成 uint8 单通道灰度图。

    参数：
        frame_bgr：BGR 三通道、BGRA、单通道灰度或浮点图都可以。
    返回：
        uint8 的二维灰度数组；输入为空/形状不对时返回 None。
    """
    if frame_bgr is None:
        return None
    try:
        arr = np.asarray(frame_bgr)
    except Exception:                      # 不是数组、也不是能转数组的对象
        return None
    if arr.ndim == 3:
        if arr.shape[2] == 1:
            arr = arr[:, :, 0]
        elif arr.shape[2] >= 3:
            import cv2

            arr = np.ascontiguousarray(arr)
            if arr.shape[2] == 4:
                arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2GRAY)
            else:
                arr = cv2.cvtColor(arr[:, :, :3], cv2.COLOR_BGR2GRAY)
        else:
            return None
    if arr.ndim != 2 or arr.size == 0:
        return None
    if arr.dtype != np.uint8:
        arr = np.clip(arr, 0, 255).astype(np.uint8)
    return np.ascontiguousarray(arr)


@dataclass(frozen=True)
class _CurveFit:
    """单侧边界曲线的最小二乘拟合结果（本模块内部使用）。

    字段说明：
        coef   多项式系数，按 numpy.polyval 的顺序排列，自变量是
               t = (y - anchor_y) / roi_h；anchor_y 是播种行（0.90H）
        keep   参与最终拟合的内点布尔掩膜
        t      所有跟踪点归一化后的纵坐标
        ratio  内点比例 0~1
        rms    内点残差均方根（像素）
        y_lo   内点覆盖的最小行号
        y_hi   内点覆盖的最大行号
    """

    coef: np.ndarray
    keep: np.ndarray
    t: np.ndarray
    ratio: float
    rms: float
    y_lo: float
    y_hi: float


@dataclass(frozen=True)
class _SideResult:
    """单侧边界通过校验后的结果（本模块内部使用）。

    字段说明：
        fit     这一侧的鲁棒曲线拟合结果
        pts     给 canvas 用的原始帧采样点，按 y 升序
        tracked 这一段里实际跟到多少行
    """

    fit: _CurveFit
    pts: tuple[tuple[float, float], ...]
    tracked: int


class _Track:
    """单侧边界在逐行跟踪过程中的状态。

    字段说明：
        x    最近一次匹配到的边界横坐标（原始帧像素）
        y    最近一次匹配到的行号
        vel  横向速度 dx/dy，用来预测下一行的位置
        miss 连续未匹配的行数
        pts  已接受的点 [(x, y), ...]，按跟踪顺序而不是 y 排序
    """

    __slots__ = ("x", "y", "vel", "miss", "pts")

    def __init__(self, x: float, y: float) -> None:
        """构造一条从 (x, y) 开始的跟踪轨迹。

        参数：
            x：起始边界横坐标（像素）。
            y：起始行号。
        返回：
            无；初始化后的 _Track 对象。
        """
        self.x = float(x)
        self.y = float(y)
        self.vel = 0.0
        self.miss = 0
        self.pts: list[tuple[float, float]] = [(float(x), float(y))]

    def predict(self, y: float) -> float:
        """按当前位置和速度预测另一行的横坐标。

        参数：
            y：要预测的行号。
        返回：
            预测横坐标（像素）。
        """
        return self.x + self.vel * (y - self.y)

    def update(self, x: float, y: float) -> None:
        """接受一个匹配点，更新位置、速度和连续丢行计数。

        参数：
            x：匹配到的边界横坐标（像素）。
            y：匹配到的行号。
        返回：
            无；原地更新跟踪状态。
        """
        dy = y - self.y
        if abs(dy) > 1e-6:
            inst = float(np.clip((x - self.x) / dy, -_VEL_CLIP, _VEL_CLIP))
            self.vel = (1.0 - _VEL_SMOOTH) * self.vel + _VEL_SMOOTH * inst
        self.x = float(x)
        self.y = float(y)
        self.miss = 0
        self.pts.append((float(x), float(y)))

    def mark_miss(self) -> int:
        """记录本行没有匹配，返回连续丢行数。

        参数：
            无。
        返回：
            连续未匹配的行数；调用方用它和 max_miss 比较。
        """
        self.miss += 1
        return self.miss

    def clone(self) -> "_Track":
        """复制一份跟踪状态，供反方向（向下）重新推进。

        参数：
            无。
        返回：
            新 _Track 对象；位置、速度、点集都复制，miss 归零。
        """
        obj = _Track(self.x, self.y)
        obj.vel = self.vel
        obj.miss = 0
        obj.pts = list(self.pts)
        return obj


class _TrackPair:
    """左右两条边界从参考行向同一个方向逐行推进的状态。

    字段说明：
        left     左侧边界跟踪器；这一侧不存在时为 None
        right    右侧边界跟踪器；这一侧不存在时为 None
        gap_last 最近一次两侧都匹配到的左右间距（像素），单边时为 None
        gap_vel  间距随 y 的变化速度 d(gap)/dy，用于预测下一行的间距
        max_miss 允许连续丢行的上限
        width    画面宽度（像素），用来把各比例门限换算成像素
    """

    __slots__ = ("left", "right", "gap_last", "gap_vel", "max_miss", "width")

    def __init__(
        self,
        left: _Track | None,
        right: _Track | None,
        gap: float | None,
        max_miss: int,
        width: float,
    ) -> None:
        """构造左右跟踪状态。

        参数：
            left：左侧初始跟踪器，可为 None。
            right：右侧初始跟踪器，可为 None。
            gap：初始左右间距（像素），单边播种时为 None。
            max_miss：连续丢行上限，超过后丢弃该侧。
            width：画面宽度（像素）。
        返回：
            无；初始化后的 _TrackPair 对象。
        """
        self.left = left
        self.right = right
        self.gap_last = gap
        self.gap_vel = 0.0
        self.max_miss = max_miss
        self.width = float(width)

    def advance(
        self,
        y: float,
        bands: list[tuple[float, float, float]],
        allow_init: bool,
    ) -> None:
        """把左右跟踪状态推进到第 y 行。

        优先找"左右两侧同时匹配、间距合理"的候选；找不到再分别匹配单侧。
        已经建立的一侧继续跟踪时，如果另一侧在本行出现且间距合理，可以
        把它初始化起来（allow_init 为 True 时）。

        参数：
            y：当前采样行号。
            bands：本行的黑色带列表，元素是 (左沿 x, 右沿 x, 质量分)；
                   左边界取右沿，右边界取左沿。
            allow_init：是否允许在本行初始化缺失的另一侧。向远处（上方）
                        跟踪时允许；向近处（下方）跟踪时不允许，避免把
                        底部车体的黑块误认成刚出现的车道边界。
        返回：
            无；原地更新 left/right/gap_last/gap_vel。
        """
        w = self.width
        tol = _TOL_RATIO * w
        gmin = _TRACK_GAP_MIN_RATIO * w
        gmax = _TRACK_GAP_MAX_RATIO * w
        # 本行开始时哪一侧已经存在：只允许初始化"本来就缺失"的一侧，
        # 防止同一行里刚丢掉的轨迹又被同一块黑带立刻拉回来
        had_left = self.left is not None
        had_right = self.right is not None
        left = self.left
        right = self.right
        pred_l = left.predict(y) if left is not None else 0.0
        pred_r = right.predict(y) if right is not None else 0.0
        # ---- 第一优先：两侧同时匹配 -----------------------------------
        if left is not None and right is not None and bands:
            if self.gap_last is not None:
                exp_gap = self.gap_last + self.gap_vel * (y - right.y)
            else:
                exp_gap = 0.45 * w
            best: tuple[float, int, int, float, float, float] | None = None
            for li, band in enumerate(bands):
                x_l = band[1]                       # 左带的内侧（右沿）
                tol_l = tol + 0.8 * abs(left.vel) * abs(y - left.y)
                if abs(x_l - pred_l) > tol_l:
                    continue
                for rj, band_r in enumerate(bands):
                    if rj == li:
                        continue
                    x_r = band_r[0]                 # 右带的内侧（左沿）
                    gap = x_r - x_l
                    if gap < gmin or gap > gmax:
                        continue
                    tol_r = tol + 0.8 * abs(right.vel) * abs(y - right.y)
                    if abs(x_r - pred_r) > tol_r:
                        continue
                    cost = abs(x_l - pred_l) + abs(x_r - pred_r) + 0.5 * abs(gap - exp_gap)
                    if best is None or cost < best[0]:
                        best = (cost, li, rj, x_l, x_r, gap)
            if best is not None:
                _, _, _, x_l, x_r, gap = best
                if self.gap_last is not None and abs(y - right.y) > 1e-6:
                    inst = (gap - self.gap_last) / (y - right.y)
                    self.gap_vel = (1.0 - _GAP_SMOOTH) * self.gap_vel + _GAP_SMOOTH * float(
                        np.clip(inst, -5.0, 5.0)
                    )
                self.gap_last = gap
                left.update(x_l, y)
                right.update(x_r, y)
                return

        # ---- 第二优先：左右分别匹配，单侧缺了也能继续 -----------------
        if left is not None:
            best_l: tuple[float, float] | None = None
            for band in bands:
                x_l = band[1]
                dist = abs(x_l - pred_l)
                if dist > tol + 0.8 * abs(left.vel) * abs(y - left.y):
                    continue
                cost = dist - 0.2 * band[2]
                if best_l is None or cost < best_l[0]:
                    best_l = (cost, x_l)
            if best_l is not None:
                left.update(best_l[1], y)
            elif left.mark_miss() > self.max_miss:
                self.left = None
                self.gap_last = None
        if right is not None:
            best_r: tuple[float, float] | None = None
            for band in bands:
                x_r = band[0]
                dist = abs(x_r - pred_r)
                if dist > tol + 0.8 * abs(right.vel) * abs(y - right.y):
                    continue
                cost = dist - 0.2 * band[2]
                if best_r is None or cost < best_r[0]:
                    best_r = (cost, x_r)
            if best_r is not None:
                right.update(best_r[1], y)
            elif right.mark_miss() > self.max_miss:
                self.right = None
                self.gap_last = None

        # ---- 第三优先：另一侧在本行出现，建立新轨迹 -------------------
        if not allow_init:
            return
        if not had_left and self.right is not None and self.left is None:
            got = _search_other_side(bands, self.right, "left", self.gap_last, w)
            if got is not None:
                self.left = _Track(got[0], y)
                self.gap_last = None
                self.gap_vel = 0.0
        elif not had_right and self.left is not None and self.right is None:
            got = _search_other_side(bands, self.left, "right", self.gap_last, w)
            if got is not None:
                self.right = _Track(got[0], y)
                self.gap_last = None
                self.gap_vel = 0.0


def _auto_canny(gray: np.ndarray) -> tuple[int, int]:
    """按 ROI 中位亮度给出 Canny 的双阈值。

    亮场地用高阈值压掉地面纹理和反光，暗场地自动降低阈值，避免车道边界
    整条消失。

    参数：
        gray：ROI 灰度图，uint8。
    返回：
        (low, high) 两个整数阈值，保证 high > low。
    """
    med = float(np.median(gray))
    low = int(max(15.0, 0.67 * med))
    high = int(min(255.0, 1.33 * med))
    if high - low < 10:
        low = max(0, high - 10)
    return low, high


def _row_bands(
    edge_row: np.ndarray,
    gray_row: np.ndarray,
    w: int,
    min_w: int,
    max_w: int,
    threshold: int,
) -> list[tuple[float, float, float]]:
    """把一行 Canny 边缘两两配对，找出"中间暗、两边亮"的黑色带横截面。

    Canny 在一条黑色粗带的两侧各给出一条沿；相邻两条沿之间如果整体明显
    比两侧暗，这一段就是黑色带。白色细线、地面反光、浅阴影两侧的亮度
    关系相反，会被极性检查丢掉。

    参数：
        edge_row：本行的 Canny 边缘布尔数组，形状 (w,)。
        gray_row：本行的原始灰度数组，形状 (w,)，用于判断明暗。
        w：画面宽度（像素）。
        min_w：黑色带最小宽度（像素）。
        max_w：黑色带最大宽度（像素）。
        threshold：黑色带内部灰度上限；再与"两侧亮度的 45%"取更严的一侧。
    返回：
        [(左沿 x, 右沿 x, 质量分), ...]；质量分 0~1，越黑越宽越高。
        没有符合条件的黑色带时返回空列表。
    """
    xs = np.flatnonzero(edge_row)
    if xs.size < 2:
        return []
    # 把相邻 1~3 像素的 Canny 沿合并成一个位置，避免同一条沿被算两次
    cuts = np.flatnonzero(np.diff(xs) > 3) + 1
    if cuts.size:
        starts = np.concatenate(([0], cuts))
    else:
        starts = np.zeros(1, dtype=xs.dtype)
    ends = np.concatenate((starts[1:], np.array([xs.size], dtype=xs.dtype)))
    centers = np.add.reduceat(xs, starts) / np.maximum(ends - starts, 1)

    bands: list[tuple[float, float, float]] = []
    for i in range(centers.size - 1):
        x_l = float(centers[i])
        x_r = float(centers[i + 1])
        band_w = x_r - x_l
        if band_w < min_w or band_w > max_w:
            continue
        i0 = int(x_l) + 1
        i1 = int(x_r)
        if i1 - i0 < 1:
            continue
        # 两侧各取一段"不带边缘模糊"的亮区，各要 5 个像素
        l0, l1 = i0 - 7, i0 - 2
        r0, r1 = i1 + 3, i1 + 8
        if l0 < 0 or r1 > w:
            continue
        inner = float(gray_row[i0:i1].mean())
        outer = 0.5 * (float(gray_row[l0:l1].mean()) + float(gray_row[r0:r1].mean()))
        if outer < 35.0:
            continue                      # 两侧本来就很暗，分不清是带还是背景
        contrast = outer - inner
        if contrast < max(18.0, 0.12 * outer):
            continue                      # 对比度不够，可能是地面纹理
        # 黑色带内部灰度还要同时满足：绝对阈值 + 不超过两侧亮度的 45%
        cap = min(float(threshold), max(45.0, 0.45 * outer))
        if inner > cap:
            continue
        score = float(np.clip(contrast / outer, 0.0, 1.0)) * min(
            1.0, band_w / max(1.0, 0.03 * w)
        )
        bands.append((x_l, x_r, score))
    return bands


def _pick_seed_pair(
    bands: list[tuple[float, float, float]], w: int
) -> tuple[int, int, float, float, float] | None:
    """在候选行挑一对能组成车道的黑色带（过滤保险杠宽黑块）。"""
    max_band_w = _SEED_BAND_MAX_RATIO * w
    best: tuple[float, int, int, float, float, float] | None = None
    for i in range(len(bands)):
        if bands[i][1] - bands[i][0] > max_band_w:
            continue
        x_l = bands[i][1]
        for j in range(i + 1, len(bands)):
            if bands[j][1] - bands[j][0] > max_band_w:
                continue
            x_r = bands[j][0]
            gap = x_r - x_l
            if gap < _SEED_GAP_MIN_RATIO * w or gap > _SEED_GAP_MAX_RATIO * w:
                continue
            mid = 0.5 * (x_l + x_r)
            cost = abs(gap - 0.45 * w) / w + 0.35 * abs(mid - 0.5 * w) / w
            if best is None or cost < best[0]:
                best = (cost, i, j, x_l, x_r, gap)
    return None if best is None else best[1:]


def _pick_seed_single(
    bands: list[tuple[float, float, float]], w: int
) -> tuple[int, float] | None:
    """在参考行附近挑一条可信的单独黑色带。

    只接受不太宽的黑带（排除底部车体），多组候选时优先靠近画面中心、
    质量分高的一条。

    参数：
        bands：该行的黑色带列表。
        w：画面宽度（像素）。
    返回：
        (黑色带下标, 带中心 x) 或 None。
    """
    best: tuple[float, int, float] | None = None
    for i, band in enumerate(bands):
        if band[1] - band[0] > _SEED_SINGLE_MAX_RATIO * w:
            continue
        center = 0.5 * (band[0] + band[1])
        cost = abs(center - 0.5 * w) / w - 0.15 * band[2]
        if best is None or cost < best[0]:
            best = (cost, i, center)
    return None if best is None else best[1:]


def _search_other_side(
    bands: list[tuple[float, float, float]],
    anchor: _Track,
    side: str,
    gap_last: float | None,
    w: int,
) -> tuple[float, float] | None:
    """沿已有的一侧，在另一侧寻找间距合理的黑色带并初始化它。

    参数：
        bands：当前行的黑色带列表。
        anchor：已经跟踪稳定的一侧。
        side：要寻找哪一侧，"left" 或 "right"。
        gap_last：最近一次两侧都匹配到的间距；未知时为 None，用 0.45W 兜底。
        w：画面宽度（像素）。
    返回：
        (候选边界 x, 质量分)；找不到返回 None。
    """
    gmin = _TRACK_GAP_MIN_RATIO * w
    gmax = _TRACK_GAP_MAX_RATIO * w
    expected = 0.45 * w if gap_last is None else gap_last
    best: tuple[float, float, float] | None = None
    for band in bands:
        if side == "right":
            x = band[0]
            gap = x - anchor.x
        else:
            x = band[1]
            gap = anchor.x - x
        if gap < gmin or gap > gmax:
            continue
        cost = abs(gap - expected) / w - 0.2 * band[2]
        if best is None or cost < best[0]:
            best = (cost, x, band[2])
    return None if best is None else (best[1], best[2])


def _pair_supported_above(
    bands_by: list[list[tuple[float, float, float]]],
    idx: int,
    x_l: float,
    x_r: float,
    w: int,
) -> bool:
    """校验候选双边种子在紧邻上方 3 行里至少有 2 行延续，避免在车体边缘或噪点上播种。"""
    tol = 0.045 * w
    max_bw = _SEED_BAND_MAX_RATIO * w
    hits = 0
    for k in range(max(0, idx - 3), idx):
        row = bands_by[k]
        has_l = any(
            (b[1] - b[0] <= max_bw) and abs(b[1] - x_l) <= tol for b in row
        )
        has_r = any(
            (b[1] - b[0] <= max_bw) and abs(b[0] - x_r) <= tol for b in row
        )
        if has_l and has_r:
            hits += 1
            if hits >= 2:
                return True
    return False


def _single_supported_above(
    bands_by: list[list[tuple[float, float, float]]],
    idx: int,
    center: float,
    w: int,
) -> bool:
    """校验候选单边种子在紧邻上方 3 行里至少有 2 行延续。"""
    tol = 0.045 * w
    max_bw = _SEED_SINGLE_MAX_RATIO * w
    hits = 0
    for k in range(max(0, idx - 3), idx):
        if any(
            (b[1] - b[0] <= max_bw) and abs(0.5 * (b[0] + b[1]) - center) <= tol
            for b in bands_by[k]
        ):
            hits += 1
            if hits >= 2:
                return True
    return False


def _find_seed(
    ys: list[int],
    bands_by: list[list[tuple[float, float, float]]],
    bumper_rows: list[bool],
    y_ref: int,
    w: int,
    h: int,
    step: int,
) -> tuple[str, int, tuple] | None:
    """从 y_ref（约 0.90H）向上自适应搜索跟踪起点。

    实车画面底部 0.82H~1.00H 常被黑色车头保险杠遮挡，旧逻辑只看 0.90H±0.02H
    会直接丢线。这里从 y_ref 向上扫遍整个 ROI：
      1. 跳过暗像素占比过高的车体行（bumper_rows）；
      2. 优先找带宽度正常、间距合理且上方连续 2/3 行均有支撑的双边对；
      3. 找不到双边时再找上方有连续支撑的单边带。
    """
    n = len(ys)
    if n < 3:
        return None
    # 找到最接近 y_ref 的行下标，优先向下极小范围（兼容 0.90H 附近），再一路向上扫
    start_idx = min(range(n), key=lambda i: abs(ys[i] - y_ref))
    near_below = [i for i in range(start_idx + 1, min(n, start_idx + 3))]
    scan_order = list(range(start_idx, 1, -1)) + near_below

    for i in scan_order:
        if bumper_rows[i]:
            continue
        pair = _pick_seed_pair(bands_by[i], w)
        if pair is not None and _pair_supported_above(bands_by, i, pair[2], pair[3], w):
            return "pair", i, pair

    for i in scan_order:
        if bumper_rows[i]:
            continue
        single = _pick_seed_single(bands_by[i], w)
        if single is not None and _single_supported_above(bands_by, i, single[1], w):
            return "single", i, single
    return None


def _track_boundaries(
    ys: list[int],
    bands_by: list[list[tuple[float, float, float]]],
    seed: tuple[str, int, tuple],
    w: int,
    roi_h: int,
    step: int,
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """从播种行出发，向远处和近处逐行跟踪左右边界。

    参数：
        ys：采样行号列表，升序。
        bands_by：每个采样行的黑色带列表。
        seed：_find_seed 的返回值。
        w：画面宽度（像素）。
        roi_h：ROI 高度（行）。
        step：采样步长（行）。
    返回：
        (左侧跟踪点, 右侧跟踪点)，元素为 (x, y) 像素坐标，按 y 升序；
        某一侧没跟踪到时返回空列表。
    """
    kind, si, payload = seed
    y_seed = float(ys[si])
    gap0: float | None = None
    left: _Track | None = None
    right: _Track | None = None
    if kind == "pair":
        i, j, x_l, x_r, gap0 = payload
        left = _Track(x_l, y_seed)
        right = _Track(x_r, y_seed)
    else:
        i, center = payload
        band = bands_by[si][i]
        if center < 0.5 * w:
            left = _Track(band[1], y_seed)
        else:
            right = _Track(band[0], y_seed)
    max_miss = max(4, int(_MISS_RATIO * roi_h / max(1, step)))

    # 向远处（画面顶部）跟踪：允许另一侧在本行首次出现
    up = _TrackPair(
        None if left is None else left.clone(),
        None if right is None else right.clone(),
        gap0,
        max_miss,
        w,
    )
    for i in range(si - 1, -1, -1):
        up.advance(float(ys[i]), bands_by[i], True)

    # 向近处（画面底部）跟踪：不再初始化新的一侧，避免底部车体干扰
    down = _TrackPair(
        None if left is None else left.clone(),
        None if right is None else right.clone(),
        gap0,
        max_miss,
        w,
    )
    for i in range(si + 1, len(ys)):
        down.advance(float(ys[i]), bands_by[i], False)

    def _merge(a: _Track | None, b: _Track | None) -> list[tuple[float, float]]:
        """把向上、向下两段跟踪点合并成按 y 排序的点列表。"""
        pts: list[tuple[float, float]] = []
        if a is not None:
            pts.extend(a.pts)
        if b is not None:
            pts.extend(b.pts)
        if not pts:
            return []
        unique = dict.fromkeys(pts)
        return sorted(unique.keys(), key=lambda p: (p[1], p[0]))

    return _merge(up.left, down.left), _merge(up.right, down.right)


def _longest_segment(
    points: list[tuple[float, float]], gap_max: float, y_ref: float
) -> list[tuple[float, float]]:
    """把跟踪点按纵向断档切成若干段，取最长的一段。

    跟踪中途丢失后重新建立的另一段（比如从底部车体上误抓到的短段）
    不应该和主曲线拼在同一个多项式里，否则参考行会被拉到错误位置。

    参数：
        points：跟踪点 [(x, y), ...]，顺序不限。
        gap_max：相邻点纵坐标差超过这个值就断开（像素）。
        y_ref：参考行号，长度相同的段优先取离参考行近的。
    返回：
        最长的一段，按 y 升序；没有点时返回空列表。
    """
    if not points:
        return []
    ordered = sorted(points, key=lambda p: p[1])
    segments: list[list[tuple[float, float]]] = [[ordered[0]]]
    for point in ordered[1:]:
        if point[1] - segments[-1][-1][1] > gap_max:
            segments.append([point])
        else:
            segments[-1].append(point)
    segments.sort(key=lambda seg: (-len(seg), abs(seg[0][1] - y_ref)))
    return segments[0]


def _robust_curve(
    ys: np.ndarray,
    xs: np.ndarray,
    anchor_y: int,
    roi_h: int,
    w: int,
) -> _CurveFit | None:
    """对单侧跟踪点做二次/三次鲁棒曲线拟合（迭代剔除外点）。

    参数：
        ys：跟踪点行号数组。
        xs：跟踪点横坐标数组，和 ys 等长。
        anchor_y：拟合用的锚点行号（播种行 0.90H），只影响数值稳定性；
                  最终参考行由 _find_dual_reference 自适应选择。
        roi_h：ROI 高度（行），用于归一化纵坐标。
        w：画面宽度（像素），用于把残差容差换算成像素。
    返回：
        _CurveFit；点数不足、拟合失败或残差异常时返回 None。
    """
    n = int(ys.size)
    if n < _MIN_SIDE_POINTS:
        return None
    span0 = float(ys.max() - ys.min())
    degree = 3 if (span0 >= 0.45 * roi_h and n >= 16) else 2
    degree = min(degree, n - 2)
    t = (ys - float(anchor_y)) / float(max(1, roi_h))
    keep = np.ones(n, dtype=bool)
    coef: np.ndarray | None = None
    for _ in range(4):
        if int(keep.sum()) < degree + 2:
            return None
        try:
            coef = np.polyfit(t[keep], xs[keep], degree)
        except (np.linalg.LinAlgError, ValueError, TypeError):
            return None
        if not np.all(np.isfinite(coef)):
            return None
        residual = np.abs(xs - np.polyval(coef, t))
        tol = float(
            np.clip(
                3.0 * float(np.median(residual[keep])) + 1.5,
                2.5,
                _MAX_RMS_RATIO * w * 1.5,
            )
        )
        new_keep = residual <= tol
        if int(new_keep.sum()) < degree + 2:
            break
        if bool(np.array_equal(new_keep, keep)):
            keep = new_keep
            break
        keep = new_keep
    if coef is None or int(keep.sum()) < degree + 2:
        return None
    try:
        coef = np.polyfit(t[keep], xs[keep], degree)
    except (np.linalg.LinAlgError, ValueError, TypeError):
        return None
    if not np.all(np.isfinite(coef)):
        return None
    residual = xs[keep] - np.polyval(coef, t[keep])
    rms = float(np.sqrt(float(np.mean(residual * residual)))) if residual.size else 0.0
    if not np.isfinite(rms):
        return None
    return _CurveFit(
        coef=coef,
        keep=keep,
        t=t,
        ratio=float(keep.sum()) / float(n),
        rms=rms,
        y_lo=float(ys[keep].min()),
        y_hi=float(ys[keep].max()),
    )


def _curve_points(
    fit: _CurveFit, anchor_y: int, roi_h: int, w: int
) -> tuple[tuple[float, float], ...]:
    """沿拟合曲线的可见纵向范围采样成原始帧像素点。

    采样点用于 /demo 的 canvas 画折线，y 升序，x 直接来自曲线；落在
    画面外的点会被丢掉，调用方再根据点数判断这一侧是否可信。

    参数：
        fit：单侧曲线拟合结果。
        anchor_y：拟合锚点行号（播种行 0.90H）。
        roi_h：ROI 高度（行）。
        w：画面宽度（像素）。
    返回：
        ((x, y), ...) 元组，按 y 升序，至少 20 个点（除非被画面裁掉）。
    """
    span = fit.y_hi - fit.y_lo
    count = int(np.clip(span / _OUT_POINT_STEP + 1.0, _MIN_OUT_POINTS, _MAX_OUT_POINTS))
    ys = np.linspace(fit.y_lo, fit.y_hi, count)
    xs = np.polyval(fit.coef, (ys - float(anchor_y)) / float(max(1, roi_h)))
    pts: list[tuple[float, float]] = []
    for x, y in zip(xs.tolist(), ys.tolist()):
        if np.isfinite(x) and 0.0 <= x <= w - 1.0:
            pts.append((float(x), float(y)))
    return tuple(pts)


def _side_rows(side: _SideResult, anchor_y: int, roi_h: int) -> np.ndarray:
    """返回单侧拟合内点对应的原始行号（升序）。

    参数：
        side：单侧检测结果。
        anchor_y：拟合锚点行号。
        roi_h：ROI 高度（行）。
    返回：
        升序排列的行号数组。
    """
    return side.fit.t[side.fit.keep] * float(roi_h) + float(anchor_y)


def _rows_near(rows: np.ndarray, y: float, tol: float) -> bool:
    """判断行号数组里是否有点落在 y 的 tol 范围内。

    参数：
        rows：升序行号数组。
        y：目标行号。
        tol：允许的纵向距离（像素）。
    返回：
        True 表示 y 附近有跟踪内点（不是纯外推）。
    """
    if rows.size == 0:
        return False
    idx = int(np.searchsorted(rows, y))
    if idx <= 0:
        return abs(float(rows[0]) - y) <= tol
    if idx >= rows.size:
        return abs(float(rows[-1]) - y) <= tol
    return min(abs(float(rows[idx]) - y), abs(float(rows[idx - 1]) - y)) <= tol


def _side_x_at(side: _SideResult, y: float, anchor_y: int, roi_h: int) -> float:
    """用单侧拟合曲线求某一行的横坐标。

    参数：
        side：单侧检测结果。
        y：目标行号。
        anchor_y：拟合锚点行号。
        roi_h：ROI 高度（行）。
    返回：
        该行的拟合横坐标（原始帧像素）。
    """
    return float(np.polyval(side.fit.coef, (float(y) - float(anchor_y)) / float(max(1, roi_h))))


def _ref_row_range(h: int, y0: int, y1: int) -> tuple[int, int]:
    """给出自适应参考行的搜索范围（从下往上）。

    参数：
        h：画面高度（像素）。
        y0, y1：ROI 的上下边界行号。
    返回：
        (start, stop)：start 是搜索起点（较大行号，约 0.90H），
        stop 是搜索终点（较小行号，约 0.55H）；两边都夹进 ROI。
    """
    start = int(min(max(round(h * _REF_SEARCH_TOP_RATIO), y0), y1 - 1))
    stop = int(min(max(round(h * _REF_SEARCH_BOTTOM_RATIO), y0), y1 - 1))
    if stop > start:
        stop = start
    return start, stop


def _find_dual_reference(
    left: _SideResult,
    right: _SideResult,
    anchor_y: int,
    roi_h: int,
    w: int,
    h: int,
    y0: int,
    y1: int,
    step: int,
) -> tuple[float, float, float] | None:
    """自适应搜索双边参考行，返回该行的左右 x 和宽度。

    从 0.90H 向上（行号变小）按采样步长搜索，优先 0.65~0.90H；这些行都
    不满足约束时继续退到约 0.55H。候选行必须左右两侧都有跟踪内点、
    left/right 都落在 [-0.98, 0.98]、间距落在 0.15~0.69（给严格模式
    0.70 留余量），并且两侧内点行数并集 >= 30（严格模式的 rows 下限）。
    取最靠底部（行号最大）的合格行，不做任何画面外外推。

    参数：
        left, right：左右两侧的拟合结果。
        anchor_y：拟合锚点行号。
        roi_h：ROI 高度（行）。
        w：画面宽度（像素）。
        h：画面高度（像素）。
        y0, y1：ROI 上下边界行号。
        step：采样步长（行）。
    返回：
        (左边界 x, 右边界 x, width)；找不到合格行返回 None。
    """
    start, stop = _ref_row_range(h, y0, y1)
    tol = max(2.0 * step, _REF_ROW_TOL_RATIO * h)
    rows_l = _side_rows(left, anchor_y, roi_h)
    rows_r = _side_rows(right, anchor_y, roi_h)
    # 双边必须能满足严格模式的 rows>=30；不足时让调用方退化为单边
    if int(np.union1d(rows_l, rows_r).size) < _MIN_DUAL_ROWS:
        return None
    x_min = (1.0 - _REF_X_LIMIT) * 0.5 * w
    x_max = (1.0 + _REF_X_LIMIT) * 0.5 * w
    width_max = _WIDTH_MAX_RATIO - _REF_WIDTH_MARGIN
    # 按跟踪步长搜索即可：参考行精度 2~3 像素，对 width 的影响 < 0.001W
    stride = max(1, step)
    for y in range(start, stop - 1, -stride):
        if not _rows_near(rows_l, y, tol) or not _rows_near(rows_r, y, tol):
            continue
        x_l = _side_x_at(left, y, anchor_y, roi_h)
        x_r = _side_x_at(right, y, anchor_y, roi_h)
        if not (x_min <= x_l <= x_max and x_min <= x_r <= x_max):
            continue
        width = (x_r - x_l) / float(w)
        if width < _WIDTH_MIN_RATIO or width > width_max:
            continue
        return x_l, x_r, width
    return None


def _find_single_reference(
    side: _SideResult,
    anchor_y: int,
    roi_h: int,
    w: int,
    h: int,
    y0: int,
    y1: int,
    step: int,
) -> float | None:
    """自适应搜索单边参考行，返回该行的边界 x。

    搜索顺序和双边一致：从 0.90H 往上找最靠底部、附近有跟踪内点、
    x 落在 [-0.98, 0.98] 的行。单边不计算宽度。

    参数：
        side：唯一有证据的一侧。
        anchor_y：拟合锚点行号。
        roi_h：ROI 高度（行）。
        w：画面宽度（像素）。
        h：画面高度（像素）。
        y0, y1：ROI 上下边界行号。
        step：采样步长（行）。
    返回：
        该侧参考行 x；找不到返回 None。
    """
    start, stop = _ref_row_range(h, y0, y1)
    tol = max(2.0 * step, _REF_ROW_TOL_RATIO * h)
    rows = _side_rows(side, anchor_y, roi_h)
    x_min = (1.0 - _REF_X_LIMIT) * 0.5 * w
    x_max = (1.0 + _REF_X_LIMIT) * 0.5 * w
    stride = max(1, step)
    for y in range(start, stop - 1, -stride):
        if not _rows_near(rows, y, tol):
            continue
        x = _side_x_at(side, y, anchor_y, roi_h)
        if x_min <= x <= x_max:
            return x
    return None


def _trace_upper_lookahead(
    gray: np.ndarray,
    left_pts: tuple[tuple[float, float], ...],
    right_pts: tuple[tuple[float, float], ...],
    lane_width: float | None,
    threshold: int,
) -> float | None:
    """从 ROI 顶边沿左右黑带向上轻量续追到 0.28H，提前看到 D 区急弯切向中心。

    只追到 0.28H（约车前 25cm）：既能提前感知即将到达的折弯方向，又不会看得
    太远越过当前弯顶看到下一段反向弯；只做 ~15 行一维暗带跟踪（<0.4ms），
    出口蓝垫/别车挡路时自动停步不串线。
    """
    if not left_pts and not right_pts:
        return None
    h, w = int(gray.shape[0]), int(gray.shape[1])
    if h < 40 or w < 40:
        return None
    min_bw = max(2, int(round(w * 0.008)))
    max_bw = max(10, int(round(w * 0.11)))
    max_jump = max(12.0, w * 0.085)
    step = max(3, h // 120)
    y_stop = int(round(h * 0.32))

    def _walk(pts: tuple[tuple[float, float], ...], is_left: bool) -> list[tuple[float, float]]:
        if len(pts) < 4:
            return []
        x_cur = float(pts[0][0])
        y_cur = int(round(pts[0][1]))
        if y_cur <= y_stop + step:
            return []
        ref_i = min(5, len(pts) - 1)
        x_ref, y_ref = float(pts[ref_i][0]), float(pts[ref_i][1])
        dx_dy = (x_cur - x_ref) / max(1.0, y_cur - y_ref)
        dx_dy = max(-1.5, min(1.5, dx_dy))
        out: list[tuple[float, float]] = []
        miss = 0
        for y in range(y_cur - step, y_stop - 1, -step):
            row = gray[y]
            dark = row < threshold
            if int(dark.sum()) > 0.45 * w:
                break
            padded = np.empty(w + 2, dtype=np.bool_)
            padded[0] = False
            padded[1:-1] = dark
            padded[-1] = False
            diff = np.diff(padded.astype(np.int8))
            starts = np.flatnonzero(diff == 1)
            ends = np.flatnonzero(diff == -1)
            pred = x_cur - dx_dy * step
            best: float | None = None
            best_d = max_jump
            for s, e in zip(starts, ends):
                bw = int(e - s)
                if bw < min_bw or bw > max_bw:
                    continue
                ex = float(e - 1) if is_left else float(s)
                d = abs(ex - pred)
                if d < best_d:
                    best_d = d
                    best = ex
            if best is None:
                miss += 1
                if miss >= 3:
                    break
                continue
            miss = 0
            dx_dy = max(-1.5, min(1.5, 0.5 * ((x_cur - best) / step) + 0.5 * dx_dy))
            x_cur = best
            out.append((x_cur, float(y)))
        return out

    ul = _walk(left_pts, True)
    ur = _walk(right_pts, False)
    if not ul and not ur:
        return None
    half = w * 0.5
    if len(ul) >= 3 and len(ur) >= 3:
        y_lo = max(ul[-1][1], ur[-1][1])
        y_hi = min(ul[0][1], ur[0][1])
        if y_hi > y_lo + 4.0:
            ymid = y_lo + 0.50 * (y_hi - y_lo)
            ls = [x for x, y in ul if y <= ymid] or [ul[-1][0]]
            rs = [x for x, y in ur if y <= ymid] or [ur[-1][0]]
            lx = float(np.median(ls))
            rx = float(np.median(rs))
            return float(np.clip((0.5 * (lx + rx) - half) / half, -1.0, 1.0))
    return None


def _detect_dual_lanes_in_roi(
    gray: np.ndarray,
    roi_top: float,
    roi_bottom: float,
    threshold: int,
) -> DualLane | None:
    """在指定 ROI 内跑一遍双边车道线检测（由 detect_dual_lanes 调用）。"""
    import cv2

    h, w = int(gray.shape[0]), int(gray.shape[1])
    top = min(max(float(roi_top), 0.0), 1.0)
    bottom = min(max(float(roi_bottom), 0.0), 1.0)
    y0 = int(min(max(round(h * top), 0), h - 1))
    y1 = int(min(max(round(h * bottom), 0), h))
    if y1 - y0 < 12:
        return None
    roi = gray[y0:y1]
    roi_h = y1 - y0

    # Canny 在轻微高斯后的 ROI 上做；阈值跟中位亮度走
    blurred = cv2.GaussianBlur(roi, (3, 3), 0)
    low, high = _auto_canny(blurred)
    edges = cv2.Canny(blurred, low, high)

    step = max(2, h // 240)
    ys = list(range(y0, y1, step))
    if len(ys) < 4:
        return None
    min_band_w = max(2, int(round(w * _BAND_MIN_RATIO)))
    max_band_w = max(8, int(round(w * _BAND_MAX_RATIO)))
    rel_ys = [y - y0 for y in ys]
    # 一次性向量化判断哪些行属于底部车体黑块（暗像素占比过高），比逐行 count_nonzero 快约一倍
    bumper_rows = (
        (roi[rel_ys] < threshold).sum(axis=1) > (_BUMPER_DARK_FRAC * w)
    ).tolist()
    bands_by: list[list[tuple[float, float, float]]] = [
        []
        if is_bumper
        else _row_bands(edges[ry] > 0, roi[ry], w, min_band_w, max_band_w, threshold)
        for ry, is_bumper in zip(rel_ys, bumper_rows)
    ]

    # 播种锚点取 0.90H：若底部被车头遮挡，_find_seed 会自动向上跳过车体行寻找起点
    y_anchor = int(min(max(round(h * _REF_SEARCH_TOP_RATIO), y0), y1 - 1))
    seed = _find_seed(ys, bands_by, bumper_rows, y_anchor, w, h, step)
    if seed is None:
        return None

    left_pts_raw, right_pts_raw = _track_boundaries(ys, bands_by, seed, w, roi_h, step)

    max_gap = max(3.0 * step, _SEGMENT_GAP_RATIO * h)

    def _finish_side(
        points: list[tuple[float, float]],
    ) -> _SideResult | None:
        """校验单侧跟踪点并做鲁棒拟合。

        这里只检查曲线本身是否可信（内点比例、RMS、跨度、输出点数），
        不绑定某一条参考行；参考行由后面的自适应搜索统一决定。

        参数：
            points：_track_boundaries 返回的单侧跟踪点。
        返回：
            _SideResult；点数不够或拟合不稳时返回 None。
        """
        segment = _longest_segment(points, max_gap, y_anchor)
        if len(segment) < _MIN_SIDE_POINTS:
            return None
        arr = np.asarray(segment, dtype=np.float64)
        seg_y = arr[:, 1]
        seg_x = arr[:, 0]
        fit = _robust_curve(seg_y, seg_x, y_anchor, roi_h, w)
        if fit is None:
            return None
        span = fit.y_hi - fit.y_lo
        if fit.ratio < _MIN_INLIER_RATIO:
            return None
        if fit.rms > max(2.5, _MAX_RMS_RATIO * w):
            return None
        if span < _MIN_SPAN_RATIO * roi_h:
            return None
        out_pts = _curve_points(fit, y_anchor, roi_h, w)
        if len(out_pts) < _MIN_OUT_POINTS:
            return None
        return _SideResult(fit=fit, pts=out_pts, tracked=len(segment))

    left = _finish_side(left_pts_raw)
    right = _finish_side(right_pts_raw)

    def _strength(side: _SideResult | None) -> float:
        """单侧证据强度，用于参考行间距异常时决定保留哪一侧。

        参数：
            side：单侧检测结果，可为 None。
        返回：
            强度分数；None 返回 -1，方便直接比较。
        """
        if side is None:
            return -1.0
        span = side.fit.y_hi - side.fit.y_lo
        return side.fit.ratio * min(1.0, span / max(1.0, 0.65 * roi_h)) + 0.2 * min(
            1.0, side.tracked / 60.0
        )

    def _norm(x: float) -> float:
        """把原始帧像素横坐标归一化到 [-1, 1]（0 = 画面中心）。

        参数：
            x：原始帧像素横坐标。
        返回：
            归一化横坐标，超出画面时夹到 [-1, 1]。
        """
        return float(np.clip((x - 0.5 * w) / (0.5 * w), -1.0, 1.0))

    # 先尝试双边自适应参考行：左右都有跟踪内点、left/right 在
    # [-0.98, 0.98]、间距 0.15~0.69，取最靠底部的一行；不做画面外外推。
    ref = None
    if left is not None and right is not None:
        ref = _find_dual_reference(left, right, y_anchor, roi_h, w, h, y0, y1, step)

    left_x: float | None = None
    right_x: float | None = None
    width: float | None = None
    if ref is not None:
        left_x, right_x, width = ref
    else:
        # 双边参考行找不到时保留证据更强的一侧，退化为单边
        if left is not None and right is not None:
            if _strength(left) >= _strength(right):
                right = None
            else:
                left = None
        side = left if left is not None else right
        if side is None:
            return None
        single_x = _find_single_reference(side, y_anchor, roi_h, w, h, y0, y1, step)
        if single_x is None:
            return None
        if side is left:
            left_x = single_x
        else:
            right_x = single_x

    if left_x is not None and right_x is not None:
        center = float(np.clip(0.5 * (_norm(left_x) + _norm(right_x)), -1.0, 1.0))
    else:
        center = None

    # 参与拟合的行数：左右两侧内点行号的并集
    row_ids: set[int] = set()
    for side in (left, right):
        if side is None:
            continue
        rows_y = side.fit.t * float(roi_h) + float(y_anchor)
        row_ids.update(int(round(float(v))) for v in rows_y[side.fit.keep].tolist())
    rows = len(row_ids)

    # 置信度：内点比例 + 行覆盖 + 左右连续性 + 参考行间距
    sides = [side for side in (left, right) if side is not None]
    quality = float(np.mean([side.fit.ratio for side in sides]))
    row_score = float(np.clip(rows / max(1.0, 0.70 * len(ys)), 0.0, 1.0))

    def _continuity(side: _SideResult) -> float:
        """单侧已跟踪点数 / 该纵向跨度下应有的采样点数。

        参数：
            side：单侧检测结果。
        返回：
            0~1 的连续性分数，1 表示这一侧每一行都跟住了。
        """
        expected = max(1.0, (side.fit.y_hi - side.fit.y_lo) / float(step) + 1.0)
        return float(np.clip(side.tracked / expected, 0.0, 1.0))

    continuity = float(np.mean([_continuity(side) for side in sides]))
    if width is not None:
        width_score = float(
            np.clip(
                (width - _WIDTH_MIN_RATIO) / (_WIDTH_MAX_RATIO - _WIDTH_MIN_RATIO),
                0.0,
                1.0,
            )
        )
        confidence = 0.42 * quality + 0.20 * row_score + 0.18 * continuity + 0.20 * width_score
    else:
        confidence = 0.85 * (0.55 * quality + 0.25 * row_score + 0.20 * continuity)
    confidence = float(np.clip(confidence, 0.0, 1.0))

    # 双边结果必须能过严格模式；置信度不够时宁可不出双边
    if width is not None and confidence < _MIN_DUAL_CONFIDENCE:
        return None

    l_pts = () if left is None else left.pts
    r_pts = () if right is None else right.pts
    far_look = _trace_upper_lookahead(gray, l_pts, r_pts, width, threshold)
    return DualLane(
        left=None if left_x is None else _norm(left_x),
        right=None if right_x is None else _norm(right_x),
        center=center,
        width=width,
        confidence=confidence,
        rows=int(rows),
        left_pts=l_pts,
        right_pts=r_pts,
        lookahead=far_look,
    )


def detect_dual_lanes(
    frame_bgr: np.ndarray,
    roi_top: float = 0.45,
    roi_bottom: float = 0.98,
    threshold: int = 90,
) -> DualLane | None:
    """检测画面中的左右两条黑色车道边界（D 区中期考核用）。

    先在默认 ROI（0.45H~0.98H）内自适应跳过底部车体保险杠播种、跟踪左右
    黑色带内侧沿并从 0.90H 向上寻找满足宽度的参考行；若调用方使用默认
    roi_top=0.45 且近处弯道过宽导致下半幅拿不到双边，再自动上扩到
    0.15H~0.98H 复查一次，保证近距大弯也能稳定出双边。
    """
    gray = _as_gray(frame_bgr)
    if gray is None:
        return None
    h, w = int(gray.shape[0]), int(gray.shape[1])
    if h < 16 or w < 16:
        return None

    primary = _detect_dual_lanes_in_roi(gray, roi_top, roi_bottom, threshold)
    if primary is not None and primary.left is not None and primary.right is not None:
        return primary

    # 仅在默认 roi_top=0.45 且下半幅未出双边时，上扩到 0.15H 找远处合拢段
    if abs(float(roi_top) - 0.45) < 1e-6 and float(roi_bottom) > 0.50:
        upper = _detect_dual_lanes_in_roi(gray, 0.15, roi_bottom, threshold)
        if upper is not None and upper.left is not None and upper.right is not None:
            return upper
    return primary


def draw_dual_lanes(frame_bgr: np.ndarray, lane: DualLane | None) -> np.ndarray:
    """把双边车道线结果画到画面上，返回新图，原图不动。

    左线绿色（BGR 0,255,0）、右线青色（BGR 255,255,0），底部标 L / R；
    叠加线直接按 left_pts/right_pts 的顺序连成折线，和 /demo 的 canvas 画法一致。
    lane 为 None 时原样返回一份副本。

    参数：
        frame_bgr：原始画面，BGR 或灰度图都可以。
        lane：detect_dual_lanes 的返回值，可以是 None。
    返回：
        与输入同尺寸的 BGR 新图；输入为空时返回 1x1 的黑色图。
    """
    import cv2

    if frame_bgr is None:
        return np.zeros((1, 1, 3), np.uint8)
    out = np.asarray(frame_bgr).copy()
    if out.dtype != np.uint8:
        out = np.clip(out, 0, 255).astype(np.uint8)
    if out.ndim == 2:
        out = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)
    elif out.ndim == 3 and out.shape[2] == 1:
        out = cv2.cvtColor(np.ascontiguousarray(out[:, :, 0]), cv2.COLOR_GRAY2BGR)
    elif out.ndim == 3 and out.shape[2] >= 3:
        out = np.ascontiguousarray(out[:, :, :3])
    else:
        return out
    if lane is None:
        return out

    h, w = int(out.shape[0]), int(out.shape[1])
    # 画面中线，方便目测车相对车道中心偏了多少
    cv2.line(out, (w // 2, 0), (w // 2, h - 1), (110, 110, 110), 1)

    # 左线绿色、右线青色
    sides = (
        (lane.left_pts, (0, 255, 0), "L"),
        (lane.right_pts, (255, 255, 0), "R"),
    )
    for pts, color, label in sides:
        if not pts:
            continue
        # left_pts/right_pts 已经按 y 排好序，直接连折线（和 canvas 的用法一致）
        arr = np.rint(np.asarray(pts, dtype=np.float64)).astype(np.int32)
        if arr.shape[0] < 2:
            continue
        arr[:, 0] = np.clip(arr[:, 0], 0, w - 1)
        arr[:, 1] = np.clip(arr[:, 1], 0, h - 1)
        cv2.polylines(out, [np.ascontiguousarray(arr)], False, color, 2)

        # 在折线底部写 L / R（Hershey 字体画不出中文，这里只用 ASCII）
        tail_x, tail_y = int(arr[-1, 0]), int(arr[-1, 1])
        lab_x = int(np.clip(tail_x - 22 if label == "L" else tail_x + 8, 0, max(0, w - 20)))
        lab_y = int(np.clip(tail_y - 8, 16, h - 6))
        cv2.putText(out, label, (lab_x, lab_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

    # 左上角汇总：L/R/W/C/置信度，没检测到的侧写 --
    def _fmt(value: float | None, spec: str) -> str:
        return "--" if value is None else format(value, spec)

    text = (
        f"L={_fmt(lane.left, '+.2f')} R={_fmt(lane.right, '+.2f')} "
        f"W={_fmt(lane.width, '.2f')} C={_fmt(lane.center, '+.2f')} "
        f"conf={lane.confidence:.2f} rows={lane.rows}"
    )
    cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
    cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return out


# ---------------------------------------------------------------------------
# 蓝色启停区（终点）检测（D 区结束时视觉瞄准归位用）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class FinishZone:
    """画面中蓝色启停区（300×300mm）的检测结果。

    字段说明：
        offset     蓝区质心相对画面中线的横向偏移（-1 最左 ~ +1 最右）
        top_y      蓝区远端上沿（中间 50% 宽度列的中位上沿）在全图中的纵坐标比例（0~1）
        bottom_y   蓝区近端下沿在全图中的纵坐标比例（0~1）
        area_frac  蓝区像素占检测 ROI 的面积比例（0~1）
        width_frac 蓝区外接框宽度占画面宽度的比例（0~1）
    """

    offset: float
    top_y: float
    bottom_y: float
    area_frac: float
    width_frac: float


def detect_finish_zone(
    frame_bgr: np.ndarray,
    roi_bottom: float = 0.84,
    min_area_frac: float = 0.02,
    min_width_frac: float = 0.14,
) -> FinishZone | None:
    """检测画面前方的蓝色启停区（仅在 D 区开启 lanes 时顺带运行，耗时 < 1ms）。

    参数：
        frame_bgr：输入 BGR 图像（灰度图直接返回 None）。
        roi_bottom：检测区底沿比例（默认 0.84，避开底部黑色铲子）。
        min_area_frac：最小面积占比，过滤偶发蓝点噪点。
        min_width_frac：最小宽度占比，过滤细小反光。
    返回：
        FinishZone | None：检测到符合条件的蓝色区域时返回定位详情，否则返回 None。
    """
    import cv2

    if frame_bgr is None:
        return None
    img = np.asarray(frame_bgr)
    if img.ndim != 3 or img.shape[2] < 3:
        return None
    full_h, full_w = int(img.shape[0]), int(img.shape[1])
    if full_h < 32 or full_w < 32:
        return None

    roi_h = max(16, int(round(full_h * float(np.clip(roi_bottom, 0.3, 1.0)))))
    roi = img[:roi_h, :, :3]

    # 降采样到 ~320 宽，整帧 HSV + 连通域耗时 < 1ms
    if full_w > 320:
        scale = 320.0 / float(full_w)
        sw = 320
        sh = max(16, int(round(roi_h * scale)))
        small = cv2.resize(roi, (sw, sh), interpolation=cv2.INTER_AREA)
    else:
        sw, sh = full_w, roi_h
        small = roi

    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    # 兼容不同曝光下的蓝色启停垫（实拍两套镜头 H≈97..105, S≈210..248, V≈94..193）
    mask = (
        (h_ch >= 88) & (h_ch <= 132) & (s_ch >= 95) & (v_ch >= 50)
    ).astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    n_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n_labels <= 1:
        return None

    roi_area = float(sw * sh)
    best_k = -1
    best_area = 0
    for k in range(1, n_labels):
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area > best_area:
            best_area = area
            best_k = k
    if best_k < 0:
        return None

    area_frac = float(best_area) / max(1.0, roi_area)
    bw = int(stats[best_k, cv2.CC_STAT_WIDTH])
    bh = int(stats[best_k, cv2.CC_STAT_HEIGHT])
    width_frac = float(bw) / float(sw)
    height_frac = float(bh) / float(sh)
    if area_frac < float(min_area_frac) or width_frac < float(min_width_frac) or height_frac < 0.04:
        return None

    x0 = int(stats[best_k, cv2.CC_STAT_LEFT])
    y0 = int(stats[best_k, cv2.CC_STAT_TOP])
    cx = float(centroids[best_k][0])
    offset = float(np.clip((cx - 0.5 * sw) / max(1.0, 0.5 * sw), -1.0, 1.0))

    # 取蓝区水平中段 50% 列的上沿中位数，避免车身微斜时单一高角拉偏远端距离估计
    c_start = x0 + max(0, bw // 4)
    c_end = max(c_start + 1, x0 + bw - max(0, bw // 4))
    comp_slice = labels[:, c_start:c_end] == best_k
    has_fg = np.any(comp_slice, axis=0)
    if np.any(has_fg):
        top_cols = np.argmax(comp_slice[:, has_fg], axis=0)
        top_small = float(np.median(top_cols))
    else:
        top_small = float(y0)

    # 折算回原图全高比例（0 顶边 ~ 1 底边）
    scale_y = float(roi_h) / float(sh)
    top_y = float(np.clip((top_small * scale_y) / float(full_h), 0.0, 1.0))
    bottom_y = float(np.clip(((y0 + bh) * scale_y) / float(full_h), 0.0, 1.0))
    return FinishZone(
        offset=offset,
        top_y=top_y,
        bottom_y=bottom_y,
        area_frac=area_frac,
        width_frac=width_frac,
    )

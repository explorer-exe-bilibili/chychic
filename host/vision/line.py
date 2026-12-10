"""赛道黑线检测。

策略：只看画面下半部分的 ROI，按行取暗像素加权质心，取底部三行的平均作为
横向偏差，顶部几行给出曲率提示（用于提前转向）。

比"整幅图找最大轮廓"稳，因为场地边缘、影子、其他队伍的道具不会干扰底部 ROI。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Detection:
    offset: float       # [-1, 1]，正 = 线在画面右侧
    confidence: float   # [0, 1]
    curve: float        # [-1, 1]，正 = 赛道向右弯
    rows: int           # 实际参与计算的行数


class LineDetector:
    def __init__(
        self,
        roi_top: float = 0.55,
        threshold: int = 90,
        use_adaptive: bool = True,   # 实测：真实赛道丢线率 3.8% vs 固定阈值 10.5%
        min_pixels: int = 25,
    ) -> None:
        self.roi_top = roi_top
        self.threshold = threshold
        self.use_adaptive = use_adaptive
        self.min_pixels = min_pixels

    def _mask(self, gray: np.ndarray, cv2) -> np.ndarray:
        if self.use_adaptive:
            mask = cv2.adaptiveThreshold(
                gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, 31, 10
            )
        else:
            _, mask = cv2.threshold(gray, self.threshold, 255, cv2.THRESH_BINARY_INV)
        # 去掉细小噪点
        kernel = np.ones((3, 3), np.uint8)
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    @staticmethod
    def _row_centroid(mask: np.ndarray, row: np.ndarray, min_pixels: int) -> float | None:
        idx = np.flatnonzero(row)
        if idx.size < min_pixels:
            return None
        weights = row[idx].astype(np.float32)
        return float((idx * weights).sum() / weights.sum())

    def detect(self, frame_bgr: np.ndarray) -> Detection | None:
        import cv2

        h, w = frame_bgr.shape[:2]
        y0 = int(h * self.roi_top)
        roi = frame_bgr[y0:, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        mask = self._mask(gray, cv2)

        rh = mask.shape[0]
        half = w / 2.0

        # 底部 20% 的几行 -> 当前偏差
        near_rows = range(int(rh * 0.80), rh, max(1, rh // 60))
        # 顶部 20% 的几行 -> 曲率
        far_rows = range(int(rh * 0.05), int(rh * 0.30), max(1, rh // 60))

        near = [c for r in near_rows if (c := self._row_centroid(mask, mask[r], self.min_pixels))]
        far = [c for r in far_rows if (c := self._row_centroid(mask, mask[r], self.min_pixels))]

        if not near:
            return None

        cx_near = float(np.median(near))
        offset = (cx_near - half) / half
        offset = float(np.clip(offset, -1.0, 1.0))

        curve = 0.0
        if far:
            cx_far = float(np.median(far))
            curve = float(np.clip((cx_far - cx_near) / half, -1.0, 1.0))

        pixels = int(np.count_nonzero(mask[-int(rh * 0.25):, :]))
        conf = float(np.clip(pixels / 400.0, 0.0, 1.0))

        return Detection(offset=offset, confidence=conf, curve=curve, rows=len(near))


# ---------------------------------------------------------------------------
# 双边车道线检测（D 区中期考核：识别 D 区域左右两条车道线）
# ---------------------------------------------------------------------------
#
# LineDetector 回答的是"线在画面哪儿"，只给单条线的横向偏差和曲率；
# 考核要求"实现 D 区域双边车道线的检测"，所以这里再加一套独立逻辑：
#
#   灰度 → 自适应阈值（固定阈值收口）→ 逐行找暗线段 → 按画面中线分左右
#   → 每侧用 x = a*y + b 做鲁棒直线拟合（polyfit + 迭代剔除残差外点）
#   → 在参考行（默认 0.92*H，ROI 底部附近）上取左右线的 x
#
# 只看到一侧时另一侧给 None，center/width 也给 None；两边都看不到返回 None。
# 这套逻辑和 LineDetector 完全独立，不改动它已有的行为。

# 单侧最少内点数：内点少于这个数认为证据不足，不输出该侧
_MIN_SIDE_POINTS = 10
# 双边最小间距占画面宽度的比例：更小说明是同一根粗线被左右各拟合了一次
_MIN_DUAL_GAP_RATIO = 0.15
# 拟合残差 RMS 上限占画面宽度的比例，噪声/杂物拼出来的假线在这里被拦掉
_MAX_RMS_RATIO = 0.03
# 单轮剔除内点的残差容差上限占画面宽度的比例
_MAX_TOL_RATIO = 0.05
# 内点必须覆盖的 ROI 纵向比例：只占几行的小物体不算车道线
_MIN_SPAN_RATIO = 0.25
# 参考行附近多大范围内必须有内点（占 ROI 高度比例），防止全靠外推
_NEAR_REF_RATIO = 0.12
# 内点占候选点的最低比例：多数行都对不上的拟合线不可信
_MIN_INLIER_RATIO = 0.30


@dataclass(frozen=True)
class DualLane:
    """双边车道线检测结果（detect_dual_lanes 的返回值）。

    坐标统一归一化：0 = 画面中心，-1 = 画面最左，+1 = 画面最右，分母是
    画面宽度的一半。所以 left=-0.40、right=+0.40 表示左右线各离开中心
    0.40，此时 width = 0.40（间距 / 画面宽度）。

    字段说明：
        left       参考行上左侧车道线中心的归一化 x；只看到单边时可能为 None
        right      参考行上右侧车道线中心的归一化 x；只看到单边时可能为 None
        center     (left + right) / 2；双边都有才给，否则 None
        width      参考行左右车道线间距 / 画面宽度，0~1；双边都有才给，否则 None
        confidence 综合置信度 0~1（内点比例 + 参与行数 + 左右间距加权）
        rows       参与拟合的采样行数（左右两侧内点行号的并集）
        left_pts   左侧车道线的原始帧像素坐标 (x, y)，按 y 从小到大排列；
                   至少 10 个点、覆盖远近不同的行，可以直接连成折线画到画面上
        right_pts  右侧车道线的原始帧像素坐标 (x, y)，含义同 left_pts
    """

    left: float | None
    right: float | None
    center: float | None
    width: float | None
    confidence: float
    rows: int
    left_pts: tuple[tuple[float, float], ...] = ()
    right_pts: tuple[tuple[float, float], ...] = ()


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


def _lane_mask(gray: np.ndarray, threshold: int) -> np.ndarray:
    """在 ROI 灰度图上提取"暗线"二值掩膜。

    自适应阈值负责"局部变暗"，白底黑线、灰底黑线、光照不均都能应付；
    再用固定阈值 threshold 收一次口，把浅阴影、反光压掉。如果整片 ROI
    都亮于 threshold（场地很亮、线是浅灰色），绝对阈值会把真正的线也
    滤掉，这时自动退化为纯自适应阈值。

    参数：
        gray：ROI 灰度图，uint8。
        threshold：绝对暗度门限，灰度 < threshold 视为暗像素。
    返回：
        与 gray 同尺寸的 uint8 二值掩膜，暗线为 255、背景为 0。
    """
    import cv2

    mask = cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, 31, 10
    )
    _, dark = cv2.threshold(gray, float(threshold), 255, cv2.THRESH_BINARY_INV)
    dark_ratio = float(cv2.countNonZero(dark)) / float(dark.size)
    # 画面里确实存在"暗物体"时才用绝对阈值收口，否则纯自适应更稳
    if 0.0005 <= dark_ratio <= 0.60:
        gated = cv2.bitwise_and(mask, dark)
        if int(cv2.countNonZero(gated)) >= 24:
            mask = gated
    # 只做竖直方向的开运算：车道线是竖长的，能清掉孤立噪点，
    # 又不会像 3x3 那样把远处只剩 1~2 像素宽的细线整个磨掉
    kernel = np.ones((3, 1), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def _scan_rows(
    mask: np.ndarray, y0: int, step: int, min_len: int, max_gap: int
) -> list[tuple[float, list[float]]]:
    """逐行扫描掩膜，找出每一行的暗线段中心。

    参数：
        mask：ROI 二值掩膜（暗线 255），形状 (roi_h, w)。
        y0：ROI 在原图中的起始行号，用来把行号换算回原图坐标。
        step：采样步长（行），2~4 兼顾精度和耗时。
        min_len：一段暗像素至少多宽才算候选（像素）。
        max_gap：同一段内允许的最大空隙（像素），反光把线切断时还能接起来。
    返回：
        [(y, [x1, x2, ...]), ...] 列表；y 是原图绝对行号，
        x 是这一段暗像素的中心横坐标。没有候选段的行不会出现在结果里。
    """
    rows: list[tuple[float, list[float]]] = []
    for r in range(0, mask.shape[0], step):
        idx = np.flatnonzero(mask[r])
        if idx.size < min_len:
            continue
        # 相邻暗像素间隔超过 max_gap 就断开成两段
        cuts = np.flatnonzero(np.diff(idx) > max_gap) + 1
        bounds = np.concatenate(([0], cuts, [idx.size]))
        segs: list[float] = []
        for start, end in zip(bounds[:-1], bounds[1:]):
            if int(end - start) < min_len:
                continue
            # 段中心取首尾像素的中点，粗线/细线的中心都一样稳
            segs.append(0.5 * float(idx[int(start)] + idx[int(end) - 1]))
        if segs:
            rows.append((float(y0 + r), segs))
    return rows


def _split_extremes(
    rows: list[tuple[float, list[float]]], half: float
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """按画面中线把每行的暗线段分成左右两组。

    车道边界一般在车道最外侧，所以每行左侧取最靠左的一段、右侧取最靠右
    的一段，保证每行每侧最多一个点，后面的鲁棒拟合再剔掉个把杂物。

    参数：
        rows：_scan_rows 的输出。
        half：画面中线横坐标（w / 2）。
    返回：
        (左侧点, 右侧点)，元素为 (x, y) 像素坐标。
    """
    left: list[tuple[float, float]] = []
    right: list[tuple[float, float]] = []
    for y, segs in rows:
        left_segs = [x for x in segs if x < half]
        right_segs = [x for x in segs if x >= half]
        if left_segs:
            left.append((min(left_segs), y))
        if right_segs:
            right.append((max(right_segs), y))
    return left, right


def _split_by_models(
    rows: list[tuple[float, list[float]]],
    left_fit: tuple[float, float, float, np.ndarray, float] | None,
    right_fit: tuple[float, float, float, np.ndarray, float] | None,
    w_img: int,
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """用已拟合好的两条线重新分配每行的暗线段。

    第一轮按画面中线分组，车没有停在车道正中时，同一条线可能被拆到两边。
    这里改为"离哪条拟合线近就归哪边"，离两条线都太远的当杂物丢掉。

    参数：
        rows：_scan_rows 的输出。
        left_fit, right_fit：_fit_side 的返回值，至少一个非 None。
        w_img：画面宽度（像素），用来换算距离门限。
    返回：
        (左侧点, 右侧点)，元素为 (x, y) 像素坐标。
    """
    tol = max(6.0, 0.04 * w_img)
    left: list[tuple[float, float]] = []
    right: list[tuple[float, float]] = []
    for y, segs in rows:
        pred_l = left_fit[1] * y + left_fit[2] if left_fit is not None else None
        pred_r = right_fit[1] * y + right_fit[2] if right_fit is not None else None
        for x in segs:
            dist_l = abs(x - pred_l) if pred_l is not None else float("inf")
            dist_r = abs(x - pred_r) if pred_r is not None else float("inf")
            if min(dist_l, dist_r) > tol:
                continue                      # 离两条线都远，按杂物扔掉
            if dist_l <= dist_r:
                left.append((x, y))
            else:
                right.append((x, y))
    return left, right


def _robust_fit(
    ys: np.ndarray, xs: np.ndarray, weights: np.ndarray, w_img: int
) -> tuple[float, float, np.ndarray] | None:
    """最小二乘拟合 x = a*y + b，并迭代剔除外点。

    参数：
        ys, xs：点的纵坐标和横坐标（像素），长度相同。
        weights：每个点的权重，离参考行越近权重越大。
        w_img：画面宽度（像素），用来把"残差容差"换算成像素。
    返回：
        (a, b, 内点布尔掩膜)；点数不足或拟合失败返回 None。
    """
    n = int(ys.size)
    if n < _MIN_SIDE_POINTS:
        return None
    keep = np.ones(n, dtype=bool)
    a = 0.0
    b = 0.0
    for _ in range(3):
        if int(keep.sum()) < _MIN_SIDE_POINTS:
            return None
        try:
            a, b = np.polyfit(ys[keep], xs[keep], 1, w=weights[keep])
        except (np.linalg.LinAlgError, ValueError, TypeError):
            return None
        if not (np.isfinite(a) and np.isfinite(b)):
            return None
        res = np.abs(xs - (a * ys + b))
        # 容差跟中位残差走（3 倍），并夹在 5 像素 ~ 0.05*W 之间
        tol = float(
            np.clip(3.0 * float(np.median(res[keep])) + 2.0, 5.0, _MAX_TOL_RATIO * w_img)
        )
        new_keep = res <= tol
        if int(new_keep.sum()) < _MIN_SIDE_POINTS:
            break                              # 这一轮剔得太狠，沿用上一轮结果
        if bool(np.array_equal(new_keep, keep)):
            keep = new_keep
            break
        keep = new_keep
    if int(keep.sum()) < _MIN_SIDE_POINTS:
        return None
    try:
        a, b = np.polyfit(ys[keep], xs[keep], 1, w=weights[keep])
    except (np.linalg.LinAlgError, ValueError, TypeError):
        return None
    if not (np.isfinite(a) and np.isfinite(b)):
        return None
    return float(a), float(b), keep


def _fit_side(
    points: list[tuple[float, float]],
    w_img: int,
    y_ref: float,
    y_lo: int,
    y_hi: int,
) -> tuple[float, float, float, np.ndarray, float] | None:
    """对单侧候选点做鲁棒直线拟合，并算出参考行上的横坐标。

    参数：
        points：该侧候选点 [(x, y), ...]，像素坐标。
        w_img：画面宽度（像素），用于把各个门限换算成像素。
        y_ref：参考行（绝对行号），最后要在这里取车道线的 x。
        y_lo, y_hi：ROI 的上下边界（绝对行号），离参考行越近的点权重越大。
    返回：
        (x_ref, a, b, 内点数组, 内点比例)；证据不足返回 None。
    """
    if not points or len(points) < _MIN_SIDE_POINTS:
        return None
    arr = np.asarray(points, dtype=np.float64)
    ys = arr[:, 1]
    xs = arr[:, 0]
    roi_h = max(1.0, float(y_hi - y_lo))
    # 越靠近参考行（ROI 底部）权重越大：参考行就在下面，近处看得最清楚
    weights = 0.35 + 0.65 * np.clip((ys - float(y_lo)) / roi_h, 0.0, 1.0)
    fit = _robust_fit(ys, xs, weights, w_img)
    if fit is None:
        return None
    a, b, keep = fit
    inl = arr[keep]
    n_in = int(inl.shape[0])
    if n_in < _MIN_SIDE_POINTS:
        return None
    ratio = n_in / float(arr.shape[0])
    if ratio < _MIN_INLIER_RATIO:
        return None
    res = np.abs(xs[keep] - (a * ys[keep] + b))
    rms = float(np.sqrt(float(np.mean(res * res)))) if res.size else 0.0
    if not np.isfinite(rms) or rms > max(6.0, _MAX_RMS_RATIO * w_img):
        return None
    # 内点要覆盖足够长的纵向范围，否则可能是把一个小物体当成了线
    span = float(inl[:, 1].max() - inl[:, 1].min())
    if span < _MIN_SPAN_RATIO * roi_h:
        return None
    x_ref = float(a * float(y_ref) + b)
    if not np.isfinite(x_ref):
        return None
    # 外推到参考行不能离已有内点太远，否则就是在瞎猜
    reach = 0.15 * w_img
    if x_ref < float(inl[:, 0].min()) - reach or x_ref > float(inl[:, 0].max()) + reach:
        return None
    # 参考行附近必须有内点：只有远处点、靠外推得到的 x 不可信
    near_win = max(6.0, _NEAR_REF_RATIO * roi_h)
    near = int(np.count_nonzero(np.abs(inl[:, 1] - float(y_ref)) <= near_win))
    if near < 3:
        return None
    return x_ref, a, b, inl, float(ratio)


def _points_tuple(arr: np.ndarray) -> tuple[tuple[float, float], ...]:
    """把内点数组 (x, y) 转成按 y 排好序的不可变元组，便于调试和绘制。

    参数：
        arr：形状 (n, 2) 的像素点数组，列顺序是 (x, y)。
    返回：
        ((x, y), ...) 元组，按 y 从小到大排列。
    """
    if arr is None or arr.size == 0:
        return ()
    order = np.argsort(arr[:, 1], kind="stable")
    rows = arr[order]
    return tuple((float(x), float(y)) for x, y in rows.tolist())


def detect_dual_lanes(
    frame_bgr: np.ndarray,
    roi_top: float = 0.45,
    roi_bottom: float = 0.98,
    threshold: int = 90,
) -> DualLane | None:
    """检测画面中的左右两条车道线（D 区中期考核用）。

    做法：取 ROI（默认画面下半部分，避开顶部背景和底部车体）→ 自适应阈值
    得到暗线掩膜 → 逐行取暗线段并按画面中线分左右（左取最左、右取最右）
    → 每侧用 x = a*y + b 做鲁棒直线拟合（polyfit + 迭代剔除外点）
    → 在参考行（默认 0.92*H）上取左右车道线的横坐标并归一化。

    参数：
        frame_bgr：输入画面，BGR 或灰度图都可以，uint8 最常见。
        roi_top：ROI 上边界，占画面高度的比例，0~1，默认 0.45。
        roi_bottom：ROI 下边界，占画面高度的比例，0~1，默认 0.98。
        threshold：绝对暗度门限，灰度 < threshold 视为暗线，默认 90；
                   用来压掉浅阴影，场地整体偏亮时自动退化为纯自适应阈值。
    返回：
        DualLane；两边都没找到返回 None。只找到一侧时，那一侧有值，
        另一侧和 center/width 为 None（页面显示"单边"）。
        不管双边还是单边，left_pts/right_pts 都给原始帧像素坐标、按 y 有序，
        每侧至少 10 个点，覆盖远近不同的行，可以直接当折线画。
    """
    gray = _as_gray(frame_bgr)
    if gray is None:
        return None
    h, w = int(gray.shape[0]), int(gray.shape[1])
    if h < 16 or w < 16:
        return None

    # ROI：比例夹到 0~1，再换算成行号
    top = min(max(float(roi_top), 0.0), 1.0)
    bottom = min(max(float(roi_bottom), 0.0), 1.0)
    y0 = int(min(max(round(h * top), 0), h - 1))
    y1 = int(min(max(round(h * bottom), 0), h))
    if y1 - y0 < 12:
        return None

    mask = _lane_mask(gray[y0:y1, :], threshold)
    if int(np.count_nonzero(mask)) < 24:
        return None

    # 逐行找暗线段。步长按高度取 2~4 行，步长越小越准、越费时
    step = max(2, h // 240)
    min_len = max(2, int(round(w * 0.003)))     # 1280 宽约 4 像素，远处细线也够
    max_gap = max(4, w // 160)                  # 同一段内允许的小空隙
    half = w / 2.0
    rows = _scan_rows(mask, y0, step, min_len, max_gap)

    left_cand, right_cand = _split_extremes(rows, half)
    if not left_cand and not right_cand:
        return None

    # 参考行：ROI 底部附近，默认 0.92*H，再夹进 ROI 里
    y_ref = int(min(max(round(h * 0.92), y0), y1 - 1))

    left_fit = _fit_side(left_cand, w, y_ref, y0, y1)
    right_fit = _fit_side(right_cand, w, y_ref, y0, y1)

    # 两边都拟合出来时，按"离哪条线近"再分一次，修正车不在车道正中时的拆分
    if left_fit is not None and right_fit is not None:
        left_pts2, right_pts2 = _split_by_models(rows, left_fit, right_fit, w)
        left_fit2 = _fit_side(left_pts2, w, y_ref, y0, y1)
        right_fit2 = _fit_side(right_pts2, w, y_ref, y0, y1)
        if left_fit2 is not None:
            left_fit = left_fit2
        if right_fit2 is not None:
            right_fit = right_fit2

    x_left = left_fit[0] if left_fit is not None else None
    x_right = right_fit[0] if right_fit is not None else None

    # 间距太小说明是一根粗线被左右各拟合了一次，只保留证据更强的一侧
    if x_left is not None and x_right is not None:
        if abs(x_right - x_left) < _MIN_DUAL_GAP_RATIO * w:
            score_left = left_fit[3].shape[0] * left_fit[4]
            score_right = right_fit[3].shape[0] * right_fit[4]
            if score_left >= score_right:
                x_right = None
                right_fit = None
            else:
                x_left = None
                left_fit = None

    if x_left is None and x_right is None:
        return None

    # 归一化：0 = 画面中心，±1 = 画面左右边缘
    def _norm(x: float) -> float:
        return float(np.clip((x - half) / half, -1.0, 1.0))

    left_norm = _norm(x_left) if x_left is not None else None
    right_norm = _norm(x_right) if x_right is not None else None
    if left_norm is not None and right_norm is not None:
        center = float(np.clip(0.5 * (left_norm + right_norm), -1.0, 1.0))
        width = float(np.clip(abs(x_right - x_left) / float(w), 0.0, 1.0))
    else:
        center = None
        width = None

    # 参与拟合的行数：左右内点的行号并集
    row_ids: set[int] = set()
    for fit in (left_fit, right_fit):
        if fit is not None:
            row_ids.update(int(y) for y in fit[3][:, 1].tolist())
    n_rows = len(row_ids)

    # 置信度：内点比例 + 行数 + 左右间距（单边整体降权）
    ratios = [fit[4] for fit in (left_fit, right_fit) if fit is not None]
    quality = float(sum(ratios)) / float(len(ratios))
    row_score = min(1.0, n_rows / 60.0)
    if width is not None:
        width_score = float(np.clip((width - _MIN_DUAL_GAP_RATIO) / 0.45, 0.0, 1.0))
        confidence = 0.55 * quality + 0.30 * width_score + 0.15 * row_score
    else:
        confidence = 0.75 * (0.70 * quality + 0.30 * row_score)
    confidence = float(np.clip(confidence, 0.0, 1.0))

    return DualLane(
        left=left_norm,
        right=right_norm,
        center=center,
        width=width,
        confidence=confidence,
        rows=int(n_rows),
        # 内点原样给出去：原始帧像素坐标、按 y 有序；只检到单边时也保留该侧的点
        left_pts=_points_tuple(left_fit[3] if left_fit is not None else None),
        right_pts=_points_tuple(right_fit[3] if right_fit is not None else None),
    )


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

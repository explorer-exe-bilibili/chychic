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

    return DualLane(
        left=None if left_x is None else _norm(left_x),
        right=None if right_x is None else _norm(right_x),
        center=center,
        width=width,
        confidence=confidence,
        rows=int(rows),
        left_pts=() if left is None else left.pts,
        right_pts=() if right is None else right.pts,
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

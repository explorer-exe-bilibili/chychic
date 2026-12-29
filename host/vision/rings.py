"""C 区圆环靶标检测：白纸数字锚点 + 连续环带验证 + 模板认号 + 三点几何。

实物规格
    物料盘上横排三个印刷靶标，中心间距 150mm、外圈直径 95mm（半径 47.5mm），
    每个靶标由 6~8 道黑色同心环（略波浪、含虚线）组成，中心印大号无衬线
    黑字 1 / 2 / 3，印在白色亚光纸面上。相机约 30~45 度俯角，透视和倾斜明显，
    且 1~2 个靶标可能被绿色/深蓝/浅蓝圆柱物料挡住。

核心设计
    1. 白纸数字锚点（_find_digits）
       - 多尺度 CLAHE + 自适应阈值 + 连通域提取候选；
       - 利用输入 BGR 的色度过滤“彩色物料顶孔/阴影”：白纸外围低饱和度
         （chroma <= 50），绿/蓝/浅蓝物料顶孔外围高饱和度（chroma >= 75），
         源头杜绝把物料孔当成圆环中心。
       - 保留等比例紧裁后的 24×24 二值字形，供后续模板认号。

    2. 连续环带径向验证（_ring_evidence）
       - 从候选中心沿 40 个方向径向采样，找比邻域暗且向外能亮回纸面的暗谷；
       - 每条射线按相邻暗谷间距聚类，只取**最内侧的连续环带簇**——把靶标外侧
         的水磨石地面斑点、黑底盘边缘彻底切掉，不再拉爆 gap_cv 或污染外半径；
       - 只在环带簇内统计环数、外半径、间距规则度、暗谷深度和纸面占比；
       - 附加象限覆盖（quads）与对径成对检查（opp_pairs），排除落在靶标外侧
         只能单侧扫到几道弧线的偏心假点。

    3. 旋转/透视鲁棒的模板认号（_DigitClassifier）
       - 预生成 1/2/3 多角度（-24°~+24°）、多横向压缩比（0.70~1.50）的
         24×24 零均值归一化模板，单次矩阵乘（<0.03ms）得出三个号码相似度；
       - 双环部分可见时结合间距比（相邻 gap≈1 vs 隔环 gap≈2）与左右两字
         相似度做联合最优配对；单环可见时按最高相似度与次高间隔确认编号。

    4. 三点几何、时序平滑与环组回退
       - 完整三环（1/2/3）：三点共线 + 等间距 + 同高度 + 至少一环通过径向验证，
         做 EMA 平滑与短时保持（hold_seconds）；
       - 无数字/极模糊场景：回退到低分辨率梯度投票 + 同一套连续环带验证。

依赖
    只用 numpy + OpenCV。
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import cv2
import numpy as np

#: 三个放置点的编号（正对托盘时从左到右）。
RING_NUMBERS: tuple[int, ...] = (1, 2, 3)

#: 相邻两个靶标中心的实际间距（毫米）。
RING_SPACING_MM: float = 150.0

#: 靶标外圈的印刷半径（毫米）：外径 95mm。
RING_OUTER_RADIUS_MM: float = 47.5

#: 像素半径 / 像素中心距（47.5 / 150 = 0.31667）。
RING_RADIUS_PER_SPACING: float = RING_OUTER_RADIUS_MM / RING_SPACING_MM

# ------------------------------------------------------------------ 内部常量
#: 回退投票峰值抑制窗口（短边 210 工作分辨率下）。
_VOTE_NMS: int = 13

#: 估白纸外围亮度/色度时，数字框向外扩的比例（相对数字高）。
_DIGIT_SURROUND_PAD: float = 0.25

#: 数字连通域几何过滤范围（相对工作图比例）。
_DIGIT_AREA_FRAC: tuple[float, float] = (0.00012, 0.02)
_DIGIT_HEIGHT_FRAC: tuple[float, float] = (0.018, 0.16)
_DIGIT_WIDTH_FRAC: tuple[float, float] = (0.006, 0.08)
_DIGIT_ASPECT: tuple[float, float] = (0.55, 4.5)
_DIGIT_FILL: tuple[float, float] = (0.20, 0.85)
_DIGIT_SOLIDITY_MIN: float = 0.35
_DIGIT_PAPER_MIN: float = 110.0
_DIGIT_CENTER_FILL_MIN: float = 0.05

#: 白纸外围色度上限（BGR 通道极差 max-min 及相对亮度比）。
#: 实拍白纸 chroma 8~22、比值 <0.15；绿/深蓝/浅蓝物料 chroma 70~200。
_DIGIT_MAX_CHROMA: float = 52.0
_DIGIT_MAX_CHROMA_RATIO: float = 0.34

#: 数字锚点允许的“外圈半径 / 数字高度”（规则约 1.48，斜视压扁可到 2.1）。
_DIGIT_RADIUS_PER_HEIGHT: tuple[float, float] = (0.85, 2.75)
#: 数字路径径向采样最远半径（数字高的倍数）。
_DIGIT_RMAX_PER_HEIGHT: float = 3.40

#: 部分环（无三点间距兜底）必须满足的环带质量门槛。
_PARTIAL_MIN_DIRS: int = 8
_PARTIAL_MIN_QUADS: int = 3
_PARTIAL_MIN_OPP_PAIRS: int = 2
_PARTIAL_MIN_DEPTH: float = 20.0
_PARTIAL_MIN_PAPER_RATIO: float = 0.50

#: 模板认号门槛（归一化相关系数及领先次高分的间隔）。
_TMPL_SIZE: int = 24
_SINGLE_MIN_SIM: float = 0.58
_SINGLE_MIN_MARGIN: float = 0.05
_SINGLE_MIN_DIGIT_SCORE: float = 0.50
_PAIR_MIN_MEAN_SIM: float = 0.58
_PAIR_MIN_EACH_SIM: float = 0.45
_PAIR_MIN_MARGIN: float = 0.04

#: 回退路径额外验证门槛。
_FALLBACK_MAX_RADIUS_FRAC: float = 0.18
_FALLBACK_MIN_DEPTH: float = 18.0
_FALLBACK_MIN_PAPER_RATIO: float = 0.50
_FALLBACK_MIN_DIRS: int = 8
_FALLBACK_MIN_QUADS: int = 3
_FALLBACK_MIN_OPP_PAIRS: int = 3

#: 单条射线上超过该数量暗谷通常是高频纯噪声而非印刷环带。
_RING_RAW_MAX_VALLEYS: int = 22

#: 数字第二遍放大扫描的工作短边上限。
_DIGIT_SECOND_SHORT_CAP: int = 1080


# ==================================================================== 数据结构
@dataclass(frozen=True)
class Ring:
    """一个放置点。长度单位是像素（原始画面，不是缩放后的）。

    字段
    ----
    number : 环内印的编号；0 = 未确认编号
    cx, cy : 靶标中心在原始画面的像素坐标
    radius : 外圈半径（像素）
    circles: 径向剖面上测到的环线条数（暗谷数）
    score  : 置信度 0~1
    """

    number: int
    cx: float
    cy: float
    radius: float
    circles: int
    score: float

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、0 正中、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        """一行调试文字（标签只用 ASCII）。"""
        tag = f"#{self.number}" if self.number else "#?"
        return (
            f"{tag} off={self.offset(frame_width):+.2f} "
            f"r={self.radius:.0f} 环数={self.circles} 置信={self.score:.2f}"
        )


@dataclass(frozen=True)
class _Digit:
    """白纸数字锚点候选（坐标已换回原始分辨率）。"""

    cx: float
    cy: float
    w: float
    h: float
    area: int
    contrast: float
    score: float
    aspect: float
    side_ratio: float
    chroma: float
    sims: tuple[float, float, float]  # 与 1 / 2 / 3 模板的归一化相关系数


@dataclass(frozen=True)
class _Evidence:
    """一次多方向连续环带径向验证的结果。"""

    good_dirs: int
    quads: int
    opp_pairs: int
    valleys: float
    radius: float
    strength: float
    contrast: float
    depth_median: float
    paper_ratio: float


@dataclass(frozen=True)
class _RingCand:
    """回退路径的环候选。"""

    cx: float
    cy: float
    radius: float
    circles: int
    score: float
    good_dirs: int
    quads: int
    opp_pairs: int
    depth_median: float
    paper_ratio: float


# ==================================================================== 模板认号
def _normalize_glyph(mask: np.ndarray, size: int = _TMPL_SIZE) -> np.ndarray | None:
    """把二值字形等比例紧裁到 size×size 居中画布并轻微平滑。"""
    ys, xs = np.nonzero(mask)
    if xs.size == 0:
        return None
    crop = mask[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1].astype(np.float32)
    if crop.max() > 1.0:
        crop *= 1.0 / 255.0
    ch, cw = crop.shape
    scale = (size - 4.0) / max(float(ch), float(cw), 1.0)
    nw = max(1, int(round(cw * scale)))
    nh = max(1, int(round(ch * scale)))
    interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR
    resized = cv2.resize(crop, (nw, nh), interpolation=interp)
    canvas = np.zeros((size, size), np.float32)
    y0 = (size - nh) // 2
    x0 = (size - nw) // 2
    canvas[y0 : y0 + nh, x0 : x0 + nw] = resized
    return cv2.GaussianBlur(canvas, (3, 3), 0.7)


def _build_digit_template_bank(size: int = _TMPL_SIZE) -> tuple[np.ndarray, np.ndarray]:
    """预生成无衬线 1 / 2 / 3 的多角度、多透视宽高比模板库。

    返回
    ----
    (labels, matrix)：labels 形状 (K,) 取值 1/2/3；matrix 形状 (size*size, K)，
    每列已做零均值单位 L2 归一化，匹配时一次矩阵乘即得全部相似度。
    """

    def render(num: int, variant: int) -> np.ndarray:
        canvas = np.zeros((64, 64), np.uint8)
        if num == 1:
            if variant == 0:
                # 竖直无衬线 1（带左上斜钩，无宽底脚）
                cv2.line(canvas, (34, 10), (34, 54), 255, 6, cv2.LINE_AA)
                cv2.line(canvas, (34, 11), (24, 19), 255, 5, cv2.LINE_AA)
            else:
                # 略向右斜的无衬线 1
                cv2.line(canvas, (36, 10), (30, 54), 255, 6, cv2.LINE_AA)
                cv2.line(canvas, (36, 11), (25, 19), 255, 5, cv2.LINE_AA)
        elif num == 2:
            cv2.ellipse(canvas, (32, 22), (14, 12), 0, 195, 385, 255, 6, cv2.LINE_AA)
            cv2.line(canvas, (45, 25), (18, 52), 255, 6, cv2.LINE_AA)
            cv2.line(canvas, (17, 52), (47, 52), 255, 6, cv2.LINE_AA)
        else:
            cv2.ellipse(canvas, (31, 21), (13, 11), 0, 210, 445, 255, 6, cv2.LINE_AA)
            cv2.ellipse(canvas, (31, 43), (14, 12), 0, -85, 155, 255, 6, cv2.LINE_AA)
        return canvas

    labels_list: list[int] = []
    vectors: list[np.ndarray] = []
    for num in RING_NUMBERS:
        variants = (0, 1) if num == 1 else (0,)
        for variant in variants:
            base = render(num, variant)
            for sx in (0.70, 0.95, 1.25, 1.50):
                sw = max(8, int(round(64 * sx)))
                scaled = cv2.resize(base, (sw, 64), interpolation=cv2.INTER_LINEAR)
                padded = np.zeros((64, 64), np.uint8)
                dst_x = max(0, (64 - sw) // 2)
                src_x = max(0, (sw - 64) // 2)
                copy_w = min(64, sw)
                padded[:, dst_x : dst_x + copy_w] = scaled[:, src_x : src_x + copy_w]
                for angle in (-24, -16, -8, 0, 8, 16, 24):
                    rot_m = cv2.getRotationMatrix2D((32.0, 32.0), float(angle), 1.0)
                    rot = cv2.warpAffine(padded, rot_m, (64, 64))
                    glyph = _normalize_glyph((rot > 64).astype(np.uint8), size)
                    if glyph is None:
                        continue
                    vec = glyph.reshape(-1)
                    vec = vec - float(vec.mean())
                    norm = float(np.linalg.norm(vec))
                    if norm > 1e-6:
                        labels_list.append(num)
                        vectors.append(vec / norm)
    return np.asarray(labels_list, np.int32), np.stack(vectors, axis=1).astype(np.float32)


_TMPL_LABELS, _TMPL_MATRIX = _build_digit_template_bank(_TMPL_SIZE)
_TMPL_MASK_1 = _TMPL_LABELS == 1
_TMPL_MASK_2 = _TMPL_LABELS == 2
_TMPL_MASK_3 = _TMPL_LABELS == 3


def _digit_template_sims(mask: np.ndarray) -> tuple[float, float, float]:
    """计算二值连通域掩膜与 1 / 2 / 3 模板的最大归一化相关系数。"""
    glyph = _normalize_glyph(mask, _TMPL_SIZE)
    if glyph is None:
        return (0.0, 0.0, 0.0)
    vec = glyph.reshape(-1)
    vec = vec - float(vec.mean())
    norm = float(np.linalg.norm(vec))
    if norm < 1e-6:
        return (0.0, 0.0, 0.0)
    sims = (vec / norm) @ _TMPL_MATRIX
    return (
        float(sims[_TMPL_MASK_1].max()),
        float(sims[_TMPL_MASK_2].max()),
        float(sims[_TMPL_MASK_3].max()),
    )


# ==================================================================== 检测器
class RingDetector:
    """白纸数字锚点 + 连续环带验证 + 模板认号 + 三点几何的圆环检测器。"""

    def __init__(
        self,
        target_short: int = 210,
        downscale: float | None = None,
        edge_percentile: float = 92.0,
        vote_step: int = 4,
        peak_ratio: float = 0.30,
        min_alternations: int = 4,
        min_contrast: float = 6.0,
        max_candidates: int = 4,
        interval: int = 1,
        max_radius_frac: float = 0.45,
        digit_short_min: int = 480,
        digit_short_max: int = 960,
        digit_clahe_clip: float = 2.0,
        digit_thresh_c: float = 7.0,
        digit_min_contrast: float = 40.0,
        digit_top_k: int = 12,
        ring_dirs: int = 40,
        ring_valley_depth: float = 9.0,
        ring_min_valleys: int = 3,
        ring_min_dirs: int = 4,
        ring_max_valleys: int = 12,
        ring_max_radius_frac: float = 0.30,
        ring_max_gap_cv: float = 0.65,
        ring_min_inner_frac: float = 0.18,
        ring_search_frac: float = 0.35,
        fallback_candidates: int = 16,
        smooth_alpha: float = 0.40,
        hold_seconds: float = 0.25,
        max_partial: int = 2,
        no_digits: bool = False,
        fallback_interval: int = 2,
    ) -> None:
        self.target_short = int(target_short)
        self.downscale = None if downscale is None else float(downscale)
        self.edge_percentile = float(edge_percentile)
        self.vote_step = max(1, int(vote_step))
        self.peak_ratio = float(peak_ratio)
        self.min_alternations = int(min_alternations)
        self.min_contrast = float(min_contrast)
        self.max_candidates = int(max_candidates)
        self.interval = max(1, int(interval))
        self.max_radius_frac = float(max_radius_frac)

        self.digit_short_min = max(120, int(digit_short_min))
        self.digit_short_max = max(self.digit_short_min + 40, int(digit_short_max))
        self.digit_clahe_clip = float(digit_clahe_clip)
        self.digit_thresh_c = float(digit_thresh_c)
        self.digit_min_contrast = float(digit_min_contrast)
        self.digit_top_k = max(3, int(digit_top_k))

        self.ring_dirs = max(12, int(ring_dirs))
        self.ring_valley_depth = max(1.0, float(ring_valley_depth))
        self.ring_min_valleys = max(2, int(ring_min_valleys))
        self.ring_min_dirs = max(2, int(ring_min_dirs))
        self.ring_max_valleys = max(3, int(ring_max_valleys))
        self.ring_max_radius_frac = float(ring_max_radius_frac)
        self.ring_max_gap_cv = float(ring_max_gap_cv)
        self.ring_min_inner_frac = float(ring_min_inner_frac)
        self.ring_search_frac = float(ring_search_frac)
        self.fallback_candidates = max(3, int(fallback_candidates))

        self.smooth_alpha = float(smooth_alpha)
        self.hold_seconds = max(0.0, float(hold_seconds))
        self.max_partial = max(0, int(max_partial))
        self.no_digits = bool(no_digits)
        # 梯度投票回退节流间隔：默认每 2 帧跑一次回退（第 1 帧必跑，兼容单帧离线测试），
        # 连续寻环且画面无环时省掉一半回退算力。
        self.fallback_interval = max(1, int(fallback_interval))

        self._clahe = cv2.createCLAHE(
            clipLimit=self.digit_clahe_clip, tileGridSize=(8, 8)
        )
        self._calls = 0
        self._last: list[Ring] = []
        self._last_triple: list[Ring] = []
        self._triple_time = 0.0
        self._ema: dict[int, tuple[float, float, float]] = {}
        self._ds = 1.0
        self.last_debug: dict = {}

    # ---------------------------------------------------------------- 对外接口
    def detect(self, frame_bgr: np.ndarray) -> list[Ring]:
        """检测当前帧里的 C 区圆环靶标，按 cx 从左到右返回 0~3 个 Ring。"""
        if frame_bgr is None or getattr(frame_bgr, "size", 0) == 0:
            return []
        self._calls += 1
        if self._calls % self.interval != 0:
            return self._last
        rings = self._detect_once(frame_bgr)
        self._last = rings
        return rings

    @staticmethod
    def find(rings: list[Ring], number: int) -> Ring | None:
        """按编号找 Ring；找不到返回 None。number=0 表示未编号目标。"""
        for ring in rings:
            if ring.number == number:
                return ring
        return None

    # ---------------------------------------------------------------- 检测主线
    def _detect_once(self, frame_bgr: np.ndarray) -> list[Ring]:
        t_start = time.monotonic()
        height, width = frame_bgr.shape[:2]
        self.last_debug = {
            "mode": "none",
            "frame": (int(width), int(height)),
            "timings": {},
            "digit_candidates": [],
            "digit_triple": None,
            "digit_rings": [],
            "ring_candidates": [],
            "grouping": {},
            "held": False,
            "rings": [],
        }
        debug = self.last_debug
        rings = self._detect_pipeline(frame_bgr, debug)
        debug["rings"] = [_ring_dict(ring) for ring in rings]
        debug["timings"]["total"] = (time.monotonic() - t_start) * 1000.0
        return rings

    def _detect_pipeline(self, frame_bgr: np.ndarray, debug: dict) -> list[Ring]:
        t0 = time.monotonic()
        gray = _to_gray(frame_bgr)
        bgr = frame_bgr[:, :, :3] if (frame_bgr.ndim == 3 and frame_bgr.shape[2] >= 3) else None
        height, width = gray.shape[:2]
        short = float(min(height, width))
        debug["timings"]["gray"] = (time.monotonic() - t0) * 1000.0

        # ---- 1. 白纸数字锚点 ----
        if self.no_digits:
            digits: list[_Digit] = []
            debug["timings"]["digit_scan"] = 0.0
        else:
            digits = self._find_digits(gray, bgr, debug)
        now = time.monotonic()

        # ---- 2. 完整三环（三点共线 + 至少一环通过连续环带验证） ----
        triple = self._pick_digit_triple(digits)
        if triple is not None:
            points, triple_score = triple
            spacing = _spacing_of(points)
            expected_radius = spacing * RING_RADIUS_PER_SPACING
            r_max = min(self.ring_search_frac * short, expected_radius * 1.9)
            t1 = time.monotonic()
            rings: list[Ring] = []
            verified_count = 0
            for number, digit in zip(RING_NUMBERS, points):
                ring = self._digit_ring(
                    gray, digit, number, expected_radius, r_max
                )
                if ring is not None:
                    if ring.circles > 0:
                        verified_count += 1
                    rings.append(ring)
                    debug["digit_rings"].append(_digit_ring_dict(ring, digit))
            debug["timings"]["verify"] = (time.monotonic() - t1) * 1000.0
            if len(rings) == 3 and verified_count >= 1:
                smoothed = self._smooth_triple(rings, spacing, now)
                debug["mode"] = "digit_triple"
                debug["held"] = False
                debug["digit_triple"] = [
                    {"cx": float(p.cx), "cy": float(p.cy), "h": float(p.h)}
                    for p in points
                ]
                debug["grouping"] = {
                    "source": "digit",
                    "spacing": float(spacing),
                    "expected_radius": float(expected_radius),
                    "triple_score": float(triple_score),
                    "verified_count": int(verified_count),
                }
                return smoothed
            debug["digit_rings"] = []

        # ---- 3. 上一帧完整三环的短时保持 ----
        if self._last_triple and not self.no_digits:
            age = now - self._triple_time
            if age <= self.hold_seconds:
                debug["mode"] = "held"
                debug["held"] = True
                debug["grouping"] = {"source": "hold", "age_s": float(age)}
                return list(self._last_triple)
            self._last_triple = []
            self._ema = {}

        # ---- 4. 部分可见数字锚点（验证全部前 top_k 候选后再去重与编组） ----
        t2 = time.monotonic()
        verified_partials: list[tuple[Ring, _Digit, _Evidence]] = []
        for digit in digits[: self.digit_top_k]:
            result = self._digit_ring_with_evidence(
                gray, digit, 0, None, self.ring_search_frac * short
            )
            if result is not None:
                ring, ev = result
                verified_partials.append((ring, digit, ev))
                debug["digit_rings"].append(_digit_ring_dict(ring, digit))
        debug["timings"]["verify"] = (time.monotonic() - t2) * 1000.0

        # 按环带证据与数字得分联合排序并做中心距 NMS，避免同一靶标碎片占位
        verified_partials.sort(
            key=lambda item: -(item[2].good_dirs * 2.0 + item[0].score * 20.0)
        )
        deduped: list[tuple[Ring, _Digit, _Evidence]] = []
        for item in verified_partials:
            ring = item[0]
            if any(
                float(np.hypot(ring.cx - other[0].cx, ring.cy - other[0].cy))
                <= 0.85 * max(ring.radius, other[0].radius)
                for other in deduped
            ):
                continue
            deduped.append(item)

        # 若有 >=2 个通过环带验证的候选，优先挑几何最一致的一对并联合认号
        if len(deduped) >= 2 and self.max_partial >= 2:
            pair_result = self._select_and_number_pair(deduped, debug)
            if pair_result is not None:
                rings_out, numbered = pair_result
                if numbered:
                    rings_out.sort(key=lambda r: r.cx)
                    # 若已可靠认出 #1 和 #3（例如 #2 的数字被场地拼接黑缝连到圆环而漏检），
                    # 在两环中点做无色度/无遮挡的径向环带验证，真环未被物料挡住时补全 #2。
                    if (
                        len(rings_out) == 2
                        and rings_out[0].number == 1
                        and rings_out[1].number == 3
                    ):
                        mid_ring = self._recover_middle_ring(
                            gray, bgr, rings_out[0], rings_out[1], short
                        )
                        if mid_ring is not None:
                            triple_rings = [rings_out[0], mid_ring, rings_out[1]]
                            spacing = _spacing_of(triple_rings)
                            smoothed = self._smooth_triple(triple_rings, spacing, now)
                            debug["mode"] = "digit_pair_mid"
                            debug["held"] = False
                            debug["timings"]["fallback"] = 0.0
                            debug["grouping"] = {
                                "source": "digit_pair_mid",
                                "spacing": float(spacing),
                                "count": 3,
                            }
                            return smoothed
                    debug["mode"] = "digit_pair"
                    debug["timings"]["fallback"] = 0.0
                    return rings_out
                # 两环都通过了真环验证但认不出号码：让回退尝试凑三环，失败则返回这两环
                t3 = time.monotonic()
                fallback = self._fallback_rings(gray, debug)
                debug["timings"]["fallback"] = (time.monotonic() - t3) * 1000.0
                if fallback:
                    return fallback
                rings_out.sort(key=lambda r: r.cx)
                debug["mode"] = "digit_partial"
                debug["grouping"] = {"source": "digit_partial", "count": len(rings_out)}
                return rings_out

        # 单环（或两环几何不一致时取证据最强的一环）：用模板认号
        if deduped and self.max_partial >= 1:
            best_ring, best_digit, _ = deduped[0]
            numbered_ring = self._number_single_digit(best_ring, best_digit)
            if numbered_ring.number:
                debug["timings"]["fallback"] = 0.0
                debug["mode"] = "digit_single"
                debug["grouping"] = {
                    "source": "digit_single",
                    "count": 1,
                    "number": int(numbered_ring.number),
                    "sims": [round(s, 3) for s in best_digit.sims],
                }
                return [numbered_ring]

        # ---- 5. 环组回退（数字全被遮挡或远景无字时；连续空帧按 fallback_interval 隔帧节流） ----
        run_fallback = (
            self.fallback_interval <= 1
            or self._calls <= 1
            or (self._calls % self.fallback_interval == 1)
        )
        if run_fallback:
            t3 = time.monotonic()
            fallback = self._fallback_rings(gray, debug)
            debug["timings"]["fallback"] = (time.monotonic() - t3) * 1000.0
            if fallback:
                return fallback
        else:
            debug["timings"]["fallback"] = 0.0
        if deduped and self.max_partial >= 1:
            ring = deduped[0][0]
            debug["mode"] = "digit_partial"
            debug["grouping"] = {"source": "digit_partial", "count": 1}
            return [ring]
        return []

    # ---------------------------------------------------------------- 数字路径
    def _digit_work_image(
        self, gray: np.ndarray, target_short: int | None = None
    ) -> tuple[np.ndarray, float]:
        short = float(min(gray.shape[:2]))
        if short <= 1.0:
            return gray, 1.0
        if target_short is None:
            target = short
            if short < self.digit_short_min:
                target = self.digit_short_min
            elif short > self.digit_short_max:
                target = self.digit_short_max
        else:
            target = max(80, int(target_short))
        scale = float(target) / short
        if abs(scale - 1.0) < 1e-3:
            return gray, 1.0
        interp = cv2.INTER_LINEAR if scale > 1.0 else cv2.INTER_AREA
        work = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=interp)
        return work, scale

    @staticmethod
    def _digit_block_size(height: int, width: int) -> int:
        block = int(round(min(height, width) * 0.045))
        block = max(21, min(41, block))
        return block | 1

    def _find_digits(
        self, gray: np.ndarray, bgr: np.ndarray | None, debug: dict
    ) -> list[_Digit]:
        t0 = time.monotonic()
        work, scale = self._digit_work_image(gray)
        digits = self._scan_digits(work, bgr, scale)
        primary_short = int(min(work.shape[:2]))
        scanned = [primary_short]
        short_side = float(min(gray.shape[:2]))

        # 720p 原图上已找到大号清晰数字（h>=42）时，相邻真数字同样清晰，无需白跑一遍 1080p 放大扫描
        want_second = (
            len(digits) == 1
            and primary_short <= 720
            and (primary_short < 600 or digits[0].h < 42.0)
        )
        if not want_second and len(digits) == 0 and short_side < 480.0:
            want_second = True
        if want_second:
            second_short = min(
                _DIGIT_SECOND_SHORT_CAP,
                max(primary_short + 80, int(round(primary_short * 1.5))),
            )
            if second_short >= primary_short * 1.15:
                work2, scale2 = self._digit_work_image(gray, second_short)
                if work2 is not gray:
                    more = self._scan_digits(work2, bgr, scale2)
                    if more:
                        digits = self._merge_digits(digits + more)
                    scanned.append(int(min(work2.shape[:2])))

        debug["digit_scales"] = scanned
        debug["digit_candidates"] = [
            {
                "cx": float(d.cx),
                "cy": float(d.cy),
                "w": float(d.w),
                "h": float(d.h),
                "contrast": float(d.contrast),
                "score": float(d.score),
                "aspect": float(d.aspect),
                "side_ratio": float(d.side_ratio),
                "chroma": float(d.chroma),
                "sims": [round(s, 3) for s in d.sims],
            }
            for d in digits[:20]
        ]
        debug["timings"]["digit_scan"] = (time.monotonic() - t0) * 1000.0
        return digits

    def _scan_digits(
        self, work: np.ndarray, bgr: np.ndarray | None, scale: float
    ) -> list[_Digit]:
        height, width = work.shape[:2]
        if min(height, width) < 80:
            return []
        enhanced = self._clahe.apply(work)
        blur = cv2.GaussianBlur(enhanced, (3, 3), 0)
        block = self._digit_block_size(height, width)
        raw_binary = cv2.adaptiveThreshold(
            blur,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV,
            block,
            self.digit_thresh_c,
        )
        closed_binary = cv2.morphologyEx(
            raw_binary,
            cv2.MORPH_CLOSE,
            np.asarray([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8),
        )
        digits = self._extract_digits_from_binary(work, bgr, closed_binary, scale)
        # 场地拼接黑缝穿过数字（如 C 区 2 号环）时，MORPH_CLOSE 容易把数字与接缝/圆环
        # 粘成一个大连通域而漏检。仅当闭运算已找到 1~2 个候选但未凑齐三点时，用未闭运算
        # 的 raw_binary 补扫一次，零噪声开销且不损失远距弱笔画召回。
        if 1 <= len(digits) <= 4 and self._pick_digit_triple(digits) is None:
            raw_digits = self._extract_digits_from_binary(work, bgr, raw_binary, scale)
            if raw_digits:
                digits = self._merge_digits(digits + raw_digits)
        return digits

    def _extract_digits_from_binary(
        self,
        work: np.ndarray,
        bgr: np.ndarray | None,
        binary: np.ndarray,
        scale: float,
    ) -> list[_Digit]:
        """从二值连通域提取白纸低色度数字锚点。

        参数：
            work：缩放后的灰度工作图。
            bgr：原分辨率 BGR 彩图（可为 None）。
            binary：前景为 255 的二值图。
            scale：work 相对原图的缩放比例。
        返回：
            list[_Digit]：按置信度降序排列的数字候选列表。
        """
        height, width = work.shape[:2]
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            binary, connectivity=8
        )
        full_area = float(height * width)
        digits: list[_Digit] = []
        for label in range(1, count):
            x0 = int(stats[label, cv2.CC_STAT_LEFT])
            y0 = int(stats[label, cv2.CC_STAT_TOP])
            bw = int(stats[label, cv2.CC_STAT_WIDTH])
            bh = int(stats[label, cv2.CC_STAT_HEIGHT])
            area = int(stats[label, cv2.CC_STAT_AREA])

            if not _in_range(area / full_area, _DIGIT_AREA_FRAC):
                continue
            if not _in_range(bh / float(height), _DIGIT_HEIGHT_FRAC):
                continue
            if not _in_range(bw / float(width), _DIGIT_WIDTH_FRAC):
                continue
            aspect = bh / float(max(bw, 1))
            if not _in_range(aspect, _DIGIT_ASPECT):
                continue
            fill = area / float(max(bw * bh, 1))
            if not _in_range(fill, _DIGIT_FILL):
                continue
            if x0 <= 1 or y0 <= 1 or x0 + bw >= width - 1 or y0 + bh >= height - 1:
                continue
            cx_frac = (x0 + bw * 0.5) / float(width)
            cy_frac = (y0 + bh * 0.5) / float(height)
            if not (0.03 <= cx_frac <= 0.97 and 0.04 <= cy_frac <= 0.94):
                continue

            mask = (labels[y0 : y0 + bh, x0 : x0 + bw] == label).astype(np.uint8)
            points = cv2.findNonZero(mask)
            if points is None:
                continue
            hull = cv2.convexHull(points)
            solidity = area / max(float(cv2.contourArea(hull)), 1.0)
            if solidity < _DIGIT_SOLIDITY_MIN:
                continue

            cx0 = int(round(bw * 0.40))
            cx1 = max(cx0 + 1, int(round(bw * 0.60)))
            cy0 = int(round(bh * 0.40))
            cy1 = max(cy0 + 1, int(round(bh * 0.60)))
            center_fill = float(mask[cy0:cy1, cx0:cx1].mean())
            if center_fill < _DIGIT_CENTER_FILL_MIN:
                if not (aspect >= 1.35 and fill >= 0.30):
                    continue

            inner = work[y0 : y0 + bh, x0 : x0 + bw]
            inner_values = inner[mask.astype(bool)]
            if inner_values.size == 0:
                continue
            inner_median = float(np.median(inner_values))
            pad = max(2, int(round(_DIGIT_SURROUND_PAD * bh)))
            surround = _surround_median(work, x0, y0, x0 + bw, y0 + bh, pad)
            if surround is None or surround < _DIGIT_PAPER_MIN:
                continue
            contrast = surround - inner_median
            if contrast < self.digit_min_contrast:
                continue

            # 白纸低色度检查（按需只算当前候选外围，零整图开销）：直接剔除绿/蓝/浅蓝物料顶孔
            surround_chroma = 0.0
            if bgr is not None:
                inv = 1.0 / scale
                ch = _surround_chroma_median(
                    bgr,
                    int(round(x0 * inv)),
                    int(round(y0 * inv)),
                    int(round((x0 + bw) * inv)),
                    int(round((y0 + bh) * inv)),
                    max(2, int(round(pad * inv))),
                )
                if ch is not None:
                    surround_chroma = ch
                    if (
                        surround_chroma > _DIGIT_MAX_CHROMA
                        or surround_chroma / max(surround, 1.0) > _DIGIT_MAX_CHROMA_RATIO
                    ):
                        continue

            half = bw // 2
            left_ink = float(mask[:, :half].mean()) if half > 0 else 0.0
            right_ink = float(mask[:, half:].mean()) if bw - half > 0 else 0.0
            side_ratio = left_ink / max(right_ink, 1e-3)
            sims = _digit_template_sims(mask)

            solid_score = float(np.clip((solidity - 0.5) / 0.4, 0.0, 1.0))
            fill_score = float(np.clip(1.0 - abs(fill - 0.45) / 0.35, 0.0, 1.0))
            contrast_score = float(np.clip(contrast / 75.0, 0.0, 1.0))
            score = 0.60 * contrast_score + 0.20 * solid_score + 0.20 * fill_score
            digits.append(
                _Digit(
                    cx=(x0 + bw * 0.5) / scale,
                    cy=(y0 + bh * 0.5) / scale,
                    w=bw / scale,
                    h=bh / scale,
                    area=int(round(area / (scale * scale))),
                    contrast=contrast,
                    score=score,
                    aspect=float(aspect),
                    side_ratio=float(side_ratio),
                    chroma=float(surround_chroma),
                    sims=sims,
                )
            )

        digits.sort(key=lambda d: -d.score)
        return digits

    @staticmethod
    def _merge_digits(digits: list[_Digit]) -> list[_Digit]:
        ordered = sorted(digits, key=lambda d: -d.score)
        kept: list[_Digit] = []
        for digit in ordered:
            duplicate = False
            for other in kept:
                limit = 0.55 * max(4.0, min(float(digit.h), float(other.h)))
                if float(np.hypot(digit.cx - other.cx, digit.cy - other.cy)) <= limit:
                    duplicate = True
                    break
            if not duplicate:
                kept.append(digit)
        kept.sort(key=lambda d: -d.score)
        return kept

    def _pick_digit_triple(
        self, digits: list[_Digit]
    ) -> tuple[list[_Digit], float] | None:
        if len(digits) < 3:
            return None
        pool = sorted(digits, key=lambda d: -d.score)[: self.digit_top_k]
        best: list[_Digit] | None = None
        best_score = -1.0
        count = len(pool)
        for a in range(count - 2):
            for b in range(a + 1, count - 1):
                for c in range(b + 1, count):
                    points = sorted((pool[a], pool[b], pool[c]), key=lambda d: d.cx)
                    score = self._score_digit_triple(points[0], points[1], points[2])
                    if score is not None and score > best_score:
                        best_score = score
                        best = points
        if best is None:
            return None
        return best, best_score

    @staticmethod
    def _score_digit_triple(p1: _Digit, p2: _Digit, p3: _Digit) -> float | None:
        d1 = float(np.hypot(p2.cx - p1.cx, p2.cy - p1.cy))
        d2 = float(np.hypot(p3.cx - p2.cx, p3.cy - p2.cy))
        if d1 < 1.0 or d2 < 1.0 or p3.cx - p1.cx < 1e-3:
            return None
        spacing = 0.5 * (d1 + d2)
        heights = (float(p1.h), float(p2.h), float(p3.h))
        median_height = float(np.median(heights))
        if median_height < 3.0:
            return None
        if max(heights) / min(heights) > 1.8:
            return None
        if max(d1, d2) / min(d1, d2) > 2.0:
            return None
        ratio = spacing / median_height
        if ratio < 1.2 or ratio > 9.0:
            return None
        line_y = p1.cy + (p3.cy - p1.cy) * (p2.cx - p1.cx) / (p3.cx - p1.cx)
        residual = abs(p2.cy - line_y)
        tolerance = max(0.35 * median_height, 0.08 * spacing)
        if residual > tolerance:
            return None
        collinear = 1.0 - residual / tolerance
        balance = min(d1, d2) / max(d1, d2)
        uniform = min(heights) / max(heights)
        contrast = (
            sum(min(1.0, max(0.0, d.contrast / 75.0)) for d in (p1, p2, p3)) / 3.0
        )
        return 0.40 * collinear + 0.25 * balance + 0.15 * uniform + 0.20 * contrast

    # ---------------------------------------------------------------- 认号逻辑
    @staticmethod
    def _classify_digit(digit: _Digit) -> tuple[int, float, float]:
        """用模板相似度判别单个数字，返回 (编号 0/1/2/3, 最高相似度, 领先间隔)。"""
        ranked = sorted(
            ((1, digit.sims[0]), (2, digit.sims[1]), (3, digit.sims[2])),
            key=lambda kv: -kv[1],
        )
        best_num, best_sim = ranked[0]
        margin = best_sim - ranked[1][1]
        if best_sim >= _SINGLE_MIN_SIM and margin >= _SINGLE_MIN_MARGIN:
            return best_num, best_sim, margin
        return 0, best_sim, margin

    def _select_and_number_pair(
        self,
        deduped: list[tuple[Ring, _Digit, _Evidence]],
        debug: dict,
    ) -> tuple[list[Ring], bool] | None:
        """从已验证的部分环里挑出几何一致的最佳一对，并用间距+模板联合认号。"""
        best_pair: tuple[tuple[Ring, _Digit, _Evidence], tuple[Ring, _Digit, _Evidence]] | None = None
        best_pair_score = -1.0
        count = min(len(deduped), 6)
        for i in range(count - 1):
            for j in range(i + 1, count):
                r1, r2 = deduped[i][0], deduped[j][0]
                if not self._pair_consistent(r1, r2, 4.10):
                    continue
                pair_score = (
                    deduped[i][2].good_dirs
                    + deduped[j][2].good_dirs
                    + 10.0 * (r1.score + r2.score)
                )
                if pair_score > best_pair_score:
                    best_pair_score = pair_score
                    if r1.cx <= r2.cx:
                        best_pair = (deduped[i], deduped[j])
                    else:
                        best_pair = (deduped[j], deduped[i])
        if best_pair is None:
            return None

        (left_ring, left_digit, _), (right_ring, right_digit, _) = best_pair
        spacing = float(
            np.hypot(right_ring.cx - left_ring.cx, right_ring.cy - left_ring.cy)
        )
        mean_radius = 0.5 * (float(left_ring.radius) + float(right_ring.radius))
        expected_spacing = mean_radius / RING_RADIUS_PER_SPACING
        gap = spacing / max(expected_spacing, 1e-6)

        # 三种合法从左到右组合：(1,2) 相邻、(2,3) 相邻、(1,3) 隔一个
        candidates: list[tuple[float, tuple[int, int], float]] = []
        if gap >= 1.48:
            # 隔一个：只可能是 (1, 3)
            s_l, s_r = left_digit.sims[0], right_digit.sims[2]
            if (
                min(s_l, s_r) >= _PAIR_MIN_EACH_SIM
                and 0.5 * (s_l + s_r) >= _PAIR_MIN_MEAN_SIM
            ):
                # 同时确认没有明显更像别的数字（防止非无衬线字体/杂块硬配）
                l_best = max(left_digit.sims)
                r_best = max(right_digit.sims)
                if (l_best - s_l <= 0.12) and (r_best - s_r <= 0.12):
                    candidates.append((0.5 * (s_l + s_r), (1, 3), min(s_l, s_r)))
        if gap <= 1.62:
            for pair_nums in ((1, 2), (2, 3)):
                s_l = left_digit.sims[pair_nums[0] - 1]
                s_r = right_digit.sims[pair_nums[1] - 1]
                if (
                    min(s_l, s_r) >= _PAIR_MIN_EACH_SIM
                    and 0.5 * (s_l + s_r) >= _PAIR_MIN_MEAN_SIM
                ):
                    candidates.append((0.5 * (s_l + s_r), pair_nums, min(s_l, s_r)))

        candidates.sort(key=lambda item: -item[0])
        chosen: tuple[int, int] | None = None
        if len(candidates) == 1:
            chosen = candidates[0][1]
        elif len(candidates) >= 2:
            if candidates[0][0] - candidates[1][0] >= _PAIR_MIN_MARGIN:
                chosen = candidates[0][1]

        debug["grouping"] = {
            "source": "digit_pair" if chosen is not None else "digit_pair_raw",
            "gap": float(gap),
            "left_sims": [round(s, 3) for s in left_digit.sims],
            "right_sims": [round(s, 3) for s in right_digit.sims],
        }
        if chosen is None:
            return [left_ring, right_ring], False

        numbered = [
            Ring(
                number=int(chosen[0]),
                cx=float(left_ring.cx),
                cy=float(left_ring.cy),
                radius=float(left_ring.radius),
                circles=int(left_ring.circles),
                score=float(left_ring.score),
            ),
            Ring(
                number=int(chosen[1]),
                cx=float(right_ring.cx),
                cy=float(right_ring.cy),
                radius=float(right_ring.radius),
                circles=int(right_ring.circles),
                score=float(right_ring.score),
            ),
        ]
        debug["grouping"]["numbers"] = [int(chosen[0]), int(chosen[1])]
        debug["grouping"]["count"] = 2
        return numbered, True

    def _number_single_digit(self, ring: Ring, digit: _Digit) -> Ring:
        if digit.score < _SINGLE_MIN_DIGIT_SCORE:
            return ring
        number, _, _ = self._classify_digit(digit)
        if not number:
            return ring
        return Ring(
            number=int(number),
            cx=float(ring.cx),
            cy=float(ring.cy),
            radius=float(ring.radius),
            circles=int(ring.circles),
            score=float(ring.score),
        )

    def _recover_middle_ring(
        self,
        gray: np.ndarray,
        bgr: np.ndarray | None,
        ring_one: Ring,
        ring_three: Ring,
        short: float,
    ) -> Ring | None:
        """已知可靠 #1/#3 时，在中点用低色度+白纸占比+径向同心环验证补全 #2。

        适用场景：场地拼接黑缝穿过 #2 数字导致连通域与圆环粘连而漏检数字，但同心圆环
        本身完整且未被物料遮挡。若 #2 上放有绿/深蓝/浅蓝圆柱物料或被黑布遮挡，会被
        中心色度检查和白纸亮度占比检查拦截，不会误报。

        参数：
            gray：原分辨率灰度图。
            bgr：原分辨率 BGR 彩图（可为 None）。
            ring_one：已验证的 1 号环。
            ring_three：已验证的 3 号环。
            short：画面短边像素数。
        返回：
            Ring | None：验证通过时返回补全的 2 号环，否则返回 None。
        """
        # mx / my：#1 与 #3 连线的几何中点（预期 #2 圆心）
        mx = 0.5 * (float(ring_one.cx) + float(ring_three.cx))
        my = 0.5 * (float(ring_one.cy) + float(ring_three.cy))
        spacing = 0.5 * float(
            np.hypot(ring_three.cx - ring_one.cx, ring_three.cy - ring_one.cy)
        )
        expected_radius = spacing * RING_RADIUS_PER_SPACING
        if expected_radius < 6.0:
            return None

        # 先做低开销中心圆盘遮挡检查（<0.1ms）：绿/蓝物料会触发高色度，黑布遮挡会触发
        # 低白纸占比，直接拦截，避免对被物料遮挡的 2 号环白跑径向搜索。
        height, width = gray.shape[:2]
        core_r = max(4, int(round(0.45 * expected_radius)))
        mx0 = max(0, int(round(mx)) - core_r)
        mx1 = min(width, int(round(mx)) + core_r + 1)
        my0 = max(0, int(round(my)) - core_r)
        my1 = min(height, int(round(my)) + core_r + 1)
        gray_mid = gray[my0:my1, mx0:mx1]
        if gray_mid.size < 16 or float(np.mean(gray_mid >= _DIGIT_PAPER_MIN)) < 0.45:
            return None
        if bgr is not None:
            bgr_mid = bgr[my0:my1, mx0:mx1]
            chroma_mid = (
                np.max(bgr_mid, axis=2).astype(np.int16)
                - np.min(bgr_mid, axis=2).astype(np.int16)
            )
            if (
                float(np.median(chroma_mid)) > 28.0
                or float(np.percentile(chroma_mid, 90.0)) > 45.0
            ):
                return None

        r_min = max(4.0, 0.28 * expected_radius)
        r_max = min(self.ring_search_frac * short, 1.65 * expected_radius)
        cx, cy, ev = self._locate_rings(
            gray,
            mx,
            my,
            r_min,
            r_max,
            half=max(4.0, 0.15 * expected_radius),
            force=True,
        )
        if ev is None:
            return None
        if (
            ev.good_dirs < max(12, _PARTIAL_MIN_DIRS)
            or ev.quads < _PARTIAL_MIN_QUADS
            or ev.opp_pairs < 4
            or ev.depth_median < _PARTIAL_MIN_DEPTH
            or ev.paper_ratio < _PARTIAL_MIN_PAPER_RATIO
            or ev.contrast < self.min_contrast
        ):
            return None
        if not (0.55 * expected_radius <= ev.radius <= 1.35 * expected_radius):
            return None
        if float(np.hypot(cx - mx, cy - my)) > 0.35 * expected_radius:
            return None

        # 对细化后的圆心再复核一次中心遮挡，防止搜索偏移后落到物料边缘
        x0 = max(0, int(round(cx)) - core_r)
        x1 = min(width, int(round(cx)) + core_r + 1)
        y0 = max(0, int(round(cy)) - core_r)
        y1 = min(height, int(round(cy)) + core_r + 1)
        gray_patch = gray[y0:y1, x0:x1]
        if gray_patch.size < 16 or float(np.mean(gray_patch >= _DIGIT_PAPER_MIN)) < 0.45:
            return None
        if bgr is not None:
            bgr_patch = bgr[y0:y1, x0:x1]
            chroma = (
                np.max(bgr_patch, axis=2).astype(np.int16)
                - np.min(bgr_patch, axis=2).astype(np.int16)
            )
            if float(np.median(chroma)) > 28.0 or float(np.percentile(chroma, 90.0)) > 45.0:
                return None

        radius = float(ev.radius)
        if not (0.65 * expected_radius <= radius <= 1.25 * expected_radius):
            radius = float(expected_radius)
        score = min(float(ring_one.score), float(ring_three.score))
        return Ring(
            number=2,
            cx=float(cx),
            cy=float(cy),
            radius=radius,
            circles=max(1, int(round(ev.valleys))),
            score=score,
        )

    # ---------------------------------------------------------------- 数字 -> 环
    def _digit_ring(
        self,
        gray: np.ndarray,
        digit: _Digit,
        number: int,
        expected_radius: float | None,
        r_max: float,
    ) -> Ring | None:
        result = self._digit_ring_with_evidence(
            gray, digit, number, expected_radius, r_max
        )
        return None if result is None else result[0]

    def _digit_ring_with_evidence(
        self,
        gray: np.ndarray,
        digit: _Digit,
        number: int,
        expected_radius: float | None,
        r_max: float,
    ) -> tuple[Ring, _Evidence] | None:
        r_min = 0.55 * float(np.hypot(digit.w, digit.h)) + 2.0
        size_cap = max(24.0, _DIGIT_RMAX_PER_HEIGHT * digit.h, 2.2 * digit.w)
        r_max = min(float(r_max), size_cap)
        _, _, evidence = self._locate_rings(
            gray,
            digit.cx,
            digit.cy,
            r_min,
            r_max,
            half=0.15 * digit.w,
        )
        verified = (
            evidence is not None
            and evidence.good_dirs >= self.ring_min_dirs
            and evidence.radius > 0.0
            and evidence.contrast >= self.min_contrast
        )
        if not verified:
            if expected_radius is None:
                return None
            dummy = _Evidence(0, 0, 0, 0.0, float(expected_radius), 0.0, 0.0, 0.0, 0.0)
            return (
                Ring(
                    number=int(number),
                    cx=float(digit.cx),
                    cy=float(digit.cy),
                    radius=float(expected_radius),
                    circles=0,
                    score=float(digit.score),
                ),
                dummy,
            )

        assert evidence is not None
        radius = float(evidence.radius)
        if expected_radius is not None and not (
            0.60 * expected_radius <= radius <= 1.25 * expected_radius
        ):
            radius = float(expected_radius)
        circles = max(1, int(round(evidence.valleys)))

        if expected_radius is None:
            if not (
                _DIGIT_RADIUS_PER_HEIGHT[0] * digit.h
                <= radius
                <= _DIGIT_RADIUS_PER_HEIGHT[1] * digit.h
            ):
                return None
            if (
                evidence.good_dirs < _PARTIAL_MIN_DIRS
                or evidence.quads < _PARTIAL_MIN_QUADS
                or evidence.opp_pairs < _PARTIAL_MIN_OPP_PAIRS
                or evidence.depth_median < _PARTIAL_MIN_DEPTH
                or evidence.paper_ratio < _PARTIAL_MIN_PAPER_RATIO
            ):
                return None

        return (
            Ring(
                number=int(number),
                cx=float(digit.cx),
                cy=float(digit.cy),
                radius=radius,
                circles=int(circles),
                score=float(digit.score),
            ),
            evidence,
        )

    def _smooth_triple(
        self, rings: list[Ring], spacing: float, now: float
    ) -> list[Ring]:
        alpha = float(np.clip(self.smooth_alpha, 0.05, 0.95))
        smoothed: list[Ring] = []
        for ring in rings:
            previous = self._ema.get(ring.number)
            if previous is not None:
                # 仅在静止微抖（<=10px 或 0.25 半径）时做 EMA 平滑；
                # 车身转动/前进引起较大位移时立刻跟上，防止控制闭环因相位滞后过冲打摆。
                jump = max(10.0, 0.25 * float(ring.radius))
                distance = float(np.hypot(ring.cx - previous[0], ring.cy - previous[1]))
                if distance <= jump:
                    cx = alpha * ring.cx + (1.0 - alpha) * previous[0]
                    cy = alpha * ring.cy + (1.0 - alpha) * previous[1]
                    radius = alpha * ring.radius + (1.0 - alpha) * previous[2]
                    ring = Ring(
                        number=ring.number,
                        cx=float(cx),
                        cy=float(cy),
                        radius=float(radius),
                        circles=ring.circles,
                        score=ring.score,
                    )
            self._ema[ring.number] = (
                float(ring.cx),
                float(ring.cy),
                float(ring.radius),
            )
            smoothed.append(ring)
        self._last_triple = list(smoothed)
        self._triple_time = now
        return smoothed

    # ---------------------------------------------------------------- 连续环带证据
    def _ring_evidence(
        self, gray: np.ndarray, cx: float, cy: float, r_min: float, r_max: float
    ) -> _Evidence | None:
        """沿 40 个方向提取最内侧的连续同心环带，统计环数、半径、规则度与对称性。"""
        directions = self.ring_dirs
        if r_max <= r_min + 8.0:
            return None
        radii = np.arange(float(r_min), float(r_max), 1.0, dtype=np.float32)
        if radii.size < 12:
            return None
        angles = np.linspace(0.0, 2.0 * np.pi, directions, endpoint=False)
        cos = np.cos(angles)[:, None].astype(np.float32)
        sin = np.sin(angles)[:, None].astype(np.float32)
        xs = cx + cos * radii[None, :]
        ys = cy + sin * radii[None, :]

        height, width = gray.shape[:2]
        inside = (xs >= 0.0) & (xs < width) & (ys >= 0.0) & (ys < height)
        prefix = np.minimum.accumulate(inside.astype(np.uint8), axis=1).sum(axis=1)
        if np.count_nonzero(prefix >= 12) < 2:
            return None

        map_x = np.clip(xs, 0.0, width - 1.0)
        map_y = np.clip(ys, 0.0, height - 1.0)
        profile = cv2.remap(
            gray,
            map_x,
            map_y,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        ).astype(np.float32)
        profile = cv2.GaussianBlur(profile, (3, 1), 0)

        neighborhood = cv2.dilate(profile, np.ones((1, 5), np.uint8))
        depth = neighborhood - profile
        left = np.concatenate((profile[:, :1], profile[:, :-1]), axis=1)
        right = np.concatenate((profile[:, 1:], profile[:, -1:]), axis=1)
        is_min = (profile <= left) & (profile < right)
        future = np.maximum.reduce(
            [np.roll(profile, -shift, axis=1) for shift in range(2, 7)]
        )
        future[:, -6:] = -1e9
        recovers = future >= profile + 0.45 * depth
        index_ok = np.arange(radii.size, dtype=np.int32)[None, :] < prefix[:, None]
        strong = is_min & (depth >= self.ring_valley_depth) & recovers & index_ok
        strong[:, 0] = False
        strong[:, -1] = False

        # 先做整图级高频噪声快速拒判：纯白噪声每条射线都有 35~45 个谷，直接退出
        min_v = self.ring_min_valleys
        max_v = self.ring_max_valleys
        raw_counts = strong.sum(axis=1)
        raw_good = raw_counts >= min_v
        if not raw_good.any():
            return None
        if float(np.median(raw_counts[raw_good])) > _RING_RAW_MAX_VALLEYS:
            return None

        # 每条射线提取最内侧的连续环带簇，剔除外侧地面斑点/盘边杂波
        ray_count = np.zeros(directions, dtype=np.int32)
        ray_outer = np.full(directions, np.nan, dtype=np.float32)
        ray_inner = np.full(directions, np.nan, dtype=np.float32)
        gap_cvs: list[float] = []
        depths_list: list[float] = []
        stds_list: list[float] = []
        band_pixels: list[np.ndarray] = []
        strength = 0.0

        for d in np.nonzero(raw_good)[0]:
            if raw_counts[d] > _RING_RAW_MAX_VALLEYS + 6:
                continue
            pos = np.nonzero(strong[d])[0]
            r_vals = radii[pos]
            chosen = _extract_inner_ring_run(r_vals, min_v)
            if chosen is None:
                continue
            run_len = chosen.stop - chosen.start
            if run_len > max_v:
                continue
            c_pos = pos[chosen]
            c_r = radii[c_pos]
            gaps = np.diff(c_r).astype(np.float32)
            mean_gap = float(gaps.mean())
            if mean_gap <= 1e-6:
                continue
            ray_count[d] = run_len
            ray_inner[d] = float(c_r[0])
            ray_outer[d] = float(c_r[-1])
            gap_cvs.append(float(gaps.std() / mean_gap))
            c_depths = depth[d, c_pos]
            depths_list.append(float(np.median(c_depths)))
            strength += float(c_depths.sum())
            end_idx = min(int(prefix[d]), int(c_pos[-1]) + 5)
            seg = profile[d, :end_idx]
            if seg.size >= 6:
                stds_list.append(float(seg.std()))
                band_pixels.append(seg)

        good = ray_count >= min_v
        good_dirs = int(good.sum())
        if good_dirs < 2 or not gap_cvs:
            return None

        valleys = float(np.median(ray_count[good]))
        if valleys > max_v:
            return None

        outer_good = ray_outer[good]
        median_outer = float(np.median(outer_good))
        if median_outer > 0.0:
            keep = (outer_good > 0.55 * median_outer) & (outer_good < 1.6 * median_outer)
            if np.count_nonzero(keep) >= 3:
                median_outer = float(np.median(outer_good[keep]))
        if median_outer <= 0.0 or median_outer > self.ring_max_radius_frac * min(height, width):
            return None

        if float(np.median(gap_cvs)) > self.ring_max_gap_cv:
            return None
        if float(np.median(ray_inner[good])) < self.ring_min_inner_frac * median_outer:
            return None

        # 象限覆盖 + 对径成对数（排除单侧扫到弧线的偏心假点）
        good_indices = np.nonzero(good)[0]
        quads = len({int(idx * 4 // directions) for idx in good_indices})
        half = directions // 2
        opp_pairs = 0
        for idx in range(half):
            if good[idx] and good[idx + half]:
                ratio = float(ray_outer[idx]) / max(float(ray_outer[idx + half]), 1e-3)
                if 0.45 <= ratio <= 2.2:
                    opp_pairs += 1

        contrast = float(np.median(stds_list)) if stds_list else 0.0
        depth_median = float(np.median(depths_list)) if depths_list else 0.0
        if band_pixels:
            valid = np.concatenate(band_pixels)
            paper_ratio = float(np.median(valid)) / max(
                float(np.percentile(valid, 85.0)), 1.0
            )
        else:
            paper_ratio = 0.0

        return _Evidence(
            good_dirs=good_dirs,
            quads=quads,
            opp_pairs=opp_pairs,
            valleys=valleys,
            radius=median_outer,
            strength=strength,
            contrast=contrast,
            depth_median=depth_median,
            paper_ratio=paper_ratio,
        )

    def _locate_rings(
        self,
        gray: np.ndarray,
        cx: float,
        cy: float,
        r_min: float,
        r_max: float,
        half: float,
        force: bool = False,
    ) -> tuple[float, float, _Evidence | None]:
        evidence = self._ring_evidence(gray, cx, cy, r_min, r_max)
        if (
            not force
            and evidence is not None
            and evidence.good_dirs >= self.ring_min_dirs
        ):
            return float(cx), float(cy), evidence
        best_x, best_y = float(cx), float(cy)
        best_evidence = evidence
        best_rank = self._evidence_rank(evidence) if evidence is not None else -1.0
        step = max(1.0, float(half) / 2.0)
        for delta_x in (-step, 0.0, step):
            for delta_y in (-step, 0.0, step):
                if delta_x == 0.0 and delta_y == 0.0:
                    continue
                current = self._ring_evidence(
                    gray, cx + delta_x, cy + delta_y, r_min, r_max
                )
                if current is None:
                    continue
                rank = self._evidence_rank(current)
                if rank > best_rank:
                    best_rank = rank
                    best_x = float(cx + delta_x)
                    best_y = float(cy + delta_y)
                    best_evidence = current
        return best_x, best_y, best_evidence

    @staticmethod
    def _evidence_rank(evidence: _Evidence) -> float:
        return (
            evidence.good_dirs * 10.0
            + evidence.opp_pairs * 4.0
            + min(evidence.contrast, 60.0) * 0.5
            + min(evidence.valleys, 8.0)
        )

    # ---------------------------------------------------------------- 环组回退
    def _fallback_rings(self, gray: np.ndarray, debug: dict) -> list[Ring]:
        height, width = gray.shape[:2]
        short = float(min(height, width))
        if short < 8.0:
            return []
        scale = (
            float(self.downscale)
            if self.downscale is not None
            else self.target_short / short
        )
        scale = float(np.clip(scale, 0.10, 1.0))
        self._ds = scale
        if scale < 0.999:
            small = cv2.resize(
                gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )
        else:
            small = gray
        blur = cv2.GaussianBlur(small, (3, 3), 0)

        t0 = time.monotonic()
        peaks = self._vote_centers(blur)
        debug["timings"]["vote"] = (time.monotonic() - t0) * 1000.0
        if not peaks:
            return []

        r_min = max(4.0, 0.02 * short)
        r_max = self.ring_search_frac * short
        inverse_scale = 1.0 / scale
        rough: list[tuple[float, float, float, _Evidence]] = []
        for vote, small_x, small_y in peaks:
            cx = small_x * inverse_scale
            cy = small_y * inverse_scale
            evidence = self._ring_evidence(gray, cx, cy, r_min, r_max)
            if evidence is None:
                continue
            rank = self._evidence_rank(evidence)
            if len(peaks) > 1:
                rank += 5.0 * vote / max(float(peaks[0][0]), 1e-6)
            rough.append((rank, cx, cy, evidence))
        if not rough:
            return []
        rough.sort(key=lambda item: -item[0])

        distinct: list[tuple[float, float, float, _Evidence]] = []
        for item in rough:
            cx, cy, evidence = item[1], item[2], item[3]
            radius = evidence.radius if evidence.radius > 2.0 else max(6.0, 0.03 * short)
            keep = True
            for other in distinct:
                other_radius = (
                    other[3].radius if other[3].radius > 2.0 else max(6.0, 0.03 * short)
                )
                if float(np.hypot(cx - other[1], cy - other[2])) <= 0.8 * 0.5 * (
                    radius + other_radius
                ):
                    keep = False
                    break
            if keep:
                distinct.append(item)
            if len(distinct) >= 8:
                break

        half = max(4.0, 0.015 * short)
        limit = max(3, self.max_candidates)
        verified: list[_RingCand] = []
        debug_candidates: list[dict] = []
        for _, cx, cy, _ in distinct[:limit]:
            refined_x, refined_y, refined = self._locate_rings(
                gray, cx, cy, r_min, r_max, half=half, force=False
            )
            if refined is None:
                continue
            ok = (
                refined.good_dirs >= max(self.ring_min_dirs, _FALLBACK_MIN_DIRS)
                and refined.quads >= _FALLBACK_MIN_QUADS
                and refined.opp_pairs >= _FALLBACK_MIN_OPP_PAIRS
                and refined.valleys >= self.min_alternations
                and refined.contrast >= self.min_contrast
                and refined.radius > 2.0
                and refined.radius <= _FALLBACK_MAX_RADIUS_FRAC * short
                and refined.depth_median >= _FALLBACK_MIN_DEPTH
                and refined.paper_ratio >= _FALLBACK_MIN_PAPER_RATIO
            )
            margin = 0.6 * refined.radius
            if (
                refined_x - margin < 0.0
                or refined_y - margin < 0.0
                or refined_x + margin >= width
                or refined_y + margin >= height
            ):
                ok = False
            debug_candidates.append(
                {
                    "cx": float(refined_x),
                    "cy": float(refined_y),
                    "radius": float(refined.radius),
                    "circles": int(round(refined.valleys)),
                    "good_dirs": int(refined.good_dirs),
                    "quads": int(refined.quads),
                    "opp_pairs": int(refined.opp_pairs),
                    "depth_median": float(refined.depth_median),
                    "paper_ratio": float(refined.paper_ratio),
                    "ok": bool(ok),
                }
            )
            if not ok:
                continue
            score = (
                min(1.0, refined.good_dirs / 16.0) * 0.6
                + min(1.0, refined.contrast / 60.0) * 0.4
            )
            verified.append(
                _RingCand(
                    cx=float(refined_x),
                    cy=float(refined_y),
                    radius=float(refined.radius),
                    circles=max(1, int(round(refined.valleys))),
                    score=float(score),
                    good_dirs=int(refined.good_dirs),
                    quads=int(refined.quads),
                    opp_pairs=int(refined.opp_pairs),
                    depth_median=float(refined.depth_median),
                    paper_ratio=float(refined.paper_ratio),
                )
            )
        debug["ring_candidates"] = debug_candidates
        if not verified:
            debug["mode"] = "none"
            return []

        picked = self._nms_ring_candidates(verified)
        if len(picked) == 1:
            only = picked[0]
            if (
                only.good_dirs < 16
                or only.opp_pairs < 6
                or only.depth_median < 24.0
                or only.paper_ratio < 0.85
            ):
                debug["mode"] = "none"
                debug["grouping"] = {"source": "ring_single_reject"}
                return []

        triple = self._pick_ring_triple(picked)
        if triple is not None:
            points, triple_score = triple
            spacing = _spacing_of(points)
            rings = [
                Ring(
                    number=RING_NUMBERS[index],
                    cx=float(cand.cx),
                    cy=float(cand.cy),
                    radius=float(cand.radius),
                    circles=int(cand.circles),
                    score=float(cand.score),
                )
                for index, cand in enumerate(points)
            ]
            rings = self._smooth_triple(rings, spacing, time.monotonic())
            debug["mode"] = "ring_triple"
            debug["grouping"] = {
                "source": "ring",
                "spacing": float(spacing),
                "triple_score": float(triple_score),
            }
            return rings

        partials = [
            Ring(
                number=0,
                cx=float(cand.cx),
                cy=float(cand.cy),
                radius=float(cand.radius),
                circles=int(cand.circles),
                score=float(cand.score),
            )
            for cand in picked[: self.max_partial]
        ]
        if len(partials) >= 2 and not self._pair_consistent(
            partials[0], partials[1], 2.40
        ):
            strongest = picked[0]
            if (
                strongest.good_dirs >= 32
                and strongest.opp_pairs >= 12
                and strongest.depth_median >= 34.0
                and strongest.paper_ratio >= 0.88
            ):
                partials = [partials[0]]
            else:
                partials = []
        partials.sort(key=lambda ring: ring.cx)
        debug["mode"] = "ring_partial" if partials else "none"
        debug["grouping"] = {"source": "ring_partial", "count": len(partials)}
        return partials

    def _vote_centers(self, blur: np.ndarray) -> list[tuple[float, int, int]]:
        gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        magnitude = cv2.magnitude(gx, gy)
        height, width = blur.shape[:2]
        threshold = np.percentile(magnitude, self.edge_percentile)
        ys, xs = np.where(magnitude > threshold)
        if xs.size < 50:
            return []
        safe = np.maximum(magnitude[ys, xs], 1e-3)
        ux = gx[ys, xs] / safe
        uy = gy[ys, xs] / safe

        accumulator = np.zeros(height * width, np.float32)
        r_max = int(min(height, width) * self.max_radius_frac)
        for radius in range(4, r_max, self.vote_step):
            for sign in (1, -1):
                xi = np.round(xs + sign * radius * ux).astype(np.int32)
                yi = np.round(ys + sign * radius * uy).astype(np.int32)
                ok = (xi >= 0) & (xi < width) & (yi >= 0) & (yi < height)
                accumulator += np.bincount(
                    yi[ok] * width + xi[ok], minlength=height * width
                )
        accumulator = cv2.GaussianBlur(accumulator.reshape(height, width), (0, 0), 3)

        ratio = max(0.10, min(self.peak_ratio, 0.20))
        dilated = cv2.dilate(accumulator, np.ones((_VOTE_NMS, _VOTE_NMS), np.uint8))
        mask = (accumulator >= dilated - 1e-6) & (
            accumulator >= accumulator.max() * ratio
        )
        py, px = np.where(mask)
        candidates = sorted(
            [(float(accumulator[y, x]), int(x), int(y)) for y, x in zip(py, px)],
            key=lambda item: -item[0],
        )
        return candidates[: self.fallback_candidates]

    @staticmethod
    def _pair_consistent(first: Ring, second: Ring, max_spacing_ratio: float) -> bool:
        spacing = float(np.hypot(second.cx - first.cx, second.cy - first.cy))
        mean_radius = 0.5 * (float(first.radius) + float(second.radius))
        if mean_radius <= 1e-6:
            return False
        ratio = spacing / (2.0 * mean_radius)
        if ratio < 1.10 or ratio > float(max_spacing_ratio):
            return False
        smaller = min(float(first.radius), float(second.radius))
        larger = max(float(first.radius), float(second.radius))
        if larger / max(smaller, 1e-6) >= 1.65:
            return False
        return True

    @staticmethod
    def _nms_ring_candidates(candidates: list[_RingCand]) -> list[_RingCand]:
        order = sorted(candidates, key=lambda c: -c.score)
        kept: list[_RingCand] = []
        for cand in order:
            if len(kept) >= 8:
                break
            if any(
                float(np.hypot(cand.cx - other.cx, cand.cy - other.cy))
                <= 0.9 * max(cand.radius, other.radius)
                for other in kept
            ):
                continue
            kept.append(cand)
        return kept

    def _pick_ring_triple(
        self, candidates: list[_RingCand]
    ) -> tuple[list[_RingCand], float] | None:
        if len(candidates) < 3:
            return None
        pool = sorted(candidates, key=lambda c: -c.score)[:8]
        best: list[_RingCand] | None = None
        best_score = -1.0
        count = len(pool)
        for a in range(count - 2):
            for b in range(a + 1, count - 1):
                for c in range(b + 1, count):
                    points = sorted((pool[a], pool[b], pool[c]), key=lambda item: item.cx)
                    score = self._score_ring_triple(points[0], points[1], points[2])
                    if score is not None and score > best_score:
                        best_score = score
                        best = points
        if best is None:
            return None
        return best, best_score

    @staticmethod
    def _score_ring_triple(
        p1: _RingCand, p2: _RingCand, p3: _RingCand
    ) -> float | None:
        d1 = float(np.hypot(p2.cx - p1.cx, p2.cy - p1.cy))
        d2 = float(np.hypot(p3.cx - p2.cx, p3.cy - p2.cy))
        if d1 < 1.0 or d2 < 1.0 or p3.cx - p1.cx < 1.0:
            return None
        if max(d1, d2) / min(d1, d2) > 2.0:
            return None
        spacing = 0.5 * (d1 + d2)
        radii = (float(p1.radius), float(p2.radius), float(p3.radius))
        median_radius = float(np.median(radii))
        if median_radius < 2.0 or max(radii) / min(radii) > 1.6:
            return None
        ratio = spacing / (2.0 * median_radius)
        if ratio < 1.25 or ratio > 2.2:
            return None
        line_y = p1.cy + (p3.cy - p1.cy) * (p2.cx - p1.cx) / (p3.cx - p1.cx)
        residual = abs(p2.cy - line_y)
        tolerance = max(0.35 * median_radius, 0.08 * spacing)
        if residual > tolerance:
            return None
        collinear = 1.0 - residual / tolerance
        balance = min(d1, d2) / max(d1, d2)
        radius_uniform = min(radii) / max(radii)
        rule_fit = 1.0 - min(1.0, abs(ratio - 1.58) / 0.6)
        evidence = sum(min(1.0, c.good_dirs / 16.0) for c in (p1, p2, p3)) / 3.0
        return (
            0.30 * collinear
            + 0.20 * balance
            + 0.20 * radius_uniform
            + 0.15 * rule_fit
            + 0.15 * evidence
        )


# ==================================================================== 工具函数
def _extract_inner_ring_run(r_vals: np.ndarray, min_valleys: int) -> slice | None:
    """把一条射线上的暗谷按间距分段，返回最内侧长度 >= min_valleys 的连续环带切片。

    真实同心环的相邻暗谷间距大致均匀（即使虚线缺一道也只有约 2 倍步长），
    而靶标外侧的地面斑点/阴影边缘往往跳开一大段空白，这里用自适应阈值
    把外侧杂波切开，只保留属于当前靶标的环带。
    """
    n = int(r_vals.size)
    if n < min_valleys:
        return None
    gaps = np.diff(r_vals)
    start = 0
    gap_sum = 0.0
    gap_cnt = 0
    for i in range(n - 1):
        gap = float(gaps[i])
        r_last = float(r_vals[i])
        if gap_cnt >= 2:
            typical = gap_sum / gap_cnt
            limit = max(10.0, min(2.7 * typical, 0.30 * r_last))
        else:
            limit = max(12.0, 0.30 * r_last)
        if gap <= limit:
            gap_sum += gap
            gap_cnt += 1
        else:
            if (i + 1) - start >= min_valleys:
                return slice(start, i + 1)
            start = i + 1
            gap_sum = 0.0
            gap_cnt = 0
    if n - start >= min_valleys:
        return slice(start, n)
    return None


def _to_gray(frame: np.ndarray) -> np.ndarray:
    """把输入转成 uint8 灰度图。"""
    if frame.ndim == 2:
        return frame
    if frame.shape[2] == 4:
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)


def _surround_chroma_median(
    bgr: np.ndarray, x0: int, y0: int, x1: int, y1: int, pad: int
) -> float | None:
    """取矩形外扩一圈（不含内部）的通道极差 max(B,G,R)-min(B,G,R) 中位数。"""
    height, width = bgr.shape[:2]
    ex0 = max(0, x0 - pad)
    ey0 = max(0, y0 - pad)
    ex1 = min(width, x1 + pad)
    ey1 = min(height, y1 + pad)
    parts: list[np.ndarray] = []
    if ey0 < y0:
        parts.append(bgr[ey0:y0, ex0:ex1].reshape(-1, 3))
    if y1 < ey1:
        parts.append(bgr[y1:ey1, ex0:ex1].reshape(-1, 3))
    sy0 = max(y0, ey0)
    sy1 = min(y1, ey1)
    if ex0 < x0 and sy0 < sy1:
        parts.append(bgr[sy0:sy1, ex0:x0].reshape(-1, 3))
    if x1 < ex1 and sy0 < sy1:
        parts.append(bgr[sy0:sy1, x1:ex1].reshape(-1, 3))
    if not parts:
        return None
    px = np.concatenate(parts, axis=0)
    if px.shape[0] < 16:
        return None
    chroma = np.max(px, axis=1).astype(np.int16) - np.min(px, axis=1).astype(np.int16)
    return float(np.median(chroma))


def _in_range(value: float, limits: tuple[float, float]) -> bool:
    return limits[0] <= value <= limits[1]


def _surround_median(
    image: np.ndarray, x0: int, y0: int, x1: int, y1: int, pad: int
) -> float | None:
    """取矩形外扩一圈（不含内部）的像素中位数。"""
    height, width = image.shape[:2]
    ex0 = max(0, x0 - pad)
    ey0 = max(0, y0 - pad)
    ex1 = min(width, x1 + pad)
    ey1 = min(height, y1 + pad)
    parts: list[np.ndarray] = []
    if ey0 < y0:
        parts.append(image[ey0:y0, ex0:ex1].reshape(-1))
    if y1 < ey1:
        parts.append(image[y1:ey1, ex0:ex1].reshape(-1))
    sy0 = max(y0, ey0)
    sy1 = min(y1, ey1)
    if ex0 < x0 and sy0 < sy1:
        parts.append(image[sy0:sy1, ex0:x0].reshape(-1))
    if x1 < ex1 and sy0 < sy1:
        parts.append(image[sy0:sy1, x1:ex1].reshape(-1))
    if not parts:
        return None
    values = np.concatenate(parts)
    if values.size < 16:
        return None
    return float(np.median(values))


def _spacing_of(points) -> float:
    d1 = float(np.hypot(points[1].cx - points[0].cx, points[1].cy - points[0].cy))
    d2 = float(np.hypot(points[2].cx - points[1].cx, points[2].cy - points[1].cy))
    return 0.5 * (d1 + d2)


def _ring_dict(ring: Ring) -> dict:
    return {
        "number": int(ring.number),
        "cx": float(ring.cx),
        "cy": float(ring.cy),
        "radius": float(ring.radius),
        "circles": int(ring.circles),
        "score": float(ring.score),
    }


def _digit_ring_dict(ring: Ring | None, digit: _Digit) -> dict:
    if ring is None:
        return {
            "number": 0,
            "cx": float(digit.cx),
            "cy": float(digit.cy),
            "radius": 0.0,
            "ok": False,
        }
    return {
        "number": int(ring.number),
        "cx": float(ring.cx),
        "cy": float(ring.cy),
        "radius": float(ring.radius),
        "circles": int(ring.circles),
        "ok": ring.circles > 0,
    }


def draw(frame_bgr: np.ndarray, rings: list[Ring]) -> np.ndarray:
    """画出检测到的放置点，调试用。空列表直接返回原图避免无意义拷贝；标签只用 ASCII。"""
    if not rings:
        return frame_bgr
    out = frame_bgr.copy()
    width = out.shape[1]

    for ring in rings:
        center = (int(ring.cx), int(ring.cy))
        radius = max(2, int(ring.radius))
        cv2.circle(out, center, radius, (255, 128, 0), 2)
        r_dot = max(5, int(ring.radius * 0.14))
        cv2.circle(out, center, r_dot, (0, 165, 255), -1, cv2.LINE_AA)
        tag = f"#{ring.number}" if ring.number else "#?"
        cv2.putText(
            out,
            f"{tag} off={ring.offset(width):+.2f} n={ring.circles}",
            (center[0] - 40, center[1] - radius - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 128, 0),
            2,
        )
    return out

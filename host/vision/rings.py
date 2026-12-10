"""C 区圆环靶标检测：数字锚点 + 环带验证 + 三点几何 + 时序平滑。

实物长什么样
    物料盘上横排三个印刷靶标，中心间距 150mm、外圈直径 95mm，每个靶标由
    6~8 道黑色装饰环组成，环线是手绘风（略波浪、粗细不匀），中心印大号
    数字 1/2/3。相机约 35 度俯角、靶标平放在地上，透视很明显。

输入假设
    调用方已经做过镜头去畸变（teleop 和 tools/ring_lab 在 detect 前 remap）。
    本模块不做畸变校正：广角桶形畸变会把边缘的数字和环拉歪，圆心/半径都会偏。

为什么主路径改成“先找数字，再验环”
    环线又细又密：1280x720 上只有一两像素宽，缩放、模糊、透视一压就断。
    数字是实心粗笔画，面积是环线的几十倍，透视压缩以后仍然是一坨黑块，
    比细环稳定得多。而且数字中心就是放置中心——拿它当锚点，圆心不会像
    霍夫/梯度投票那样被每一道环各拉一点，帧间也就不会乱跳。
    所以顺序是：数字候选 -> 三点几何成组 -> 再沿径向验证环带、精修半径。

为什么透视下不能假设“同心”
    斜着看一个平面时，圆会投影成椭圆；而且**圆心的投影不是椭圆的中心**，
    同一组同心圆投影出来的椭圆彼此也不同心。用“对径两侧对称”“椭圆拟合
    中心”这一类先验去求圆心会被系统性带偏，越靠边越明显。所以这里不用
    椭圆/对径假设，只用两样东西：
      1. 数字中心（放置中心，透视不变）；
      2. 从该点出发、多个方向上的“明暗交替次数”（环带证据）——它只要求
         环线存在，不要求环是正圆，也不要求得先知道圆心。

环带证据怎么算
    以候选中心为原点，取 40 个方向，每个方向从数字外侧一直采到
    0.35*短边（或 1.9 倍预期半径）。剖面平滑后找“暗谷”：比左右邻域明显
    暗、并且往外几像素内能重新亮回纸面的局部极小。最后一条很关键：地面/
    黑布是“一路暗下去”，不会亮回来，用它可以把靶标外沿和背景分开。
    一个方向至少 3 条暗谷算“看到环”，至少 4 个方向都看到，环证据才成立。

环组回退
    万一数字被挡住/太模糊，才退回老思路：低分辨率梯度投票找圆心候选，
    映射回原图后做多方向暗谷精修，再用“三个成组”的几何约束筛选。这条
    路径只在数字路径失败时跑，所以不会拖慢正常帧。

三点几何（编号只认它）
    三个靶标的中心在一条直线上、等间距（150mm）、外圈等大（半径 47.5mm），
    所以 spacing / (2*radius) 约等于 1.58。图像透视会把三个间距都按各自
    的深度缩放，但等比关系不变，可以用“共线 + 间距比 + 半径比”来验证。
    只有真的凑齐三个、几何也成立时才编号 1/2/3（从左到右）；只看到一两个
    时一律 number=0，最多返回两个——多返回假目标会让 align_three 误以为
    “三个都看见了”而开始瞎对。

时序平滑
    完整 triple 做 EMA（cx/cy/radius），压掉帧间抖动。某一帧只看到一两个
    时，上一帧的 triple 最多再撑 hold_seconds（默认 0.25s），给视觉线程
    一点容错；超时就只报当前的部分目标（number=0）。跳变太大（比如车已经
    开走）不做平滑，直接重置。

参数（都给了默认值，旧构造参数名一个没改）
    target_short        : 回退投票的工作短边像素数（210；数字路径不用它）
    downscale           : 强制回退投票的缩放比；None = 按 target_short 自动算
    edge_percentile     : 回退投票只让梯度最强的这部分像素投票（92 = 前 8%）
    vote_step           : 回退投票沿梯度每走几像素投一票
    peak_ratio          : 回退投票峰值门槛；实际取 min(peak_ratio, 0.20)，
                          远处小靶标也能进候选池
    min_alternations    : 回退候选每个方向至少要几条暗谷（默认 4）
    min_contrast        : 径向剖面灰度标准差下限，太“平”的不要
    max_candidates      : 回退路径最多详细验证几个候选
    interval            : 每几次 detect 才真正跑一遍；跳过的帧返回上次结果
    max_radius_frac     : 回退投票沿梯度最多投多远（短边的比例）
    digit_short_min     : 数字路径工作短边下限，低于它先放大（默认 480）
    digit_short_max     : 数字路径工作短边上限，高于它先缩小（默认 960）
    digit_clahe_clip    : CLAHE 的对比度裁剪；低对比度场景先调大它
    digit_thresh_c      : 自适应阈值减去的常数 C；调大更严格（默认 7）
    digit_min_contrast  : 数字内部至少比外围纸面暗多少灰度（默认 40；调小会放进
                          噪声里的暗块，调大会漏掉低对比度数字）
    digit_top_k         : 参与三点组合的数字候选个数（按分数取前几个）
    ring_dirs           : 径向剖面方向数（36~48，默认 40）
    ring_valley_depth   : 多深的暗谷才算一道环（灰度差，默认 9）
    ring_min_valleys    : 一个方向至少几条暗谷才算看到环（默认 3）
    ring_min_dirs       : 至少多少个方向看到环才算环证据成立（默认 4）
    ring_max_valleys    : 一个方向暗谷数的上限（默认 12；真靶标 4~8，噪声 37~40）
    ring_max_radius_frac: 外半径上限，占短边的比例（默认 0.30）
    ring_max_gap_cv     : 相邻暗谷间距变异系数上限（默认 0.65）
    ring_min_inner_frac : 最内暗谷半径 / 最外半径 的下限（默认 0.18）
    ring_search_frac    : 径向剖面最远取短边的多少倍（默认 0.35）
    fallback_candidates : 回退投票保留多少个峰值候选（默认 16）
    smooth_alpha        : 完整 triple 的 EMA 系数（0.35~0.5，越大跟得越快）
    hold_seconds        : 上一帧 triple 最多保留多久（秒，默认 0.25）
    max_partial         : 没凑成 triple 时最多返回几个未编号目标（默认 2）
    no_digits           : True = 关掉数字主路径、强制走环组回退（调参/对照用）

调试
    self.last_debug 是普通 dict，每次真正执行检测时刷新，包含：
    mode / timings / digit_candidates / digit_triple / digit_rings /
    ring_candidates / grouping / held / rings。调参工具直接读它即可。

依赖
    只用 numpy + OpenCV，不引入 scipy。
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import cv2
import numpy as np

#: 三个放置点的编号，车**左转正对托盘之后**从左到右的顺序。
#: 沿黑线行驶时依次遇到 1、2、3（视频 4:37 / 4:39 / 4:41）；左转 90 度正对
#: 托盘后，原来「更靠前」的那个跑到右手边，所以正对时从左到右是 1、2、3。
RING_NUMBERS: tuple[int, ...] = (1, 2, 3)

#: 相邻两个靶标中心的实际间距（毫米），规则示意图里写的 150mm。
RING_SPACING_MM: float = 150.0

#: 靶标外圈的印刷半径（毫米）：外径 95mm。
RING_OUTER_RADIUS_MM: float = 47.5

#: 像素半径 / 像素中心距。150mm 的间距对应 95mm 的外径，所以
#: radius = spacing / 2 * (95 / 150) = spacing * 0.31666...
RING_RADIUS_PER_SPACING: float = RING_OUTER_RADIUS_MM / RING_SPACING_MM

#: 回退投票时峰值抑制的窗口（像素，按短边 210 的工作分辨率调的）。
_VOTE_NMS: int = 13

#: 估“白纸底”亮度时，数字框向外扩的比例（相对数字框高）。
_DIGIT_SURROUND_PAD: float = 0.25

#: 数字候选的面积/尺寸过滤范围，都是相对整幅工作图的比例。
#: 面积 0.00012~0.02、高 0.018~0.16、宽 0.006~0.08，见模块文档。
#: 面积下限比经验值 0.0004 更低：远距离时数字只有二十来像素高、一百多像素面积，
#: 按 0.0004 会整组漏掉；形状/填充率/对比度这几道过滤已经够严。
_DIGIT_AREA_FRAC: tuple[float, float] = (0.00012, 0.02)
_DIGIT_HEIGHT_FRAC: tuple[float, float] = (0.018, 0.16)
_DIGIT_WIDTH_FRAC: tuple[float, float] = (0.006, 0.08)
#: 长宽比下限放到 0.60：35 度俯角会把数字竖向压扁，远端实测 3 号数字能到 0.76
#: （原来卡 0.85 会把整个 right 靶标丢掉）；环网通常更扁且中心为空，另有过滤。
_DIGIT_ASPECT: tuple[float, float] = (0.60, 4.5)
_DIGIT_FILL: tuple[float, float] = (0.22, 0.85)
#: 实心度下限：数字是实心笔画，环网/环带是细线围出来的“空心饼”，实心度明显低。
#: 2/3 号数字远端实测 0.41~0.45，环网/环带一般 <0.32，取 0.35 分开。
_DIGIT_SOLIDITY_MIN: float = 0.35
#: 数字周围的纸面亮度下限。数字印在白纸上，外围一圈必须够亮；地面/黑布上
#: 的暗块即使形状像数字，周围也亮不起来，用这一条挡掉。
_DIGIT_PAPER_MIN: float = 110.0
#: 外框正中间 40% 区域里必须有点笔画。环网中间是留白的数字空地，靠这一条分开。
#: 数字 1 是窄竖笔画，远端/斜视时中心可能是 0，代码里对 aspect>=1.35 且 fill>=0.30
#: 的竖长候选开特例放过（环网通常 aspect<1 且 fill 低，不会走特例）。
_DIGIT_CENTER_FILL_MIN: float = 0.05


@dataclass(frozen=True)
class Ring:
    """一个放置点。长度单位是像素（原始画面，不是缩放后的）。

    字段
    ----
    number : 环内印的编号；0 = 还没确认（没凑齐三个，不硬编号）
    cx, cy : 靶标中心（数字中心）在原始画面的像素坐标
    radius : 外圈半径（像素）
    circles: 径向剖面上测到的环线条数（暗谷数）
    score  : 置信度 0~1（数字对比度/几何得分，可以当排序用）
    """

    number: int  # 环内印的编号
    cx: float
    cy: float
    radius: float  # 外圈半径
    circles: int  # 径向剖面上明暗交替了几次（= 大致几道环）
    score: float  # 置信度 0~1

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、0 正中、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        """一行调试文字（标签只用 ASCII，画面里不会缺字）。"""
        tag = f"#{self.number}" if self.number else "#?"
        return (
            f"{tag} off={self.offset(frame_width):+.2f} "
            f"r={self.radius:.0f} 环数={self.circles} 置信={self.score:.2f}"
        )


@dataclass(frozen=True)
class _Digit:
    """数字锚点候选（内部用，坐标已经换回原始分辨率）。

    字段
    ----
    cx, cy   : 数字连通域外框的中心（像素）
    w, h     : 外框宽、高（像素）
    area     : 连通域面积（像素）
    contrast : 外围纸面亮度中位数 - 数字内部亮度中位数（越大越像黑字）
    score    : 0~1 置信度（对比度、实心度、填充率加权）
    """

    cx: float
    cy: float
    w: float
    h: float
    area: int
    contrast: float
    score: float


@dataclass(frozen=True)
class _Evidence:
    """一次多方向径向采样的结果（内部用）。

    字段
    ----
    good_dirs : 暗谷数达到 ring_min_valleys 的方向个数
    valleys   : 这些方向暗谷数的中位数
    radius    : 这些方向“最外一条暗谷”半径的中位数（像素）
    strength  : 所有方向暗谷深度的总和（打分用）
    contrast  : 有效方向剖面的灰度标准差中位数（太平的剖面很小）
    """

    good_dirs: int
    valleys: float
    radius: float
    strength: float
    contrast: float


@dataclass(frozen=True)
class _RingCand:
    """回退路径的环候选（内部用）。

    字段
    ----
    cx, cy    : 候选圆心（原始画面像素）
    radius    : 环带外半径（像素）
    circles   : 暗谷数中位数（大致几道环）
    score     : 0~1 的证据得分（方向数、对比度、投票票数加权）
    good_dirs : 看到环的方向个数
    """

    cx: float
    cy: float
    radius: float
    circles: int
    score: float
    good_dirs: int


class RingDetector:
    """数字主路径 + 环带验证 + 三点几何 + 时序平滑的圆环检测器。

    详细原理见模块 docstring；参数含义见类构造函数的文档表。
    """

    def __init__(
        self,
        target_short: int = 210,
        downscale: float | None = None,
        edge_percentile: float = 92.0,
        vote_step: int = 3,
        peak_ratio: float = 0.30,
        min_alternations: int = 4,
        min_contrast: float = 6.0,
        max_candidates: int = 6,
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
    ) -> None:
        #: 回退投票的工作短边像素数。投票开销和“短边立方”成正比，固定工作
        #: 分辨率比固定缩放比稳：1280x720 缩到约 0.29 倍，640x480 缩到 0.44 倍。
        self.target_short = int(target_short)
        #: 回退投票强制缩放比；None = 按 target_short 自动算。
        self.downscale = None if downscale is None else float(downscale)
        #: 只让梯度最强的这部分像素投票（92 = 前 8%）。
        self.edge_percentile = float(edge_percentile)
        #: 投票时沿梯度每走几像素投一票。
        self.vote_step = max(1, int(vote_step))
        #: 峰值门槛：实际用 min(peak_ratio, 0.20)，保证远处小靶标也进候选池。
        self.peak_ratio = float(peak_ratio)
        #: 回退候选每个方向至少要几条暗谷。
        self.min_alternations = int(min_alternations)
        #: 径向剖面灰度标准差下限。
        self.min_contrast = float(min_contrast)
        #: 回退路径最多详细验证几个候选。
        self.max_candidates = int(max_candidates)
        #: 每几次 detect 才真正跑一遍检测；跳过的帧返回上次结果。
        self.interval = max(1, int(interval))
        #: 回退投票沿梯度最多投多远（短边的比例）。
        self.max_radius_frac = float(max_radius_frac)

        #: 数字路径工作短边的下限/上限：低于 480 先放大，高于 960 先缩小。
        self.digit_short_min = max(120, int(digit_short_min))
        self.digit_short_max = max(self.digit_short_min + 40, int(digit_short_max))
        #: CLAHE 对比度裁剪；低对比度场景先调大。
        self.digit_clahe_clip = float(digit_clahe_clip)
        #: 自适应阈值减去的常数 C，调大更严格。
        self.digit_thresh_c = float(digit_thresh_c)
        #: 数字内部要比外围纸面暗多少灰度。
        self.digit_min_contrast = float(digit_min_contrast)
        #: 参与三点组合的数字候选个数。
        self.digit_top_k = max(3, int(digit_top_k))

        #: 径向剖面方向数。
        self.ring_dirs = max(12, int(ring_dirs))
        #: 暗谷深度门槛（灰度差）。
        self.ring_valley_depth = max(1.0, float(ring_valley_depth))
        #: 一个方向至少几条暗谷才算“看到环”。
        self.ring_min_valleys = max(2, int(ring_min_valleys))
        #: 至少多少个方向看到环才算环证据成立。
        self.ring_min_dirs = max(2, int(ring_min_dirs))
        #: 一个方向上暗谷数的上限：真靶标 4~8 条，噪声能在整条剖面上“每几像素一个谷”，
        #: 一帧能数出 37~40 条，这里超过 ring_max_valleys 直接判为非靶标。
        self.ring_max_valleys = max(3, int(ring_max_valleys))
        #: 外半径上限（占短边比例）。1280x720 下真实外径约 0.12~0.20*短边；
        #: 噪声候选的最外暗谷会顶到搜索上限（约 0.34*短边），用 0.30 挡住。
        self.ring_max_radius_frac = float(ring_max_radius_frac)
        #: 相邻暗谷间距的变异系数上限：真环间距大致均匀（手绘/透视会波动），
        #: 地面纹理/盘边阴影的间距忽大忽小。各方向取中位数后再比较。
        self.ring_max_gap_cv = float(ring_max_gap_cv)
        #: 最内一条暗谷离圆心的最小比例：靶标中心是印数字的空白（半径约 0.5R），
        #: 纹理却经常从圆心附近就开始“一圈一圈”，用它挡掉“整块都是环”的假目标。
        self.ring_min_inner_frac = float(ring_min_inner_frac)
        #: 径向剖面最远取短边的多少倍。
        self.ring_search_frac = float(ring_search_frac)
        #: 回退投票保留多少个峰值候选。
        self.fallback_candidates = max(3, int(fallback_candidates))

        #: EMA 系数：0.4 在 15Hz 下大约 2 帧跟上，抖动压掉 40%。
        self.smooth_alpha = float(smooth_alpha)
        #: 上一帧 triple 最多保留多久（秒）。
        self.hold_seconds = max(0.0, float(hold_seconds))
        #: 没凑成 triple 时最多返回几个未编号目标（默认 2，见模块文档）。
        self.max_partial = max(0, int(max_partial))
        #: True = 不跑数字主路径，强制走环组回退。只给调参/对照实验用，
        #: 正常检测保持 False（数字锚点比环投票稳）。
        self.no_digits = bool(no_digits)

        #: CLAHE 对象建一次就好，detect 里反复用。
        self._clahe = cv2.createCLAHE(
            clipLimit=self.digit_clahe_clip, tileGridSize=(8, 8)
        )
        #: 调用计数，配合 interval 跳帧。
        self._calls = 0
        #: 上一次 detect 的返回值（interval 跳帧时直接返回它）。
        self._last: list[Ring] = []
        #: 最近一次“完整 triple”的结果和时间戳，用于短暂保持。
        self._last_triple: list[Ring] = []
        self._triple_time = 0.0
        #: 按编号记的 EMA 状态：number -> (cx, cy, radius)。
        self._ema: dict[int, tuple[float, float, float]] = {}
        #: 回退投票用的缩放比，写入 last_debug 方便对照。
        self._ds = 1.0
        #: 最近一次真正执行检测的调试信息（普通 dict，JSON 友好）。
        self.last_debug: dict = {}

    # ---------------------------------------------------------------- 对外接口
    def detect(self, frame_bgr: np.ndarray) -> list[Ring]:
        """检测当前帧里的靶标。

        参数
        ----
        frame_bgr : 原始相机画面（BGR，H×W×3；也接受灰度 H×W）

        返回
        ----
        最多 3 个 Ring，按画面横坐标从左到右：
        - 三个都找到且三点几何成立：number 为 1/2/3（左到右）；
        - 只确认了一部分（被挡住/太远/环证据不足）：number 为 0，最多 2 个。
        """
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
        """跑一遍完整检测，并刷新 self.last_debug。"""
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
        """检测主流程：数字 triple -> 保持 -> 数字 partial -> 环组回退。

        参数
        ----
        frame_bgr : 原始 BGR/灰度画面
        debug     : self.last_debug，边跑边写

        返回
        ----
        list[Ring]，0~3 个（按 cx 从左到右）。
        """
        t0 = time.monotonic()
        gray = _to_gray(frame_bgr)
        height, width = gray.shape[:2]
        short = float(min(height, width))
        debug["timings"]["gray"] = (time.monotonic() - t0) * 1000.0

        # ---- 1. 数字锚点（主路径） ----
        if self.no_digits:
            # 调参/对照用：完全跳过数字路径，直接看环组回退能做到什么程度
            digits = []
            debug["timings"]["digit_scan"] = 0.0
        else:
            digits = self._find_digits(gray, debug)
        now = time.monotonic()

        triple = self._pick_digit_triple(digits)
        if triple is not None:
            points, triple_score = triple
            spacing = _spacing_of(points)
            expected_radius = spacing * RING_RADIUS_PER_SPACING
            r_max = min(self.ring_search_frac * short, expected_radius * 1.9)
            t1 = time.monotonic()
            rings = []
            for number, digit in zip(RING_NUMBERS, points):
                ring = self._digit_ring(gray, digit, number, expected_radius, r_max)
                rings.append(ring)
                debug["digit_rings"].append(_digit_ring_dict(ring, digit))
            debug["timings"]["verify"] = (time.monotonic() - t1) * 1000.0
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
            }
            return smoothed

        # ---- 2. 这帧没凑齐三个：上一帧的 triple 还没过期就先用着 ----
        # no_digits 是“强制走环组回退”的对照模式，这时不能再让保持逻辑
        # 把回退也挡住（否则每 0.25s 才真正跑一次投票）。
        if self._last_triple and not self.no_digits:
            age = now - self._triple_time
            if age <= self.hold_seconds:
                debug["mode"] = "held"
                debug["held"] = True
                debug["grouping"] = {"source": "hold", "age_s": float(age)}
                return list(self._last_triple)
            # 过期了：清掉，避免下次拿旧位置做 EMA 或继续骗 align_three
            self._last_triple = []
            self._ema = {}

        # ---- 3. 数字部分目标（必须通过环带验证，最多 2 个，未编号） ----
        t2 = time.monotonic()
        partials: list[Ring] = []
        for digit in digits:
            if len(partials) >= self.max_partial:
                break
            ring = self._digit_ring(gray, digit, 0, None, self.ring_search_frac * short)
            if ring is not None:
                partials.append(ring)
                debug["digit_rings"].append(_digit_ring_dict(ring, digit))
        debug["timings"]["verify"] = (time.monotonic() - t2) * 1000.0
        if len(partials) >= 2 and not self._pair_consistent(
            partials[0], partials[1], 3.40
        ):
            # 两个 partial 的间距/半径对不上（同一靶标拆出的碎片、随机暗块），
            # 只留得分最高的那个；3.40 的上限允许“只看见 1、3 号、中间被挡”
            partials = [partials[0]]
        if partials:
            partials.sort(key=lambda ring: ring.cx)
            debug["mode"] = "digit_partial"
            debug["grouping"] = {"source": "digit_partial", "count": len(partials)}
            return partials

        # ---- 4. 环组回退（只在数字路径失败时跑） ----
        t3 = time.monotonic()
        rings = self._fallback_rings(gray, debug)
        debug["timings"]["fallback"] = (time.monotonic() - t3) * 1000.0
        return rings

    # ---------------------------------------------------------------- 数字路径
    def _digit_work_image(self, gray: np.ndarray) -> tuple[np.ndarray, float]:
        """把灰度图缩放到数字路径的工作分辨率。

        参数
        ----
        gray : 原始灰度图

        返回
        ----
        (工作图, 缩放比)：工作图坐标 / 缩放比 = 原图坐标。
        """
        short = float(min(gray.shape[:2]))
        if short <= 1.0:
            return gray, 1.0
        scale = 1.0
        if short < self.digit_short_min:
            scale = self.digit_short_min / short
        elif short > self.digit_short_max:
            scale = self.digit_short_max / short
        if abs(scale - 1.0) < 1e-3:
            return gray, 1.0
        interp = cv2.INTER_LINEAR if scale > 1.0 else cv2.INTER_AREA
        work = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=interp)
        return work, scale

    def _digit_block_size(self, height: int, width: int) -> int:
        """自适应阈值的块大小：随短边变，限制在 21~41 且保证是奇数。"""
        block = int(round(min(height, width) * 0.045))
        block = max(21, min(41, block))
        return block | 1

    def _find_digits(self, gray: np.ndarray, debug: dict) -> list[_Digit]:
        """找“白纸上的黑数字”候选，坐标换回原始分辨率。

        做法：CLAHE 提对比度 -> 自适应阈值反相 -> 十字核闭运算 -> 连通域，
        再用面积/尺寸/长宽比/填充率/实心度/外围亮度等条件过滤。

        参数
        ----
        gray  : 原始分辨率灰度图
        debug : self.last_debug，写入 digit_candidates 和耗时

        返回
        ----
        list[_Digit]，按 score 从高到低。
        """
        t0 = time.monotonic()
        work, scale = self._digit_work_image(gray)
        height, width = work.shape[:2]
        if min(height, width) < 80:
            debug["timings"]["digit_scan"] = (time.monotonic() - t0) * 1000.0
            return []

        enhanced = self._clahe.apply(work)
        blur = cv2.GaussianBlur(enhanced, (3, 3), 0)
        block = self._digit_block_size(height, width)
        binary = cv2.adaptiveThreshold(
            blur,
            255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV,
            block,
            self.digit_thresh_c,
        )
        # 闭运算用十字核而不是实心 3x3：实心核会把远距离下紧挨数字的最内圈环
        # 和数字连成一整块（数字被吞掉、圆心也偏低），十字核只补一格断口。
        binary = cv2.morphologyEx(
            binary, cv2.MORPH_CLOSE, np.asarray([[0, 1, 0], [1, 1, 1], [0, 1, 0]], np.uint8)
        )

        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            binary, connectivity=8
        )
        full_area = float(height * width)
        digits: list[_Digit] = []
        # 候选上限：连通域可能上千个，这里不设硬上限，但过滤都很便宜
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
            # 贴边的不要：靶标不会贴着画面边缘，贴边多半是车体/黑布/UI
            if x0 <= 1 or y0 <= 1 or x0 + bw >= width - 1 or y0 + bh >= height - 1:
                continue

            mask = (labels[y0:y0 + bh, x0:x0 + bw] == label).astype(np.uint8)
            points = cv2.findNonZero(mask)
            if points is None:
                continue
            hull = cv2.convexHull(points)
            solidity = area / max(float(cv2.contourArea(hull)), 1.0)
            if solidity < _DIGIT_SOLIDITY_MIN:
                continue
            # 中心必须有点东西：环网中间是空的，数字中间有笔画。
            # 只看外框正中 20%：环网的内孔大约 0.4*外框宽，取太大就会把环带算进来。
            cx0 = int(round(bw * 0.40))
            cx1 = max(cx0 + 1, int(round(bw * 0.60)))
            cy0 = int(round(bh * 0.40))
            cy1 = max(cy0 + 1, int(round(bh * 0.60)))
            center_fill = float(mask[cy0:cy1, cx0:cx1].mean())
            if center_fill < _DIGIT_CENTER_FILL_MIN:
                # 数字 1 是窄竖笔画：远处/斜视时外框正中 20% 可能正好是空白
                # （实测 center_fill=0.00），但长宽比明显大于 1、填充也正常。
                # 环网外框通常宽大于高（aspect<1）且中心为空，不会走这个特例。
                if not (aspect >= 1.35 and fill >= 0.30):
                    continue

            inner = work[y0:y0 + bh, x0:x0 + bw]
            inner_values = inner[mask.astype(bool)]
            if inner_values.size == 0:
                continue
            inner_median = float(np.median(inner_values))
            pad = max(2, int(round(_DIGIT_SURROUND_PAD * bh)))
            surround = _surround_median(work, x0, y0, x0 + bw, y0 + bh, pad)
            if surround is None:
                continue
            if surround < _DIGIT_PAPER_MIN:
                continue
            contrast = surround - inner_median
            if contrast < self.digit_min_contrast:
                continue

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
                )
            )

        digits.sort(key=lambda digit: -digit.score)
        debug["digit_candidates"] = [
            {
                "cx": float(digit.cx),
                "cy": float(digit.cy),
                "w": float(digit.w),
                "h": float(digit.h),
                "contrast": float(digit.contrast),
                "score": float(digit.score),
            }
            for digit in digits[:20]
        ]
        debug["timings"]["digit_scan"] = (time.monotonic() - t0) * 1000.0
        return digits

    def _pick_digit_triple(
        self, digits: list[_Digit]
    ) -> tuple[list[_Digit], float] | None:
        """从数字候选里挑“三个横排、等间距、同高度”的一组。

        参数
        ----
        digits : 已通过过滤的数字候选（按 score 降序）

        返回
        ----
        (按 cx 从左到右排好的三个 _Digit, 0~1 得分) 或 None。
        """
        if len(digits) < 3:
            return None
        pool = sorted(digits, key=lambda digit: -digit.score)[: self.digit_top_k]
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

    def _score_digit_triple(
        self, p1: _Digit, p2: _Digit, p3: _Digit
    ) -> float | None:
        """判断三个数字候选是不是同一排的三个靶标，是就返回得分。

        透视保持共线，所以“中间点到首尾连线的距离”可以卡得很紧；间距比和
        高度比用来排除“同一靶标拆出来的碎块”和偶然排成一排的杂物。

        参数
        ----
        p1, p2, p3 : 已按 cx 从左到右排好的数字候选

        返回
        ----
        0~1 得分；几何不成立返回 None。
        """
        d1 = float(np.hypot(p2.cx - p1.cx, p2.cy - p1.cy))
        d2 = float(np.hypot(p3.cx - p2.cx, p3.cy - p2.cy))
        if d1 < 1.0 or d2 < 1.0:
            return None
        if p3.cx - p1.cx < 1e-3:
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
        # 远端/俯视下数字高度被压缩，实测 spacing/height 可到 6.7；上限放到 9.0。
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
        contrast = sum(
            min(1.0, max(0.0, digit.contrast / 75.0)) for digit in (p1, p2, p3)
        ) / 3.0
        return 0.40 * collinear + 0.25 * balance + 0.15 * uniform + 0.20 * contrast

    def _digit_ring(
        self,
        gray: np.ndarray,
        digit: _Digit,
        number: int,
        expected_radius: float | None,
        r_max: float,
    ) -> Ring | None:
        """数字锚点 -> Ring：中心用数字框中心，半径用环带证据精修。

        参数
        ----
        gray            : 原始分辨率灰度图
        digit           : 数字候选
        number          : 编号；0 = 还没确认
        expected_radius : 由三点间距估的外半径（像素）；None = 只知道部分目标
        r_max           : 径向采样最远半径

        返回
        ----
        Ring；expected_radius 为 None 且环证据不足时返回 None（部分目标必须
        通过环带验证才输出）。
        """
        # 从数字外侧开始采样：0.55*外接矩形对角线，刚好跨过数字笔画
        r_min = 0.55 * float(np.hypot(digit.w, digit.h)) + 2.0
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
            radius = float(expected_radius)
            circles = 0
        else:
            radius = float(evidence.radius)
            if expected_radius is not None and not (
                0.60 * expected_radius <= radius <= 1.20 * expected_radius
            ):
                # 透视下最外环各方向半径不同，但差太多就说明把盘边/地面当环了；
                # 这时宁可用三点间距估的半径（误差只有几个百分点）
                radius = float(expected_radius)
            circles = max(1, int(round(evidence.valleys)))
            if expected_radius is None and not (
                0.8 * digit.h <= radius <= 3.2 * digit.h
            ):
                # 没有间距兜底时，环半径要和外圈/数字的比例对得上（规则约 1.5~2.4）；
                # 半径是数字高的五六倍，说明认到的是盘边/地砖，不是靶标
                return None
        return Ring(
            number=int(number),
            cx=float(digit.cx),
            cy=float(digit.cy),
            radius=radius,
            circles=int(circles),
            score=float(digit.score),
        )

    def _smooth_triple(
        self, rings: list[Ring], spacing: float, now: float
    ) -> list[Ring]:
        """完整 triple 的 EMA 平滑，并记下“最近一帧完整的三個”。

        参数
        ----
        rings   : 本帧量到的三个 Ring（number 已经是 1/2/3，从左到右）
        spacing : 三点平均中心距（像素），用来判断是不是跳变
        now     : time.monotonic() 的时间戳（秒）

        返回
        ----
        list[Ring]：平滑后的三个（顺序不变）。
        """
        alpha = float(np.clip(self.smooth_alpha, 0.05, 0.95))
        smoothed: list[Ring] = []
        for ring in rings:
            previous = self._ema.get(ring.number)
            if previous is not None:
                jump = max(0.9 * float(ring.radius), 0.35 * float(spacing))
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
            self._ema[ring.number] = (float(ring.cx), float(ring.cy), float(ring.radius))
            smoothed.append(ring)
        self._last_triple = list(smoothed)
        self._triple_time = now
        return smoothed

    # ---------------------------------------------------------------- 环带证据
    def _ring_evidence(
        self, gray: np.ndarray, cx: float, cy: float, r_min: float, r_max: float
    ) -> _Evidence | None:
        """沿多个方向取径向灰度剖面，统计暗谷（环线）证据。

        暗谷的判据：局部极小、比邻域明显暗、而且往外几个像素内能重新亮回
        纸面。最后一条用来排除“一路暗下去”的黑布/地面边缘。

        参数
        ----
        gray       : 原始分辨率灰度图
        cx, cy     : 采样中心（像素）
        r_min      : 起始半径（跳过中心的数字）
        r_max      : 最远半径

        返回
        ----
        _Evidence；方向数不够、没有暗谷时返回 None。
        """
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
        # 从 r_min 起连续有多少个采样点在画面内（出界的后半段直接不参与）
        prefix = np.minimum.accumulate(inside.astype(np.uint8), axis=1).sum(axis=1)
        if np.count_nonzero(prefix >= 12) < 2:
            return None

        map_x = np.clip(xs, 0.0, width - 1.0)
        map_y = np.clip(ys, 0.0, height - 1.0)
        profile = cv2.remap(
            gray, map_x, map_y, interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        ).astype(np.float32)
        # 沿半径轻微平滑，压掉单像素噪声；环距再小也还有两三个像素
        profile = cv2.GaussianBlur(profile, (3, 1), 0)

        # 暗谷：比左右邻域暗出 ring_valley_depth
        neighborhood = cv2.dilate(profile, np.ones((1, 5), np.uint8))
        depth = neighborhood - profile
        left = np.concatenate((profile[:, :1], profile[:, :-1]), axis=1)
        right = np.concatenate((profile[:, 1:], profile[:, -1:]), axis=1)
        is_min = (profile <= left) & (profile < right)
        # 往外 2~6 像素内要能亮回来（回到纸面），黑布/地面不会
        future = np.maximum.reduce(
            [np.roll(profile, -shift, axis=1) for shift in range(2, 7)]
        )
        future[:, -6:] = -1e9
        recovers = future >= profile + 0.45 * depth
        index_ok = np.arange(radii.size, dtype=np.int32)[None, :] < prefix[:, None]
        strong = is_min & (depth >= self.ring_valley_depth) & recovers & index_ok
        strong[:, 0] = False
        strong[:, -1] = False

        counts = strong.sum(axis=1).astype(np.int32)
        good = counts >= self.ring_min_valleys
        if not good.any():
            return None
        # 谷数上限：噪声在整条剖面上每几像素就是一个“暗谷”，能数出 37~40 条；
        # 真靶标只有 4~8 条。没有这条上限时，噪声会顶到搜索半径、被当成大靶标。
        valleys = float(np.median(counts[good]))
        if valleys > self.ring_max_valleys:
            return None

        directions_with_valley = counts > 0
        reverse_index = strong[:, ::-1].argmax(axis=1)
        last_pos = (radii.size - 1) - reverse_index
        # 最外一条暗谷如果离上一条隔着一大段纸面（>0.2*半径），那多半是盘边阴影/
        # 地面纹理而不是环；环带内部的间隙只有 0.05~0.12*半径。
        second = strong.copy()
        second[np.arange(directions), last_pos] = False
        second_pos = (radii.size - 1) - second[:, ::-1].argmax(axis=1)
        last_radius = radii[last_pos]
        second_radius = radii[second_pos]
        isolated = (counts >= 3) & (last_radius - second_radius > 0.20 * last_radius)
        outer_radii = np.where(
            directions_with_valley,
            np.where(isolated, second_radius, last_radius),
            np.nan,
        )
        outer_good = outer_radii[good]
        outer_good = outer_good[np.isfinite(outer_good)]
        if outer_good.size == 0:
            return None
        median_outer = float(np.median(outer_good))
        if median_outer > 0.0:
            keep = (outer_good > 0.55 * median_outer) & (outer_good < 1.6 * median_outer)
            if np.count_nonzero(keep) >= 3:
                median_outer = float(np.median(outer_good[keep]))
        # 半径上限：噪声候选的最外暗谷会顶到径向采样上限（约 0.34*短边），
        # 真实 C 区在 1280x720 下外径只有 0.12~0.20*短边。
        if median_outer > self.ring_max_radius_frac * min(gray.shape[:2]):
            return None

        # 间距规则性：真环相邻暗谷的间距大致均匀，纹理/盘边的间距忽大忽小。
        gap_cvs: list[float] = []
        inner_radii: list[float] = []
        for direction in np.nonzero(good)[0]:
            positions = np.nonzero(strong[direction])[0]
            if positions.size:
                inner_radii.append(float(radii[positions[0]]))
            if positions.size < 3:
                continue
            gaps = np.diff(radii[positions]).astype(np.float32)
            mean_gap = float(gaps.mean())
            if mean_gap > 1e-6:
                gap_cvs.append(float(gaps.std() / mean_gap))
        if not gap_cvs or not inner_radii:
            return None
        if float(np.median(gap_cvs)) > self.ring_max_gap_cv:
            return None
        # 靶标中心是空的（印数字的地方），最内一条环大约在 0.4~0.5R；纹理则
        # 常常从圆心附近就开始有暗谷，最内半径只有 0.1~0.2R。
        if float(np.median(inner_radii)) < self.ring_min_inner_frac * median_outer:
            return None

        profile_std = profile[good].std(axis=1)
        contrast = float(np.median(profile_std)) if profile_std.size else 0.0
        strength = float(depth[strong].sum()) if strong.any() else 0.0
        return _Evidence(
            good_dirs=int(good.sum()),
            valleys=valleys,
            radius=median_outer,
            strength=strength,
            contrast=contrast,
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
        """在候选点附近做小范围搜索，找环带证据最强的位置。

        数字路径一般不做搜索（中心要稳，不能每帧漂）；只有证据不足时才在
        ±half 的 3x3 网格上找一次。回退路径的候选来自低分辨率投票，必须
        force=True 精修。

        参数
        ----
        gray  : 原始分辨率灰度图
        cx,cy : 初始候选中心
        r_min : 径向采样起点
        r_max : 径向采样终点
        half  : 搜索半宽（像素）
        force : True = 即使当前点证据够也做 3x3 搜索

        返回
        ----
        (x, y, _Evidence 或 None)。
        """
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
        """给一次环带证据打分（局部搜索和回退粗排都用它）。

        方向数最重要（说明整圈都有环），其次是剖面起伏和暗谷条数。

        参数
        ----
        evidence : _ring_evidence() 的结果

        返回
        ----
        越大越好（无上界）。
        """
        return (
            evidence.good_dirs * 10.0
            + min(evidence.contrast, 60.0) * 0.5
            + min(evidence.valleys, 8.0)
        )

    # ---------------------------------------------------------------- 环组回退
    def _fallback_rings(self, gray: np.ndarray, debug: dict) -> list[Ring]:
        """数字路径失败时的环组回退。

        步骤：低分辨率梯度投票 -> 映射回原图 -> 多方向暗谷精修/验证 ->
        按中心距 NMS -> 枚举三点组合。凑齐三个才编号；否则最多返回两个
        number=0 的目标（再多会让 align_three 误以为“三个都看见了”）。

        参数
        ----
        gray  : 原始分辨率灰度图
        debug : self.last_debug，写入 ring_candidates 和耗时

        返回
        ----
        list[Ring]，0~3 个。
        """
        height, width = gray.shape[:2]
        short = float(min(height, width))
        if short < 8.0:
            return []
        if self.downscale is not None:
            scale = float(self.downscale)
        else:
            scale = self.target_short / short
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

        # 先按中心距做一次 NMS，再精修：避免三个峰都落在同一个强靶标上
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
        for _, cx, cy, evidence in distinct[:limit]:
            refined_x, refined_y, refined = self._locate_rings(
                gray, cx, cy, r_min, r_max, half=half, force=True
            )
            if refined is None:
                continue
            ok = (
                refined.good_dirs >= self.ring_min_dirs
                and refined.valleys >= self.min_alternations
                and refined.contrast >= self.min_contrast
                and refined.radius > 2.0
            )
            # 环带要基本在画面内：贴着画面边缘的候选（比如被裁掉一半的靶标）
            # 中心不可靠，不能拿去凑三点，否则 align_three 会拿假圆心去对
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
                )
            )
        debug["ring_candidates"] = debug_candidates
        if not verified:
            debug["mode"] = "none"
            return []

        picked = self._nms_ring_candidates(verified)
        triple = self._pick_ring_triple(picked)
        if triple is not None:
            points, triple_score = triple
            spacing = _spacing_of(points)
            rings = [
                Ring(
                    number=RING_NUMBERS[index],
                    cx=float(candidate.cx),
                    cy=float(candidate.cy),
                    radius=float(candidate.radius),
                    circles=int(candidate.circles),
                    score=float(candidate.score),
                )
                for index, candidate in enumerate(points)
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
                cx=float(candidate.cx),
                cy=float(candidate.cy),
                radius=float(candidate.radius),
                circles=int(candidate.circles),
                score=float(candidate.score),
            )
            for candidate in picked[: self.max_partial]
        ]
        if len(partials) >= 2 and not self._pair_consistent(
            partials[0], partials[1], 2.40
        ):
            # 回退路径没有 triple 时，两个随机点必须看起来像相邻靶标（间距约
            # 1.58*2R、半径接近），否则只返回得分最高的一个
            partials = [partials[0]]
        partials.sort(key=lambda ring: ring.cx)
        debug["mode"] = "ring_partial" if partials else "none"
        debug["grouping"] = {"source": "ring_partial", "count": len(partials)}
        return partials

    def _vote_centers(self, blur: np.ndarray) -> list[tuple[float, int, int]]:
        """梯度中心投票，返回按票数从高到低排好的候选圆心。

        每条边缘像素沿梯度正反两侧投票，同心圆的票会堆到圆心。做完高斯
        平滑后用 13x13 的局部极大做 NMS，阈值取 0.20*峰值（远处小靶标票数
        低，门槛再高就漏了）。

        参数
        ----
        blur : 工作分辨率下的灰度图（已经模糊过）

        返回
        ----
        [(票数, x, y), ...]，最多 fallback_candidates 个。
        """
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
                # bincount 比 np.add.at 快一个数量级
                accumulator += np.bincount(
                    yi[ok] * width + xi[ok], minlength=height * width
                )
        accumulator = cv2.GaussianBlur(
            accumulator.reshape(height, width), (0, 0), 3
        )

        ratio = max(0.10, min(self.peak_ratio, 0.20))
        dilated = cv2.dilate(accumulator, np.ones((_VOTE_NMS, _VOTE_NMS), np.uint8))
        mask = (accumulator >= dilated - 1e-6) & (
            accumulator >= accumulator.max() * ratio
        )
        py, px = np.where(mask)
        candidates = sorted(
            [
                (float(accumulator[y, x]), int(x), int(y))
                for y, x in zip(py, px)
            ],
            key=lambda item: -item[0],
        )
        return candidates[: self.fallback_candidates]

    @staticmethod
    def _pair_consistent(first: Ring, second: Ring, max_spacing_ratio: float) -> bool:
        """两个未编号目标像不像同一排的相邻靶标（过滤随机 partial）。

        参数
        ----
        first, second     : 两个 Ring（未编号）
        max_spacing_ratio : spacing/(2*平均半径) 的上限。回退路径用 2.40；
                            数字路径放宽到 3.40，允许“只看见 1、3 号、中间被挡”。

        返回
        ----
        间距比在 1.10~上限、且两半径比 < 1.6 才返回 True。
        """
        spacing = float(np.hypot(second.cx - first.cx, second.cy - first.cy))
        mean_radius = 0.5 * (float(first.radius) + float(second.radius))
        if mean_radius <= 1e-6:
            return False
        ratio = spacing / (2.0 * mean_radius)
        if ratio < 1.10 or ratio > float(max_spacing_ratio):
            return False
        smaller = min(float(first.radius), float(second.radius))
        larger = max(float(first.radius), float(second.radius))
        if larger / max(smaller, 1e-6) >= 1.6:
            return False
        return True

    def _nms_ring_candidates(self, candidates: list[_RingCand]) -> list[_RingCand]:
        """按中心距去重：同一个靶标的多道环只留证据最强的一个。

        参数
        ----
        candidates : 已经通过环带验证的候选

        返回
        ----
        list[_RingCand]，按得分从高到低，最多 8 个。
        """
        order = sorted(candidates, key=lambda candidate: -candidate.score)
        kept: list[_RingCand] = []
        for candidate in order:
            if len(kept) >= 8:
                break
            too_close = False
            for other in kept:
                distance = float(
                    np.hypot(candidate.cx - other.cx, candidate.cy - other.cy)
                )
                # 用“较大的那个半径”做尺度：同一个靶标内圈/外圈各出一个候选时，
                # 两个半径可能差一倍，按平均值会漏合并；相邻靶标间距约 3.2R，不会误合
                if distance <= 0.9 * max(candidate.radius, other.radius):
                    too_close = True
                    break
            if not too_close:
                kept.append(candidate)
        return kept

    def _pick_ring_triple(
        self, candidates: list[_RingCand]
    ) -> tuple[list[_RingCand], float] | None:
        """在环候选里枚举三点组合，取几何得分最高的一组。

        参数
        ----
        candidates : 已通过环带验证、去过重的环候选

        返回
        ----
        (按 cx 从左到右的三个候选, 0~1 得分) 或 None。
        """
        if len(candidates) < 3:
            return None
        pool = sorted(candidates, key=lambda candidate: -candidate.score)[:8]
        best: list[_RingCand] | None = None
        best_score = -1.0
        count = len(pool)
        for a in range(count - 2):
            for b in range(a + 1, count - 1):
                for c in range(b + 1, count):
                    points = sorted(
                        (pool[a], pool[b], pool[c]), key=lambda item: item.cx
                    )
                    score = self._score_ring_triple(points[0], points[1], points[2])
                    if score is not None and score > best_score:
                        best_score = score
                        best = points
        if best is None:
            return None
        return best, best_score

    def _score_ring_triple(
        self, p1: _RingCand, p2: _RingCand, p3: _RingCand
    ) -> float | None:
        """判断三个环候选是不是一组靶标，是就返回得分。

        判据：共线、间距比 0.5~2.0、三个半径比 < 1.6、
        spacing/(2*半径) 在 1.25~2.2（规则值约 1.58）。

        参数
        ----
        p1, p2, p3 : 已按 cx 从左到右排好的环候选

        返回
        ----
        0~1 得分；几何不成立返回 None。
        """
        d1 = float(np.hypot(p2.cx - p1.cx, p2.cy - p1.cy))
        d2 = float(np.hypot(p3.cx - p2.cx, p3.cy - p2.cy))
        if d1 < 1.0 or d2 < 1.0:
            return None
        if p3.cx - p1.cx < 1.0:
            return None
        if max(d1, d2) / min(d1, d2) > 2.0:
            return None
        spacing = 0.5 * (d1 + d2)
        radii = (float(p1.radius), float(p2.radius), float(p3.radius))
        median_radius = float(np.median(radii))
        if median_radius < 2.0:
            return None
        if max(radii) / min(radii) > 1.6:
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
        evidence = sum(
            min(1.0, candidate.good_dirs / 16.0)
            for candidate in (p1, p2, p3)
        ) / 3.0
        return (
            0.30 * collinear
            + 0.20 * balance
            + 0.20 * radius_uniform
            + 0.15 * rule_fit
            + 0.15 * evidence
        )


# ====================================================================== 工具函数
def _to_gray(frame: np.ndarray) -> np.ndarray:
    """把输入转成灰度图；已经是单通道就直接用。

    参数
    ----
    frame : BGR 或灰度图

    返回
    ----
    灰度图（uint8）。
    """
    if frame.ndim == 2:
        return frame
    if frame.shape[2] == 4:
        # 有的相机/录像给 BGRA，直接按 BGR 转会报错
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)


def _in_range(value: float, limits: tuple[float, float]) -> bool:
    """判断数值是否落在闭区间 [低, 高] 内。

    参数
    ----
    value  : 待判断的数值
    limits : (低, 高) 闭区间

    返回
    ----
    bool
    """
    return limits[0] <= value <= limits[1]


def _surround_median(
    image: np.ndarray, x0: int, y0: int, x1: int, y1: int, pad: int
) -> float | None:
    """取矩形外扩一圈后的亮度中位数（去掉矩形内部）。

    参数
    ----
    image    : 灰度图
    x0,y0,x1,y1 : 数字外框（右开、下开）
    pad      : 向外扩多少像素

    返回
    ----
    中位灰度；取样太少时返回 None。
    """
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
    """三个点（按 cx 排好）的相邻中心距平均值。

    参数
    ----
    points : 有三个 cx/cy 字段的对象（_Digit 或 _RingCand）

    返回
    ----
    平均间距（像素）。
    """
    d1 = float(np.hypot(points[1].cx - points[0].cx, points[1].cy - points[0].cy))
    d2 = float(np.hypot(points[2].cx - points[1].cx, points[2].cy - points[1].cy))
    return 0.5 * (d1 + d2)


def _ring_dict(ring: Ring) -> dict:
    """Ring -> 调试用 dict（JSON 友好）。"""
    return {
        "number": int(ring.number),
        "cx": float(ring.cx),
        "cy": float(ring.cy),
        "radius": float(ring.radius),
        "circles": int(ring.circles),
        "score": float(ring.score),
    }


def _digit_ring_dict(ring: Ring | None, digit: _Digit) -> dict:
    """数字锚点 + 生成的 Ring -> 调试用 dict。"""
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
    """画出检测到的放置点，调试用。标签只用 ASCII。

    参数
    ----
    frame_bgr : 原始画面
    rings     : detect() 的返回值

    返回
    ----
    画好圈的副本（不改原图）。number=0 显示 #?。
    """
    out = frame_bgr.copy()
    width = out.shape[1]
    cv2.line(out, (width // 2, 0), (width // 2, out.shape[0]), (255, 255, 255), 1)
    for ring in rings:
        center = (int(ring.cx), int(ring.cy))
        radius = max(2, int(ring.radius))
        cv2.circle(out, center, radius, (255, 128, 0), 2)
        # 中心点画大一点、橙色实心：小尺寸下红点太小，根本看不出圆心在哪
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

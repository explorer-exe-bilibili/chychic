"""C 区圆环检测：梯度中心投票 + 径向剖面验证。

实物长什么样
    白纸上印着五六道很密的黑色同心圆，圆心印着数字 1/2/3；三个靶标横排，
    间距 150mm。图案线条细、在 1280×720 上只有一两像素宽。

为什么不用霍夫圆（试过，不行）
    霍夫对"密而细的同心圆"很不友好：它会把每一道圆环各拟合成一个圆，圆心
    互相错开几十像素，导致一帧报出八、九个重叠的假靶标，而且**帧间乱跳**——
    对准时圆心一直在动，`align_three` 拿到的 mean/skew 全是噪声。

现在怎么找
    同心圆有个很强的性质：**每一条边缘的梯度方向都指向同一个圆心**。所以

    1. 算 Sobel，取梯度最强的若干像素（默认前 8%）；
    2. 让每个边缘像素沿梯度（正反两侧）向里/向外投票，累加成一张"圆心票数图"；
    3. 票数图的局部极大值就是候选圆心；
    4. 对每个候选，沿半径取一圈灰度剖面：**真靶标会出现很多次明暗交替**
       （实测真靶标 5~8 次，白纸/地面/靶标之间只有 1 次），顺便量出外径。

    实测这张画面：投票 19ms，前三个峰值正好是三个靶标，后续候选的交替次数
    全是 1，区分得非常干净。

代价
    半分辨率下每帧约 25~30ms，比原来的霍夫略慢，但圆心稳定、不跳。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

#: 三个放置点的编号，车**左转正对托盘之后**从左到右的顺序。
#: 沿黑线行驶时依次遇到 1、2、3（视频 4:37 / 4:39 / 4:41）；左转 90 度正对
#: 托盘后，原来「更靠前」的那个跑到右手边，所以正对时从左到右是 1、2、3。
RING_NUMBERS: tuple[int, ...] = (1, 2, 3)


@dataclass(frozen=True)
class Ring:
    """一个放置点。长度单位是像素（原始画面，不是缩放后的）。"""

    number: int  # 环内印的编号
    cx: float
    cy: float
    radius: float  # 外圈半径
    circles: int  # 径向剖面上明暗交替了几次（= 大致几道环）
    score: float  # 圆心票数，可以当置信度看

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、0 正中、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        return (
            f"#{self.number} off={self.offset(frame_width):+.2f} "
            f"r={self.radius:.0f} 环数={self.circles} 票={self.score:.0f}"
        )


class RingDetector:
    """梯度投票找圆心，再用径向剖面确认是不是同心圆靶标。

    参数
    ----
    downscale          : 先缩小几倍再算，省时间（0.5 精度已经够）
    edge_percentile    : 只让梯度最强的这部分像素投票（92 = 前 8%）
    vote_step          : 投票时沿梯度每走几像素投一票
    peak_ratio         : 票数达到最高峰的多少倍才算候选
    min_alternations   : 径向剖面至少明暗交替几次才算靶标（真靶标 5~8）
    min_contrast       : 剖面灰度标准差下限，太"平"的不要
    max_candidates     : 最多验证几个候选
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
    ) -> None:
        #: 检测用的短边像素数。投票开销和"短边立方"成正比，所以固定工作分辨率
        #: 而不是固定缩放比：1280x720 会缩到约 0.29 倍，763x463 缩到 0.45 倍，
        #: 两种情况下每帧耗时都在 20ms 左右。
        self.target_short = int(target_short)
        self.downscale = None if downscale is None else float(downscale)
        self.edge_percentile = float(edge_percentile)
        self.vote_step = max(1, int(vote_step))
        self.peak_ratio = float(peak_ratio)
        self.min_alternations = int(min_alternations)
        self.min_contrast = float(min_contrast)
        self.max_candidates = int(max_candidates)
        #: 每几次调用才真正跑一遍检测。半分辨率下投票约 20~40ms，每帧都跑会把
        #: 视觉线程拖慢一半；对准用 15Hz 的位置完全够，所以默认隔一次跑一次。
        self.interval = max(1, int(interval))
        self._calls = 0
        self._last: list[Ring] = []
        self.max_radius_frac = float(max_radius_frac)

    # ---------------------------------------------------------------- 检测
    def detect(self, frame_bgr: np.ndarray) -> list[Ring]:
        """返回画面里的靶标，按从左到右排序并贴上编号。"""
        if frame_bgr is None:
            return []
        self._calls += 1
        if self._calls % self.interval != 0:
            return self._last
        rings = self._detect_once(frame_bgr)
        self._last = rings
        return rings

    def _detect_once(self, frame_bgr) -> list[Ring]:
        if self.downscale is not None:
            ds = self.downscale
        else:
            short = min(frame_bgr.shape[:2])
            ds = max(0.15, min(1.0, self.target_short / float(short)))
        self._ds = ds
        small = (frame_bgr if ds >= 0.999
                 else cv2.resize(frame_bgr, None, fx=ds, fy=ds, interpolation=cv2.INTER_AREA))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (3, 3), 0)
        h, w = blur.shape

        cands = self._vote_centers(blur)
        if not cands:
            return []

        scale_back = 1.0 / self._ds
        found: list[Ring] = []
        for score, cx, cy in cands[: self.max_candidates]:
            alternations, contrast, outer = self._profile(gray, cx, cy)
            if alternations < self.min_alternations or contrast < self.min_contrast:
                continue
            found.append((score, cx, cy, outer, alternations))

        found.sort(key=lambda t: t[1])          # 从左到右
        return [
            Ring(
                number=RING_NUMBERS[i] if i < len(RING_NUMBERS) else i + 1,
                cx=cx * scale_back,
                cy=cy * scale_back,
                radius=outer * scale_back,
                circles=int(alternations),
                score=float(score),
            )
            for i, (score, cx, cy, outer, alternations) in enumerate(found)
        ]

    # ---------------------------------------------------------------- 内部
    def _vote_centers(self, blur: np.ndarray):
        """梯度投票，返回按票数从高到低的候选圆心 [(票数, x, y), ...]。"""
        gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(gx, gy)
        h, w = blur.shape
        ys, xs = np.where(mag > np.percentile(mag, self.edge_percentile))
        if len(xs) < 50:
            return []
        safe = np.maximum(mag[ys, xs], 1e-3)
        ux = gx[ys, xs] / safe
        uy = gy[ys, xs] / safe

        acc = np.zeros(h * w, np.float32)
        r_max = int(min(h, w) * self.max_radius_frac)
        for r in range(4, r_max, self.vote_step):
            for sign in (1, -1):
                xi = np.round(xs + sign * r * ux).astype(np.int32)
                yi = np.round(ys + sign * r * uy).astype(np.int32)
                ok = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
                # bincount 比 np.add.at 快一个数量级
                acc += np.bincount(yi[ok] * w + xi[ok], minlength=h * w)
        acc = cv2.GaussianBlur(acc.reshape(h, w), (0, 0), 3)

        dil = cv2.dilate(acc, np.ones((17, 17), np.uint8))
        mask = (acc >= dil - 1e-6) & (acc >= acc.max() * self.peak_ratio)
        py, px = np.where(mask)
        cands = sorted(
            [(float(acc[y, x]), int(x), int(y)) for y, x in zip(py, px)],
            key=lambda t: -t[0],
        )
        return cands

    @staticmethod
    def _profile(gray: np.ndarray, cx: float, cy: float, r_max: float = 80.0):
        """沿半径取灰度剖面，返回 (明暗交替次数, 对比度, 外径)。

        一次性把所有采样点铺开算（numpy 向量化），比逐半径循环快一个数量级：
        这个函数每个候选都要调一次，写成 Python 循环会成为整帧的瓶颈。
        """
        h, w = gray.shape
        radii = np.arange(4.0, r_max, 1.5)
        ang = np.linspace(0.0, 2.0 * np.pi, 128, endpoint=False)
        cos, sin = np.cos(ang), np.sin(ang)
        xs = np.round(cx + radii[:, None] * cos[None, :]).astype(np.int32)
        ys = np.round(cy + radii[:, None] * sin[None, :]).astype(np.int32)
        ok = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
        rows_ok = ok.mean(axis=1) >= 0.6
        if not rows_ok.any():
            return 0, 0.0, 0.0
        bad = np.where(~rows_ok)[0]
        n = int(bad[0]) if len(bad) else len(radii)
        if n < 15:
            return 0, 0.0, 0.0
        xi = np.clip(xs[:n], 0, w - 1)
        yi = np.clip(ys[:n], 0, h - 1)
        vals = np.where(ok[:n], gray[yi, xi], np.nan)
        prof = np.nanmean(vals, axis=1)
        rs = radii[:n]

        centered = prof - prof.mean()
        alternations = int(np.sum(np.diff(np.sign(centered)) != 0))
        contrast = float(prof.std())

        # 外径 = 环带结束的半径。环带内灰度沿半径剧烈交替（导数大），出了靶标
        # 就是平坦的地面（导数接近 0）。所以看**平滑后的径向导数**：从外往里
        # 找第一个"导数还够大"的位置，就是外沿。
        # 不用"偏离均值"判据：靶标外面的地面本来就和画面均值不一样，会一路
        # 撑到剖面尽头（实测半径被撑成 174px，真实只有 62px）。
        if len(prof) >= 5:
            deriv = np.abs(np.diff(prof))
            kern = np.ones(3) / 3.0
            deriv = np.convolve(deriv, kern, mode="same")
            thr = 0.30 * float(deriv.max())
            idx = np.where(deriv > thr)[0]
            outer = float(rs[int(idx[-1]) + 1]) if len(idx) else float(rs[-1])
        else:
            outer = float(rs[-1])
        return alternations, contrast, outer

    @staticmethod
    def find(rings: list[Ring], number: int) -> Ring | None:
        for ring in rings:
            if ring.number == number:
                return ring
        return None


def draw(frame_bgr: np.ndarray, rings: list[Ring]) -> np.ndarray:
    """画出检测到的放置点，调试用。标签只用 ASCII。"""
    out = frame_bgr.copy()
    w = out.shape[1]
    cv2.line(out, (w // 2, 0), (w // 2, out.shape[0]), (255, 255, 255), 1)
    for ring in rings:
        center = (int(ring.cx), int(ring.cy))
        cv2.circle(out, center, int(ring.radius), (255, 128, 0), 2)
        # 中心点画大一点、橙色实心：小尺寸下红点太小，根本看不出圆心在哪
        r_dot = max(5, int(ring.radius * 0.14))
        cv2.circle(out, center, r_dot, (0, 165, 255), -1, cv2.LINE_AA)
        cv2.putText(
            out,
            f"#{ring.number} off={ring.offset(w):+.2f} n={ring.circles}",
            (center[0] - 40, center[1] - int(ring.radius) - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 128, 0),
            2,
        )
    return out

"""C 区圆环检测：找放置点，并按从左到右的顺序贴上编号。

实物长什么样
    不是"蓝外环/绿中环/红内环"那种彩色圆，而是**一张白纸上印的六七道
    黑色细同心圆**，圆心印着数字 1/2/3。实测截图（track.mp4 第 446 帧）
    上每个靶标直径 50 像素左右，三道之间间距 150mm。

怎么找
    灰度 + 中值滤波后跑霍夫圆，会一次找出六七道同心圆；把圆心聚在一起
    的归成一组，组内圆数太少的是噪声（真靶标至少 3 道）。外圈半径取组内
    最大值。

为什么不认数字
    数字又小又斜，640×480 下 OCR 基本不靠谱。但三个靶标是等距排列的，
    顺序固定，所以按画面里的横向位置推编号，比认数字稳得多。
    规则附录里三处缺口从左到右印的是 3、2、1，默认按这个来。

为什么半径用画面高度比例
    摄像头一换、装高一点低一点，靶标在画面里的像素大小就变了。
    写死像素范围换个机位就废，用比例省事。

干扰长什么样（2026-12 实测）
    光靠「几道同心圆」会把**黑色线缆的弯环**和**叉子的圆角**当成靶标：
    实测一张 C 区画面里霍夫同时报了两个假环（线缆一个、叉子一个）。所以
    加了三道闸：整圆必须在画面内、圆心附近必须是浅色纸面（排除黑叉子和
    深色线缆）、一帧里至少 ``min_targets`` 个候选（C 区本来就是三个一排，
    孤零零的一个基本都是干扰）。真靶标更远、更小的时候如果被误杀，
    把 ``min_targets`` 调回 1 或者把 ``min_inner`` 调低即可。
"""

from __future__ import annotations

import math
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
    circles: int  # 这一组里检测到几道同心圆
    score: float  # 霍夫累加器强度之和，可以当置信度看

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        return (
            f"#{self.number} off={self.offset(frame_width):+.2f} "
            f"r={self.radius:.0f} 圆数={self.circles} 强度={self.score:.0f}"
        )


class RingDetector:
    """按同心圆结构找放置点，再按从左到右的顺序贴编号。"""

    def __init__(
        self,
        min_radius_frac: float = 0.015,
        max_radius_frac: float = 0.20,
        downscale: float = 0.5,
        dp: float = 1.2,
        param1: float = 120.0,
        param2: float = 20.0,
        min_dist_frac: float = 0.008,
        merge_frac: float = 0.45,
        min_circles: int = 3,
        min_inner: float = 95.0,
        min_targets: int = 2,
    ) -> None:
        self.min_radius_frac = min_radius_frac
        self.max_radius_frac = max_radius_frac
        self.downscale = downscale
        self.dp = dp
        self.param1 = param1
        self.param2 = param2
        #: 霍夫圆的圆心最小间距。**必须给小**：同心圆之间只差几个像素，
        #: 给大了每个靶标只会返回一道圆，后面的「至少 3 道」判据就全废。
        self.min_dist_frac = min_dist_frac
        #: 两圆心距离小于「较大半径 × merge_frac」就归成同一组
        self.merge_frac = merge_frac
        #: 一组里至少几道同心圆才算真靶标
        self.min_circles = min_circles
        #: 圆心附近（0.45r）的平均灰度下限：真靶标是白纸，黑叉子/深色线缆过不了
        self.min_inner = min_inner
        #: 一帧里至少要有几个候选靶标才认。C 区本来就是三个一排，少于两个
        #: 的孤立检测基本都是干扰（实测叉子的圆角、线缆的弯环都能骗过霍夫）。
        self.min_targets = min_targets

    def detect(self, frame_bgr: np.ndarray) -> list[Ring]:
        """返回画面里的放置点，按从左到右排序并贴上编号。"""
        if frame_bgr is None:
            return []
        h, w = frame_bgr.shape[:2]
        if self.downscale != 1.0:
            small = cv2.resize(frame_bgr, None, fx=self.downscale, fy=self.downscale)
        else:
            small = frame_bgr
        sh, sw = small.shape[:2]

        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)

        min_r = max(4, int(sh * self.min_radius_frac))
        max_r = max(min_r + 4, int(sh * self.max_radius_frac))

        circles = cv2.HoughCircles(
            gray,
            cv2.HOUGH_GRADIENT,
            dp=self.dp,
            minDist=max(3, int(sh * self.min_dist_frac)),
            param1=self.param1,
            param2=self.param2,
            minRadius=min_r,
            maxRadius=max_r,
        )
        if circles is None:
            return []

        groups: list[dict] = []
        for cx, cy, r in circles[0]:
            placed = False
            for g in groups:
                limit = max(r, g["r"]) * self.merge_frac
                if (cx - g["cx"]) ** 2 + (cy - g["cy"]) ** 2 <= limit * limit:
                    n = g["n"]
                    g["cx"] = (g["cx"] * n + cx) / (n + 1)
                    g["cy"] = (g["cy"] * n + cy) / (n + 1)
                    g["r"] = max(g["r"], r)
                    g["n"] = n + 1
                    g["radii"].append(float(r))
                    placed = True
                    break
            if not placed:
                groups.append(
                    {
                        "cx": float(cx),
                        "cy": float(cy),
                        "r": float(r),
                        "n": 1,
                        "radii": [float(r)],
                    }
                )

        targets = []
        for g in groups:
            distinct = _count_distinct(g["radii"])
            if distinct < self.min_circles:
                continue
            # 同心圆的半径不会差太多；差距大的说明是把背景里的圆凑到一起了
            rmin, rmax = min(g["radii"]), max(g["radii"])
            if rmin > 0 and rmax / rmin > 2.5:
                continue
            if not self._looks_printed(gray, g):
                continue
            g["distinct"] = distinct
            g["score"] = float(sum(1 for _ in g["radii"]))
            targets.append(g)

        targets.sort(key=lambda g: g["cx"])
        # 孤立的一个「环」基本都是干扰：C 区永远是一排好几个
        if len(targets) < self.min_targets:
            return []

        scale = 1.0 / self.downscale
        rings: list[Ring] = []
        for i, g in enumerate(targets):
            number = RING_NUMBERS[i] if i < len(RING_NUMBERS) else i + 1
            rings.append(
                Ring(
                    number=number,
                    cx=g["cx"] * scale,
                    cy=g["cy"] * scale,
                    radius=g["r"] * scale,
                    circles=int(g["distinct"]),
                    score=g["score"],
                )
            )
        return rings

    def _looks_printed(self, gray, g: dict) -> bool:
        """中心必须是浅色纸面——用来排除黑色叉子、深色线缆这类干扰。

        真正的放置靶标是白纸上印的黑同心圆，圆心附近是纸（或被物料挡住，
        那是 B 区的情况，这里只服务 C 区）；叉子的圆角、线缆的弯环虽然能被
        霍夫凑成同心圆，但圆心落在深色物体上，平均灰度很低。
        """
        cx, cy, r = g["cx"], g["cy"], g["r"]
        h, w = gray.shape[:2]
        # 整个圆必须落在画面内：贴着画面边缘的「半圆」多半是别的东西的轮廓，
        # 而且真要对准它也不需要它压在边上。
        if cx - r < 0 or cy - r < 0 or cx + r >= w or cy + r >= h:
            return False
        ir = max(2.0, 0.45 * r)
        x0, x1 = max(0, int(cx - ir)), min(w, int(cx + ir) + 1)
        y0, y1 = max(0, int(cy - ir)), min(h, int(cy + ir) + 1)
        if x1 - x0 < 3 or y1 - y0 < 3:
            return False
        yy, xx = np.mgrid[y0:y1, x0:x1]
        mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= ir * ir
        if mask.sum() < 8:
            return False
        return float(gray[y0:y1, x0:x1][mask].mean()) >= self.min_inner

    @staticmethod
    def find(rings: list[Ring], number: int) -> Ring | None:
        for ring in rings:
            if ring.number == number:
                return ring
        return None


def _count_distinct(radii: list[float], tol: float = 0.2) -> int:
    """把一堆半径按接近程度去重，返回大致有几道不同的同心圆。"""
    distinct: list[float] = []
    for r in sorted(radii):
        for d in distinct:
            if abs(r - d) <= d * tol:
                break
        else:
            distinct.append(r)
    return len(distinct)


def draw(frame_bgr: np.ndarray, rings: list[Ring]) -> np.ndarray:
    """画出检测到的放置点，调试用。标签只用 ASCII。"""
    out = frame_bgr.copy()
    w = out.shape[1]
    cv2.line(out, (w // 2, 0), (w // 2, out.shape[0]), (255, 255, 255), 1)
    for ring in rings:
        center = (int(ring.cx), int(ring.cy))
        cv2.circle(out, center, int(ring.radius), (255, 128, 0), 2)
        cv2.circle(out, center, 3, (0, 0, 255), -1)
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

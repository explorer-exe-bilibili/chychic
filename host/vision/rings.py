"""C 区圆环检测：定位三个放置点，并给出它们的编号。

场地长什么样
    C 区物料盘 580×150，上面等间距（300 mm）排三个放置点。每个放置点是
    三个同心圆环：红小 Ø53、绿中 Ø75、蓝大 Ø95，环里印着编号。

为什么只认最外圈的蓝环
    蓝环最大最好找，而且三个放置点之间隔着 300 mm，蓝环的直径 95 mm，
    不会互相粘在一起。红环和绿环是判分用的（落进哪一圈算几分），
    定位用不着，所以只在调试时顺手统计一下。

编号从哪来
    规则附图里三个放置点从左到右印的是 **3、2、1**（不是 1、2、3！）。
    这张图是官方给的，但现场实物会不会换顺序不确定，所以做成常量
    ``RING_NUMBERS``，默认按附图，需要时改一行。
    真要上数字识别，把 ``assign_numbers`` 换掉即可，其余代码不用动。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

#: 圆环的 HSV 区间。圆环是印在板子上的细线，和 B/C 区物料的颜色不是一回事，
#: 所以单独一套，别跟 vision/blocks.py 的混用。
RING_RANGES: dict[str, tuple] = {
    "blue": (((100, 90, 60), (125, 255, 255)),),
    "green": (((45, 80, 60), (85, 255, 255)),),
    "red": (((0, 100, 60), (10, 255, 255)), ((170, 100, 60), (180, 255, 255))),
}

#: 三个放置点的编号，从左到右。规则附图是 3、2、1。
RING_NUMBERS: tuple[int, ...] = (3, 2, 1)


@dataclass(frozen=True)
class Ring:
    """一个放置点。长度单位是像素。"""

    number: int  # 环内印的编号
    cx: float
    cy: float
    radius: float  # 蓝环外径的像素半径
    colors: tuple[str, ...]  # 这一组里认出哪几个环，调试用

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def describe(self, frame_width: int) -> str:
        return (
            f"#{self.number} off={self.offset(frame_width):+.2f} "
            f"r={self.radius:.0f}px 环={','.join(self.colors)}"
        )


class RingDetector:
    """按最外圈蓝环找放置点，再按从左到右的顺序贴编号。"""

    def __init__(
        self,
        min_radius_px: int = 6,
        max_radius_px: int = 400,
        merge_frac: float = 0.7,
        min_fill: float = 0.30,
    ) -> None:
        self.min_radius_px = min_radius_px
        self.max_radius_px = max_radius_px
        #: 两个圆心距离小于「较大半径 × merge_frac」就算同一个放置点
        self.merge_frac = merge_frac
        self.min_fill = min_fill

    @staticmethod
    def _mask(hsv: np.ndarray, ranges) -> np.ndarray:
        mask = None
        for lo, hi in ranges:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        return mask

    def _circles(self, mask: np.ndarray) -> list[tuple[float, float, float]]:
        """返回 [(cx, cy, r), ...]。用外轮廓的最小外接圆近似。"""
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        clean = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out: list[tuple[float, float, float]] = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area <= 0:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            if not (self.min_radius_px <= radius <= self.max_radius_px):
                continue
            # 圆环是细线，轮廓面积远小于外接圆；太小的直接扔掉
            if area < np.pi * radius * radius * self.min_fill * 0.15:
                continue
            out.append((float(cx), float(cy), float(radius)))
        return out

    def detect(self, frame_bgr: np.ndarray) -> list[Ring]:
        """返回画面里的放置点，按从左到右排序并贴上编号。"""
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        found: dict[str, list[tuple[float, float, float]]] = {
            name: self._circles(self._mask(hsv, ranges)) for name, ranges in RING_RANGES.items()
        }

        # 以蓝环为骨架聚簇，绿环和红环并到最近的蓝环上
        groups: list[dict] = []
        for cx, cy, radius in found["blue"]:
            for group in groups:
                limit = max(radius, group["r"]) * self.merge_frac
                if (cx - group["cx"]) ** 2 + (cy - group["cy"]) ** 2 <= limit * limit:
                    group["r"] = max(group["r"], radius)
                    group["cx"] = (group["cx"] + cx) * 0.5
                    group["cy"] = (group["cy"] + cy) * 0.5
                    break
            else:
                groups.append({"cx": cx, "cy": cy, "r": radius, "colors": ["blue"]})

        for name in ("green", "red"):
            for cx, cy, radius in found[name]:
                best, best_d2 = None, None
                for group in groups:
                    d2 = (cx - group["cx"]) ** 2 + (cy - group["cy"]) ** 2
                    limit = max(radius, group["r"]) * self.merge_frac
                    if d2 <= limit * limit and (best_d2 is None or d2 < best_d2):
                        best, best_d2 = group, d2
                if best is not None:
                    best["colors"].append(name)

        groups.sort(key=lambda g: g["cx"])
        rings: list[Ring] = []
        for index, group in enumerate(groups):
            number = RING_NUMBERS[index] if index < len(RING_NUMBERS) else index + 1
            rings.append(
                Ring(
                    number=number,
                    cx=group["cx"],
                    cy=group["cy"],
                    radius=group["r"],
                    colors=tuple(group["colors"]),
                )
            )
        return rings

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
        cv2.putText(
            out,
            f"#{ring.number} {ring.offset(w):+.2f}",
            (center[0] - 24, center[1] - int(ring.radius) - 6),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 128, 0),
            1,
        )
    return out

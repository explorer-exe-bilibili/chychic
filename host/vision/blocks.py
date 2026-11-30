"""A 区物块检测：黄、红两色。

为什么全用 HSV 不用 RGB
    场地灯是暖白的，同一个物块在白天和场地灯下的 RGB 值能差一大截，
    阈值换个场地就废。HSV 把「是什么颜色」（H）和「多亮」（S/V）分开，
    只调 H 一个量就能跟着灯走。

红色的坑
    红色在色相环上跨 0 度：0~10 和 170~180 两段都是红，只取一段会漏掉
    偏紫或偏橙的那半边。所以 RED_RANGES 是两段，掩膜要合起来。

输出的坐标
    cx 是像素中心，用 offset() 换成 -1（最左）~ +1（最右）的相对偏移，
    这样换分辨率（640×480 / 1280×720）不用改阈值。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

#: HSV 阈值，(lower, upper)。H 取 0~179，S/V 取 0~255。
#: 改了这里记得同步 tools/color_tune.py 打印出来的值。
RED_RANGES = (((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (180, 255, 255)))
YELLOW_RANGES = (((20, 80, 80), (35, 255, 255)),)

COLOR_CN = {"red": "红", "yellow": "黄"}


@dataclass(frozen=True)
class Block:
    """一个物块的检测结果。所有长度单位是像素。"""

    color: str  # "red" / "yellow"
    cx: float  # 外接框中心横坐标
    cy: float  # 外接框中心纵坐标
    width: int
    height: int
    area: int  # 轮廓面积
    fill: float  # area / 外接框面积，越接近 1 越像实心色块

    def offset(self, frame_width: int) -> float:
        """相对画面中线的横向偏移，-1 最左、0 正中、+1 最右。"""
        return (self.cx - frame_width * 0.5) / (frame_width * 0.5)

    def bottom(self) -> float:
        """外接框下沿。物块在地上，这个值越大离车越近，可当粗测距用。"""
        return self.cy + self.height * 0.5


class BlockDetector:
    """黄/红物块检测器。

    min_area_frac 用画面面积的比例而不是绝对像素，换分辨率不用重调。
    fill 过滤掉细长的干扰（比如黄色横幅、红色队服）：实心方块的 fill
    一般在 0.6 以上，细长条的 fill 很低。
    """

    def __init__(
        self,
        min_area_frac: float = 0.0015,
        min_fill: float = 0.45,
        max_aspect: float = 3.0,
        roi_top: float = 0.25,
        open_ksize: int = 3,
        close_ksize: int = 5,
    ) -> None:
        self.min_area_frac = min_area_frac
        self.min_fill = min_fill
        self.max_aspect = max_aspect
        self.roi_top = roi_top
        self._open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_ksize, open_ksize))
        self._close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_ksize, close_ksize))

    # -- 掩膜 -----------------------------------------------------------
    @staticmethod
    def _mask(hsv: np.ndarray, ranges) -> np.ndarray:
        """把若干段 HSV 区间合成一张掩膜。ranges 为 ((lo, hi), ...)。"""
        mask = None
        for lo, hi in ranges:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        return mask

    def masks(self, frame_bgr: np.ndarray) -> dict[str, np.ndarray]:
        """返回 {"red": mask, "yellow": mask}，已做开闭运算。调试时直接显示它。"""
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        h = frame_bgr.shape[0]
        out: dict[str, np.ndarray] = {}
        for name, ranges in (("red", RED_RANGES), ("yellow", YELLOW_RANGES)):
            mask = self._mask(hsv, ranges)
            if self.roi_top > 0.0:
                mask[: int(h * self.roi_top), :] = 0
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._open)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close)
            out[name] = mask
        return out

    # -- 检测 -----------------------------------------------------------
    def detect(self, frame_bgr: np.ndarray) -> list[Block]:
        """返回画面里所有像物块的色块，按面积从大到小（近的在前）。"""
        h, w = frame_bgr.shape[:2]
        min_area = max(1, int(w * h * self.min_area_frac))
        found: list[Block] = []

        for color, mask in self.masks(frame_bgr).items():
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(contour)
                if bw == 0 or bh == 0:
                    continue
                fill = area / float(bw * bh)
                if fill < self.min_fill:
                    continue
                if max(bw, bh) / float(min(bw, bh)) > self.max_aspect:
                    continue
                found.append(
                    Block(
                        color=color,
                        cx=x + bw * 0.5,
                        cy=y + bh * 0.5,
                        width=bw,
                        height=bh,
                        area=int(area),
                        fill=fill,
                    )
                )

        found.sort(key=lambda b: b.area, reverse=True)
        return found

    def nearest(self, blocks: list[Block]) -> Block | None:
        """按外接框下沿挑最靠前（离车最近）的那个。"""
        return max(blocks, key=lambda b: b.bottom()) if blocks else None


def draw(frame_bgr: np.ndarray, blocks: list[Block]) -> np.ndarray:
    """在画面上画出检测结果，调试和调参用。返回新图，不改原图。

    标签只用 ASCII：cv2.putText 的 Hershey 字体画不出中文，写中文会变成方块。
    """
    out = frame_bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
    for block in blocks:
        x = int(block.cx - block.width / 2)
        y = int(block.cy - block.height / 2)
        color = (0, 0, 255) if block.color == "red" else (0, 255, 255)
        cv2.rectangle(out, (x, y), (x + block.width, y + block.height), color, 2)
        tag = "R" if block.color == "red" else "Y"
        label = f"{tag} off={block.offset(w):+.2f}"
        cv2.putText(out, label, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    return out

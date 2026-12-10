"""物块检测：A 区的黄/红方块，B/C 区的绿/深蓝/浅蓝物料。

为什么全用 HSV 不用 RGB
    场地灯是暖白的，同一个物块在白天和场地灯下的 RGB 值能差一大截，
    阈值换个场地就废。HSV 把「是什么颜色」（H）和「多亮」（S/V）分开，
    只调 H 一个量就能跟着灯走。

红色的坑
    红色在色相环上跨 0 度：0~10 和 170~180 两段都是红，只取一段会漏掉
    偏紫或偏橙的那半边。所以 red 是两段，掩膜要合起来。

深蓝 vs 浅蓝
    这两个色相几乎一样，差在**明度和饱和度**上：深蓝 S 高 V 低，
    浅蓝 S 低 V 高。场地灯会把 V 整体抬上去，所以这一对必须拿实物在
    场地灯下用 tools/color_tune.py 现调，下面给的范围只是起点。

输出的坐标
    cx 是像素中心，用 offset() 换成 -1（最左）~ +1（最右）的相对偏移，
    这样换分辨率（640×480 / 1280×720）不用改阈值。
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

#: 全部颜色的 HSV 区间，(lower, upper)，H 取 0~179、S/V 取 0~255。
#: 改这里之后记得跑一遍 tools/color_tune.py 核对。
COLOR_RANGES: dict[str, tuple] = {
    # A 区障碍物
    "red": (((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (180, 255, 255))),
    "yellow": (((20, 80, 80), (35, 255, 255)),),
    # B/C 区物料：绿、深蓝、浅蓝
    "green": (((45, 70, 50), (85, 255, 255)),),

    # 2026-12-10 实拍：深蓝 H≈102 S≈228 V≈88；浅蓝 H≈96 S≈189 V≈150。
    # 两者 H 接近，靠 V 分开（<=129 深蓝，>=130 浅蓝）；换场地灯后重调。
    "darkblue": (((90, 120, 20), (125, 255, 129)),),
    "lightblue": (((85, 70, 130), (118, 255, 255)),),
}

COLOR_CN = {
    "red": "红",
    "yellow": "黄",
    "green": "绿",
    "darkblue": "深蓝",
    "lightblue": "浅蓝",
}

#: A 区会出现的两种颜色。
A_COLORS = ("red", "yellow")
#: B/C 区会出现的三种颜色。
BC_COLORS = ("green", "darkblue", "lightblue")

#: 标定页现采 HSV 范围写在这个文件里（与 teleop.py 同目录，即 host/color_calib.json）。
#: 格式：{"green": [[h_lo, s_lo, v_lo], [h_hi, s_hi, v_hi]], ...}
COLOR_CALIB_FILE = Path(__file__).resolve().parents[1] / "color_calib.json"

#: 模块导入时先把出厂默认值备份一份，标定页「恢复默认」用它还原。
#: 嵌套都是 tuple，浅拷贝足够，之后改 COLOR_RANGES 不会动到这里。
DEFAULT_COLOR_RANGES: dict[str, tuple] = {
    name: tuple(ranges) for name, ranges in COLOR_RANGES.items()
}


def _coerce_triplet(value, h_high: int = 179, sv_high: int = 255) -> tuple:
    """把 [h, s, v] 这样的三元素序列转成合法 tuple。

    参数：
        value：待转换的序列，长度必须为 3。
        h_high：H 分量的上限，默认 179（OpenCV 的 H 是 0~179）。
        sv_high：S、V 分量的上限，默认 255。
    返回：
        (int, int, int)，H 夹在 0~h_high，S/V 夹在 0~sv_high。
    异常：
        ValueError / TypeError：长度不对或不是数字时抛出，由调用方兜住。
    """
    seq = list(value)
    if len(seq) != 3:
        raise ValueError("HSV 范围要三个数")
    out = []
    for index, item in enumerate(seq):
        high = h_high if index == 0 else sv_high
        number = int(round(float(item)))
        out.append(max(0, min(high, number)))
    return tuple(out)


def load_color_ranges(path: str | Path | None = None) -> int:
    """启动时读 color_calib.json，把现采范围覆盖进 COLOR_RANGES。

    文件不存在、JSON 坏了、某个颜色格式不对，都只是跳过，绝不让 teleop
    起不来；格式对的颜色才会覆盖默认值。

    参数：
        path：标定文件路径；None 用模块级的 COLOR_CALIB_FILE。
    返回：
        成功覆盖的颜色个数（int）；文件不存在/读不了返回 0。
    """
    target = Path(path) if path is not None else COLOR_CALIB_FILE
    try:
        raw = json.loads(target.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001 - 没有文件/坏文件都按默认值跑
        return 0
    if not isinstance(raw, dict):
        return 0

    loaded = 0
    for name, entry in raw.items():
        if name not in COLOR_RANGES:
            continue  # 多出来的键（手写的备注之类）直接忽略
        try:
            if not isinstance(entry, (list, tuple)) or len(entry) != 2:
                continue
            lower = _coerce_triplet(entry[0])
            upper = _coerce_triplet(entry[1])
            if lower[0] > upper[0] or lower[1] > upper[1] or lower[2] > upper[2]:
                continue
        except (TypeError, ValueError):
            continue
        COLOR_RANGES[name] = ((lower, upper),)
        loaded += 1
    return loaded


def save_color_range(name: str, lower, upper,
                     path: str | Path | None = None) -> tuple[bool, str]:
    """保存一种颜色的 HSV 范围，并立即更新内存里的 COLOR_RANGES。

    写文件失败不会抛异常（标定页只需显示一句提示），但内存里的范围仍会
    尽量更新，这样即使磁盘只读，当前这一箱也能先跑起来。

    参数：
        name：颜色名，必须在 COLOR_RANGES 里（green/darkblue/lightblue 等）。
        lower：HSV 下限，长度 3 的序列。
        upper：HSV 上限，长度 3 的序列。
        path：标定文件路径；None 用模块级的 COLOR_CALIB_FILE。
    返回：
        (是否成功写盘, 提示文字)；失败时提示文字非空。
    """
    if name not in COLOR_RANGES:
        return False, f"没有这个颜色：{name}"
    try:
        lo = _coerce_triplet(lower)
        hi = _coerce_triplet(upper)
    except (TypeError, ValueError) as exc:
        return False, f"HSV 范围格式不对：{exc}"
    if lo[0] > hi[0] or lo[1] > hi[1] or lo[2] > hi[2]:
        return False, "下限比上限还大，检查输入"

    COLOR_RANGES[name] = ((lo, hi),)

    target = Path(path) if path is not None else COLOR_CALIB_FILE
    try:
        data: dict = {}
        try:
            old_data = json.loads(target.read_text(encoding="utf-8"))
            if isinstance(old_data, dict):
                data = old_data
        except Exception:  # noqa: BLE001 - 旧文件坏了就重写一份
            data = {}
        data[name] = [list(lo), list(hi)]
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                          encoding="utf-8")
    except Exception as exc:  # noqa: BLE001 - 磁盘问题不能拖垮检测
        return False, f"内存已更新，但写 {target.name} 失败：{exc}"
    return True, ""


def reset_color_ranges(path: str | Path | None = None) -> tuple[bool, str]:
    """恢复出厂默认 HSV 范围，并删掉 color_calib.json（下次启动也是默认值）。

    参数：
        path：标定文件路径；None 用模块级的 COLOR_CALIB_FILE。
    返回：
        (是否成功, 提示文字)；删文件失败不算致命，会在提示里写出来。
    """
    COLOR_RANGES.clear()
    COLOR_RANGES.update(DEFAULT_COLOR_RANGES)

    target = Path(path) if path is not None else COLOR_CALIB_FILE
    try:
        if target.exists():
            target.unlink()
    except Exception as exc:  # noqa: BLE001
        return False, f"已恢复默认，但删 {target.name} 失败：{exc}"
    return True, ""


#: 模块导入时就应用 color_calib.json（存在且格式对才覆盖）。
load_color_ranges()


@dataclass(frozen=True)
class Block:
    """一个物块的检测结果。所有长度单位是像素。"""

    color: str  # COLOR_RANGES 的键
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

    def describe(self, frame_width: int) -> str:
        return (
            f"{COLOR_CN.get(self.color, self.color)} off={self.offset(frame_width):+.2f} "
            f"area={self.area} fill={self.fill:.2f}"
        )


class BlockDetector:
    """多颜色物块检测器。

    min_area_frac 用画面面积的比例而不是绝对像素，换分辨率不用重调。
    fill 过滤掉细长的干扰（比如黄色横幅、红色队服）：实心方块的 fill
    一般在 0.6 以上，细长条的 fill 很低。

    roi_top 为什么要小（默认 0.05，别调大）
        它把画面顶部这一段掩膜清零，用来过滤挂在高处的横幅/队服。但这台车
        的相机装得低、俯角大：物料摆在 400mm 左右时，底边已经跑到画面第
        168 行（1280x720 的 23%），整个物料都在画面上部。

        按 250mm 处底边 299px 实测反推的几何（俯角约 27.6°）：

            距离     底边行号   roi_top=0.25 切完剩的高度   结果
            250mm    300px     120px                     认得到
            350mm    201px      21px                     面积/长宽比都不够，丢掉
            400mm    168px       0px                     完全看不见

        也就是说 0.25 会让 B 区 400mm 的物料直接消失。0.05（裁到 36 行）
        之后 400mm 处还剩 130px 高，正常检出。
    """

    def __init__(
        self,
        min_area_frac: float = 0.0015,
        min_fill: float = 0.45,
        max_aspect: float = 3.0,
        roi_top: float = 0.05,
        open_ksize: int = 3,
        close_ksize: int = 5,
        colors: tuple[str, ...] | None = None,
    ) -> None:
        self.min_area_frac = min_area_frac
        self.min_fill = min_fill
        self.max_aspect = max_aspect
        self.roi_top = roi_top
        self.colors = tuple(colors) if colors else tuple(COLOR_RANGES)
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
        """返回 {颜色: 掩膜}，已做开闭运算。调试时直接显示它。"""
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        h = frame_bgr.shape[0]
        out: dict[str, np.ndarray] = {}
        for name in self.colors:
            mask = self._mask(hsv, COLOR_RANGES[name])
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

    # -- 查询 -----------------------------------------------------------
    def nearest(self, blocks: list[Block]) -> Block | None:
        """按外接框下沿挑最靠前（离车最近）的那个。"""
        return max(blocks, key=lambda b: b.bottom()) if blocks else None

    @staticmethod
    def of_color(blocks: list[Block], color: str) -> list[Block]:
        return [b for b in blocks if b.color == color]

    @staticmethod
    def find(blocks: list[Block], color: str) -> Block | None:
        """挑指定颜色里最靠前的那个。"""
        candidates = BlockDetector.of_color(blocks, color)
        return max(candidates, key=lambda b: b.bottom()) if candidates else None


def draw(frame_bgr: np.ndarray, blocks: list[Block]) -> np.ndarray:
    """在画面上画出检测结果，调试和调参用。返回新图，不改原图。

    标签只用 ASCII：cv2.putText 的 Hershey 字体画不出中文，写中文会变成方块。
    """
    out = frame_bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
    palette = {
        "red": (0, 0, 255),
        "yellow": (0, 255, 255),
        "green": (0, 255, 0),
        "darkblue": (140, 60, 0),
        "lightblue": (255, 200, 120),
    }
    for block in blocks:
        x = int(block.cx - block.width / 2)
        y = int(block.cy - block.height / 2)
        color = palette.get(block.color, (255, 255, 255))
        cv2.rectangle(out, (x, y), (x + block.width, y + block.height), color, 2)
        label = f"{block.color[:2].upper()} off={block.offset(w):+.2f}"
        cv2.putText(out, label, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    return out

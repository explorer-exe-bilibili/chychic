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
    # 浅蓝实物的 V 常在 120~150；130 的下限太靠上，遇到正常光照会掉进深蓝。
    # 下限放到 100，V 分界约 (129+100)/2=114.5：深蓝 V≈88 仍是深蓝，
    # 浅蓝 V≈120+ 能稳定判浅蓝；标定页采过范围时以标定值为准。
    "lightblue": (((85, 70, 100), (118, 255, 255)),),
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
    median_v: float | None = None  # 蓝色物体轮廓内蓝色像素的 V 中位数（分深浅用）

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



def _bbox_intersection(a: Block, b: Block) -> float:
    """两个 Block 外接框的相交面积（像素^2）。"""
    ax0, ay0 = a.cx - a.width * 0.5, a.cy - a.height * 0.5
    ax1, ay1 = a.cx + a.width * 0.5, a.cy + a.height * 0.5
    bx0, by0 = b.cx - b.width * 0.5, b.cy - b.height * 0.5
    bx1, by1 = b.cx + b.width * 0.5, b.cy + b.height * 0.5
    iw = max(0.0, min(ax1, bx1) - max(ax0, bx0))
    ih = max(0.0, min(ay1, by1) - max(ay0, by0))
    return iw * ih


def _dedupe_blocks(found: list[Block]) -> list[Block]:
    """合并同一物体的多个颜色/多个轮廓候选。

    同一物料常会同时被 darkblue 和 lightblue 命中：深色阴影一块、亮面一块。
    这里按“交集占较小框 >45% 或 IoU>30%”视为同一物体；如果两个框几乎不
    重叠但中心离得很近（小于较大框的 30%），也合并。保留面积最大的候选，
    大框通常是物体主体，小框多是阴影/反光。

    参数：
        found：未排序的 Block 列表。
    返回：
        去重后的列表，按 area 从大到小。
    """
    kept: list[Block] = []
    for block in sorted(found, key=lambda item: item.area, reverse=True):
        duplicate = False
        for other in kept:
            inter = _bbox_intersection(block, other)
            min_area = min(float(block.width * block.height),
                           float(other.width * other.height))
            union = float(block.width * block.height + other.width * other.height) - inter
            if min_area > 0 and inter / min_area > 0.45:
                duplicate = True
                break
            if union > 0 and inter / union > 0.30:
                duplicate = True
                break
            dx = block.cx - other.cx
            dy = block.cy - other.cy
            if (dx * dx + dy * dy) ** 0.5 < 0.30 * max(block.width, block.height,
                                                       other.width, other.height):
                duplicate = True
                break
        if not duplicate:
            kept.append(block)
    return kept


def _blue_v_median(hsv: np.ndarray, block: Block) -> float | None:
    """取 Block 外接框内“蓝色系且足够饱和”像素的 V 中位数。

    不用颜色掩膜本身统计：darkblue 掩膜只含 V<=129 的像素，统计出来永远
    是深蓝。这里在 bbox 里按 H 80~130、S>=60 重新取像素，才能看到物体
    亮面的真实明度。

    参数：
        hsv：整帧 HSV 图。
        block：待复核的蓝/浅蓝 Block。
    返回：
        V 中位数；框内没有足够蓝色像素时返回 None。
    """
    h, w = hsv.shape[:2]
    x0 = max(0, int(round(block.cx - block.width * 0.5)))
    x1 = min(w, int(round(block.cx + block.width * 0.5)))
    y0 = max(0, int(round(block.cy - block.height * 0.5)))
    y1 = min(h, int(round(block.cy + block.height * 0.5)))
    patch = hsv[y0:y1, x0:x1]
    if patch.size == 0:
        return None
    hue = patch[:, :, 0]
    sat = patch[:, :, 1]
    val = patch[:, :, 2]
    mask = (hue >= 80) & (hue <= 130) & (sat >= 60) & (val >= 20)
    values = val[mask]
    if values.size < 20:
        return None
    return float(np.median(values))


def _blue_s_median(hsv: np.ndarray, block: Block) -> float | None:
    """取 Block 外接框内蓝色系像素的 S 中位数。

    深蓝 S≈228、浅蓝 S≈189；S 比 V 更抗打光/阴影，作为深/浅主判据。
    框内没有足够蓝色像素时返回 None。
    """
    h, w = hsv.shape[:2]
    x0 = max(0, int(round(block.cx - block.width * 0.5)))
    x1 = min(w, int(round(block.cx + block.width * 0.5)))
    y0 = max(0, int(round(block.cy - block.height * 0.5)))
    y1 = min(h, int(round(block.cy + block.height * 0.5)))
    patch = hsv[y0:y1, x0:x1]
    if patch.size == 0:
        return None
    hue = patch[:, :, 0]
    sat = patch[:, :, 1]
    val = patch[:, :, 2]
    mask = (hue >= 80) & (hue <= 130) & (sat >= 60) & (val >= 20)
    values = sat[mask]
    if values.size < 20:
        return None
    return float(np.median(values))


def _blue_v_split() -> float:
    """返回 darkblue/lightblue 的 V 分界（默认范围是 129/130 -> 129.5）。

    标定页改过范围时用标定后的上/下界中点，避免仍按旧的 130 分。
    """
    # 标定页会把 V 上限写成 255，深蓝范围会覆盖浅蓝，拿“深蓝上限+浅蓝下限”
    # 算分界会得到 187，明显不对。分界固定 114.5：深蓝 V≈88 仍深，
    # 浅蓝 V≈120~150 判浅；标定范围只决定掩膜，不参与分界。
    return 114.5


def _recolor_blue(hsv: np.ndarray, block: Block) -> Block:
    """按 bbox 内蓝色像素 V 中位数复核 darkblue/lightblue。

    参数：
        hsv：整帧 HSV 图。
        block：候选 Block（可能颜色标错）。
    返回：
        颜色复核后的 Block；非蓝色或像素不足时原样返回。
    """
    if block.color not in ("darkblue", "lightblue"):
        return block
    # 深蓝 S≈228、浅蓝 S≈189；S 比 V 抗打光/阴影，作为主判据。
    median_s = _blue_s_median(hsv, block)
    if median_s is not None:
        color = "darkblue" if median_s >= 208.0 else "lightblue"
    else:
        median_v = block.median_v
        if median_v is None:
            median_v = _blue_v_median(hsv, block)
        if median_v is None:
            return block
        color = "lightblue" if median_v >= _blue_v_split() else "darkblue"
    if color == block.color:
        return block
    return Block(color=color, cx=block.cx, cy=block.cy, width=block.width,
                 height=block.height, area=block.area, fill=block.fill,
                 median_v=block.median_v)



def _classify_blue_blocks(blocks: list[Block], hsv: np.ndarray) -> list[Block]:
    """两个蓝色物料时按相对 S 排序分深/浅。

    B 区固定是一深蓝一浅蓝。深蓝 S≈228、浅蓝 S≈189，S 比 V
    更抗打光/阴影；两个蓝框里 S 中位数较高的判 darkblue，
    另一个判 lightblue。只有一个蓝物体时仍走绝对 S 阈值。

    参数：
        blocks：已完成 _recolor_blue 的 Block 列表。
        hsv：整帧 HSV 图，用于取 bbox 内 S 中位数。
    返回：
        重新分色后的列表；非蓝物体的顺序/内容不变。
    """
    blue = [block for block in blocks if block.color in ("darkblue", "lightblue")]
    if len(blue) < 2:
        return blocks
    def score(block: Block) -> float:
        value = _blue_s_median(hsv, block)
        return value if value is not None else -1.0

    ranked = sorted(blue, key=score, reverse=True)
    recolored: list[Block] = []
    for index, block in enumerate(ranked):
        color = "darkblue" if index == 0 else "lightblue"
        if color == block.color:
            recolored.append(block)
        else:
            recolored.append(Block(color=color, cx=block.cx, cy=block.cy, width=block.width,
                                   height=block.height, area=block.area, fill=block.fill,
                                   median_v=block.median_v))
    others = [block for block in blocks if block.color not in ("darkblue", "lightblue")]
    return others + recolored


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
        """返回画面里所有像物块的色块，按面积从大到小（近的在前）。

        深蓝和浅蓝在光照下经常是同一个物体的暗部/亮部：如果分别找轮廓，
        同一个物料会出两个框（甚至两个颜色各一个）。所以先把两张蓝色掩膜
        合并成一张 blue 掩膜找轮廓，一个蓝色物体只出一个框；轮廓颜色再按
        bbox 内蓝色像素的 V 中位数分深蓝/浅蓝。绿/红/黄仍按各色掩膜找。
        """
        h, w = frame_bgr.shape[:2]
        min_area = max(1, int(w * h * self.min_area_frac))
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        masks = self.masks(frame_bgr)
        found: list[Block] = []

        def add_contours(mask: np.ndarray, color: str) -> None:
            """从一张掩膜提取符合面积/填充率/长宽比的 Block。"""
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
                # 贴画面边缘的框多半是椅子/桌子/背景，不是摆在场上的物料；
                # 右边缘那个 cx≈1222 的绿色假框就是这种情况。
                if x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2:
                    continue
                median_v = None
                if color in ("darkblue", "lightblue"):
                    # 用轮廓内部、不是 bbox：bbox 会把阴影/背景算进去，
                    # 浅蓝物体常常因此被误判成深蓝。
                    interior = np.zeros(mask.shape, np.uint8)
                    cv2.drawContours(interior, [contour], -1, 255, -1)
                    pixels = hsv[interior > 0]
                    if pixels.size:
                        ok_px = (pixels[:, 0] >= 80) & (pixels[:, 0] <= 130) & \
                                (pixels[:, 1] >= 60) & (pixels[:, 2] >= 20)
                        vals = pixels[ok_px, 2]
                        if vals.size:
                            median_v = float(np.median(vals))
                found.append(
                    Block(
                        color=color,
                        cx=x + bw * 0.5,
                        cy=y + bh * 0.5,
                        width=bw,
                        height=bh,
                        area=int(area),
                        fill=fill,
                        median_v=median_v,
                    )
                )

        blue_names = [name for name in ("darkblue", "lightblue") if name in masks]
        for color, mask in masks.items():
            if color in ("darkblue", "lightblue"):
                continue  # 蓝色合并处理，避免同一物体出两个框
            add_contours(mask, color)

        if blue_names:
            blue_mask = masks[blue_names[0]].copy()
            for name in blue_names[1:]:
                blue_mask = cv2.bitwise_or(blue_mask, masks[name])
            # 先用 darkblue 作为占位，下面 _recolor_blue 按 V 中位数复核。
            add_contours(blue_mask, "darkblue")

        found = _dedupe_blocks(found)
        found = [_recolor_blue(hsv, block) for block in found]
        found = _classify_blue_blocks(found, hsv)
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

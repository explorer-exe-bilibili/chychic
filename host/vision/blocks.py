"""物块检测：A 区的黄/红方块，B/C 区的绿/深蓝/浅蓝物料。

为什么全用 HSV 不用 RGB
    场地灯是暖白的，同一个物块在白天和场地灯下的 RGB 值能差一大截，
    阈值换个场地就废。HSV 把「是什么颜色」（H）和「多亮」（S/V）分开，
    只调 H 一个量就能跟着灯走。

红色的坑
    红色在色相环上跨 0 度：0~10 和 170~180 两段都是红，只取一段会漏掉
    偏紫或偏橙的那半边。所以 red 是两段，掩膜要合起来。

深蓝 vs 浅蓝
    实拍表明两者本质差在**色相 H**（浅蓝偏青绿 H≈93~97，深蓝偏宝蓝
    H≈101~104）。S 和 V 会随光照、曝光、相机型号大幅波动（强光下浅蓝
    S 可到 250，暗光下浅蓝 V 可掉到 95），唯独 H 对乘性照度与加性白光
    反光均不敏感；因此以轮廓内部蓝色像素的 H 中位数作为深/浅蓝主判据，
    S/V 只作边界微调。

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
    "green": (((36, 55, 30), (85, 255, 255)),),

    # 实拍色相稳定分离：浅蓝偏青 H≈93~97（暗光 V 可低至 ~90），深蓝偏宝蓝 H≈101~104。
    # 合并蓝色掩膜后按轮廓内部 H 中位数分深/浅（分界约 98.5）；标定页采过范围时自动跟进分界。
    # S 下限保持深蓝 120 / 浅蓝 70，避免暗灰阴影和低饱和背景混入蓝色掩膜。
    "darkblue": (((99, 120, 20), (125, 255, 255)),),
    "lightblue": (((85, 70, 45), (99, 255, 255)),),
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
    median_v: float | None = None  # 蓝色物体轮廓内蓝色像素的 V 中位数
    median_h: float | None = None  # 蓝色物体轮廓内蓝色像素的 H 中位数（深/浅蓝主判据）
    median_s: float | None = None  # 蓝色物体轮廓内蓝色像素的 S 中位数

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


def _same_color_family(c1: str, c2: str) -> bool:
    """同色或同属蓝色系才可能来自同一个物料；不同色（如红方块上立着绿物料）互不去重。"""
    if c1 == c2:
        return True
    return c1 in ("darkblue", "lightblue") and c2 in ("darkblue", "lightblue")


def _merge_vertical_parts(found: list[Block], max_aspect: float = 3.0) -> list[Block]:
    """合并同一哑铃物料因顶檐阴影/反光被拦腰截断成的上下两段同色框。"""
    items = list(found)
    merged_any = True
    while merged_any:
        merged_any = False
        for i in range(len(items)):
            a = items[i]
            ax0, ax1 = a.cx - a.width * 0.5, a.cx + a.width * 0.5
            ay0, ay1 = a.cy - a.height * 0.5, a.cy + a.height * 0.5
            for j in range(i + 1, len(items)):
                b = items[j]
                if not _same_color_family(a.color, b.color):
                    continue
                bx0, bx1 = b.cx - b.width * 0.5, b.cx + b.width * 0.5
                by0, by1 = b.cy - b.height * 0.5, b.cy + b.height * 0.5
                ov_x = min(ax1, bx1) - max(ax0, bx0)
                min_w = max(1.0, min(float(a.width), float(b.width)))
                if ov_x / min_w < 0.45:
                    continue
                gap_y = max(by0 - ay1, ay0 - by1)
                if gap_y > 0.35 * max(float(a.width), float(b.width)):
                    continue
                nx0, nx1 = min(ax0, bx0), max(ax1, bx1)
                ny0, ny1 = min(ay0, by0), max(ay1, by1)
                nw = max(1, int(round(nx1 - nx0)))
                nh = max(1, int(round(ny1 - ny0)))
                if max(nw, nh) / float(min(nw, nh)) > max_aspect:
                    continue
                major = a if a.area >= b.area else b
                new_area = a.area + b.area
                new_fill = min(1.0, new_area / float(nw * nh))
                combined = Block(
                    color=major.color,
                    cx=0.5 * (nx0 + nx1),
                    cy=0.5 * (ny0 + ny1),
                    width=nw,
                    height=nh,
                    area=new_area,
                    fill=new_fill,
                    median_v=major.median_v,
                    median_h=major.median_h,
                    median_s=major.median_s,
                )
                items[i] = combined
                items.pop(j)
                merged_any = True
                break
            if merged_any:
                break
    return items


def _dedupe_blocks(found: list[Block]) -> list[Block]:
    """合并同一物体的同色系重叠候选（不跨色误删，如红方块上立着绿物料两者都保留）。"""
    found = _merge_vertical_parts(found)
    kept: list[Block] = []
    for block in sorted(found, key=lambda item: item.area, reverse=True):
        duplicate = False
        for other in kept:
            if not _same_color_family(block.color, other.color):
                continue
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


def _blue_hsv_medians_bbox(
    hsv: np.ndarray, block: Block
) -> tuple[float, float, float] | None:
    """取 Block 外接框内“蓝色系且足够饱和”像素的 (H, S, V) 中位数。"""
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
    if int(np.count_nonzero(mask)) < 20:
        return None
    return (
        float(np.median(hue[mask])),
        float(np.median(sat[mask])),
        float(np.median(val[mask])),
    )


def _blue_v_median(hsv: np.ndarray, block: Block) -> float | None:
    """取 Block 外接框内蓝色像素的 V 中位数（兼容旧调用）。"""
    stats = _blue_hsv_medians_bbox(hsv, block)
    return None if stats is None else stats[2]


def _blue_s_median(hsv: np.ndarray, block: Block) -> float | None:
    """取 Block 外接框内蓝色像素的 S 中位数（兼容旧调用）。"""
    stats = _blue_hsv_medians_bbox(hsv, block)
    return None if stats is None else stats[1]


def _blue_h_split() -> float:
    """返回 darkblue / lightblue 的色相 H 分界。

    默认实拍分界 98.5（浅蓝 H≈93~97，深蓝 H≈101~104）。若标定页采过
    darkblue 和/或 lightblue（与出厂范围不同），用两段 H 中心的中点，
    让现场标定直接生效于深/浅蓝分界。
    """
    default_split = 98.5
    db_ranges = COLOR_RANGES.get("darkblue")
    lb_ranges = COLOR_RANGES.get("lightblue")
    if (
        not db_ranges
        or not lb_ranges
        or (
            db_ranges == DEFAULT_COLOR_RANGES["darkblue"]
            and lb_ranges == DEFAULT_COLOR_RANGES["lightblue"]
        )
    ):
        return default_split
    try:
        db_center = 0.5 * (float(db_ranges[0][0][0]) + float(db_ranges[0][1][0]))
        lb_center = 0.5 * (float(lb_ranges[0][0][0]) + float(lb_ranges[0][1][0]))
    except (IndexError, TypeError, ValueError):
        return default_split
    # 若只标了其中一种颜色，另一种用实拍典型中心（深蓝 102 / 浅蓝 94.5）
    if db_ranges == DEFAULT_COLOR_RANGES["darkblue"]:
        db_center = 102.0
    if lb_ranges == DEFAULT_COLOR_RANGES["lightblue"]:
        lb_center = 94.5
    if db_center - lb_center >= 3.0:
        return 0.5 * (db_center + lb_center)
    return default_split


def _blue_v_split() -> float:
    """兼容旧接口：V 兜底分界。"""
    return 114.5


def _block_blue_stats(hsv: np.ndarray, block: Block) -> tuple[float | None, float | None, float | None]:
    """优先使用轮廓内部统计的 (H, S, V) 中位数；缺失时退回 bbox 统计。"""
    if block.median_h is not None and block.median_s is not None and block.median_v is not None:
        return block.median_h, block.median_s, block.median_v
    stats = _blue_hsv_medians_bbox(hsv, block)
    if stats is None:
        return block.median_h, block.median_s, block.median_v
    return (
        block.median_h if block.median_h is not None else stats[0],
        block.median_s if block.median_s is not None else stats[1],
        block.median_v if block.median_v is not None else stats[2],
    )


def _with_color(block: Block, color: str) -> Block:
    if color == block.color:
        return block
    return Block(
        color=color,
        cx=block.cx,
        cy=block.cy,
        width=block.width,
        height=block.height,
        area=block.area,
        fill=block.fill,
        median_v=block.median_v,
        median_h=block.median_h,
        median_s=block.median_s,
    )


def _recolor_blue(hsv: np.ndarray, block: Block) -> Block:
    """按轮廓内蓝色像素的色相 H 中位数（抗光照/阴影）复核 darkblue/lightblue。"""
    if block.color not in ("darkblue", "lightblue"):
        return block
    median_h, median_s, median_v = _block_blue_stats(hsv, block)
    if median_h is not None:
        split = _blue_h_split()
        if median_h <= split - 0.5:
            color = "lightblue"
        elif median_h >= split + 0.5:
            color = "darkblue"
        elif median_s is not None and median_v is not None:
            # 极窄过渡带（split ±0.5）内结合 S 和 V 决策
            color = "darkblue" if (median_s >= 205.0 and median_v < 120.0) else "lightblue"
        else:
            color = "darkblue" if median_h >= split else "lightblue"
    elif median_s is not None:
        color = "darkblue" if median_s >= 208.0 else "lightblue"
    elif median_v is not None:
        color = "lightblue" if median_v >= _blue_v_split() else "darkblue"
    else:
        return block
    return _with_color(block, color)


def _classify_blue_blocks(blocks: list[Block], hsv: np.ndarray) -> list[Block]:
    """多个蓝色物料同屏时按相对色相 H 分深/浅，抵消整帧白平衡漂移。

    - 当两个蓝色物料色相差 >= 3.0（实拍深蓝 102 vs 浅蓝 94，差约 6~9）：
      H 更高者必为 darkblue，更低者必为 lightblue；
    - 当色相几乎相同（差 < 3.0，如合成测试或极端色偏）且 S 差距明显（>=25）：
      高 S 判 darkblue、低 S 判 lightblue；
    - 若两者 H/S 都接近（例如场上实际摆了两个浅蓝），保留各自单块判定，
      不强行把其中一个掰成深蓝。
    """
    blue = [block for block in blocks if block.color in ("darkblue", "lightblue")]
    if len(blue) < 2:
        return blocks

    scored = [(block, _block_blue_stats(hsv, block)) for block in blue]
    hs = [st[0] for _, st in scored if st[0] is not None]
    ss = [st[1] for _, st in scored if st[1] is not None]

    recolored: list[Block] | None = None
    if len(hs) == len(blue) and (max(hs) - min(hs)) >= 3.0:
        ranked = sorted(scored, key=lambda item: float(item[1][0]), reverse=True)
        recolored = [
            _with_color(block, "darkblue" if idx == 0 else "lightblue")
            for idx, (block, _) in enumerate(ranked)
        ]
    elif len(ss) == len(blue) and (max(ss) - min(ss)) >= 25.0:
        ranked = sorted(scored, key=lambda item: float(item[1][1]), reverse=True)
        recolored = [
            _with_color(block, "darkblue" if idx == 0 else "lightblue")
            for idx, (block, _) in enumerate(ranked)
        ]

    if recolored is None:
        return blocks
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
        max_work_width: int = 640,
    ) -> None:
        self.min_area_frac = min_area_frac
        self.min_fill = min_fill
        self.max_aspect = max_aspect
        self.roi_top = roi_top
        self.colors = tuple(colors) if colors else tuple(COLOR_RANGES)
        # 内部检测工作图最大宽度：1280x720 缩到 640x360 后像素量降为 1/4，
        # HSV + 形态学耗时降约 3~4 倍，结果坐标自动换算回原图尺度。
        self.max_work_width = int(max_work_width)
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

    def _masks_from_hsv(self, hsv: np.ndarray) -> dict[str, np.ndarray]:
        h = hsv.shape[0]
        out: dict[str, np.ndarray] = {}
        for name in self.colors:
            mask = self._mask(hsv, COLOR_RANGES[name])
            if self.roi_top > 0.0:
                mask[: int(h * self.roi_top), :] = 0
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._open)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close)
            out[name] = mask
        return out

    def masks(self, frame_bgr: np.ndarray) -> dict[str, np.ndarray]:
        """返回 {颜色: 掩膜}，已做开闭运算。调试时直接显示它。"""
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        return self._masks_from_hsv(hsv)

    # -- 检测 -----------------------------------------------------------
    def detect(self, frame_bgr: np.ndarray) -> list[Block]:
        """返回画面里所有像物块的色块，按面积从大到小（近的在前）。

        深蓝和浅蓝在光照下经常是同一个物体的暗部/亮部：先把两张蓝色掩膜
        合并成一张 blue 掩膜找轮廓，一个蓝色物体只出一个框；再按轮廓内部
        蓝色像素的色相 H 中位数分深蓝/浅蓝（H 抗光照/阴影/曝光波动）。
        """
        orig_h, orig_w = frame_bgr.shape[:2]
        if self.max_work_width > 0 and orig_w > self.max_work_width:
            scale_x = orig_w / float(self.max_work_width)
            work_h = max(1, int(round(orig_h / scale_x)))
            work_bgr = cv2.resize(
                frame_bgr, (self.max_work_width, work_h), interpolation=cv2.INTER_AREA
            )
            scale_y = orig_h / float(work_h)
        else:
            work_bgr = frame_bgr
            scale_x = 1.0
            scale_y = 1.0

        h, w = work_bgr.shape[:2]
        min_area = max(1, int(w * h * self.min_area_frac))
        hsv = cv2.cvtColor(work_bgr, cv2.COLOR_BGR2HSV)
        masks = self._masks_from_hsv(hsv)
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
                median_h = None
                median_s = None
                median_v = None
                if color in ("darkblue", "lightblue"):
                    # 只在紧裁 ROI 内画轮廓掩膜，既省内存又排除背景/阴影/顶孔干扰
                    roi_mask = np.zeros((bh, bw), np.uint8)
                    shifted = contour - np.array([[[x, y]]], dtype=contour.dtype)
                    cv2.drawContours(roi_mask, [shifted], -1, 255, -1)
                    roi_hsv = hsv[y : y + bh, x : x + bw]
                    pixels = roi_hsv[roi_mask > 0]
                    if pixels.size:
                        ok_px = (
                            (pixels[:, 0] >= 80)
                            & (pixels[:, 0] <= 130)
                            & (pixels[:, 1] >= 60)
                            & (pixels[:, 2] >= 20)
                        )
                        valid = pixels[ok_px]
                        if valid.size:
                            median_h = float(np.median(valid[:, 0]))
                            median_s = float(np.median(valid[:, 1]))
                            median_v = float(np.median(valid[:, 2]))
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
                        median_h=median_h,
                        median_s=median_s,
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
        if scale_x != 1.0 or scale_y != 1.0:
            area_scale = scale_x * scale_y
            found = [
                Block(
                    color=b.color,
                    cx=b.cx * scale_x,
                    cy=b.cy * scale_y,
                    width=max(1, int(round(b.width * scale_x))),
                    height=max(1, int(round(b.height * scale_y))),
                    area=max(1, int(round(b.area * area_scale))),
                    fill=b.fill,
                    median_v=b.median_v,
                    median_h=b.median_h,
                    median_s=b.median_s,
                )
                for b in found
            ]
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
    """在画面上画出检测结果，调试和调参用。有目标时返回新图，不改原图；空列表直接返回原图省拷贝。

    标签只用 ASCII：cv2.putText 的 Hershey 字体画不出中文，写中文会变成方块。
    """
    if not blocks:
        return frame_bgr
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

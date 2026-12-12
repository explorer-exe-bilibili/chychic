"""像素宽度 → 米制距离：用相机内参（fx）测距。

标定文件由 ``host/tools/calibrate_camera.py`` 调用现成的
``rm_cube_vision/tools/calib_board.py`` 生成，只要里面有两样东西就能用：

    camera_matrix  —— 3x3 内参，取 [0,0] 就是像素焦距 fx
    image_size     —— 标定时的分辨率，换分辨率时按比例缩放 fx

测距公式只有一个（小孔成像，物面平行于成像面）：

    Z = fx × W_真实 / w_像素

``fx`` 是像素焦距，``W_真实`` 是被测物真实宽度（毫米），``w_像素`` 是它
在画面里的像素宽度。

**为什么不用「单点标定」**：单点那个式子把 fx 和 W 折成了一个常数

    K = b_ref_mm × b_ref_px

量一次只能测一种东西：换分辨率 K 变、换物料 K 变、镜头动一下 K 变。
而标定出来的 fx 是**相机自己的属性**：

* 换分辨率 → fx 按 当前宽/标定宽 线性缩放（本文件自动算）；
* 换物料   → 只改 W（``params.MATERIAL_WIDTH_MM``）；
* 镜头畸变 → 标定顺带就得到了，需要时还能去畸变再看。

注意适用范围：**相机是斜装的**（俯角约 40°），这时宽度公式算出来的是
光轴方向的斜距，不是地面上的前进距离，正前方就会短 15%；物料偏到画面
一侧（B 区实测 offset ≈ -0.73）时，直线投影的径向拉伸会让宽度虚胖，读数
还要再低一截。仿真数据见下面「地面标定」那一节。

所以 B 区触发用的距离走的是 ``FloorMapper``（物料底边行号 → 地面距离，
三个实测点拟合），宽度公式退居其次。两者都在 ``block_distance_mm()`` 里，
B 区和网页共用同一个入口，读数不会打架。
"""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

_HERE = Path(__file__).resolve().parent
#: 上位机目录（``host/``）。标定文件放在这里，和 params.py 同级
HOST_DIR = _HERE.parent

#: 依次尝试的文件名。第一个是 calibrate_camera.py 的默认输出，
#: 第二个兼容以前用 calib_board.py 自己命名的文件。
DEFAULT_NAMES = ("calibration_result.npz", "camera_calib.npz")

#: 去畸变之后画面被裁放，等效内参变了。teleop 启动时把去畸变用的 newK 同步
#: 到这里，宽度/tag 测距才不会因为「放大填满」而系统性偏小。
_matrix_override: np.ndarray | None = None
#: 上面这份内参对应的画面尺寸。相机实际分辨率和标定分辨率可能不同
#: （比如标定 1280x720、相机开成 640x480），`for_width` 得知道基准是谁。
_override_size: tuple[int, int] = (0, 0)


def set_matrix_override(k, size: tuple[int, int] | None = None) -> None:
    """同步去畸变后的等效内参（3x3）和它对应的画面尺寸。传 None 取消。"""
    global _matrix_override, _override_size
    if k is None:
        _matrix_override, _override_size = None, (0, 0)
        return
    _matrix_override = np.asarray(k, dtype=np.float64).reshape(3, 3)
    _override_size = (int(size[0]), int(size[1])) if size else (0, 0)


def matrix_override() -> np.ndarray | None:
    """当前的等效内参（没开去畸变就是 None）。"""
    return _matrix_override


class Calib:
    """一份相机内参，以及由它派生的测距。

    属性
    ----
    path : 标定文件路径
    fx, fy, cx, cy : 像素焦距与主点（标定分辨率下）
    dist : 畸变系数（k1,k2,p1,p2,k3 ...），没标定就是全 0
    w, h : 标定时的分辨率
    mean_error : 重投影误差（像素），越小越好，> 1.0 说明标定质量差
    mtime : 文件修改时间（秒），用来判断要不要重读
    """

    def __init__(self, path: Path, data: Any) -> None:
        self.path = Path(path)
        self.mtime = self.path.stat().st_mtime

        cam = np.asarray(data["camera_matrix"], dtype=np.float64).reshape(3, 3)
        self.fx = float(cam[0, 0])
        self.fy = float(cam[1, 1])
        self.cx = float(cam[0, 2])
        self.cy = float(cam[1, 2])

        if "dist_coeffs" in data:
            self.dist = np.asarray(data["dist_coeffs"], dtype=np.float64).reshape(-1)
        else:
            self.dist = np.zeros(5, dtype=np.float64)

        size = data.get("image_size") if hasattr(data, "get") else None
        if size is None and "image_size" in data:
            size = data["image_size"]
        try:
            seq = np.asarray(size, dtype=np.float64).reshape(-1)
            self.w, self.h = int(seq[0]), int(seq[1])
        except Exception:  # noqa: BLE001 - 老文件可能没有这个字段
            self.w, self.h = 0, 0

        try:
            self.mean_error = float(np.asarray(data["mean_error"]).reshape(-1)[0])
        except Exception:  # noqa: BLE001
            self.mean_error = float("nan")

    # -- 测距 ----------------------------------------------------------
    def for_width(self, frame_w: int | None) -> float:
        """按当前画面宽度缩放后的 fx。

        标定时是 1280 宽、现在跑 640 宽，fx 就减半——小孔成像里 fx 和
        分辨率是线性关系，不用重新标定。

        开了去畸变（画面被裁放）时用等效内参的 fx，否则距离会系统性偏小。
        """
        if _matrix_override is not None:
            base_fx = float(_matrix_override[0, 0])
            base_w = _override_size[0] or self.w
        else:
            base_fx = self.fx
            base_w = self.w
        if not frame_w or base_w <= 0:
            return base_fx
        return base_fx * float(frame_w) / float(base_w)

    def depth_mm(
        self,
        width_px: float,
        real_width_mm: float,
        frame_w: int | None = None,
    ) -> float | None:
        """由像素宽度反算距离（毫米）。参数不合理时返回 None。

        width_px : 物体在画面里的像素宽度
        real_width_mm : 物体真实宽度（毫米）
        frame_w : 当前画面宽度；给了就按分辨率缩放 fx
        """
        if not width_px or width_px <= 0 or real_width_mm <= 0:
            return None
        fx = self.for_width(frame_w)
        if fx <= 0:
            return None
        return fx * float(real_width_mm) / float(width_px)

    # -- 可选：去畸变 --------------------------------------------------
    def undistort(self, frame):
        """去畸变后再测宽会更准，代价是多一次重映射（1280x720 约 2ms）。"""
        import cv2

        return cv2.undistort(frame, self.camera_matrix, self.dist)

    @property
    def camera_matrix(self) -> np.ndarray:
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    # -- 给网页看的一行字 ----------------------------------------------
    def describe(self) -> str:
        size = f"{self.w}x{self.h}" if self.w else "?"
        err = "?" if self.mean_error != self.mean_error else f"{self.mean_error:.2f}"
        return f"fx={self.fx:.0f} {size} 误差={err}px"


# ---------------------------------------------------------------- 加载缓存
_lock = threading.Lock()
_cache: Calib | None = None
_cache_key: tuple[str, float] | None = None
_last_error = ""


def find_file(path: str | Path | None = None) -> Path | None:
    """找到标定文件。path 为空时依次试 params.CALIB_FILE 和默认文件名。"""
    cands: list[Path] = []
    if path:
        cands.append(Path(path))
    else:
        try:
            from params import CALIB_FILE  # 延迟导入：单独跑标定工具时没有 params

            cands.append(Path(CALIB_FILE))
        except Exception:  # noqa: BLE001
            pass
        cands.extend(HOST_DIR / name for name in DEFAULT_NAMES)
    for cand in cands:
        if cand.is_file():
            return cand
    return None


def load(path: str | Path | None = None, reload: bool = False) -> Calib | None:
    """读取内参，带缓存。

    每次调用只 stat 一下文件：标定完不用重启程序，网页刷新就生效。
    读不到/格式不对返回 None，并把原因记在 ``status()`` 里。
    """
    global _cache, _cache_key, _last_error

    target = find_file(path)
    if target is None:
        with _lock:
            _cache, _cache_key = None, None
            _last_error = "没有标定文件（先跑 tools/calibrate_camera.py）"
        return None

    try:
        mtime = target.stat().st_mtime
    except OSError as exc:
        with _lock:
            _last_error = f"读不到 {target.name}: {exc}"
        return None

    key = (str(target), mtime)
    with _lock:
        if not reload and _cache is not None and _cache_key == key:
            return _cache

    try:
        with np.load(target, allow_pickle=False) as data:
            calib = Calib(target, data)
    except Exception as exc:  # noqa: BLE001 - 文件坏了别把整机拖死
        with _lock:
            _cache, _cache_key = None, key
            _last_error = f"{target.name} 解析失败: {type(exc).__name__}: {exc}"
        return None

    with _lock:
        _cache, _cache_key, _last_error = calib, key, ""
    return calib


def clear() -> None:
    """丢掉缓存，下次 load() 强制重读。"""
    global _cache, _cache_key
    with _lock:
        _cache, _cache_key = None, None


def status(path: str | Path | None = None) -> dict:
    """标定状态，给网页 /calib/status 用。字段都是能直接显示的。"""
    calib = load(path)
    if calib is None:
        target = find_file(path)
        return {
            "ok": False,
            "file": str(target) if target else "",
            "error": _last_error,
        }
    band = None
    try:
        from params import CAM_HEIGHT, CAM_PITCH_DEG

        band = visible_floor_mm(calib, CAM_HEIGHT * 1000.0, CAM_PITCH_DEG)
    except Exception:  # noqa: BLE001 - 没有 params 也要能看 fx
        band = None
    return {
        "ok": True,
        "file": str(calib.path),
        "fx": round(calib.fx, 1),
        "fy": round(calib.fy, 1),
        "cx": round(calib.cx, 1),
        "cy": round(calib.cy, 1),
        "width": calib.w,
        "height": calib.h,
        "mean_error": None if calib.mean_error != calib.mean_error else round(calib.mean_error, 3),
        "mtime": time.strftime("%m-%d %H:%M", time.localtime(calib.mtime)),
        "floor_band": None if band is None else [round(band[0]),
                                                 None if band[1] is None else round(band[1])],
        "detail": calib.describe(),
    }


def depth_mm(width_px: float, real_width_mm: float, frame_w: int | None = None) -> float | None:
    """一次到位的便捷函数：用缓存的标定把宽度换成距离。没标定返回 None。"""
    calib = load()
    if calib is None:
        return None
    return calib.depth_mm(width_px, real_width_mm, frame_w)


# ==========================================================================
#  地面标定：底边行号 → 地面距离
# ==========================================================================
#
# 相机是斜装的（俯角 40°），宽度公式在这种几何下并不等于地面距离，
# 用几何仿真量出来的误差（真值 / 宽度公式读数 / 地面反投影读数）：
#
#     物料在正前方 350mm        350 / 300 / 330
#     物料偏到画面右侧 350mm    350 / 208 / 330
#     物料在正前方 550mm        550 / 453 / 531
#
# 两件事：一是 40° 俯角下算出来的是**光轴方向的斜距**，比地面距离短 15%；
# 二是物料偏到画面边缘时，直线投影（rectilinear）会沿径向把它拉伸
# 1/cos²β（β 是离光轴的横向角），宽度虚胖，读数再低一截。
#
# 所以测距改用「物料底边落在地面哪一点」：物料立在地面上，底边行号只由
# 它在地面上的位置决定，和它多大、什么颜色、偏左偏右都无关。地面上
# (D, 0, 0) 的点投到相机里满足
#
#     v - cy = fy·(h·cosθ - D·sinθ) / (D·cosθ + h·sinθ)
#
# 解出 D 就是 v 的一次分式 D = (A·v + B) / (C·v + 1)，三个参数，
# 摆三个距离各读一次底边行号就能拟合出来——**不用量相机高度，也不用
# 量俯角**，装歪了、量不准都自动吸收进参数里。

#: 地面标定文件，tools/calib_floor.py 写
FLOOR_FILE = HOST_DIR / "floor_calib.json"


class FloorMapper:
    """底边行号 → 地面距离的拟合结果。

    属性
    ----
    a, b, c : 分式参数，D = (a·v + b) / (c·v + 1)，v 是**归一化**行号
              （底边像素 / 画面高度，0 顶部、1 底部）
    samples : 拟合用的实测点 [(v_rel, D_mm), ...]
    rms_mm  : 拟合残差（毫米）
    updated : 采样时间字符串
    """

    def __init__(self, a: float, b: float, c: float, samples, rms_mm: float,
                 updated: str, path: Path | None = None) -> None:
        self.a, self.b, self.c = float(a), float(b), float(c)
        self.samples = [(float(v), float(d)) for v, d in samples]
        self.rms_mm = float(rms_mm)
        self.updated = str(updated)
        self.path = path

    # -- 拟合 ----------------------------------------------------------
    @classmethod
    def fit(cls, samples, path: Path | None = None) -> FloorMapper:
        """最小二乘拟合 a,b,c。

        每给一个实测点 (v, D)，原来的分式就变成一条线性方程：

            D·(c·v + 1) = a·v + b
            a·v + b - D·v·c = D

        未知数 (a, b, c) 是线性的，三个点就能解，多给几个点最小二乘。
        """
        rows, rhs = [], []
        for v, d in samples:
            rows.append([v, 1.0, -d * v])
            rhs.append(d)
        if len(rows) < 3:
            raise ValueError(f"至少要点 3 个距离，现在只有 {len(rows)} 个")
        sol, *_ = np.linalg.lstsq(np.asarray(rows, float), np.asarray(rhs, float), rcond=None)
        mapper = cls(sol[0], sol[1], sol[2], samples, 0.0,
                     time.strftime("%Y-%m-%d %H:%M"), path)
        preds = [mapper.depth_mm(v * 1000, 1000, check=False) for v, _ in mapper.samples]
        errs = [p - d for p, (_, d) in zip(preds, mapper.samples) if p is not None]
        mapper.rms_mm = float(np.sqrt(np.mean(np.square(errs)))) if errs else float("nan")
        return mapper

    # -- 换算 ----------------------------------------------------------
    def range_mm(self) -> tuple[float, float]:
        """标定覆盖的距离区间（毫米）。出了这个范围就是外推，别信。"""
        if not self.samples:
            return (0.0, 0.0)
        ds = [d for _, d in self.samples]
        return (min(ds), max(ds))

    def depth_mm(self, v_px: float, frame_h: int, check: bool = True) -> float | None:
        """底边像素行号 → 地面距离（毫米）。

        ``check=True`` 时会拒绝两个结果：解出来不是正数、或者超出了标定
        覆盖范围太多（外推）。分式在采样区间外可以翻负，宁可返回 None 让
        上层退回别的算法，也不要给个明显错误的距离去触发转向。
        """
        if frame_h <= 0:
            return None
        v = float(v_px) / float(frame_h)
        den = self.c * v + 1.0
        if abs(den) < 1e-6:
            return None
        d = (self.a * v + self.b) / den
        if not check:
            return d
        if not (20.0 < d < 6000.0):
            return None
        lo, hi = self.range_mm()
        if hi > 0 and not (lo * 0.6 <= d <= hi * 1.6):
            return None
        return d

    # -- 存取 ----------------------------------------------------------
    def to_dict(self) -> dict:
        return {
            "a": self.a,
            "b": self.b,
            "c": self.c,
            "rms_mm": self.rms_mm,
            "updated": self.updated,
            "samples": [[v, d] for v, d in self.samples],
        }

    def save(self, path: str | Path | None = None) -> Path:
        target = Path(path) if path else (self.path or FLOOR_FILE)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
        self.path = target
        return target

    def describe(self) -> str:
        lo, hi = self.range_mm()
        return (f"地面标定 {len(self.samples)} 点，{lo:.0f}~{hi:.0f}mm，"
                f"残差 {self.rms_mm:.0f}mm，采样 {self.updated}")


#: 缓存：文件路径 + 修改时间 → FloorMapper
_floor: FloorMapper | None = None
_floor_key: tuple[str, float] | None = None
_floor_error = ""


def floor_load(path: str | Path | None = None, reload: bool = False) -> FloorMapper | None:
    """读地面标定文件（带 mtime 缓存），没有就返回 None。"""
    global _floor, _floor_key, _floor_error

    target = Path(path) if path else FLOOR_FILE
    if not target.is_file():
        with _lock:
            _floor, _floor_key = None, None
            _floor_error = "没有地面标定（先跑 tools/calib_floor.py）"
        return None
    try:
        mtime = target.stat().st_mtime
    except OSError as exc:
        with _lock:
            _floor_error = f"读不到 {target.name}: {exc}"
        return None

    key = (str(target), mtime)
    with _lock:
        if not reload and _floor is not None and _floor_key == key:
            return _floor
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
        mapper = FloorMapper(data["a"], data["b"], data["c"], data.get("samples", ()),
                             data.get("rms_mm", float("nan")), data.get("updated", ""), target)
    except Exception as exc:  # noqa: BLE001
        with _lock:
            _floor, _floor_key, _floor_error = None, key, f"{target.name} 解析失败: {exc}"
        return None
    with _lock:
        _floor, _floor_key, _floor_error = mapper, key, ""
    return mapper


def floor_status(path: str | Path | None = None) -> dict:
    """地面标定状态，给网页显示。"""
    mapper = floor_load(path)
    if mapper is None:
        return {"ok": False, "error": _floor_error}
    lo, hi = mapper.range_mm()
    return {
        "ok": True,
        "rms_mm": round(mapper.rms_mm, 1),
        "points": len(mapper.samples),
        "range_mm": [round(lo), round(hi)],
        "updated": mapper.updated,
        "detail": mapper.describe(),
    }


def block_distance_mm(block, frame_w: int, frame_h: int, real_width_mm: float) -> tuple[float | None, str]:
    """给一个检测到的物料估距离，返回 ``(毫米, 用的是什么)``。

    优先地面标定（底边行号，最准），其次相机内参 + 宽度，都没有就是
    ``(None, "")``。B 区和网页都走这里，保证两边读数一致。
    """
    mapper = floor_load()
    if mapper is not None and block is not None and hasattr(block, "bottom"):
        d = mapper.depth_mm(block.bottom(), frame_h)
        if d is not None:
            return d, "地面"

    calib = load()
    if calib is not None and block is not None:
        d = calib.depth_mm(block.width, real_width_mm, frame_w)
        if d is not None:
            return d, "fx"
    return None, ""


def visible_floor_mm(calib: Calib | None, height_mm: float, pitch_deg: float,
                     frame_h: int | None = None) -> tuple[float, float | None] | None:
    """按内参和安装参数，算出画面**能看到的地面**离车多远（毫米）。

    相机斜装时，画面上下边界各对应地面上的一条线：下边界最近、上边界最远；
    俯角小于半视场角时上边界直接看到地平线（远处返回 None）。

    为什么值得算一下：相机装得俯、视场又窄的时候，地面可见范围可能只覆盖
    脚下几十厘米。想用「物料底边」测 400mm，结果物料根本不在画面里——这个
    函数就是提前发现这种事，不用到赛道上才发现。

    参数
    ----
    calib      : 相机内参；None 时返回 None
    height_mm  : 镜头光心离地高度（毫米）
    pitch_deg  : 俯角（度，向前下方为正）
    frame_h    : 按这个画面高度算；默认用标定分辨率

    返回
    ----
    (最近, 最远) 毫米，最远为 None 表示看得到地平线
    """
    if calib is None or height_mm <= 0:
        return None
    fh = frame_h or calib.h or 0
    if fh <= 0:
        return None
    if _matrix_override is not None:
        base_fy = float(_matrix_override[1, 1])
        base_h = _override_size[1] or calib.h
    else:
        base_fy = calib.fy
        base_h = calib.h
    fy = base_fy * fh / base_h if base_h else base_fy
    half = math.degrees(math.atan((fh / 2.0) / fy)) if fy else 0.0
    near = height_mm / math.tan(math.radians(min(pitch_deg + half, 89.0)))
    top = pitch_deg - half
    far = None if top <= 0.5 else height_mm / math.tan(math.radians(top))
    return near, far


# ==========================================================================
#  圆环（C 区放置点）测距
# ==========================================================================


def ring_distance_mm(ring, frame_h: int, mapper: "FloorMapper | None" = None) -> float | None:
    """圆环离车多远（毫米）：用**地面标定**把环的「最下沿」换成距离。

    圆环是平铺在地上的印刷圈，所以它最靠车的那一点（画面里 ``cy + radius``）
    同样是地面上的点——和物料底边用的是同一张映射表，不用另做标定。

    注意返回的是**环的近边**到车的距离，比环心近一个环半径（实测几厘米）。
    对「什么时候该停」够用；要环心的距离就加上环的实际半径。

    参数
    ----
    ring    : ``vision.rings.Ring`` 或者 dict（有 cx/cy/radius 就行）
    frame_h : 当前画面高度
    mapper  : 已经加载好的 FloorMapper（批量算时传进来，省得每次都 stat 文件）

    没有地面标定时返回 None。
    """
    if ring is None or frame_h <= 0:
        return None
    m = mapper if mapper is not None else floor_load()
    if m is None:
        return None
    cy, r = _attr(ring, "cy"), _attr(ring, "radius")
    if cy is None or r is None:
        return None
    return m.depth_mm(float(cy) + float(r), frame_h)


def ring_distances_mm(rings, frame_h: int) -> list[float | None]:
    """一次算一帧里所有圆环的距离（映射表只读一次）。"""
    if not rings:
        return []
    mapper = floor_load()
    return [ring_distance_mm(r, frame_h, mapper) for r in rings]


def floor_point_distance_mm(
    v_px: float, frame_h: int, mapper: "FloorMapper | None" = None
) -> float | None:
    """地面上任意一点的画面行号 → 距车头前端的地面距离（毫米）。

    用于直角拐点等贴地特征测距。与 ``FloorMapper.depth_mm(..., check=True)``
    的区别：直角拐点靠近车头时距离可能落到 80~150mm（略低于标定最近点 250mm 的
    0.6 倍下限），这里放宽近端下限到 30mm，只要分式值落在合理物理范围内就返回。

    参数：
        v_px：特征点在原始画面中的像素行号（0=顶沿，frame_h=底沿）。
        frame_h：原始画面高度（像素）。
        mapper：可选的已加载 FloorMapper，省去重复读盘。
    返回：
        float | None：地面距离（毫米）；无地面标定或数值越界时返回 None。
    """
    if frame_h <= 0:
        return None
    m = mapper if mapper is not None else floor_load()
    if m is None:
        return None
    d = m.depth_mm(float(v_px), int(frame_h), check=False)
    if d is None:
        return None
    _lo, hi = m.range_mm()
    hi_cap = max(800.0, hi * 1.6) if hi > 0 else 2000.0
    if not (30.0 <= d <= hi_cap):
        return None
    return float(d)


def ring_size_distance_mm(radius_px: float, diameter_mm: float,
                          frame_w: int | None = None) -> float | None:
    """按**已知印刷直径**测环的距离：``Z = fx × 直径 / (2·半径像素)``。

    和 tag 测距一个思路。规则里三个计分环的直径是 53/75/95mm，但那是
    「计分用的彩色圈」，靶标本身的外圈直径要你们实测后传进来。

    没有相机内参时返回 None。
    """
    calib = load()
    if calib is None or not radius_px or radius_px <= 0 or diameter_mm <= 0:
        return None
    return calib.depth_mm(2.0 * float(radius_px), float(diameter_mm), frame_w)


def _attr(obj, name):
    """Ring 是 dataclass、快照里是 dict，两种都取一下。"""
    if isinstance(obj, dict):
        return obj.get(name)
    return getattr(obj, name, None)

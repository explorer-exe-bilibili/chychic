#!/usr/bin/env python3
"""圆环检测/采集调参工具（ring_lab）。

这个工具只做一件事：把图片、录像或相机画面喂给 vision.rings.RingDetector，
把检测结果画出来、存下来，并写一份 report.json。它不修改检测算法，只负责
把「同一批画面」反复跑、对比、留档，方便调参和排查误检。

三条常用命令
------------

1) 跑六张 WebUI 截图（先去掉页面上的蓝圈/蓝字/红点/绿线再检测）：

     python host/tools/ring_lab.py --source host/logs/ring_shots/shot_222836.png host/logs/ring_shots/shot_223643.png host/logs/ring_shots/shot_223726.png host/logs/ring_shots/shot_224817.png host/logs/ring_shots/shot_230544.png host/logs/ring_shots/shot_232106.png --mask-overlay --out host/logs/ring_lab/shots

   截图边缘带页面边框/黑边时，再加 --crop x,y,w,h（例如 --crop 10,32,700,370）。

2) 跑 UVC 相机，原始帧和标注帧都留着：

     python host/tools/ring_lab.py --source uvc --frames 300 --every 5 --save-raw --show --out host/logs/ring_lab/uvc

3) 跑一段录像：

     python host/tools/ring_lab.py --source host/logs/race.mp4 --every 3 --out host/logs/ring_lab/race

   相机模式默认按 host/calibration_result.npz 自动去畸变（和 teleop 检测输入一致）；
   不是标定那颗相机时加 --no-undistort 或 --calib 指定它的标定。
   图片/录像默认不去畸变（可能已经拉直）；车载原始录像要显式加 --undistort。

输出
----
    <out>/annotated/  画了检测框的帧（PNG，文件名带帧号或图片名）
    <out>/raw/        没有检测框的原始帧（--save-raw 才有；去畸变后、crop/mask 之后、draw 之前）
    <out>/masks/      颜色掩膜（--save-mask 且 --mask-overlay 才有）
    <out>/report.json 每帧的 rings(number/cx/cy/radius/circles/score)、耗时、源信息

相机/录像模式按 --every 存帧；Ctrl-C 会释放相机并写完 report.json 再退出。
图片模式一次可以给多张（--source 后面接多个路径），每张都存 annotated，
控制台每张打一行「数量/编号/中心/半径/耗时」。图片之间互相独立：每张都新建
一个 RingDetector，避免上一张的时序平滑/短暂保持污染下一张；录像和相机则整个
序列共用一个检测器，保留时序平滑。

注意
----
* --mask-overlay 只该用于 WebUI 截图。蓝圈压在黑色同心环上时，inpaint 只能
  从周围猜，猜出来的环线会糊；想要干净素材请用 --save-raw 从相机/录像直接采。
* 工具用 getattr/inspect 过滤 RingDetector 的构造参数：新版本还没落地的参数
  （例如 --no-digits、--interval、--downscale）不会让工具崩，只会打印警告。
* 控制台的标签/字段名只用 ASCII（#1 cx=... / rings=... / detect=...），
  提示语和文件名可能含中文，Windows 控制台按本地编码显示。
* 中文路径的图片读写走 cv2.imdecode / imencode(...).tofile；录像优先直接打开，
  某些 OpenCV 构建打不开非 ASCII 路径时会自动复制到临时 ASCII 文件再读。
"""

from __future__ import annotations

import argparse
import inspect
import json
import math
import os
import re
import shutil
import statistics
import sys
import tempfile
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np

# host/tools/ring_lab.py -> host，保证从仓库根目录或 host 目录运行都能 import vision
_HOST_DIR = Path(__file__).resolve().parent.parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))

#: 图片/录像后缀。未知后缀会实际试探一下（先当图片解码，再当录像打开）。
IMAGE_SUFFIXES = {
    ".png", ".jpg", ".jpeg", ".bmp", ".webp", ".tif", ".tiff", ".ppm", ".pgm",
}
VIDEO_SUFFIXES = {
    ".mp4", ".avi", ".mkv", ".mov", ".wmv", ".flv", ".m4v", ".mpg", ".mpeg",
    ".ts", ".mts", ".m2ts", ".mjpg", ".mjpeg", ".webm",
}
#: 这些前缀当 MJPEG/RTSP 流处理，交给 vision.Camera。
URL_PREFIXES = ("http://", "https://", "rtsp://", "rtmp://")

#: 网页叠加层的颜色范围（HSV，OpenCV 的 H 是 0~180）。
#: 蓝圈/蓝字：draw_rings 的 (255,128,0) 约 H=105；绿线/绿字 H=60；红点 H=0/180；
#: 橙色圆心点 H≈19。
#: 饱和度门槛要区分颜色：白纸 S 只有 12~15；室外水泥地是暖灰/土黄，H 落在
#: 橙色区间、S 能到 50~77；植物/阴影的绿 S 也能到 50~90。所以蓝圈可以放到
#: S>=50（网页蓝经常半透明，压得比较淡），绿/红/橙必须 >=80/100 才不会误伤背景。
MASK_BLUE = ((80, 50, 60), (135, 255, 255))
MASK_GREEN = ((35, 100, 60), (85, 255, 255))
MASK_RED_A = ((0, 80, 60), (12, 255, 255))
MASK_RED_B = ((168, 80, 60), (180, 255, 255))
MASK_ORANGE = ((13, 80, 60), (34, 255, 255))


class LabError(RuntimeError):
    """可以直接打印给用户看的错误（不带 traceback）。"""


@dataclass(frozen=True)
class Source:
    """一个已经判定过类型的输入源。

    raw    : 命令行里原样的字符串
    kind   : image / video / camera
    path   : 图片或录像的路径
    camera : 相机下标、MJPEG URL 或设备名
    uvc    : 是否走 libuvc 的 UvcCamera
    """

    raw: str
    kind: str
    path: Path | None = None
    camera: int | str | None = None
    uvc: bool = False


@dataclass
class FrameResult:
    """一帧处理完的中间结果。clean 永远没有检测框，annotated 才有。"""

    clean: np.ndarray
    annotated: np.ndarray
    rings: list[Any]
    detect_ms: float
    process_ms: float
    mask: np.ndarray | None
    width: int
    height: int
    src_width: int
    src_height: int
    crop: tuple[int, int, int, int] | None


# ---------------------------------------------------------------- 基础读写
def imread_unicode(path: Path) -> np.ndarray | None:
    """读图片，路径里有中文也能读。

    cv2.imread 在 Windows 上按 ANSI 编码打开文件，中文路径会失败；先
    np.fromfile 读原始字节再 cv2.imdecode 就绕开了文件名编码问题。
    """
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except OSError:
        return None
    if data.size == 0:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def imwrite_unicode(path: Path, image: np.ndarray) -> bool:
    """写图片，路径里有中文也能写。用 imencode + ndarray.tofile。"""
    ext = path.suffix.lower() or ".png"
    try:
        ok, buffer = cv2.imencode(ext, image)
    except cv2.error:
        return False
    if not ok:
        return False
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        buffer.tofile(str(path))
    except OSError:
        return False
    return True


def open_video_capture(path: Path) -> tuple[cv2.VideoCapture | None, Path | None]:
    """打开录像，返回 (cap, 临时副本路径)。

    有些 OpenCV/FFmpeg 构建打不开非 ASCII 文件名；这种情况下复制到系统临时
    目录的 ASCII 文件名再打开，退出时由调用方删掉副本。
    """
    cap = cv2.VideoCapture(str(path))
    if cap.isOpened():
        return cap, None
    cap.release()
    if str(path).isascii():
        return None, None

    temp_copy = Path(tempfile.gettempdir()) / (
        f"ring_lab_{os.getpid()}_{time.time_ns()}{path.suffix.lower() or '.mp4'}"
    )
    try:
        shutil.copyfile(path, temp_copy)
    except OSError:
        return None, None
    cap = cv2.VideoCapture(str(temp_copy))
    if cap.isOpened():
        return cap, temp_copy
    cap.release()
    try:
        temp_copy.unlink()
    except OSError:
        pass
    return None, None


def to_bgr(frame: np.ndarray) -> np.ndarray:
    """统一成三通道 BGR：相机有时会给灰度或带 alpha 的帧。"""
    if frame.ndim == 2:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if frame.ndim == 3 and frame.shape[2] == 1:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if frame.ndim == 3 and frame.shape[2] == 4:
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    return frame


# ---------------------------------------------------------------- 输入判定
def _looks_like_image(path: Path) -> bool:
    return imread_unicode(path) is not None


def _looks_like_video(path: Path) -> bool:
    cap, temp = open_video_capture(path)
    if cap is None:
        return False
    try:
        return True
    finally:
        cap.release()
        if temp is not None:
            try:
                temp.unlink()
            except OSError:
                pass


def classify_source(raw: str) -> Source:
    """按写法/后缀自动判断是图片、录像还是相机。

    规则顺序很重要：数字和 uvc 优先当相机（哪怕当前目录刚好有个叫 0 的文件），
    然后才是 URL、/dev/video*、已存在的文件、设备名。裸字符串（不带路径分隔符、
    也不是已知媒体后缀）当相机设备名，交给 vision.Camera 去 pygrabber 里找。
    """
    text = raw.strip()
    if not text:
        raise LabError("--source 不能是空字符串")
    low = text.lower()

    if low in ("uvc", "usb"):
        return Source(raw=raw, kind="camera", uvc=True)
    if text.isdigit():
        return Source(raw=raw, kind="camera", camera=int(text))
    if low.startswith(URL_PREFIXES):
        return Source(raw=raw, kind="camera", camera=text)
    if text.startswith("/dev/"):
        return Source(raw=raw, kind="camera", camera=text)

    try:
        path = Path(text).expanduser()
        exists = path.exists()
    except (OSError, ValueError) as exc:
        raise LabError(f"--source 不合法：{raw!r}（{exc}）") from exc

    if exists:
        if path.is_dir():
            raise LabError(f"--source 是目录，不是文件：{path}")
        suffix = path.suffix.lower()
        if suffix in VIDEO_SUFFIXES:
            return Source(raw=raw, kind="video", path=path)
        if suffix in IMAGE_SUFFIXES:
            return Source(raw=raw, kind="image", path=path)
        # 后缀不认识：实际试探，先图片后录像
        if _looks_like_image(path):
            return Source(raw=raw, kind="image", path=path)
        if _looks_like_video(path):
            return Source(raw=raw, kind="video", path=path)
        raise LabError(f"文件存在，但既不像图片也不像录像：{path}")

    # 文件不存在：带分隔符或媒体后缀的肯定是写错了；否则当相机设备名
    has_sep = ("/" in text) or ("\\" in text)
    known_suffix = path.suffix.lower() in (IMAGE_SUFFIXES | VIDEO_SUFFIXES)
    if has_sep or known_suffix:
        raise LabError(f"找不到文件：{path}（如果这是相机设备名，不要带路径分隔符）")
    return Source(raw=raw, kind="camera", camera=text)


def resolve_sources(values: list[str]) -> list[Source]:
    """解析 --source；多张图片可以一次给，视频/相机只能给一个。"""
    sources = [classify_source(value) for value in values]
    if len(sources) > 1 and any(src.kind != "image" for src in sources):
        raise LabError("一次只能给一个录像/相机；图片可以一次给多张")
    return sources


def parse_crop(text: str | None) -> tuple[int, int, int, int] | None:
    """解析 --crop x,y,w,h。允许逗号、空格或 x 分隔。"""
    if not text:
        return None
    parts = [part for part in re.split(r"[,xX\s]+", text.strip()) if part]
    if len(parts) != 4:
        raise LabError("--crop 格式应为 x,y,w,h（例如 10,32,700,370）")
    try:
        x, y, w, h = (int(part) for part in parts)
    except ValueError as exc:
        raise LabError("--crop 的四个值都必须是整数") from exc
    if x < 0 or y < 0 or w <= 0 or h <= 0:
        raise LabError("--crop 的 x/y 不能为负，w/h 必须大于 0")
    return x, y, w, h


def apply_crop(
    frame: np.ndarray, crop: tuple[int, int, int, int]
) -> tuple[np.ndarray, tuple[int, int, int, int]]:
    """裁剪画面，越界部分自动缩到画面内，并返回实际生效的 x,y,w,h。"""
    x, y, w, h = crop
    height, width = frame.shape[:2]
    if x >= width or y >= height:
        raise LabError(f"--crop 起点 ({x},{y}) 在画面 {width}x{height} 外面")
    x1 = min(width, x + w)
    y1 = min(height, y + h)
    if x1 - x < 2 or y1 - y < 2:
        raise LabError("--crop 缩进画面后只剩不到 2 像素")
    return frame[y:y1, x:x1], (x, y, x1 - x, y1 - y)


# ---------------------------------------------------------------- 叠加层清理
def build_overlay_mask(frame: np.ndarray) -> np.ndarray:
    """掩掉 WebUI 叠加的蓝圈/蓝字/红点/绿线，返回 uint8 掩膜。

    颜色取自 teleop.py 和 vision.rings.draw：
      * 蓝圈/蓝字 (BGR 255,128,0) -> H≈105
      * 绿线/绿字 (0,255,0)      -> H=60
      * 红点 (0,0,255)           -> H=0 / 180（跨色相环，取两段）
      * 橙色圆心点 (0,165,255)   -> H≈19

    饱和度门槛按颜色分开：蓝圈经常是半透明的（S 50~150），放到 S>=50；绿线和
    红/橙点用 S>=100/S>=80，避开室外水泥地（暖灰，S 50~77）和植物阴影。
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, MASK_BLUE[0], MASK_BLUE[1])
    green = cv2.inRange(hsv, MASK_GREEN[0], MASK_GREEN[1])
    red = cv2.inRange(hsv, MASK_RED_A[0], MASK_RED_A[1])
    red |= cv2.inRange(hsv, MASK_RED_B[0], MASK_RED_B[1])
    orange = cv2.inRange(hsv, MASK_ORANGE[0], MASK_ORANGE[1])
    mask = blue | green | red | orange
    if not mask.any():
        return mask
    # 网页上的线有抗锯齿和录像压缩的晕边，只掩芯会留一圈淡蓝；向外扩几像素。
    return cv2.dilate(mask, np.ones((5, 5), np.uint8), iterations=2)


def mask_and_inpaint(frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """按颜色去掉 WebUI 叠加层并 inpaint，返回 (clean, mask)。"""
    mask = build_overlay_mask(frame)
    if not mask.any():
        return frame, mask
    clean = cv2.inpaint(frame, mask, 4, cv2.INPAINT_TELEA)
    return clean, mask


def draw_unknown_mark(frame: np.ndarray, ring: Any) -> None:
    """number==0 的环在 rings.draw 之外补一个问号，提醒编号没识别出来。"""
    cx = int(_finite_float(getattr(ring, "cx", 0.0)))
    cy = int(_finite_float(getattr(ring, "cy", 0.0)))
    cv2.putText(
        frame, "?", (cx - 8, cy + 9), cv2.FONT_HERSHEY_SIMPLEX,
        0.9, (0, 0, 255), 2, cv2.LINE_AA,
    )


# ---------------------------------------------------------------- 检测器
def _import_rings():
    """延迟导入 vision.rings，导入失败时给一句人话。"""
    try:
        from vision.rings import RingDetector, draw as draw_rings
    except Exception as exc:  # noqa: BLE001
        raise LabError(
            f"导入 vision.rings 失败：{type(exc).__name__}: {exc}"
        ) from exc
    return RingDetector, draw_rings


def _finite_float(value: Any, default: float = 0.0) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def _safe_int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError, OverflowError):
        return default


def build_detector(args: argparse.Namespace, detector_cls: type) -> tuple[Any, dict[str, Any]]:
    """构造 RingDetector，只传它当前版本认识的参数。

    另一个子代理正在重写 RingDetector，构造参数可能会变（比如加 no_digits）。
    所以先用 inspect.signature 看当前参数表：
      * 认识的直接当关键字参数传；
      * 不认识的先看实例上有没有同名属性，有就 setattr；
      * 仍然落不下来的只打印警告，不影响工具继续跑。
    """
    try:
        signature = inspect.signature(detector_cls)
        parameters = signature.parameters
    except (TypeError, ValueError):
        parameters = {}
    accepts_kwargs = any(
        parameter.kind is inspect.Parameter.VAR_KEYWORD
        for parameter in parameters.values()
    )
    names = {
        name for name, parameter in parameters.items()
        if parameter.kind in (
            inspect.Parameter.POSITIONAL_OR_KEYWORD,
            inspect.Parameter.KEYWORD_ONLY,
        )
    }

    requested: dict[str, Any] = {}
    if args.interval is not None:
        requested["interval"] = int(args.interval)
    if args.downscale is not None:
        requested["downscale"] = float(args.downscale)

    digit_param: str | None = None
    if args.no_digits:
        # 新检测器可能叫 no_digits，也可能叫 read_digits=False；先认显式参数，
        # 都没有再看构造器有没有 **kwargs（这样不会让 **kwargs 抢先吃掉一个
        # 本来叫 read_digits 的具名参数）。
        for candidate in ("no_digits", "skip_digits", "disable_digits"):
            if candidate in names:
                digit_param = candidate
                requested[candidate] = True
                break
        if digit_param is None:
            for candidate in ("read_digits", "detect_digits", "parse_digits"):
                if candidate in names:
                    digit_param = candidate
                    requested[candidate] = False
                    break
        if digit_param is None and accepts_kwargs:
            digit_param = "no_digits"
            requested["no_digits"] = True

    accepted = {key: value for key, value in requested.items() if accepts_kwargs or key in names}
    rejected = sorted(set(requested) - set(accepted))
    try:
        detector = detector_cls(**accepted)
    except TypeError as exc:
        if not accepted:
            raise
        print(f"[warn] RingDetector rejected {sorted(accepted)}: {exc}; using defaults")
        detector = detector_cls()
        rejected = sorted(requested)
        accepted = {}

    applied = dict(accepted)
    post_set: dict[str, Any] = {}
    for key in rejected:
        if hasattr(detector, key):
            try:
                setattr(detector, key, requested[key])
            except Exception:  # noqa: BLE001
                continue
            post_set[key] = requested[key]
            applied[key] = requested[key]
    ignored = sorted(set(requested) - set(applied))
    if ignored:
        print(f"[warn] RingDetector has no option(s) {ignored}; ignored")

    digit_applied = any(
        key in applied
        for key in (
            "no_digits", "skip_digits", "disable_digits",
            "read_digits", "detect_digits", "parse_digits",
        )
    )
    if args.no_digits and not digit_applied:
        print("[warn] --no-digits requested, but this RingDetector has no digit option")

    effective: dict[str, Any] = {}
    for key in ("interval", "downscale", "no_digits", "read_digits", "target_short", "min_alternations"):
        if hasattr(detector, key):
            value = getattr(detector, key)
            if isinstance(value, (int, float, bool, str)) or value is None:
                effective[key] = value

    info = {
        "class": f"{type(detector).__module__}.{type(detector).__name__}",
        "signature": sorted(names),
        "requested": requested,
        "constructor_kwargs": accepted,
        "post_set": post_set,
        "applied": applied,
        "ignored": ignored,
        "effective": effective,
        "digit_param": digit_param,
        "no_digits_requested": bool(args.no_digits),
        "no_digits_applied": digit_applied,
    }
    return detector, info


def ring_to_dict(ring: Any) -> dict[str, Any]:
    """把 Ring 转成 report.json 要的字段；字段缺失/NaN 时给安全默认值。"""
    return {
        "number": _safe_int(getattr(ring, "number", 0)),
        "cx": _finite_float(getattr(ring, "cx", 0.0)),
        "cy": _finite_float(getattr(ring, "cy", 0.0)),
        "radius": _finite_float(getattr(ring, "radius", 0.0)),
        "circles": _safe_int(getattr(ring, "circles", 0)),
        "score": _finite_float(getattr(ring, "score", 0.0)),
    }


def ring_brief(ring: Any) -> str:
    """控制台用的单环摘要，只用 ASCII 标签。"""
    return (
        f"#{_safe_int(getattr(ring, 'number', 0))}"
        f" cx={_finite_float(getattr(ring, 'cx', 0.0)):.1f}"
        f" cy={_finite_float(getattr(ring, 'cy', 0.0)):.1f}"
        f" r={_finite_float(getattr(ring, 'radius', 0.0)):.1f}"
        f" n={_safe_int(getattr(ring, 'circles', 0))}"
        f" s={_finite_float(getattr(ring, 'score', 0.0)):.2f}"
    )


# ---------------------------------------------------------------- 输出
def _now_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="seconds")


def _safe_stem(path: Path | str) -> str:
    """文件名去掉 Windows 不允许的字符；中文保留。"""
    stem = Path(path).stem
    stem = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", stem).strip(" .")
    return stem[:80] or "image"


def write_report(path: Path, report: dict[str, Any]) -> None:
    """原子写 report.json：先写 .tmp 再 os.replace，Ctrl-C 不会留下半截 JSON。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + ".tmp")
    try:
        temp.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(temp, path)
    except Exception:
        try:
            temp.unlink()
        except OSError:
            pass
        raise


# ---------------------------------------------------------------- 主流程
class RingLab:
    """一次运行的上下文：输出目录、检测器、报告和视频/相机句柄。"""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.out_dir = self._resolve_out_dir(args.out)
        self.annotated_dir = self.out_dir / "annotated"
        self.raw_dir = self.out_dir / "raw"
        self.mask_dir = self.out_dir / "masks"
        self.sources = resolve_sources(args.source)
        self.crop = parse_crop(args.crop)
        self._preview_window = "ring_lab preview (q/Esc quit)"
        self._preview_opened = False
        self._show_failed = False
        self._undistorter: Any = None
        self._undistort_tried = False
        self._auto_undistort = False
        self.undistort_enabled = False

        try:
            self.detector_cls, self.draw_rings = _import_rings()
            self.detector, self.detector_info = build_detector(args, self.detector_cls)
        except LabError:
            raise
        except Exception as exc:  # noqa: BLE001
            raise LabError(
                f"构造 RingDetector 失败：{type(exc).__name__}: {exc}"
            ) from exc

        #: 视频/相机句柄，_close_stream 里统一释放
        self.cap: cv2.VideoCapture | None = None
        self.cam: Any = None
        self.temp_video: Path | None = None
        self.source_fps = 0.0

        self.frames: list[dict[str, Any]] = []
        self.detect_times: list[float] = []
        self.processed = 0
        self.saved = 0
        self.total_rings = 0
        self.errors = 0
        self.interrupted = False
        self._crop_note_printed = False
        self._last_report_write = time.monotonic()
        self.t0 = time.perf_counter()
        self.report = self._make_report()

    # -- 初始化细节 -----------------------------------------------------
    @staticmethod
    def _resolve_out_dir(value: str | None) -> Path:
        if value:
            out = Path(value).expanduser()
            if not out.is_absolute():
                out = Path.cwd() / out
        else:
            # 默认按脚本位置算 host/logs/ring_lab，不随当前目录漂
            out = _HOST_DIR / "logs" / "ring_lab"
        try:
            out = out.resolve()
        except OSError:
            pass
        if out.exists() and not out.is_dir():
            raise LabError(f"--out 不是目录：{out}")
        try:
            out.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise LabError(f"创建输出目录失败：{out}（{exc}）") from exc
        return out

    def _make_report(self) -> dict[str, Any]:
        kind = "image" if all(src.kind == "image" for src in self.sources) else self.sources[0].kind
        backend = {"image": "image_files", "video": "video_file", "camera": "camera"}[kind]
        return {
            "tool": "ring_lab",
            "version": 1,
            "started_at": _now_iso(),
            "finished_at": None,
            "cwd": str(Path.cwd()),
            "out_dir": str(self.out_dir),
            "source": {
                "kind": kind,
                "backend": backend,
                "count": len(self.sources),
                "inputs": [src.raw for src in self.sources],
                "files": [str(src.path) for src in self.sources if src.path is not None],
            },
            "options": {
                "crop": list(self.crop) if self.crop else None,
                "mask_overlay": bool(self.args.mask_overlay),
                "save_mask": bool(self.args.save_mask),
                "save_raw": bool(self.args.save_raw),
                "frames": int(self.args.frames),
                "every": int(self.args.every),
                "width": int(self.args.width),
                "height": int(self.args.height),
                "fps": int(self.args.fps),
                "fresh_detector_per_image": kind == "image",
                "show": bool(self.args.show),
                "undistort": self.args.undistort,
                "calib": self.args.calib or "",
            },
            "undistort": {"enabled": False, "calib": self.args.calib or "", "reason": "not tried"},
            "detector": self.detector_info,
            "frames": self.frames,
            "summary": {},
        }

    def _ensure_dir(self, path: Path) -> Path:
        try:
            path.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise LabError(f"创建目录失败：{path}（{exc}）") from exc
        return path

    def _prepare_dirs(self) -> None:
        self._ensure_dir(self.annotated_dir)
        if self.args.save_raw:
            self._ensure_dir(self.raw_dir)
        if self.args.save_mask:
            self._ensure_dir(self.mask_dir)

    def _new_detector(self) -> Any:
        """图片模式每张新建一个检测器。

        RingDetector 会做时序平滑/短暂保持；六张截图互相独立，沿用同一个实例
        会让上一张的 triple 或 EMA 漏到下一张。录像/相机则相反，整个序列必须
        共用一个实例。
        """
        kwargs = self.detector_info.get("constructor_kwargs", {})
        try:
            detector = self.detector_cls(**kwargs)
        except TypeError:
            detector = self.detector_cls()
        except Exception as exc:  # noqa: BLE001
            raise LabError(
                f"创建 RingDetector 失败：{type(exc).__name__}: {exc}"
            ) from exc
        for key, value in self.detector_info.get("post_set", {}).items():
            if hasattr(detector, key):
                try:
                    setattr(detector, key, value)
                except Exception:  # noqa: BLE001
                    pass
        return detector

    # -- 运行入口 -------------------------------------------------------
    def run(self) -> int:
        code = 0
        try:
            if all(src.kind == "image" for src in self.sources):
                code = self._run_images()
            else:
                code = self._run_stream(self.sources[0])
        except KeyboardInterrupt:
            self.interrupted = True
            print("[stop] interrupted (Ctrl-C); writing report and releasing source")
            code = 0
        except LabError as exc:
            self.errors += 1
            self.report["error"] = str(exc)
            print(f"[error] {exc}")
            code = 1
        finally:
            try:
                self._finish()
            except Exception as exc:  # noqa: BLE001
                print(f"[error] finish failed: {type(exc).__name__}: {exc}")
        return code

    # -- 帧处理 ---------------------------------------------------------
    def _process_frame(self, frame: np.ndarray, force_detect: bool = False) -> FrameResult:
        started = time.perf_counter()
        frame = to_bgr(frame)
        frame = self._maybe_undistort(frame)
        source_height, source_width = frame.shape[:2]
        crop_used = None
        if self.crop is not None:
            frame, crop_used = apply_crop(frame, self.crop)
            if not self._crop_note_printed:
                if crop_used != self.crop:
                    print(f"[info] crop clamped: requested {self.crop} -> applied {crop_used}")
                else:
                    print(f"[info] crop x,y,w,h={crop_used}")
                self._crop_note_printed = True

        mask = None
        if self.args.mask_overlay:
            frame, mask = mask_and_inpaint(frame)

        height, width = frame.shape[:2]
        detect_started = time.perf_counter()
        # interval>1 时 RingDetector 的第一次 detect 会直接返回上一帧（空）。
        # 单张图片没有“下一帧”，补足到真正跑检测的那次，否则 --interval 2
        # 会把每张图片都跑成 0 个环。视频/相机不补，保持原生的隔帧语义。
        repeats = 1
        if force_detect:
            repeats = max(1, int(getattr(self.detector, "interval", 1) or 1))
        rings: list[Any] = []
        for _ in range(repeats):
            rings = list(self.detector.detect(frame) or [])
        detect_ms = (time.perf_counter() - detect_started) * 1000.0

        # 传副本给 draw，保证 clean 永远不会被画上检测框（--save-raw 用 clean）
        annotated = self.draw_rings(frame.copy(), rings)
        if annotated is None:
            raise LabError("vision.rings.draw 返回了 None")
        for ring in rings:
            if _safe_int(getattr(ring, "number", -1), -1) == 0:
                draw_unknown_mark(annotated, ring)

        process_ms = (time.perf_counter() - started) * 1000.0
        return FrameResult(
            clean=frame,
            annotated=annotated,
            rings=rings,
            detect_ms=detect_ms,
            process_ms=process_ms,
            mask=mask,
            width=width,
            height=height,
            src_width=source_width,
            src_height=source_height,
            crop=crop_used,
        )

    def _wants_undistort(self) -> bool:
        """这一帧要不要去畸变：显式开关优先，否则相机源自动、图片/录像默认关。"""
        if self.args.undistort is not None:
            return bool(self.args.undistort)
        return bool(self._auto_undistort)

    def _maybe_undistort(self, frame: np.ndarray) -> np.ndarray:
        """需要时按第一帧分辨率建去畸变器，之后每帧 remap；失败就原样放行。"""
        if not self._wants_undistort():
            if self.report["undistort"].get("reason") == "not tried":
                self.report["undistort"]["reason"] = (
                    "auto off for image/video" if self.args.undistort is None else "disabled"
                )
            return frame
        if not self._undistort_tried:
            self._undistort_tried = True
            self._undistorter = self._make_undistorter(frame)
        if self._undistorter is None:
            return frame
        self.undistort_enabled = True
        return self._undistorter(frame)

    def _make_undistorter(self, frame: np.ndarray) -> Any:
        """用标定文件建去畸变器；标定缺失/畸变系数为 0/初始化失败都返回 None。"""
        try:
            from vision import distance as dist
            from vision.distortion import Undistorter, needed

            calib = dist.load(self.args.calib or None, reload=True)
            if calib is None:
                print("[undistort] no calibration found; pass --calib or use --no-undistort")
                self.report["undistort"] = {
                    "enabled": False, "calib": self.args.calib or "", "reason": "calibration not found",
                }
                return None
            if not needed(calib):
                print("[undistort] calibration has zero distortion; skip")
                self.report["undistort"] = {
                    "enabled": False, "calib": str(calib.path), "reason": "zero distortion",
                }
                return None
            height, width = frame.shape[:2]
            undistorter = Undistorter(calib, alpha=0.0, size=(width, height))
            print(
                f"[undistort] on: frame {width}x{height}, calib {calib.w}x{calib.h}, "
                f"fx {calib.fx:.0f} -> {undistorter.fx:.0f}"
            )
            print("[undistort] 如果这不是标定那颗相机，请加 --no-undistort 或 --calib 指定它的标定")
            self.report["undistort"] = {
                "enabled": True,
                "calib": str(calib.path),
                "calib_size": [int(calib.w), int(calib.h)],
                "frame_size": [int(width), int(height)],
                "fx": float(undistorter.fx),
            }
            return undistorter
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] undistort init failed: {type(exc).__name__}: {exc}")
            self.report["undistort"] = {
                "enabled": False, "calib": self.args.calib or "",
                "reason": f"{type(exc).__name__}: {exc}",
            }
            return None

    def _show_frame(self, result: FrameResult, wait_ms: int = 1) -> bool:
        """实时预览 annotated 帧；返回 False 表示用户按 q/Esc 要求退出。"""
        if not self.args.show or self._show_failed:
            return True
        try:
            image = result.annotated
            state = "undist=on" if self.undistort_enabled else "undist=off"
            text = (
                f"{state}  {result.width}x{result.height}  "
                f"detect={result.detect_ms:.1f}ms  rings={len(result.rings)}"
            )
            cv2.putText(image, text, (8, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 0), 2)
            height, width = image.shape[:2]
            if width > 1100:
                image = cv2.resize(image, (1100, int(height * 1100.0 / width)))
            cv2.imshow(self._preview_window, image)
            self._preview_opened = True
            key = cv2.waitKey(wait_ms) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                return False
        except cv2.error as exc:  # noqa: BLE001 - 无图形界面时只警告一次
            self._show_failed = True
            print(f"[warn] preview unavailable: {exc}")
        return True

    def _close_preview(self) -> None:
        """关闭预览窗口；headless 环境下 destroy 也可能抛，忽略即可。"""
        if self._preview_opened:
            try:
                cv2.destroyWindow(self._preview_window)
            except cv2.error:
                pass
            self._preview_opened = False

    def _save_visuals(
        self, result: FrameResult, stem: str
    ) -> tuple[str, str | None, str | None]:
        """保存 annotated/raw/mask，返回相对 out 的路径。"""
        annotated_path = self._ensure_dir(self.annotated_dir) / f"{stem}_annotated.png"
        if not imwrite_unicode(annotated_path, result.annotated):
            raise LabError(f"写图片失败：{annotated_path}")

        raw_rel = None
        if self.args.save_raw:
            raw_path = self._ensure_dir(self.raw_dir) / f"{stem}_raw.png"
            if not imwrite_unicode(raw_path, result.clean):
                raise LabError(f"写图片失败：{raw_path}")
            raw_rel = self._rel(raw_path)

        mask_rel = None
        if self.args.save_mask and result.mask is not None:
            mask_path = self._ensure_dir(self.mask_dir) / f"{stem}_mask.png"
            if not imwrite_unicode(mask_path, result.mask):
                raise LabError(f"写图片失败：{mask_path}")
            mask_rel = self._rel(mask_path)

        self.saved += 1
        return self._rel(annotated_path), raw_rel, mask_rel

    def _rel(self, path: Path) -> str:
        try:
            return path.relative_to(self.out_dir).as_posix()
        except ValueError:
            return str(path)

    def _frame_entry(
        self,
        index: int,
        source: str,
        result: FrameResult,
        saved_annotated: str | None,
        saved_raw: str | None,
        saved_mask: str | None,
        seq: int | None = None,
    ) -> dict[str, Any]:
        entry: dict[str, Any] = {
            "index": int(index),
            "source": source,
            "width": int(result.width),
            "height": int(result.height),
            "src_width": int(result.src_width),
            "src_height": int(result.src_height),
            "crop": list(result.crop) if result.crop else None,
            "masked": bool(self.args.mask_overlay),
            "detect_ms": round(result.detect_ms, 3),
            "process_ms": round(result.process_ms, 3),
            "rings": [ring_to_dict(ring) for ring in result.rings],
            "saved_annotated": saved_annotated,
            "saved_raw": saved_raw,
            "saved_mask": saved_mask,
        }
        if seq is not None:
            entry["seq"] = int(seq)
        return entry

    # -- 图片模式 -------------------------------------------------------
    def _run_images(self) -> int:
        self._prepare_dirs()
        self._auto_undistort = False
        total = len(self.sources)
        limit = total if self.args.frames <= 0 else min(total, self.args.frames)
        if limit < total:
            print(f"[info] --frames {self.args.frames}: only first {limit}/{total} image(s) processed")
        if self.args.every != 1:
            print("[warn] --every only applies to video/camera; all images are saved")
        print(f"[image] {limit}/{total} image(s), out={self.out_dir}")
        multi = total > 1

        for ordinal, src in enumerate(self.sources[:limit]):
            assert src.path is not None
            path = src.path
            frame = imread_unicode(path)
            if frame is None:
                self.errors += 1
                print(f"[error] cannot decode image: {path}")
                self.frames.append({"index": ordinal, "source": str(path), "error": "decode failed"})
                continue
            try:
                self.detector = self._new_detector()
                result = self._process_frame(frame, force_detect=True)
                stem = (
                    f"{ordinal + 1:02d}_{_safe_stem(path)}"
                    if multi else _safe_stem(path)
                )
                annotated_rel, raw_rel, mask_rel = self._save_visuals(result, stem)
            except LabError as exc:
                self.errors += 1
                print(f"[error] {path}: {exc}")
                self.frames.append({"index": ordinal, "source": str(path), "error": str(exc)})
                continue

            self.processed += 1
            self.detect_times.append(result.detect_ms)
            self.total_rings += len(result.rings)
            entry = self._frame_entry(
                ordinal, str(path), result, annotated_rel, raw_rel, mask_rel
            )
            self.frames.append(entry)

            brief = " ".join(ring_brief(ring) for ring in result.rings) or "-"
            print(
                f"[image] {ordinal + 1:02d}/{limit:02d} {path.name} "
                f"{result.width}x{result.height} rings={len(result.rings)} "
                f"detect={result.detect_ms:.1f}ms {brief}"
            )
            print(
                f"[save] {annotated_rel}"
                + (f" raw={raw_rel}" if raw_rel else "")
                + (f" mask={mask_rel}" if mask_rel else "")
            )
            if not self._show_frame(result, wait_ms=0):
                print("[preview] stop requested")
                self.interrupted = True
                break
            self._maybe_write_report()

        if self.processed == 0:
            print("[error] no image was processed")
            return 1
        return 1 if self.errors else 0

    # -- 录像/相机模式 --------------------------------------------------
    def _run_stream(self, src: Source) -> int:
        self._prepare_dirs()
        self._auto_undistort = (src.kind == "camera")
        if self.args.mask_overlay:
            print("[warn] --mask-overlay is for WebUI screenshots; live frames may lose real colored objects")
        self._open_stream(src)
        every = max(1, int(self.args.every))
        index = -1
        last_seq = -1
        idle_reads = 0
        idle_warned = False
        window_started = time.perf_counter()
        window_frames = 0
        first_frame = True

        try:
            while True:
                if self.args.frames > 0 and self.processed >= self.args.frames:
                    break

                seq: int | None = None
                if src.kind == "video":
                    assert self.cap is not None
                    ok, frame = self.cap.read()
                    if not ok:
                        break
                    index += 1
                else:
                    assert self.cam is not None
                    frame, seq = self.cam.read()
                    if frame is None or seq == last_seq:
                        idle_reads += 1
                        if idle_reads == 300 and not idle_warned:
                            print("[warn] no new camera frame for ~3s; still waiting (Ctrl-C to stop)")
                            idle_warned = True
                        time.sleep(0.01)
                        continue
                    idle_reads = 0
                    idle_warned = False
                    last_seq = seq
                    index += 1

                if frame is None or getattr(frame, "size", 0) == 0:
                    continue

                try:
                    result = self._process_frame(frame)
                except LabError as exc:
                    # 裁剪越界、写盘失败这类问题是结构性的，下一帧还会再犯；
                    # 记录一次并停下，避免把 report.json 刷成几千条重复错误。
                    self.errors += 1
                    self.report["error"] = str(exc)
                    print(f"[error] frame {index}: {exc}")
                    self.frames.append(
                        {"index": index, "source": src.raw, "error": str(exc)}
                    )
                    break

                self.processed += 1
                self.detect_times.append(result.detect_ms)
                self.total_rings += len(result.rings)

                annotated_rel = raw_rel = mask_rel = None
                if index % every == 0:
                    annotated_rel, raw_rel, mask_rel = self._save_visuals(
                        result, f"frame_{index:06d}"
                    )

                entry = self._frame_entry(
                    index, src.raw, result, annotated_rel, raw_rel, mask_rel, seq=seq
                )
                if src.kind == "video" and self.source_fps > 0:
                    entry["time_s"] = round(index / self.source_fps, 3)
                self.frames.append(entry)

                if self.processed == 1:
                    # 相机第一帧才知道实际分辨率（请求的分辨率可能被设备改掉）
                    self.report["source"]["width"] = result.src_width
                    self.report["source"]["height"] = result.src_height
                    self.report["source"]["frame_width"] = result.width
                    self.report["source"]["frame_height"] = result.height

                brief = " ".join(ring_brief(ring) for ring in result.rings) or "-"
                now = time.perf_counter()
                window_frames += 1
                if first_frame:
                    print(
                        f"[{src.kind}] first frame {result.width}x{result.height} "
                        f"rings={len(result.rings)} detect={result.detect_ms:.1f}ms {brief}"
                    )
                    first_frame = False
                elif now - window_started >= 1.0:
                    fps = window_frames / (now - window_started) if now > window_started else 0.0
                    print(
                        f"[{src.kind}] frame={index:06d} fps={fps:5.1f} "
                        f"detect={result.detect_ms:6.1f}ms rings={len(result.rings)} {brief}"
                    )
                    window_started = now
                    window_frames = 0

                if not self._show_frame(result):
                    print("[preview] stop requested")
                    self.interrupted = True
                    break
                self._maybe_write_report()
        finally:
            self._close_stream()

        if self.processed == 0:
            print("[error] no frame was processed")
            return 1
        return 1 if self.errors else 0

    def _open_stream(self, src: Source) -> None:
        if src.kind == "video":
            self._open_video(src)
        else:
            self._open_camera(src)

    def _open_video(self, src: Source) -> None:
        assert src.path is not None
        cap, temp = open_video_capture(src.path)
        if cap is None:
            raise LabError(f"打不开录像：{src.path}")
        self.cap = cap
        self.temp_video = temp

        fps = _finite_float(cap.get(cv2.CAP_PROP_FPS))
        total = int(_finite_float(cap.get(cv2.CAP_PROP_FRAME_COUNT)))
        width = int(_finite_float(cap.get(cv2.CAP_PROP_FRAME_WIDTH)))
        height = int(_finite_float(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.source_fps = fps
        self.report["source"].update({
            "kind": "video",
            "backend": "video_file",
            "path": str(src.path),
            "width": width,
            "height": height,
            "fps": round(fps, 3),
            "frames_total": total,
            "temp_copy": str(temp) if temp is not None else None,
        })
        total_text = str(total) if total > 0 else "?"
        print(
            f"[video] {src.path} {width}x{height} fps={fps:.2f} "
            f"frames={total_text} every={self.args.every}"
        )

    def _open_camera(self, src: Source) -> None:
        backend = "uvc" if src.uvc else "camera"
        try:
            if src.uvc:
                from vision.uvc import UvcCamera

                cam = UvcCamera(
                    width=self.args.width,
                    height=self.args.height,
                    fps=self.args.fps,
                )
            else:
                from vision import Camera

                cam = Camera(
                    src.camera,
                    width=self.args.width,
                    height=self.args.height,
                    fps=self.args.fps,
                )
        except Exception as exc:  # noqa: BLE001
            raise LabError(
                f"打不开相机 {src.raw!r}（{backend}）：{type(exc).__name__}: {exc}"
            ) from exc

        self.cam = cam
        source = self.report["source"]
        source.update({
            "kind": "camera",
            "backend": backend,
            "camera": src.camera,
            "requested_width": int(self.args.width),
            "requested_height": int(self.args.height),
            "requested_fps": int(self.args.fps),
        })
        if hasattr(cam, "source"):
            source["resolved_source"] = cam.source
        if hasattr(cam, "source_name"):
            source["source_name"] = cam.source_name
        size = getattr(cam, "size", None)
        if size:
            try:
                source["actual_size"] = [int(value) for value in size]
            except (TypeError, ValueError):
                pass
        print(
            f"[camera] backend={backend} source={src.raw} "
            f"request={self.args.width}x{self.args.height}@{self.args.fps}"
        )

    def _close_stream(self) -> None:
        if self.cam is not None:
            cam, self.cam = self.cam, None
            try:
                cam.close()
            except Exception as exc:  # noqa: BLE001
                print(f"[warn] camera close failed: {exc}")
        if self.cap is not None:
            cap, self.cap = self.cap, None
            try:
                cap.release()
            except Exception:  # noqa: BLE001
                pass
        if self.temp_video is not None:
            temp, self.temp_video = self.temp_video, None
            try:
                temp.unlink()
            except OSError:
                pass

    # -- 报告 -----------------------------------------------------------
    def _update_summary(self) -> dict[str, Any]:
        elapsed = max(0.0, time.perf_counter() - self.t0)
        detect_times = self.detect_times
        summary: dict[str, Any] = {
            "frames_processed": self.processed,
            "frames_saved": self.saved,
            "rings_total": self.total_rings,
            "detect_ms_avg": round(sum(detect_times) / len(detect_times), 3) if detect_times else None,
            "detect_ms_p50": round(float(statistics.median(detect_times)), 3) if detect_times else None,
            "elapsed_s": round(elapsed, 3),
            "process_fps": round(self.processed / elapsed, 2) if elapsed > 0 else None,
            "interrupted": self.interrupted,
            "errors": self.errors,
        }
        if self.source_fps > 0:
            summary["source_fps"] = round(self.source_fps, 3)
        self.report["summary"] = summary
        return summary

    def _maybe_write_report(self) -> None:
        """长时间跑相机时每 30 秒落一次盘，Ctrl-C 或进程被杀也不至于全丢。"""
        now = time.monotonic()
        if now - self._last_report_write < 30.0:
            return
        self._last_report_write = now
        self._update_summary()
        try:
            write_report(self.out_dir / "report.json", self.report)
        except Exception as exc:  # noqa: BLE001
            print(f"[warn] periodic report write failed: {type(exc).__name__}: {exc}")

    def _finish(self) -> None:
        self._close_preview()
        self._close_stream()
        summary = self._update_summary()
        self.report["finished_at"] = _now_iso()
        report_path = self.out_dir / "report.json"
        written = True
        try:
            write_report(report_path, self.report)
        except Exception as exc:  # noqa: BLE001
            written = False
            print(f"[error] cannot write report {report_path}: {type(exc).__name__}: {exc}")

        avg = summary["detect_ms_avg"]
        avg_text = f" avg_detect={avg:.1f}ms" if avg is not None else ""
        fps = summary.get("process_fps")
        fps_text = ""
        if fps and self.report["source"]["kind"] in ("video", "camera"):
            fps_text = f" proc_fps={fps:.1f}"
        flags = ""
        if self.interrupted:
            flags += " interrupted=1"
        if self.errors:
            flags += f" errors={self.errors}"
        report_text = str(report_path) if written else "FAILED"
        print(
            f"[done] frames={self.processed} saved={self.saved} rings={self.total_rings}"
            f"{avg_text}{fps_text} elapsed={summary['elapsed_s']:.1f}s{flags} report={report_text}"
        )


# ---------------------------------------------------------------- 命令行
_EXAMPLES = """\
示例：
  1) 跑六张 WebUI 截图（先去掉蓝圈/蓝字/红点/绿线）：
     python host/tools/ring_lab.py --source host/logs/ring_shots/shot_222836.png host/logs/ring_shots/shot_223643.png host/logs/ring_shots/shot_223726.png host/logs/ring_shots/shot_224817.png host/logs/ring_shots/shot_230544.png host/logs/ring_shots/shot_232106.png --mask-overlay --out host/logs/ring_lab/shots

  2) 跑 UVC 相机 300 帧，每 5 帧存一帧，原始帧和标注帧都留：
     python host/tools/ring_lab.py --source uvc --frames 300 --every 5 --save-raw --show --out host/logs/ring_lab/uvc

  3) 跑一段录像，每 3 帧存一帧：
     python host/tools/ring_lab.py --source host/logs/race.mp4 --every 3 --out host/logs/ring_lab/race

   相机模式默认按 host/calibration_result.npz 自动去畸变（和 teleop 检测输入一致）；
   不是标定那颗相机时加 --no-undistort 或 --calib 指定它的标定。
   图片/录像默认不去畸变（可能已经拉直）；车载原始录像要显式加 --undistort。

截图边缘带页面边框/黑边时再加 --crop x,y,w,h；Ctrl-C 会释放相机并写完 report.json。
"""


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="圆环检测/采集调参工具：图片、录像、相机都能跑，保存 annotated/raw 帧和 report.json。",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=_EXAMPLES,
    )
    parser.add_argument(
        "--source",
        nargs="+",
        required=True,
        metavar="SRC",
        help="图片/视频/相机。相机写 0、uvc、MJPEG URL（http://、rtsp://）或设备名；图片可一次给多个。",
    )
    parser.add_argument(
        "--out",
        default=None,
        help="输出目录。默认 host/logs/ring_lab（按脚本位置算，和当前目录无关）。",
    )
    parser.add_argument(
        "--crop",
        default=None,
        metavar="X,Y,W,H",
        help="检测前先裁剪，格式 x,y,w,h（像素；截图带页面边框/黑边时用）。",
    )
    parser.add_argument(
        "--mask-overlay",
        action="store_true",
        help="WebUI 截图专用：按颜色掩掉蓝圈/蓝字/红点/绿线并 inpaint；默认关闭。",
    )
    parser.add_argument(
        "--save-mask",
        action="store_true",
        help="配合 --mask-overlay，把颜色掩膜也存到 masks/，方便调阈值。",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=0,
        help="处理多少帧/张，0=直到结束或 Ctrl-C，默认 0。",
    )
    parser.add_argument(
        "--every",
        type=int,
        default=1,
        help="视频/相机每 N 帧保存一帧，默认 1（图片模式忽略）。",
    )
    parser.add_argument(
        "--save-raw",
        action="store_true",
        help="同时保存没有检测框的原始帧（raw/，去畸变后、crop/mask 之后、draw 之前；加 --no-undistort 保存相机原图）。",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="实时预览 annotated 帧（q/Esc 退出）；需要图形界面，相机模式最有用。",
    )
    parser.add_argument(
        "--interval",
        type=int,
        default=None,
        help="透传给 RingDetector(interval=...)：每几次调用跑一次检测；前几次可能返回空/上次结果，图片模式会自动补足到真正检测的那一次。",
    )
    parser.add_argument(
        "--downscale",
        type=float,
        default=None,
        help="透传给 RingDetector(downscale=...)：检测前缩放倍数，如 0.5。",
    )
    parser.add_argument(
        "--no-digits",
        action="store_true",
        help="透传给 RingDetector(no_digits=True)：新检测器支持时关闭数字识别；不支持时警告并继续。",
    )
    undistort_group = parser.add_mutually_exclusive_group()
    undistort_group.add_argument(
        "--undistort",
        dest="undistort",
        action="store_true",
        default=None,
        help="强制去畸变（读 host/calibration_result.npz；相机模式默认自动尝试）。",
    )
    undistort_group.add_argument(
        "--no-undistort",
        dest="undistort",
        action="store_false",
        help="强制不去畸变：相机不是标定那颗、或输入已经拉直过时用。",
    )
    parser.add_argument(
        "--calib",
        default="",
        help="去畸变标定文件路径，默认 host/calibration_result.npz。",
    )
    parser.add_argument("--width", type=int, default=1280, help="相机请求宽度，默认 1280。")
    parser.add_argument("--height", type=int, default=720, help="相机请求高度，默认 720。")
    parser.add_argument("--fps", type=int, default=30, help="相机请求帧率，默认 30。")
    return parser


def _configure_console() -> None:
    """Windows 控制台编码不一定是 UTF-8；中文文件名打印不出来时转义而不是崩。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(errors="backslashreplace")
        except Exception:  # noqa: BLE001
            pass


def main(argv: list[str] | None = None) -> int:
    _configure_console()
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.frames < 0:
        parser.error("--frames 必须 >= 0")
    if args.every < 1:
        parser.error("--every 必须 >= 1")
    if args.interval is not None and args.interval < 1:
        parser.error("--interval 必须 >= 1")
    if args.downscale is not None and args.downscale <= 0:
        parser.error("--downscale 必须 > 0")
    if args.width <= 0 or args.height <= 0 or args.fps <= 0:
        parser.error("--width/--height/--fps 必须 > 0")

    try:
        lab = RingLab(args)
    except LabError as exc:
        print(f"[error] {exc}")
        return 1
    return lab.run()


if __name__ == "__main__":
    raise SystemExit(main())

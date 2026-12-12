#!/usr/bin/env python3
"""网页遥控：手机（或树莓派）在车上跑这个，笔记本浏览器打开就能开。

    python3 teleop.py --port android
    # 然后在笔记本浏览器里打开  http://<车上设备的IP>:8000

为什么做成网页而不是终端键盘：
    MT 管理器的终端对方向键支持很差，而且手机夹在车上根本看不见。
    网页方案不依赖任何第三方库（用标准库 http.server），笔记本/平板/另一台手机
    都能当遥控器。

安全设计：
    - 浏览器 20Hz 持续上报，超过 800ms 没有任何指令就自动停车（拔网线/关网页都安全）
    - 速度在服务端再限幅一次，前端改参数也超不过 --v-max / --w-max
    - Ctrl-C 或退出时先发急停，再切 IDLE，最后才关串口
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
import traceback
import types
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import link as link_mod
import params
import protocol as p
from mcu import MCU

#: 多久没收到浏览器指令就自动停车（秒）。
#: 前端是 20Hz 上报，但浏览器在页面不可见时会把定时器限到 1Hz，
#: 留 0.8s 才不会把"切后台"误判成"抖动"。真正的保护由页面在
#: visibilitychange 时主动停车承担。
CMD_TIMEOUT = 0.8

_state = {
    "v": 0.0,
    "w": 0.0,
    "t": 0.0,
    "estop": False,
    "lf": False,
}
_lock = threading.Lock()

#: 当前主控页面。多个页面同时打开时，只有最后一个操作过的那页能下发指令，
#: 否则两个 20Hz 的数据流会互相覆盖，车在两个速度之间来回跳。
_active = {"cid": "", "t": 0.0}

#: 另一页要接管，必须等当前页静默这么久（秒）
TAKEOVER_S = 0.5

#: 网页画面上要不要画检测到的圆环。默认画——但只画半径最大的三个（控制器实际
#: 用的就是那三个），其余候选不画，免得满屏重叠的蓝圈。--no-ring-overlay 可关。
DRAW_RING_OVERLAY = True

#: /demo 的「严格检测」开关，默认开（考核现场只信证据够硬的检测结果）。
#: 只影响网页显示、视频标注和 /demo/data，**不影响 _vision['rings']/['lanes']**，
#: 剧本和 AlignThree 仍拿原始检测结果。GET /demo/strict?on=0|1 可切换。
_strict_display = True

#: 二维码每隔几帧找一次。QRCodeDetector 一次二三十毫秒，每帧都找会把
#: 视觉线程的节奏拖垮；而且只在启动区需要，拿到一次就不再找了。
QR_EVERY = 5

#: vision 包不可用（笔记本没装 cv2）时的检测开关兜底，和
#: vision.detect_config.DEFAULTS 保持一致（只开二维码）。
#: 有视觉线程时永远以 detect_config.snapshot() 为准。
_DETECT_DEFAULT = {"line": False, "tags": False, "qr": True,
                   "blocks": False, "rings": False, "lanes": False}

#: 视觉线程的最新结果。主循环只读，绝不在控制回路里做图像处理。
_vision = {
    "line": None,
    "conf": 0.0,
    "curve": 0.0,
    "rows": 0,
    #: 直角拐角检测结果（vision.line.CornerDetection），随 "line" 开关一起更新。
    "corner": None,
    "blocks": [],
    "rings": [],
    #: 严格模式过滤后的圆环/双边线，只给网页显示和视频标注用；
    #: 上面两组原始值留给 MissionLink.snapshot()，剧本不受严格开关影响。
    "rings_display": [],
    "tags": [],
    #: 双边车道线（vision.line.DualLane）。接口没落地/没检测到都是 None，
    #: 考核页靠 lanes_ready 区分「未就绪」和「未检测」。
    "lanes": None,
    "lanes_display": None,
    "qr": "",
    "seq": 0,
    "w": 640,
    "h": 480,
    "t": 0.0,
    "err": "",
    "frame": None,
    #: 去畸变后缩放过的干净画面（BGR，短边约 360），标定页现采 HSV 用。
    #: 没有相机时保持 None。
    "raw_small": None,
    #: 视觉线程这一帧用的检测开关快照（vision.detect_config.snapshot()）。
    #: 页面据此区分「没开」和「开了但没检测到」。
    "detect": dict(_DETECT_DEFAULT),
}
_vision_lock = threading.Lock()

#: 正在看视频流的客户端数。没人看就不编码 JPEG，省 CPU。
_video_clients = 0
_video_lock = threading.Lock()
_placeholder_cache: bytes | None = None

#: 标定用的定时运动。非空时主循环优先执行它，忽略摇杆。
_calib = {"v": 0.0, "w": 0.0, "until": 0.0}
_calib_lock = threading.Lock()


def _vision_snapshot() -> dict:
    """拿一份视觉结果的拷贝，顺带算一下这帧有多旧。"""
    with _vision_lock:
        snap = dict(_vision)
    snap["age"] = time.monotonic() - snap.get("t", 0.0) if snap.get("t") else 1e9
    return snap


# ---------------------------------------------------------------- 检测开关
def _detect_module():
    """拿到 vision.detect_config 模块；vision 包不可用（没装 cv2 的笔记本）返回 None。

    返回：
        module | None：检测开关模块；None 表示只能用 _DETECT_DEFAULT 兜底。
    """
    try:
        from vision import detect_config

        return detect_config
    except Exception:  # noqa: BLE001 - 没有 cv2 也要能遥控/看页面
        return None


def _detect_snapshot() -> dict:
    """读一次检测开关快照（给 /demo/data、/state、/demo/detect 用）。

    返回：
        dict[str, bool]：六个检测项；vision 包不可用时返回 _DETECT_DEFAULT。
    """
    mod = _detect_module()
    if mod is None:
        return dict(_DETECT_DEFAULT)
    try:
        return dict(mod.snapshot())
    except Exception:  # noqa: BLE001 - 开关读失败不能拖垮页面
        return dict(_DETECT_DEFAULT)


def _parse_onoff(raw: str) -> bool | None:
    """把网页传的开关值解析成 bool。

    参数：
        raw：查询串里的原始值，大小写不敏感。
    返回：
        True / False；认不出来（空串、乱写）返回 None，调用方应当忽略。
    """
    text = str(raw or "").strip().lower()
    if text in ("1", "true", "on", "yes"):
        return True
    if text in ("0", "false", "off", "no"):
        return False
    return None


def _apply_detect_query(query: str) -> dict:
    """按 /demo/detect 的查询串改检测开关（只改传了的项）。

    参数：
        query：URL 里 ? 后面的部分（不含 ?），例如 "line=1&tags=0"。
    返回：
        dict[str, bool]：改完后的完整快照。
    异常：
        RuntimeError：vision 包不可用（没有 detect_config 可改）。
    """
    mod = _detect_module()
    if mod is None:
        raise RuntimeError("vision.detect_config 不可用")
    changes: dict[str, bool] = {}
    for key, values in parse_qs(query).items():
        if key not in mod.FEATURES:
            continue          # 不认识的参数直接忽略，手滑的 URL 不能弄坏页面
        value = _parse_onoff((values or [""])[0])
        if value is not None:
            changes[key] = value
    for key, value in changes.items():
        mod.set_enabled(key, value)
    return dict(mod.snapshot())


# ---------------------------------------------------------------- 双边车道线
#: 双边线接口（vision.line.detect_dual_lanes）的加载状态。
#:
#: 这个接口由另一个分支在 vision/line.py 里加，可能比 teleop.py 晚落地。
#: 所以**不在模块顶层 import**：没有它 teleop 也必须能正常启动，考核页显示
#: 「双边线未就绪」，遥控、视觉、剧本一点都不受影响。
_lane_api: dict = {"tried": False, "detect": None, "draw": None,
                   "err": "", "warned": set()}


def _lane_fns():
    """延迟 import 双边线接口，返回 (detect_dual_lanes, draw_dual_lanes)。

    只试着 import 一次（结果缓存在 _lane_api 里），失败就把异常信息记下来
    并打印一次警告，之后每次调用都直接返回 (None, None)，不再反复 import。

    返回
    ----
    tuple[Callable | None, Callable | None]
        (检测函数, 绘制函数)；接口没就绪时两个都是 None。
    """
    if not _lane_api["tried"]:
        _lane_api["tried"] = True
        try:
            from vision.line import detect_dual_lanes, draw_dual_lanes
        except Exception as exc:  # noqa: BLE001 - 新接口没就绪不能拖垮 teleop
            _lane_api["err"] = f"{type(exc).__name__}: {exc}"
            print(f"  [warn] 双边线接口未就绪（{_lane_api['err']}）："
                  "考核页显示「双边线未就绪」，其余功能照常", flush=True)
        else:
            _lane_api["detect"] = detect_dual_lanes
            _lane_api["draw"] = draw_dual_lanes
    return _lane_api["detect"], _lane_api["draw"]


def _lane_warn_once(what: str, exc: Exception) -> None:
    """双边线检测/绘制出错时每类只打印一次，别每帧刷屏。"""
    if what in _lane_api["warned"]:
        return
    _lane_api["warned"].add(what)
    print(f"  [warn] 双边线 {what} 出错（只提示一次）：{type(exc).__name__}: {exc}",
          flush=True)


def _dual_detect(frame):
    """跑一遍双边线检测；接口没就绪或这一帧出错都返回 None，绝不影响主循环。"""
    detect, _draw = _lane_fns()
    if detect is None:
        return None
    try:
        return detect(frame)
    except Exception as exc:  # noqa: BLE001 - 视觉线程不能因为新接口挂掉
        _lane_warn_once("detect", exc)
        return None


def _finish_detect(frame):
    """D 区蓝色启停区检测（仅开 lanes 时顺带运行，<1ms）；出错返回 None。"""
    try:
        from vision.line import detect_finish_zone

        return detect_finish_zone(frame)
    except Exception as exc:  # noqa: BLE001
        _lane_warn_once("finish", exc)
        return None


def _dual_draw(frame, lane):
    """把双边线画到画面副本上；没有车道线或接口没就绪就原样返回。

    注意：**共享视频默认不调用它**。主页面和考核页共用 /video，画面上不能有
    循迹线；考核页改用 canvas 拿 left_pts/right_pts 描点。要恢复视频上的
    双边线标注，在 _vision_worker 里加一行即可。
    """
    if lane is None:
        return frame
    _detect, draw = _lane_fns()
    if draw is None:
        return frame
    try:
        out = draw(frame, lane)
        return frame if out is None else out
    except Exception as exc:  # noqa: BLE001
        _lane_warn_once("draw", exc)
        return frame


# ---------------------------------------------------------------- 严格显示过滤
def _obj_get(obj, name: str, default=None):
    """从 dataclass / 普通对象 / dict 里取一个字段，取不到返回 default。

    参数：
        obj：vision 的 Ring / DualLane，或它们的 dict 版本。
        name：字段名。
        default：字段缺失或值为 None 时返回什么。
    返回：
        字段值；两种载体都没有该字段时返回 default。
    """
    if obj is None:
        return default
    if isinstance(obj, dict):
        got = obj.get(name, default)
    else:
        got = getattr(obj, name, default)
    return default if got is None else got


def _strict_rings(rings) -> list:
    """严格模式的圆环过滤：**逐环**放行证据够硬的 1/2/3 号环。

    C 区纸板在画面里时，2 号经常被物料挡住，1/3 号仍然可靠。以前要求
    「正好 3 个环」，这种情况会整组丢掉、考核页直接空白，所以改成逐环：

        - number 必须在 {1, 2, 3}（#?、非法编号丢）；
        - score >= 0.55（数字/几何证据太弱的不算）；
        - 同一个 number 只留第一个（重复编号丢）。

    circles 不再当门槛：真实 C 区 1/2 号融合后可能是 0 道纹路，只有 3 号
    看得到几道，按 circles 卡会把真环丢掉。

    参数：
        rings：Ring 列表，或字段同名的 dict 列表；None 当空列表。
    返回：
        list：按输入顺序保留的合格环（同一批对象/字典），0~3 个。
    """
    items = list(rings or [])
    kept: list = []
    seen: set[int] = set()
    for ring in items:
        # Ring 用 number；有的轻量 dict 版本可能写成 count，两种都兼容
        raw_number = _obj_get(ring, "number")
        if raw_number is None:
            raw_number = _obj_get(ring, "count", 0)
        try:
            number = int(raw_number)
            score = float(_obj_get(ring, "score", 0.0))
        except (TypeError, ValueError):
            continue          # 坏掉的一个环不该拖累其它环
        if number not in (1, 2, 3) or score < 0.55:
            continue
        if number in seen:
            continue
        seen.add(number)
        kept.append(ring)
    return kept


#: 编号环在显示层的短时保持（秒）。检测器单帧抖动/物料遮挡时，页面不闪。
_RING_HOLD_SEC = 0.5


def _hold_numbered_rings(current, cache: dict, now: float,
                          hold_sec: float = _RING_HOLD_SEC) -> list:
    """编号环的显示层短时保持。

    只处理 number=1/2/3 的环；缓存每个编号最近一次的有效结果，当前帧
    缺失且未超过 hold_sec 时把它补回来。#?/未知编号不缓存，避免假环
    被保持。剧本用的 _vision["rings"] 仍是原始检测，不受这里影响。

    参数：
        current：当前帧（已 strict 过滤）的 ring 列表。
        cache：worker 内的 dict[number] = (ring, 时间)。会被原地更新。
        now：当前 time.monotonic()。
        hold_sec：保持时长。
    返回：
        list：当前环 + 未超时的编号环。
    """
    active = {}
    out = []
    for ring in current or []:
        try:
            number = int(_obj_get(ring, "number", 0))
        except (TypeError, ValueError):
            number = 0
        if 1 <= number <= 3:
            active[number] = ring
            cache[number] = (ring, now)
        out.append(ring)
    for number, (ring, stamp) in list(cache.items()):
        if number in active:
            continue
        if now - stamp <= hold_sec:
            out.append(ring)
        else:
            cache.pop(number, None)
    return out


def _strict_lanes(lane):
    """严格模式的双边线过滤：证据不足的一律当「未检测」。

    规则（必须同时满足，否则返回 None）：
        - left、right 都非 None；
        - confidence >= 0.55；
        - rows >= 30；
        - width 在 0.15~0.70（画面归一化宽度；白布上误报的 0.75 会被拒）；
        - left_pts / right_pts 各至少 20 个点；
        - left、right 参考行的 x 都在 [-0.98, 0.98]。

    参数：
        lane：DualLane，或字段同名的 dict；None 直接返回 None。
    返回：
        合格时返回原对象，否则返回 None。
    """
    if lane is None:
        return None

    left = _obj_get(lane, "left")
    right = _obj_get(lane, "right")
    if left is None or right is None:
        return None
    try:
        left = float(left)
        right = float(right)
        confidence = float(_obj_get(lane, "confidence", 0.0))
        width = float(_obj_get(lane, "width", -1.0))
        rows = _obj_get(lane, "rows", 0)
        rows = len(rows) if isinstance(rows, (list, tuple)) else int(rows)
    except (TypeError, ValueError):
        return None

    if confidence < 0.55 or rows < 30:
        return None
    if not (0.15 <= width <= 0.70):
        return None
    if not (-0.98 <= left <= 0.98) or not (-0.98 <= right <= 0.98):
        return None

    try:
        left_pts = list(_obj_get(lane, "left_pts", ()) or ())
        right_pts = list(_obj_get(lane, "right_pts", ()) or ())
    except TypeError:
        return None
    if len(left_pts) < 20 or len(right_pts) < 20:
        return None
    return lane


# ---------------------------------------------------------------- 物料颜色标定
#: 标定页中央方框对应的 ROI：(x0, x1, y0, y1)，都是画面宽/高的比例。
#: 页面上的虚线框正好是 left/top 30%、宽/高 40%，两边必须保持一致。
COLOR_ROI = (0.30, 0.70, 0.30, 0.70)


def _small_frame(frame, short_side: int = 360):
    """把去畸变后的画面缩到短边约 short_side，给标定页现采颜色用。

    只缩不放：相机本来就只有 320x240 时原样返回，避免放大插值污染 HSV。

    参数：
        frame：BGR 画面（numpy.ndarray），允许为 None。
        short_side：目标短边像素，默认 360。
    返回：
        缩放后的 BGR 画面；frame 为空或缩放失败返回 None。
    """
    if frame is None:
        return None
    try:
        import cv2

        height, width = frame.shape[:2]
        if height <= 0 or width <= 0:
            return None
        current = min(height, width)
        if current <= short_side:
            return frame
        scale = short_side / float(current)
        size = (max(1, int(round(width * scale))),
                max(1, int(round(height * scale))))
        return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
    except Exception:  # noqa: BLE001 - 标定缓存失败不影响检测
        return None


def _color_range_from_roi(frame_bgr, roi: tuple = COLOR_ROI) -> dict:
    """从画面中心 ROI 统计 HSV 范围，供标定页现采绿/深蓝/浅蓝物料。

    ROI 按画面比例给，默认和页面预览上的中央虚线框完全一致。只统计
    S>=70 且 V>=40 的像素（滤掉白布/地面的低饱和背景），再取 H/S/V 的
    p2/p98 作为物料主体范围：
        H：p2-6 ~ p98+6，夹在 0~179；
        S：lower=max(30, p2-30) ~ 255；
        V：lower=max(20, p2-30) ~ 255。

    参数：
        frame_bgr：BGR 画面（也接受灰度/BGRA，会先转成 BGR）。
        roi：ROI 比例 (x0, x1, y0, y1)，默认 COLOR_ROI。
    返回：
        dict：
            ok      : 是否采到足够像素；
            msg     : 失败原因（ok=True 时为空串）；
            lower   : [h, s, v] 下限；
            upper   : [h, s, v] 上限；
            median  : 框内颜色像素的 [h, s, v] 中位数；
            pixels  : 参与统计的像素数。
        失败时只保证 ok/msg/pixels 存在，调用方别假设 lower 一定有。
    """
    if frame_bgr is None:
        return {"ok": False, "msg": "没有相机画面，先接上相机再标定", "pixels": 0}
    try:
        import cv2
        import numpy as np

        image = np.asarray(frame_bgr)
        if image.ndim == 2:
            image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        elif image.ndim == 3 and image.shape[2] == 4:
            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        elif image.ndim != 3 or image.shape[2] != 3:
            return {"ok": False, "msg": "画面格式不认识（要 BGR 三通道）", "pixels": 0}
        if image.size == 0:
            return {"ok": False, "msg": "画面是空的", "pixels": 0}

        height, width = image.shape[:2]
        try:
            x0, x1, y0, y1 = (float(v) for v in roi)
        except (TypeError, ValueError):
            return {"ok": False, "msg": "ROI 格式不对", "pixels": 0}
        x0 = min(max(x0, 0.0), 1.0)
        x1 = min(max(x1, 0.0), 1.0)
        y0 = min(max(y0, 0.0), 1.0)
        y1 = min(max(y1, 0.0), 1.0)
        xa, xb = int(round(width * x0)), int(round(width * x1))
        ya, yb = int(round(height * y0)), int(round(height * y1))
        xa, xb = max(0, min(xa, width - 1)), max(0, min(xb, width))
        ya, yb = max(0, min(ya, height - 1)), max(0, min(yb, height))
        if xb - xa < 2 or yb - ya < 2:
            return {"ok": False, "msg": "中央框太小，检查画面分辨率", "pixels": 0}

        crop = image[ya:yb, xa:xb]
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        # 低饱和（白布/地面）和过暗（黑铲子）的像素不参与统计
        mask = (hsv[:, :, 1] >= 70) & (hsv[:, :, 2] >= 40)
        pixels = int(np.count_nonzero(mask))
        if pixels < 200:
            return {"ok": False,
                    "msg": "框内颜色像素太少，把物料放近/放中间",
                    "pixels": pixels}

        hue = hsv[:, :, 0][mask].astype(np.float64)
        sat = hsv[:, :, 1][mask].astype(np.float64)
        val = hsv[:, :, 2][mask].astype(np.float64)
        h2, h98 = np.percentile(hue, [2, 98])
        s2 = float(np.percentile(sat, 2))
        v2 = float(np.percentile(val, 2))

        lower = [int(max(0, min(179, round(h2 - 6)))),
                 int(max(30, min(255, round(s2 - 30)))),
                 int(max(20, min(255, round(v2 - 30))))]
        upper = [int(max(0, min(179, round(h98 + 6)))), 255, 255]
        if lower[0] > upper[0]:  # 色相跨 0 时 p2/p98 的冗余可能反过来
            lower[0], upper[0] = upper[0], lower[0]
        median = [int(round(float(np.median(hue)))),
                  int(round(float(np.median(sat)))),
                  int(round(float(np.median(val))))]
        return {"ok": True, "msg": "", "lower": lower, "upper": upper,
                "median": median, "pixels": pixels}
    except Exception as exc:  # noqa: BLE001 - 标定接口不能把服务弄挂
        return {"ok": False, "msg": f"统计算不出来：{type(exc).__name__}: {exc}",
                "pixels": 0}


def _build_undistorter(frame, force: bool | None = None):
    """按**第一帧的实际分辨率**建去畸变器，失败就降级成原始画面。

    为什么要等第一帧：标定分辨率（1280x720）和相机实际打开的尺寸不一定一样
    （Windows 上 DirectShow 默认常常是 640x480）。映射表如果按标定尺寸建、
    画面却小一圈，重映射后内容会缩在左上角、其余全黑。
    """
    try:
        from vision import distance as _distance
        from vision.distortion import Undistorter, needed

        calib = _distance.load()
        if calib is None:
            if force:
                print("  [warn] 要开去畸变但没有标定文件，跳过", flush=True)
            return None
        if not needed(calib):
            if force:
                print("  [warn] 标定里畸变系数全是 0，没什么可去的", flush=True)
            return None

        h, w = frame.shape[:2]
        und = Undistorter(calib, alpha=0.0, size=(w, h))
        # 等效内参是「实际画面」尺度，把尺寸一起同步过去，测距才能正确缩放
        _distance.set_matrix_override(und.k, (w, h))
        print(f"  去畸变已开启：画面 {w}x{h}（标定 {calib.w}x{calib.h}），"
              f"fx {calib.fx:.0f} → {und.fx:.0f}", flush=True)
        return und
    except Exception as exc:  # noqa: BLE001
        print(f"  [warn] 去畸变初始化失败，用原始画面：{exc}", flush=True)
        return None


def _vision_worker(cam, line_det, block_det, ring_det, tag_det, qr_reader,
                   undistort, stop_evt: threading.Event,
                   save_frames: str = "", save_every: int = 10) -> None:
    """相机 -> 线/物块/圆环/tag/二维码，结果写进 _vision。

    单开一个线程是因为一次检测要十几毫秒，放在 50Hz 的控制回路里
    会把下发节奏拖成 20Hz，下位机看门狗直接刹车。

    tag 每帧都找（几毫秒，直角转弯靠它判断）；二维码慢（一次二三十毫秒），
    每 ``QR_EVERY`` 帧找一次，而且只在**还没拿到任务码**的时候找——比赛时
    只在启动区需要它，之后白花 CPU。
    """
    from vision.blocks import draw as draw_blocks
    from vision.rings import draw as draw_rings
    from vision.tags import draw as draw_tags
    from vision import detect_config
    import cv2

    last_seq = -1
    qr_text = ""
    frame_no = 0
    ring_hold: dict[int, tuple] = {}
    undist = None
    und_tried = False
    save_dir = None
    if save_frames:
        try:
            save_dir = Path(save_frames)
            save_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:  # noqa: BLE001
            print(f"  [warn] 原始帧保存目录不可用：{exc}", flush=True)
            save_dir = None
    save_every = max(1, int(save_every))
    while not stop_evt.is_set():
        try:
            frame, seq = cam.read()
            if frame is None or seq == last_seq:
                time.sleep(0.01)
                continue
            last_seq = seq
            frame_no += 1
            # 第一帧到了才知道相机真实分辨率，去畸变器按它建（不是按标定尺寸）
            if not und_tried and undistort is not False:
                und_tried = True
                undist = _build_undistorter(frame, undistort)
            # 先拉直再检测：圆环才像圆、tag 角点才不弯、横向偏移才和角度成正比
            if undist is not None:
                frame = undist(frame)
            # 标定页现采颜色用：每帧留一份去畸变后的干净小图（短边约 360）。
            # 缩放只要不到 1ms，和检测流水线并行不了但也不值得省。
            raw_small = _small_frame(frame)
            if save_dir is not None and (frame_no - 1) % save_every == 0:
                ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                if ok:
                    buf.tofile(str(save_dir / f"frame_{frame_no:06d}.jpg"))
            # 每帧只读一次检测开关快照：网页切开关，下一帧就生效。
            cfg = detect_config.snapshot()
            det = line_det.detect(frame) if cfg["line"] else None
            corner_det = (
                line_det.detect_corner(frame)
                if cfg["line"] and hasattr(line_det, "detect_corner")
                else None
            )
            # 双边线：接口可能还没落地，_dual_detect 里延迟 import + 吞异常，
            # 拿不到就是 None，页面显示「双边线未就绪」，不影响其它检测。
            lanes_all = _dual_detect(frame) if cfg["lanes"] else None
            finish_det = _finish_detect(frame) if cfg["lanes"] else None
            blocks = block_det.detect(frame) if cfg["blocks"] else []
            rings_all = ring_det.detect(frame) if cfg["rings"] else []
            tags = (tag_det.detect(frame)
                    if cfg["tags"] and tag_det is not None else [])
            # QR 关掉就不扫；已拿到的码保留（启动区只读一次，页面显示上一次）。
            if (cfg["qr"] and qr_reader is not None
                    and not qr_text and frame_no % QR_EVERY == 0):
                qr_text = qr_reader.read(frame) or ""
            # 严格过滤只做给「显示」：_vision['rings']/['lanes'] 保持原始结果，
            # MissionLink.snapshot() 和剧本拿到的永远是未过滤的数据。
            rings_display = (_strict_rings(rings_all) if _strict_display
                             else rings_all)
            if cfg["rings"]:
                rings_display = _hold_numbered_rings(rings_display, ring_hold,
                                                 time.monotonic())
            else:
                ring_hold.clear()
            lanes_display = (_strict_lanes(lanes_all) if _strict_display
                             else lanes_all)
            # 画好再存：网页上看到的就是「检测结果」，不用再猜它认到了什么
            # 只画控制器真正会用的那三个环（半径最大的三个，和 align_three 取法一致）。
            # 霍夫会把每个靶标的每一道印环都当成独立靶标，全画出来就是一堆重叠
            # 的蓝圈，看不出哪个是实际用的。严格模式下白布上的 #? 假环不画。
            shown_rings = ([] if not DRAW_RING_OVERLAY
                           else sorted(rings_display, key=lambda r: r.radius,
                                       reverse=True)[:3])
            annotated = draw_tags(
                draw_rings(draw_blocks(frame, blocks), shown_rings), tags)
            # 共享视频只画物料/圆环/tag。视觉循迹线（_overlay 的绿色竖线 +
            # line/conf 文字）和双边车道线的直线都不再画到画面上：主页面和
            # 考核页共用同一路 /video，画面上不许出现那根线；车道线改由
            # /demo 的 canvas 用 left_pts/right_pts 描点（见 DEMO_PAGE）。
            # 需要恢复双边线标注时，这里加回 annotated = _dual_draw(annotated, lanes)。
            with _vision_lock:
                _vision.update(
                    line=det.offset if det else None,
                    conf=det.confidence if det else 0.0,
                    curve=det.curve if det else 0.0,
                    rows=int(det.rows) if det else 0,
                    corner=corner_det,
                    lanes=lanes_all,
                    lanes_display=lanes_display,
                    finish=finish_det,
                    blocks=blocks,
                    rings=rings_all,
                    rings_display=rings_display,
                    tags=tags,
                    qr=qr_text,
                    detect=cfg,
                    seq=seq,
                    h=frame.shape[0],
                    w=frame.shape[1],
                    t=time.monotonic(),
                    err="",
                    frame=annotated,
                    raw_small=raw_small,
                )
        except Exception as exc:  # noqa: BLE001
            with _vision_lock:
                _vision["err"] = f"{type(exc).__name__}: {exc}"
            time.sleep(0.2)
        time.sleep(0.005)


def _placeholder_jpeg() -> bytes:
    """没有相机时给网页一张「无画面」的占位图，比裂图友好。"""
    global _placeholder_cache
    if _placeholder_cache is None:
        import cv2
        import numpy as np

        img = np.full((360, 640, 3), 24, np.uint8)
        cv2.putText(img, "no camera", (196, 188), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (110, 110, 110), 2)
        _placeholder_cache = cv2.imencode(".jpg", img)[1].tobytes()
    return _placeholder_cache


def _calib_overview() -> dict:
    """标定总览：每一项的当前值、来源（标过/默认）、影响什么、什么时候重标。

    数据来自三处：``params.py`` 默认值、``params.json``（标定页存下来的覆盖值）、
    ``vision.distance``（相机内参文件 + 地面标定文件）。标定页用它渲染一张表。
    """
    over: dict = {}
    try:
        # 先按启动时的规则应用 params.json，保证显示的就是运行时真正在用的值
        over = params.load_override() or {}
    except Exception:  # noqa: BLE001
        over = {}

    def item(key: str, value, unit: str, what: str, when: str,
             calibrated: bool | None = None, source: str = "") -> dict:
        if calibrated is None:
            calibrated = key in over
            source = "params.json（标定页存过）" if calibrated else "params.py 默认值"
        return {"key": key, "value": value, "unit": unit,
                "calibrated": bool(calibrated), "source": source,
                "what": what, "when": when}

    try:
        from vision import distance as _distance

        cam = _distance.status()
        floor = _distance.floor_status()
        fx = cam.get("fx")
        band = cam.get("floor_band")
        undist = _distance.matrix_override() is not None
    except Exception:  # noqa: BLE001
        cam, floor, fx, band = {"ok": False}, {"ok": False}, None, None
        undist = False

    band_text = ""
    if band:
        band_text = f"（能看到的地面 {band[0]}~{band[1] or '∞'}mm）"

    return {
        "items": [
            item("TICKS_PER_METER", params.TICKS_PER_METER, "counts/m",
                 "走多远、转多少度（turn_left/arc 都用它换算）",
                 "换轮、轮胎磨损明显、或换场地地面材质时"),
            item("WHEEL_BASE", params.WHEEL_BASE, "m",
                 "原地转角和推块圆弧的角度",
                 "改轮距、换底盘结构时"),
            item("LIFT_COUNTS_PER_MM", params.LIFT_COUNTS_PER_MM, "counts/mm",
                 "升降抬到某个高度的准头",
                 "换丝杆、换升降电机时"),
            item("相机内参 fx", fx, "px",
                 "tag 测距、物料宽度测距" + band_text,
                 "换镜头/换相机时（换分辨率不用）",
                 calibrated=bool(cam.get("ok")),
                 source=(str(cam.get("file") or "").split("\\")[-1].split("/")[-1]
                         or "没有标定文件")),
            item("地面标定", floor.get("range_mm"), "mm",
                 "物料距离、B 区触发距离（相机斜装时只有它准）",
                 "**相机支架/俯角一旦改动就要重标**",
                 calibrated=bool(floor.get("ok")),
                 source=floor.get("updated") or "没有 floor_calib.json"),
        ],
        "lift_max": params.LIFT_MAX_MM,
        "undistort": undist,
    }


def _imu_payload() -> dict | None:
    """手机 IMU 的航向摘要（给网页显示）。没 IMU 就是 None。"""
    if _yaw is None:
        return None
    return {
        "yaw": round(_yaw.yaw_deg(), 1),
        "age": round(_yaw.age(), 2),
        "ready": _yaw.ready(),
        "bias_dps": round(__import__("math").degrees(_yaw.bias), 2),
        "sign": 1 if _yaw.sign > 0 else -1,
    }


def _vision_payload() -> dict:
    """视觉线程的摘要，网页上显示一行就够。"""
    snap = _vision_snapshot()
    # 测距：取画面里最宽的那个物料。地面标定优先（相机斜装时只有它准），
    # 没标定就退回 fx + 宽度，再没有就是 None，网页上不显示这一段。
    dist = None
    if snap["blocks"]:
        widest = max(snap["blocks"], key=lambda b: b.width)
        try:
            from params import MATERIAL_WIDTH_MM
            from vision.distance import block_distance_mm

            dist, _src = block_distance_mm(widest, snap["w"], snap["h"], MATERIAL_WIDTH_MM)
        except Exception:  # noqa: BLE001
            dist = None
    corner_obj = snap.get("corner")
    corner_summary = None
    if corner_obj is not None:
        c_dist = None
        try:
            from vision.distance import floor_point_distance_mm

            c_dist = floor_point_distance_mm(corner_obj.y, snap["h"])
        except Exception:  # noqa: BLE001
            c_dist = None
        corner_summary = {
            "direction": str(corner_obj.direction),
            "y_frac": round(float(corner_obj.y_frac), 3),
            "conf": round(float(corner_obj.confidence), 2),
            "dist": None if c_dist is None else int(round(c_dist)),
        }
    return {
        # 检测开关：某一项结果是 None/空的时候，据此区分「没开」和「没检测到」
        "detect": _detect_snapshot(),
        "line": None if snap["line"] is None else round(snap["line"], 3),
        "conf": round(snap["conf"], 2),
        "corner": corner_summary,
        "blocks": len(snap["blocks"]),
        # 主页面 /state 的圆环计数也按显示规则来（严格模式不把假环算进去）
        "rings": len(snap.get("rings_display") or []),
        "tags": [t.tag_id for t in snap.get("tags") or []],
        "qr": snap.get("qr", ""),
        "dist": None if dist is None else int(round(dist)),
        "age": round(snap["age"], 2),
        "err": snap["err"],
    }


# ---------------------------------------------------------------- 剧本（mission.py）

#: 手机 IMU 的航向积分器。主循环每拍喂一次；没有 IMU 时 ready() 恒为 False。
_yaw = None

#: 剧本运行状态。剧本跑在**独立线程**里，只改「期望命令」；真正 50Hz 下发
#: 在下面的 MissionLink.pump() 里。这样剧本里 wait(3) 睡三秒，主循环照常
#: 发包，下位机 200ms 看门狗不会刹车。
_mission = {"name": "", "active": False, "note": "", "t0": 0.0}
_mission_lock = threading.Lock()
_mission_link: "MissionLink | None" = None

#: 剧本文件。**每次启动剧本都重新编译它**，改完保存就能用，不用重启服务。
MISSION_FILE = Path(__file__).with_name("mission.py")
#: api.py 的 mtime，变了就热加载 + 重新 bind
_api_mtime: float | None = None


def _reload_api(force: bool = False) -> tuple[bool, str]:
    """api.py 改过就热加载，然后重新绑上控制器。返回 (是否可用, 提示语)。

    不用 ``importlib.reload``：那个是在**原模块字典**上重跑，删掉的名字会残留
    （改了函数名，旧名字还在，很容易踩）。这里和剧本一样，读源码编译到一个
    全新模块里，成功了才顶替 ``sys.modules["api"]``——失败则旧模块原封不动，
    一个笔误不会把正在服务的整车弄停。

    新模块的 ``_ctl`` 是 None，必须紧接着 ``bind()``；异常类在
    不参与热加载的 ``api_errors`` 里，身份不变（详见那个文件）。
    """
    global _api_mtime

    import api as api_mod

    path = getattr(api_mod, "__file__", None)
    if not path:
        return True, ""
    try:
        mtime = os.path.getmtime(path)
    except OSError:
        return True, ""
    if not force:
        if _api_mtime is None:          # 第一次调用：只记基准，不 reload
            _api_mtime = mtime
            return True, ""
        if mtime == _api_mtime:
            return True, ""

    try:
        source = Path(path).read_text(encoding="utf-8")
        code = compile(source, path, "exec")
    except (OSError, SyntaxError) as exc:
        return False, f"api.py 没加载上（继续用旧版本）：{type(exc).__name__}: {exc}"

    mod = types.ModuleType("api")
    mod.__file__ = path
    try:
        exec(code, mod.__dict__)  # noqa: S102 - 跑的是项目自己的 api.py
    except Exception as exc:  # noqa: BLE001
        return False, f"api.py 执行出错（继续用旧版本）：{type(exc).__name__}: {exc}"

    mod.bind(_mission_link)             # 新模块的 _ctl 还是 None，先绑上
    sys.modules["api"] = mod            # 之后 import api 拿到的就是新的
    _api_mtime = mtime
    print("  [剧本] api.py 已热加载", flush=True)
    return True, "api.py 已重新加载"


def _load_mission(name: str, check_only: bool = False):
    """读 mission.py 源码，编译执行到**全新命名空间**，取出 start_xxx 函数。

    每次都重新读文件，所以改完脚本保存就生效。不用 ``importlib.reload``
    是为了避开模块缓存和旧函数对象那些麻烦：每次都是一份干净的。
    """
    func_name = MissionLink.FUNCS.get(name, "")
    if not func_name:
        raise RuntimeError(f"没有这个剧本：{name}")
    try:
        source = MISSION_FILE.read_text(encoding="utf-8")
    except OSError as exc:
        raise RuntimeError(f"读不到 {MISSION_FILE.name}：{exc}")

    try:
        code = compile(source, str(MISSION_FILE), "exec")
    except SyntaxError as exc:
        raise RuntimeError(f"mission.py 第 {exc.lineno} 行语法错误：{exc.msg}")

    mod = types.ModuleType("mission")
    mod.__file__ = str(MISSION_FILE)
    try:
        exec(code, mod.__dict__)  # noqa: S102 - 跑的就是用户自己的剧本文件
    except Exception as exc:  # noqa: BLE001
        # 找出出错行：文件顶部 import 挂了也要报得准，不然很难查
        lineno, tb = 0, exc.__traceback__
        while tb is not None:
            if tb.tb_frame.f_code.co_filename == str(MISSION_FILE):
                lineno = tb.tb_lineno
            tb = tb.tb_next
        where = f"第 {lineno} 行" if lineno else ""
        raise RuntimeError(f"mission.py {where}出错：{type(exc).__name__}: {exc}")

    sys.modules["mission"] = mod      # 剧本里若 import mission 也拿到新的
    if check_only:
        return None
    func = getattr(mod, func_name, None)
    if func is None:
        raise RuntimeError(f"mission.py 里没有 {func_name}()")
    return func


class MissionLink:
    """api.py 和 50Hz 主循环之间的桥。

    api 那边只认几个动作：``go`` / ``track`` / ``halt`` / ``snapshot``；
    这边把「期望命令」记下来，由主循环每拍取一次真正发给下位机；同时负责
    起线程跑剧本、接住 Stopped（摇杆接管/急停/网页停止）、结束时保证停车。
    """

    #: 网页上的名字 → mission.py 里的函数
    FUNCS = {
        "a": "start_a",
        "b": "start_b",
        "c": "start_c",
        "d": "start_d",
        "all": "start_all",
    }

    def __init__(self, mcu, default_lf_speed: float = 200.0) -> None:
        self.mcu = mcu
        self._lock = threading.Lock()
        self._mode = "stop"  # manual / track / stop
        self._v = 0.0
        self._w = 0.0
        self._default_lf_speed = max(20.0, min(400.0, float(default_lf_speed)))
        self._lf_speed: float | None = None
        self._sent_lf_speed: float | None = None
        self._last_lf_tx = 0.0
        self._lift_cfg = False
        self._lift_target_mm: int | None = None
        self._lift_cmd_ts = 0.0
        self._alive = threading.Event()
        self._thread: threading.Thread | None = None
        self._stop_reason = ""

    # -- api.py 调这些 --------------------------------------------------
    def running(self) -> bool:
        return self._alive.is_set()

    def go(self, v: float, w: float) -> None:
        with self._lock:
            self._mode, self._v, self._w = "manual", v, w

    def track(self, speed_mm_s: float | None) -> None:
        with self._lock:
            self._mode = "track"
            if speed_mm_s is None:
                # 传 None 时恢复默认循迹速度，避免上一区域的低速设定串到下一段
                self._lf_speed = self._default_lf_speed
            else:
                # 固件合法范围为 20~400 mm/s，超出会被下位机静默忽略
                self._lf_speed = max(20.0, min(400.0, float(speed_mm_s)))

    def halt(self) -> None:
        with self._lock:
            self._mode, self._v, self._w = "stop", 0.0, 0.0

    def enc(self) -> tuple[int, int]:
        st = self.mcu.state
        return (st.enc_l, st.enc_r) if st else (0, 0)

    def yaw(self) -> tuple[float, float]:
        """(手机陀螺积分出的航向 °，数据年龄 s)。没 IMU 就是 (0, 很大)。"""
        if _yaw is None:
            return (0.0, 1e9)
        return (_yaw.yaw_deg(), _yaw.age())

    def yaw_ready(self, max_age: float = 0.3) -> bool:
        return _yaw is not None and _yaw.ready(max_age)

    def yaw_reset(self, deg: float = 0.0) -> None:
        if _yaw is not None:
            _yaw.reset(deg)

    def yaw_flip(self) -> None:
        """左转方向的符号反了：翻转积分符号（第一次转向时自动调用）。"""
        if _yaw is not None:
            _yaw.sign = -_yaw.sign

    def line_mask(self) -> int:
        """五路红外位图（bit0 最左，1 = 压到黑线）。没遥测就是 0。"""
        st = self.mcu.state
        return int(getattr(st, "line_mask", 0)) if st else 0

    def lift_to(self, mm: int) -> None:
        target = max(0, int(round(float(mm))))
        self._lift_target_mm = target
        self._lift_cmd_ts = time.monotonic()
        self.mcu.lift_move(target)

    def lift_state(self) -> int:
        return int(getattr(self.mcu.lift, "state", -1))

    def lift_info(self) -> dict | None:
        """返回升降台完整遥测与上位机最新指令目标，供 lift_wait 防旧状态误判。"""
        lift = getattr(self.mcu, "lift", None)
        if lift is None:
            return None
        return {
            "state": int(getattr(lift, "state", -1)),
            "pos": float(getattr(lift, "position_mm", 0.0)),
            "target": int(getattr(lift, "target_mm", 0)),
            "referenced": bool(getattr(lift, "referenced", False)),
            "fault": int(getattr(lift, "fault", 0)),
            "cmd_target": self._lift_target_mm,
            "cmd_ts": self._lift_cmd_ts,
        }

    def set_note(self, text: str) -> None:
        with _mission_lock:
            _mission["note"] = str(text)

    def snapshot(self) -> dict:
        """最新一帧视觉，转成纯 dict 给剧本用（剧本不该碰 dataclass）。"""
        snap = _vision_snapshot()
        w = max(1, snap["w"])
        blocks = [
            {
                "color": b.color,
                "cx": float(b.cx),
                "cy": float(b.cy),
                "width": int(b.width),
                "height": int(b.height),
                "area": int(b.area),
                "fill": float(b.fill),
                "offset": b.offset(w),
                "bottom": b.bottom(),
            }
            for b in snap["blocks"]
        ]
        # 圆环顺带算个距离（用地面标定，环的近边；没有标定就是 None）。
        # 一帧只读一次映射表，别每个环都去 stat 文件。
        try:
            from vision.distance import ring_distances_mm

            ring_dists = ring_distances_mm(snap["rings"], snap["h"])
        except Exception:  # noqa: BLE001
            ring_dists = [None] * len(snap["rings"])
        rings = [
            {
                "number": int(r.number),
                "cx": float(r.cx),
                "cy": float(r.cy),
                "radius": float(r.radius),
                "circles": int(r.circles),
                "score": float(r.score),
                "offset": r.offset(w),
                "dist": None if d is None else round(float(d)),
            }
            for r, d in zip(snap["rings"], ring_dists)
        ]
        corner_obj = snap.get("corner")
        corner_dict = None
        if corner_obj is not None:
            c_dist = None
            try:
                from vision.distance import floor_point_distance_mm

                c_dist = floor_point_distance_mm(corner_obj.y, snap["h"])
            except Exception:  # noqa: BLE001
                c_dist = None
            corner_dict = {
                "direction": str(corner_obj.direction),
                "x": float(corner_obj.x),
                "y": float(corner_obj.y),
                "x_frac": float(corner_obj.x_frac),
                "y_frac": float(corner_obj.y_frac),
                "offset": float(corner_obj.offset),
                "angle_deg": float(corner_obj.angle_deg),
                "arm_ratio": float(corner_obj.arm_ratio),
                "conf": float(corner_obj.confidence),
                "dist": None if c_dist is None else round(float(c_dist)),
            }
        finish_obj = snap.get("finish")
        finish_dict = None
        if finish_obj is not None:
            f_dist = None
            try:
                from vision.distance import floor_point_distance_mm

                f_dist = floor_point_distance_mm(float(finish_obj.top_y) * float(snap["h"]), snap["h"])
            except Exception:  # noqa: BLE001
                f_dist = None
            finish_dict = {
                "offset": float(finish_obj.offset),
                "top_y": float(finish_obj.top_y),
                "bottom_y": float(finish_obj.bottom_y),
                "area_frac": float(finish_obj.area_frac),
                "width_frac": float(finish_obj.width_frac),
                "far_dist": None if f_dist is None else round(float(f_dist)),
            }
        return {
            "blocks": blocks,
            "rings": rings,
            "tags": [
                {
                    "id": int(t.tag_id),
                    "cx": float(t.cx),
                    "cy": float(t.cy),
                    "size": float(t.size),
                    "offset": t.offset(w),
                }
                for t in (snap.get("tags") or [])
            ],
            "qr": snap.get("qr", ""),
            "line": snap["line"],
            "conf": snap["conf"],
            "lanes": _lane_dict(snap.get("lanes")),
            "finish": finish_dict,
            "corner": corner_dict,
            "seq": int(snap.get("seq", 0)),
            "w": w,
            "h": snap["h"],
            "age": snap["age"],
        }

    # -- 主循环每拍调一次 ------------------------------------------------
    def pump(self, mcu) -> None:
        if not self._lift_cfg and params.LIFT_COUNTS_PER_MM > 0 and mcu.is_online():
            mcu.lift_config(params.LIFT_COUNTS_PER_MM, params.LIFT_MAX_MM)
            self._lift_cfg = True
        with self._lock:
            mode, v, w, lf = self._mode, self._v, self._w, self._lf_speed
        if mode == "manual":
            mcu.manual(v, w)
        elif mode == "track":
            if lf is not None:
                now = time.monotonic()
                if lf != self._sent_lf_speed or (now - self._last_lf_tx) >= 0.5:
                    mcu.set_lf_speed(float(lf))
                    self._sent_lf_speed = lf
                    self._last_lf_tx = now
            mcu.start_line_follow()
        else:
            mcu.stop()

    def active(self) -> bool:
        return self._alive.is_set()

    # -- 起停 -----------------------------------------------------------
    def start(self, name: str) -> tuple[bool, str]:
        # 先看看 api.py 有没有改过（改了就热加载），再重新编译剧本
        ok, msg = _reload_api()
        if not ok:
            return False, msg
        try:
            func = _load_mission(name)
        except RuntimeError as exc:
            return False, str(exc)
        self.stop("")  # 之前有在跑的，先干净停掉
        self._stop_reason = ""
        self._sent_lf_speed = None
        self._alive.set()
        with _mission_lock:
            _mission.update(name=name, active=True, note=f"{func.__name__}() 启动",
                            t0=time.monotonic())
        self._thread = threading.Thread(
            target=self._run, args=(func,), name=f"mission-{name}", daemon=True
        )
        self._thread.start()
        return True, f"{func.__name__}() 已启动"

    def _run(self, func) -> None:
        # 异常类从不参与热加载，所以这里 except 的身份永远有效
        from api_errors import Aborted, Stopped

        try:
            func()
        except Stopped:
            self._finish("已停止")
            return
        except Aborted as exc:
            self._finish(f"中止：{exc}")
            return
        except Exception as exc:  # noqa: BLE001
            traceback.print_exc()
            self._finish(f"出错：{type(exc).__name__}: {exc}")
            return
        self._finish("正常结束")

    def _finish(self, text: str) -> None:
        self._alive.clear()
        self.halt()
        # 被 stop() 叫停过：状态和日志它已经写好了，别再覆盖一遍
        if text == "已停止" and self._stop_reason:
            return
        with _mission_lock:
            _mission["active"] = False
            _mission["note"] = text
        print(f"  [剧本] {text}", flush=True)

    def stop(self, reason: str = "") -> None:
        if not self._alive.is_set():
            return
        self._stop_reason = reason
        self._alive.clear()
        self.halt()
        with _mission_lock:
            _mission["active"] = False
            if reason:
                _mission["note"] = reason
        if reason:
            print(f"  [剧本] {reason}", flush=True)


def _mission_payload() -> dict:
    with _mission_lock:
        return {
            "name": _mission["name"],
            "active": bool(_mission["active"]),
            "note": _mission["note"],
            "t": round(time.monotonic() - _mission["t0"], 1) if _mission["active"] else 0.0,
        }


def _mission_start(name: str) -> tuple[bool, str]:
    if _mission_link is None:
        return False, "车还没连上"
    return _mission_link.start(name)


def _mission_stop(reason: str = "") -> None:
    if _mission_link is not None:
        _mission_link.stop(reason or "剧本已手动停止")



def _lift_payload(mcu: "MCU | None") -> dict | None:
    """把升降状态压成前端能直接显示的字典；还没收到 0x82 时返回 None。"""
    lift = mcu.lift if mcu else None
    if lift is None:
        return None
    return {
        "state": lift.state,
        "state_cn": lift.state_name,
        "fault": lift.fault,
        "fault_cn": lift.fault_name,
        "pos": round(lift.position_mm, 1),
        "target": lift.target_mm,
        "enc": lift.encoder_count,
        "referenced": lift.referenced,
        "configured": lift.configured,
        "result": lift.result,
        "result_cn": p.LIFT_RESULT_CN.get(lift.result, str(lift.result)),
    }


# ---------------------------------------------------------------- 中期考核页

def _lane_dict(lane) -> "dict | None":
    """把 DualLane 压成 JSON 友好的字典；没检测到（None）就原样返回 None。

    字段
    ----
    left / right / center / width : -1..1 的归一化 x（None = 那一侧没找到）
    confidence : 0~1
    rows       : 参与计算的行数（有的实现给的是行列表，这里取长度）
    left_pts / right_pts : [[x, y], ...] 原始画面像素坐标，考核页 canvas 用它
                           把两条黑线描出来（共享视频上不再画直线）

    页面只看 left/right 有没有值来区分「双边（绿）/单边（黄）/未检测（红）」，
    所以这里不做任何合并，原样给出去。
    """
    if lane is None:
        return None

    def val(name, default=None):
        got = lane.get(name) if isinstance(lane, dict) else getattr(lane, name, None)
        return default if got is None else got

    def rnd(name, nd: int = 3):
        try:
            return round(float(val(name)), nd)
        except (TypeError, ValueError):
            return None

    rows = val("rows")
    if isinstance(rows, (list, tuple)):
        rows = len(rows)
    try:
        rows = int(rows)
    except (TypeError, ValueError):
        rows = None

    def pts(name: str) -> list:
        """拟合内点 [[x, y], ...]，原始画面像素坐标（考核页 canvas 描点用）。"""
        out = []
        for item in val(name) or ():
            try:
                out.append([round(float(item[0]), 1), round(float(item[1]), 1)])
            except (TypeError, ValueError, IndexError):
                continue
        return out

    return {
        "left": rnd("left"),
        "right": rnd("right"),
        "center": rnd("center"),
        "width": rnd("width"),
        "lookahead": rnd("lookahead"),
        "confidence": rnd("confidence", 2),
        "rows": rows,
        "left_pts": pts("left_pts"),
        "right_pts": pts("right_pts"),
    }


def _demo_empty(error: str = "") -> dict:
    """_demo_payload 出错时的兜底结构：字段一个不少，值全是空/零。

    页面按字段读，少一个字段就是白屏。宁可给一份「什么也没看到」的数据，
    也不要让评委看到一块空白。
    """
    return {
        "online": False,
        "mode": -1,
        "lf_state": -1,
        "estop": bool(_state.get("estop")),
        # 严格开关即使后端异常也要让页面读得到，切换逻辑才不会卡住
        "strict": bool(_strict_display),
        # 开关也要给，页面渲染卡片时要判断该项是不是「未启用」
        "detect": _detect_snapshot(),
        "error": error,
        "vision": {
            "line": None, "conf": 0.0, "curve": 0.0, "rows": 0, "age": 1e9,
            "w": 0, "h": 0, "err": error,
            "qr": "", "qr_task": None, "lanes": None, "lanes_ready": False,
            "blocks": [], "rings": [],
        },
        "serial": {
            "online": False, "mode": -1, "lf_state": -1, "tick_ms": 0,
            "enc_l": 0, "enc_r": 0, "v_l": 0.0, "v_r": 0.0, "status": 0,
            "link_stats": {"frames": 0, "crc_errors": 0, "sent": 0},
            "frames": 0, "crc_errors": 0, "sent": 0,
        },
        "lift": None,
        "imu": None,
        "mission": _mission_payload(),
    }


def _demo_payload(mcu: "MCU | None") -> dict:
    """中期考核页 /demo/data：考核表五项要看的原始数据，一次全给。

    「连续稳定 N 秒」的计时全在前端做：后端只报当前这一帧，不存历史。
    这样刷新页面、同时开几个页面都不会互相干扰，也不用担心时序数据把
    内存涨上去。

    参数
    ----
    mcu : MCU | None
        当前下位机对象；没连上时传 None 也能正常返回。

    返回
    ----
    dict
        字段固定（见 _demo_empty），null 安全，前端缺省值直接可用。
    """
    snap = _vision_snapshot()
    w = max(1, int(snap.get("w") or 0))
    h = max(0, int(snap.get("h") or 0))
    st = mcu.state if mcu is not None else None

    # -- B 区物料：只转 JSON 友好的字段，颜色判断留给前端 --
    blocks = []
    for b in snap.get("blocks") or []:
        try:
            blocks.append({
                "color": str(b.color),
                "cx": round(float(b.cx), 1),
                "cy": round(float(b.cy), 1),
                "width": int(b.width),
                "height": int(b.height),
                "offset": round(float(b.offset(w)), 3),
                "bottom": round(float(b.bottom()), 1),
            })
        except (AttributeError, TypeError, ValueError):
            continue  # 坏掉的一个物料不该让整页空白

    # -- C 区圆环：距离用地面标定，一帧只读一次映射表。
    # 考核页显示严格过滤后的 rings_display；剧本仍用 _vision['rings']。
    all_rings = snap.get("rings_display") or []
    try:
        from vision.distance import ring_distances_mm

        ring_dists = ring_distances_mm(all_rings, h)
    except Exception:  # noqa: BLE001 - 没标定/没 numpy 都只是少一列距离
        ring_dists = [None] * len(all_rings)
    rings = []
    for r, d in zip(all_rings, ring_dists):
        try:
            rings.append({
                "number": int(r.number),
                "cx": round(float(r.cx), 1),
                "cy": round(float(r.cy), 1),
                "radius": round(float(r.radius), 1),
                "circles": int(r.circles),
                "score": round(float(r.score), 2),
                "offset": round(float(r.offset(w)), 3),
                "dist": None if d is None else int(round(float(d))),
            })
        except (AttributeError, TypeError, ValueError):
            continue

    # -- 启动区二维码：原始字符串 + 解析结果（解析不了就是 None） --
    qr_raw = str(snap.get("qr") or "")
    qr_task = None
    if qr_raw:
        try:
            from vision.qr import parse_task

            task = parse_task(qr_raw)
            if task is not None:
                qr_task = {"colors": [str(c) for c in task.colors],
                           "rings": [int(x) for x in task.rings]}
        except Exception:  # noqa: BLE001
            qr_task = None

    # -- 双边线：这里也是延迟 import；接口没就绪就给 None + lanes_ready=False。
    # 严格模式下用 lanes_display（证据不足的误报已被 _strict_lanes 过滤成 None）。
    detect_lanes, _draw_lanes = _lane_fns()
    lanes = (_lane_dict(snap.get("lanes_display")) if detect_lanes is not None
             else None)

    # -- 串口链路统计（有的链路没有 stats，或属性会抛异常） --
    stats: dict = {}
    if mcu is not None:
        try:
            stats = dict(getattr(mcu.link, "stats", None) or {})
        except Exception:  # noqa: BLE001
            stats = {}

    def _stat(key: str) -> int:
        try:
            return int(stats.get(key) or 0)
        except (TypeError, ValueError):
            return 0

    online = bool(mcu is not None and mcu.is_online())
    serial = {
        "online": online,
        "mode": int(st.mode) if st is not None else -1,
        "lf_state": int(st.lf_state) if st is not None else -1,
        "tick_ms": int(st.tick_ms) if st is not None else 0,
        "enc_l": int(st.enc_l) if st is not None else 0,
        "enc_r": int(st.enc_r) if st is not None else 0,
        "v_l": round(float(st.v_l), 1) if st is not None else 0.0,
        "v_r": round(float(st.v_r), 1) if st is not None else 0.0,
        "status": int(st.status) if st is not None else 0,
        "link_stats": stats,
        "frames": _stat("frames"),
        "crc_errors": _stat("crc_errors"),
        "sent": _stat("sent"),
    }

    return {
        "online": online,
        "mode": serial["mode"],
        "lf_state": serial["lf_state"],
        "estop": bool(_state.get("estop")),
        "strict": bool(_strict_display),
        # 六项检测开关：页面顶部的「检测开关」卡片据此初始化
        "detect": _detect_snapshot(),
        "error": str(_state.get("error") or ""),
        "vision": {
            "line": None if snap.get("line") is None else round(float(snap["line"]), 3),
            "conf": round(float(snap.get("conf") or 0.0), 2),
            "curve": round(float(snap.get("curve") or 0.0), 3),
            "rows": int(snap.get("rows") or 0),
            "age": round(float(snap.get("age") or 0.0), 2),
            "w": w,
            "h": h,
            "err": str(snap.get("err") or ""),
            "qr": qr_raw,
            "qr_task": qr_task,
            "lanes": lanes,
            "lanes_ready": detect_lanes is not None,
            "blocks": blocks,
            "rings": rings,
        },
        "serial": serial,
        "lift": _lift_payload(mcu),
        "imu": _imu_payload(),
        "mission": _mission_payload(),
    }


PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>机甲遥控</title>
<style>
:root{
  --bg:#0e1114; --panel:#161b20; --panel2:#1b2128; --line:#2a323a;
  --text:#dfe6ee; --muted:#8a97a3; --accent:#3f9bfa;
  --ok:#3ddc84; --warn:#f0b429; --bad:#ff5c52; --radius:14px;
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%}
body{background:var(--bg);color:var(--text);
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
  padding:10px;max-width:1280px;margin:0 auto;
  display:flex;flex-direction:column;gap:10px;padding-bottom:24px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;
  background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:8px 12px;position:sticky;top:0;z-index:20}
header .t{font-weight:650;letter-spacing:.4px;margin-right:4px}
.pill{font-size:12px;padding:3px 9px;border-radius:999px;background:var(--panel2);
  color:var(--muted);border:1px solid var(--line);font-variant-numeric:tabular-nums;white-space:nowrap}
.pill.ok{color:#b9f5cf;border-color:#2c5b3c;background:#15261c}
.pill.warn{color:#ffe1a3;border-color:#5b4a20;background:#2a2213}
.pill.bad{color:#ffc9c4;border-color:#5e2a26;background:#2a1716}
a.pill{text-decoration:none;cursor:pointer}
a.pill:hover{color:var(--text);border-color:#3b4753}
header .sp{flex:1}
button{font:inherit;color:var(--text);background:#212a32;border:1px solid var(--line);
  border-radius:10px;padding:9px 14px;cursor:pointer;transition:background .15s,transform .05s}
button:hover{background:#28323c}
button:active{transform:scale(.98)}
button.primary{background:var(--accent);border-color:transparent;color:#04121f;font-weight:650}
button.danger{background:#3a1d1b;border-color:#6b2f2a;color:#ffbdb7}
button.on{background:#1c3323;border-color:#2f6b41;color:#c9f7d8}
button:disabled{opacity:.45;cursor:not-allowed}
.stopal{padding:10px 20px;font-size:16px;font-weight:700;flex:0 0 auto}

main{display:grid;gap:10px;grid-template-columns:1fr;align-items:start}
@media(min-width:880px){main{grid-template-columns:minmax(0,2fr) minmax(0,3fr)}}
.col{display:flex;flex-direction:column;gap:10px;min-width:0}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:12px;min-width:0}
.card h2{margin:0 0 10px;font-size:12px;font-weight:650;color:var(--muted);
  letter-spacing:.8px;text-transform:uppercase}
#cam{width:100%;aspect-ratio:16/9;object-fit:contain;background:#05070a;
  border-radius:10px;display:block}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.row.wrap{flex-wrap:wrap}
.row+.row{margin-top:8px}
.muted{font-size:12px;color:var(--muted);line-height:1.6}
.ok{color:var(--ok)} .warn{color:var(--warn)} .bad{color:var(--bad)}
.msg{font-size:13px;color:#9fd7ff;margin-top:8px;min-height:18px}
.note{font-size:12px;color:var(--muted);margin-top:2px;min-height:16px;
  font-variant-numeric:tabular-nums}

/* 摇杆 */
#drive-pad{display:flex;justify-content:center}
#pad{position:relative;width:min(72vw,340px);max-width:100%;aspect-ratio:1;
  border-radius:50%;background:radial-gradient(circle at 50% 42%,#232d36,#141a20 72%);
  border:2px solid var(--line);touch-action:none;user-select:none}
#pad::after{content:"";position:absolute;inset:24%;border:1px dashed #39434d;
  border-radius:50%;pointer-events:none}
#knob{position:absolute;width:24%;aspect-ratio:1;border-radius:50%;left:38%;top:38%;
  background:radial-gradient(circle at 35% 30%,#7bb8ff,#2f6fb8);
  box-shadow:0 0 18px rgba(63,155,250,.45);pointer-events:none;transition:background .15s}
#knob.drag{background:radial-gradient(circle at 35% 30%,#a7d2ff,#3f9bfa)}
#sliders{display:none;flex-direction:column;gap:12px}
.srow{display:flex;align-items:center;gap:10px}
.slab{width:34px;font-size:13px;color:var(--muted)}
.sval{width:52px;text-align:right;font-size:13px;color:var(--accent);
  font-variant-numeric:tabular-nums}
input[type=range]{-webkit-appearance:none;appearance:none;height:34px;flex:1;background:transparent}
input[type=range]::-webkit-slider-runnable-track{height:8px;border-radius:999px;
  background:linear-gradient(90deg,#28323c,#39434d)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:26px;height:26px;
  margin-top:-9px;border-radius:50%;background:var(--accent);border:2px solid #0b1520}
input[type=range]::-moz-range-track{height:8px;border-radius:999px;background:#39434d}
input[type=range]::-moz-range-thumb{width:24px;height:24px;border-radius:50%;
  background:var(--accent);border:2px solid #0b1520}
details.card > summary{cursor:pointer;font-size:12px;font-weight:650;color:var(--muted);
                       list-style:none;margin:0}
details.card > summary::-webkit-details-marker{display:none}
details.card > summary::before{content:"▸ "}
details.card[open] > summary::before{content:"▾ "}
details.card[open] > summary{margin-bottom:10px}
details.mini{margin-top:10px}
details.mini summary{cursor:pointer;font-size:12px;color:var(--muted);
  list-style:none;padding:4px 0}
details.mini summary::-webkit-details-marker{display:none}
details.mini summary::before{content:"▸ "}
details.mini[open] summary::before{content:"▾ "}
input[type=number]{width:78px;background:#0f1418;color:var(--text);
  border:1px solid var(--line);border-radius:8px;padding:7px;font-size:13px}

/* 升降 */
#liftstate{font-size:13px;color:var(--muted);font-variant-numeric:tabular-nums}
.sep{border:0;border-top:1px solid var(--line);margin:14px 0 10px}
.sectitle{font-size:12px;font-weight:650;color:var(--muted);letter-spacing:.8px;
  text-transform:uppercase}
#hint-lift{margin-top:6px}
  #chartcard canvas { width: 100%; height: 200px; display: block; background: #0d0d0d;
                     border: 1px solid var(--line); border-radius: 8px; }
  #chartkeys label { display: flex; align-items: center; gap: 4px; }
  #lfcard canvas { width: 100%; height: 150px; display: block; background: #0d0d0d;
                   border: 1px solid var(--line); border-radius: 8px; }
</style></head>
<body>

<header>
  <span class="t">机甲遥控</span>
  <a class="pill" href="/demo" title="算法组中期考核实时检测">中期考核</a>
  <span id="link" class="pill bad">未连接</span>
  <span id="mode" class="pill">模式 —</span>
  <span id="hz" class="pill">上报 0.0 Hz</span>
  <span class="sp"></span>
  <button id="stop" class="danger stopal">急停</button>
</header>

<main>
  <div class="col">
    <section class="card">
      <h2>摄像头</h2>
      <img id="cam" src="/video" alt="camera">
      <div class="row" style="margin-top:10px">
        <button id="rec">● 录制</button>
        <span class="muted" id="recmsg">录到「下载」文件夹</span>
      </div>
      <div class="row">
        <label class="muted" style="display:flex;align-items:center;gap:4px">
          <input type="checkbox" id="ringov" checked> 画环（只画实际用的三个）
        </label>
      </div>
      <div class="row">
        <span class="muted" id="imuLine">IMU —</span>
      </div>
      <div class="row">
        <span class="muted" id="rvis">视觉 —</span>
      </div>
    </section>

    <section class="card">
      <h2>剧本 mission.py</h2>
      <div class="row wrap">
        <button data-mission="a">A 区</button>
        <button data-mission="b">B 区</button>
        <button data-mission="c">C 区</button>
        <button data-mission="d">D 区</button>
        <button data-mission="all" class="primary">整个任务</button>
      </div>
      <div class="row">
        <button id="mstop" class="danger">停止</button>
        <button id="mreload">重新加载</button>
      </div>
      <div class="row">
        <button id="lfon">基础循迹</button>
        <button id="lfoff">循迹停</button>
      </div>
      <div class="msg" id="mmsg">改完 mission.py 保存，点「重新加载」即可，不用重启</div>
      <div class="note" id="mnote"></div>
      <div class="note" id="mstate"></div>
    </section>
  </div>

  <div class="col">
    <details class="card" id="drivecard" open>
      <summary>控制 / 升降</summary>
      <div id="drive-pad"><div id="pad"><div id="knob"></div></div></div>
      <div id="sliders">
        <div class="srow">
          <span class="slab">前进</span>
          <input id="sv" type="range" min="-100" max="100" step="5" value="0">
          <span class="sval" id="svv">0</span>
        </div>
        <div class="srow">
          <span class="slab">转向</span>
          <input id="sw" type="range" min="-100" max="100" step="5" value="0">
          <span class="sval" id="swv">0</span>
        </div>
      </div>
      <div class="row" style="margin-top:10px">
        <button id="m-knob" class="on">圆盘</button>
        <button id="m-dpad">双滑块</button>
        <span style="flex:1"></span>
        <span class="muted" id="readout">拖动摇杆，或 W A S D</span>
      </div>
      <details class="mini"><summary>限幅</summary>
        <div class="row">
          <label class="muted">v-max <input id="lv" type="number" step="0.05" min="0.05" max="2" value="__MAXV__"></label>
          <label class="muted">w-max <input id="lw" type="number" step="0.1" min="0.1" max="4" value="__MAXW__"></label>
          <button id="lapply">应用</button>
          <span class="muted" id="lmsg"></span>
        </div>
      </details>

      <hr class="sep">
      <div class="row">
        <span class="sectitle">升降台</span>
        <span id="liftstate">—</span>
      </div>
      <div class="row">
        <input id="lmm" type="number" min="0" step="1" value="70" inputmode="numeric">
        <button data-lift="move">移到</button>
        <button data-lift="zero">设零</button>
        <button data-lift="stop">停</button>
      </div>
      <div class="row">
        <input id="ljog" type="range" min="100" max="1000" step="50" value="600">
        <span class="sval" id="ljogv">600‰</span>
      </div>
      <div class="row">
        <button id="lup">↑ 点动上升</button>
        <button id="ldn">↓ 点动下降</button>
        <span class="muted">按住才转，松手自停</span>
      </div>
      <div class="muted" id="liftmsg" style="margin-top:6px"></div>
    </details>

    <section class="card" id="chartcard">
      <h2>实时曲线</h2>
      <canvas id="chart"></canvas>
      <div class="row wrap" id="chartkeys">
        <label class="muted"><input type="checkbox" data-series="line" checked> 视觉线</label>
        <label class="muted"><input type="checkbox" data-series="vl" checked> 轮速 L</label>
        <label class="muted"><input type="checkbox" data-series="vr" checked> 轮速 R</label>
        <label class="muted"><input type="checkbox" data-series="dist"> 距离</label>
        <label class="muted"><input type="checkbox" data-series="lift"> 升降</label>
      </div>
      <div class="muted" id="chartinfo">最近约 55 秒（300ms 一点，指数平滑）</div>
    </section>

    <section class="card" id="lfcard">
      <h2>循迹模块 <span class="muted" id="lfinfo">—</span></h2>
      <canvas id="lfchart"></canvas>
      <div class="muted" id="lfbottom">五路红外（上=1号最左，下=5号最右），曲线在上方=压到黑线</div>
    </section>

  </div>
</main>

<footer class="row" style="margin-top:4px">
  <a href="/calib" style="text-decoration:none;color:var(--text);background:#212a32;
     border:1px solid var(--line);border-radius:10px;padding:9px 14px">标定页 →</a>
  <span class="muted">页面在后台会自动停车</span>
</footer>

<script>
const $ = id => document.getElementById(id);
const MAXV0 = __MAXV__, MAXW0 = __MAXW__;
let MAXV = MAXV0, MAXW = MAXW0;

/* ---------------- 指令上报：20Hz ---------------- */
const CID = Math.random().toString(36).slice(2, 10);
let v = 0, w = 0, dead = false, lastSendOk = 0, sentCount = 0, hz = 0;
let cmdInFlight = false, cmdPending = false, cmdIgnored = false;

async function fetchWithTimeout(url, opts = {}, ms = 1200) {
  const ac = new AbortController();
  const timer = setTimeout(() => ac.abort(), ms);
  try {
    return await fetch(url, { ...opts, signal: ac.signal });
  } finally {
    clearTimeout(timer);
  }
}

async function sendCmd(force = false) {
  // 页面在后台时不要持续发空闲包，避免和前台页面抢主控锁或占满浏览器 6 路连接池
  if (document.hidden && !force) return;
  if (cmdInFlight) { cmdPending = true; return; }
  cmdInFlight = true;
  const q = `v=${v.toFixed(3)}&w=${w.toFixed(3)}&dead=${dead ? 1 : 0}&cid=${CID}`;
  try {
    const resp = await fetchWithTimeout('/cmd?' + q, { method: 'POST' }, 1000);
    if (resp.ok) {
      const data = await resp.json().catch(() => null);
      cmdIgnored = Boolean(data && data.ignored);
      lastSendOk = performance.now(); sentCount++;
    }
  } catch (e) { /* 断连或超时自动释放，下个周期继续 */ }
  finally {
    cmdInFlight = false;
    if (cmdPending && !document.hidden) {
      cmdPending = false;
      queueMicrotask(() => sendCmd());
    }
  }
}
setInterval(sendCmd, 50);
setInterval(() => {
  const now = performance.now();
  hz = sentCount; sentCount = 0;
  const ok = now - lastSendOk < 1200;
  $('hz').textContent = cmdIgnored ? '上报 被另页占用' : ('上报 ' + hz.toFixed(1) + ' Hz');
  $('hz').className = 'pill ' + ((ok && !cmdIgnored) ? 'ok' : 'bad');
}, 1000);

/* ---------------- 摇杆 / 滑块 ---------------- */
const pad = $('pad'), knob = $('knob');
let dragging = false;

function setKnob(x, y) {          // x,y ∈ [-1,1]
  knob.style.left = (38 + x * 38) + '%';
  knob.style.top = (38 - y * 38) + '%';
  knob.classList.toggle('drag', dragging);
}
function applyPad(x, y) {         // 圆盘：x 右为正、y 上为正
  v = y * MAXV; w = -x * MAXW;
  setKnob(x, y);
  $('readout').textContent = `前进 ${v.toFixed(2)} m/s   转向 ${w.toFixed(2)} rad/s`;
}
function center() { v = 0; w = 0; setKnob(0, 0); $('readout').textContent = '已回中'; }

function padPos(e) {
  const r = pad.getBoundingClientRect();
  let x = (e.clientX - r.left) / r.width * 2 - 1;
  let y = -(e.clientY - r.top) / r.height * 2 + 1;
  const m = Math.hypot(x, y);
  if (m > 1) { x /= m; y /= m; }
  return [x, y];
}
pad.addEventListener('pointerdown', e => {
  dragging = true; dead = false; pad.setPointerCapture(e.pointerId);
  applyPad(...padPos(e));
});
pad.addEventListener('pointermove', e => { if (dragging && !dead) applyPad(...padPos(e)); });
pad.addEventListener('pointerup', () => { dragging = false; center(); sendCmd(true); });
pad.addEventListener('pointercancel', () => { dragging = false; center(); sendCmd(true); });
pad.addEventListener('lostpointercapture', () => { if (dragging) { dragging = false; center(); sendCmd(true); } });

/* 双滑块模式 */
const sv = $('sv'), sw = $('sw');
function sliderApply() {
  const a = sv.value / 100, b = sw.value / 100;
  v = a * MAXV; w = -b * MAXW;
  $('svv').textContent = sv.value;
  $('swv').textContent = sw.value;
  $('readout').textContent = `前进 ${v.toFixed(2)} m/s   转向 ${w.toFixed(2)} rad/s`;
}
// 拖动双滑块必须清除 dead 锁存（否则切过标签页或点过急停后双滑块永久失效）
sv.addEventListener('input', () => { dead = false; sw.value = 0; sliderApply(); sendCmd(true); });
sw.addEventListener('input', () => { dead = false; sv.value = 0; sliderApply(); sendCmd(true); });
sv.addEventListener('pointerdown', () => { dead = false; });
sw.addEventListener('pointerdown', () => { dead = false; });
function modeKnob() {
  $('sliders').style.display = 'none';
  $('drive-pad').style.display = 'flex';
  $('m-knob').classList.add('on'); $('m-dpad').classList.remove('on');
  center();
}
function modeDpad() {
  $('drive-pad').style.display = 'none';
  $('sliders').style.display = 'flex';
  $('m-dpad').classList.add('on'); $('m-knob').classList.remove('on');
  sv.value = 0; sw.value = 0; sliderApply();
}
$('m-knob').onclick = modeKnob;
$('m-dpad').onclick = modeDpad;

/* 键盘 */
const KEYMAP = {
  w: [1, 0], s: [-1, 0], a: [0, 1], d: [0, -1],
  arrowup: [1, 0], arrowdown: [-1, 0], arrowleft: [0, 1], arrowright: [0, -1]
};
document.addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (k === ' ') { dead = true; v = 0; w = 0; center(); fetch('/estop', { method: 'POST' }); sendCmd(); return; }
  const m = KEYMAP[k];
  if (!m) return;
  e.preventDefault();
  dead = false;
  if (m[0] !== 0) { sv.value = m[0] * 100; sw.value = 0; }
  if (m[1] !== 0) { sw.value = m[1] * 100; sv.value = 0; }
  if ($('sliders').style.display !== 'flex') modeDpad();
  sliderApply();
});
document.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (!KEYMAP[k]) return;
  sv.value = 0; sw.value = 0; sliderApply();
});

/* 急停 */
$('stop').onclick = () => {
  dead = true; v = 0; w = 0; center();
  fetch('/estop', { method: 'POST' });
  sendCmd();
};

/* 页面在后台 → 主动停车并暂停轮询；切回前台时解除后台暂停（急停需等用户推杆解除） */
document.addEventListener('visibilitychange', () => {
  if (document.hidden) { dragging = false; dead = true; v = 0; w = 0; center(); sendCmd(true); }
  else { sendCmd(true); }
});

/* ---------------- 限幅 ---------------- */
$('lapply').onclick = () => {
  const a = parseFloat($('lv').value), b = parseFloat($('lw').value);
  if (a > 0) MAXV = a;
  if (b > 0) MAXW = b;
  $('lmsg').textContent = `已应用 ${MAXV.toFixed(2)} m/s / ${MAXW.toFixed(2)} rad/s（服务端还会再限一次）`;
};



/* ---------------- 实时曲线 ---------------- */
const CHART = {
  N: 180,                       // 采样点数：250ms 一个 → 45 秒
  alpha: 0.25,                  // 指数平滑系数，越小越平滑
  series: {
    line: { name: '视觉线', color: '#4fc3f7', get: s => s.vision && s.vision.line },
    vl:   { name: '轮速L', color: '#8fd18f', get: s => s.v_l },
    vr:   { name: '轮速R', color: '#e0a030', get: s => s.v_r },
    dist: { name: '距离',  color: '#c792ea', get: s => s.vision && s.vision.dist },
    lift: { name: '升降',  color: '#ff8a65', get: s => s.lift && s.lift.pos },
  },
  data: {}, enabled: {},
};
for (const k in CHART.series) { CHART.data[k] = []; CHART.enabled[k] = false; }
document.querySelectorAll('[data-series]').forEach(cb => {
  const k = cb.dataset.series;
  CHART.enabled[k] = cb.checked;
  cb.onchange = () => { CHART.enabled[k] = cb.checked; drawChart(); };
});

const chartCv = $('chart'), chartCtx = chartCv.getContext('2d');

function pushSample(s) {
  for (const k in CHART.series) {
    const raw = CHART.series[k].get(s);
    const v = (typeof raw === 'number' && isFinite(raw)) ? raw : null;
    const arr = CHART.data[k];
    arr.push(v);
    if (arr.length > CHART.N) arr.shift();
  }
  drawChart();
}

function drawChart() {
  const dpr = window.devicePixelRatio || 1;
  const w = chartCv.clientWidth || 320;
  const h = chartCv.clientHeight || 200;
  if (chartCv.width !== Math.round(w * dpr) || chartCv.height !== Math.round(h * dpr)) {
    chartCv.width = Math.round(w * dpr);
    chartCv.height = Math.round(h * dpr);
  }
  const g = chartCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  // 网格
  g.strokeStyle = 'rgba(255,255,255,0.07)';
  g.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const y = (h - 1) * i / 4;
    g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
  }

  const keys = Object.keys(CHART.series).filter(k => CHART.enabled[k]);
  if (!keys.length) {
    g.fillStyle = '#777'; g.font = '12px system-ui';
    g.fillText('勾选上面的曲线', 10, 18);
    return;
  }

  let labelY = 16;
  for (const k of keys) {
    const meta = CHART.series[k];
    const arr = CHART.data[k];
    const vals = arr.filter(v => v !== null);
    if (vals.length < 2) continue;

    let lo = Math.min.apply(null, vals), hi = Math.max.apply(null, vals);
    if (hi - lo < 1e-6) { hi = lo + 1; }
    const pad = 8;
    const X = i => (i / (CHART.N - 1)) * w;
    const Y = v => h - pad - ((v - lo) / (hi - lo)) * (h - 2 * pad);

    // 指数平滑 + 二次贝塞尔连线（折线看起来不像锯齿）
    let ema = null, prev = null, started = false;
    g.strokeStyle = meta.color; g.lineWidth = 1.8; g.lineJoin = 'round';
    g.beginPath();
    for (let i = 0; i < arr.length; i++) {
      const raw = arr[i];
      if (raw === null) { ema = null; started = false; prev = null; continue; }
      ema = (ema === null) ? raw : ema + CHART.alpha * (raw - ema);
      const x = X(i), y = Y(ema);
      if (!started) { g.moveTo(x, y); started = true; }
      else {
        const mx = (prev.x + x) / 2, my = (prev.y + y) / 2;
        g.quadraticCurveTo(prev.x, prev.y, mx, my);
      }
      prev = { x: x, y: y };
    }
    if (prev) g.lineTo(prev.x, prev.y);
    g.stroke();

    // 数值标签：当前值 + 窗口范围
    const cur = vals[vals.length - 1];
    g.fillStyle = meta.color; g.font = '12px system-ui';
    g.fillText(meta.name + ' ' + cur.toFixed(1) + '  [' + lo.toFixed(0) + '~' + hi.toFixed(0) + ']', 8, labelY);
    labelY += 15;
  }
}
window.addEventListener('resize', drawChart);


/* ---------------- 循迹模块 60Hz 曲线 ---------------- */
const LF = {
  N: 300,                       // 300 点 @60Hz ≈ 5 秒
  mask: [],
  ok: false,
  last: { mask: 0, state: -1, err: 0, t: 0 },
};
const lfCv = $('lfchart'), lfCtx = lfCv.getContext('2d');
const LF_COLORS = ['#4fc3f7', '#8fd18f', '#e0a030', '#c792ea', '#ff8a65'];

let lfInFlight = false;
async function lfTick() {
  if (document.hidden || lfInFlight) return;
  lfInFlight = true;
  try {
    const resp = await fetchWithTimeout('/lf', {}, 1000);
    const d = await resp.json();
    LF.last = d;
    LF.mask.push(d.mask & 0x1f);
    if (LF.mask.length > LF.N) LF.mask.shift();
    LF.ok = true;
    const bits = [0, 1, 2, 3, 4].map(i => ((d.mask >> i) & 1) ? '●' : '○').join('');
    $('lfinfo').textContent = `线 ${bits}  状态 ${d.state}  err ${d.err.toFixed(2)}`;
  } catch (e) {
    LF.ok = false;
  } finally {
    lfInFlight = false;
  }
  drawLF();
}
setInterval(lfTick, 80);        // 12.5Hz + 在途防重入，避免 62Hz 轮询占满浏览器连接池

function drawLF() {
  const dpr = window.devicePixelRatio || 1;
  const w = lfCv.clientWidth || 320;
  const h = lfCv.clientHeight || 150;
  if (lfCv.width !== Math.round(w * dpr) || lfCv.height !== Math.round(h * dpr)) {
    lfCv.width = Math.round(w * dpr);
    lfCv.height = Math.round(h * dpr);
  }
  const g = lfCtx;
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  const rows = 5, band = h / rows;
  g.font = '10px system-ui';
  g.textBaseline = 'middle';
  for (let i = 0; i < rows; i++) {
    const y0 = band * i;
    g.strokeStyle = 'rgba(255,255,255,0.06)';
    g.beginPath(); g.moveTo(0, y0); g.lineTo(w, y0); g.stroke();
    g.fillStyle = '#666';
    g.fillText(String(i + 1), 2, y0 + band / 2);
  }

  const n = LF.mask.length;
  if (n < 2) {
    g.fillStyle = '#777';
    g.fillText(LF.ok ? '等待数据…' : '无一 /lf 数据', 20, h / 2);
    return;
  }

  const x0 = 16, span = Math.max(1, w - x0 - 2);
  const X = i => x0 + (i / (LF.N - 1)) * span;
  for (let ch = 0; ch < rows; ch++) {
    const cy = band * ch + band / 2;
    const amp = Math.min(13, band * 0.30);
    g.strokeStyle = LF_COLORS[ch];
    g.lineWidth = 1.6;
    g.beginPath();
    let prevY = null;
    for (let i = 0; i < n; i++) {
      const bit = (LF.mask[i] >> ch) & 1;
      const y = bit ? cy - amp : cy + amp;
      const x = X(i);
      if (prevY === null) g.moveTo(x, y);
      else { g.lineTo(x, prevY); g.lineTo(x, y); }   // 阶梯线
      prevY = y;
    }
    g.stroke();
  }
}

/* ---------------- 状态轮询 ---------------- */
const MODE_CN = { 0: '空闲', 1: '循迹', 2: '手动', 3: '急停' };

let stateInFlight = false;
async function pollState() {
  if (document.hidden || stateInFlight) return;
  stateInFlight = true;
  try {
    const resp = await fetchWithTimeout('/state', {}, 1500);
    const s = await resp.json();
    $('link').textContent = s.online ? '在线' : '离线';
    $('link').className = 'pill ' + (s.online ? 'ok' : 'bad');
    $('mode').textContent = '模式 ' + (MODE_CN[s.mode] || s.mode);
    $('mode').className = 'pill ' + (s.mode === 3 ? 'bad' : '');
    pushSample(s);
    showVision(s.vision);
    showImu(s.imu);
    showMission(s.mission);
    showLift(s.lift);
  } catch (e) {
    $('link').textContent = '断连';
    $('link').className = 'pill bad';
  } finally {
    stateInFlight = false;
  }
}
setInterval(pollState, 120);
pollState();

function showVision(x) {
  const el = $('rvis');
  if (!x) { el.textContent = '视觉 —'; return; }
  if (x.age > 3) { el.textContent = '视觉 无画面' + (x.err ? (' · ' + x.err) : ''); el.className = 'muted bad'; return; }
  const line = (x.line === null || x.line === undefined) ? '—' : (x.line >= 0 ? '+' : '') + x.line.toFixed(2);
  el.textContent = `视觉 线 ${line}  块 ${x.blocks}  环 ${x.rings}`
    + (x.tags && x.tags.length ? `  tag ${x.tags.join(',')}` : '')
    + (x.qr ? `  码 ${x.qr}` : '')
    + (x.dist ? `  距 ${x.dist}mm` : '')
    + `  ${(x.age * 1000) | 0}ms`;
  el.className = 'muted';
}

function showImu(im) {
  const el = $('imuLine');
  if (!im) { el.textContent = 'IMU —（电脑直连时用编码器转向）'; el.className = 'muted'; return; }
  el.textContent = `IMU 航向 ${im.yaw.toFixed(1)}°  年龄 ${im.age.toFixed(2)}s  零偏 ${im.bias_dps.toFixed(2)}°/s`
    + (im.ready ? '' : '（不可用）');
  el.className = 'muted ' + (im.ready ? 'ok' : 'warn');
}

function showMission(m) {
  if (!m) return;
  $('mstate').textContent = m.active
    ? `运行中 ${m.t.toFixed(1)}s` : (m.name ? '已停止' : '未运行');
  if (m.note) $('mnote').textContent = m.note;
}

const LIFT_STATE_CN = { 0: '未设零', 1: '空闲', 2: '运行中', 3: '到位', 4: '故障' };
function showLift(l) {
  const el = $('liftstate');
  if (!l) { el.textContent = '—（等遥测）'; return; }
  el.textContent = `${LIFT_STATE_CN[l.state] || l.state}  位置 ${l.pos.toFixed(1)}mm  编码器 ${l.enc}`
    + (l.referenced ? '  已设零' : '  未设零')
    + (l.fault ? `  ⚠ ${l.fault_cn}` : '');
}

/* ---------------- 剧本 ---------------- */
const mmsg = $('mmsg');
document.querySelectorAll('[data-mission]').forEach(b => {
  b.onclick = async () => {
    mmsg.textContent = '启动中…';
    try {
      const r = await (await fetch('/mission?name=' + b.dataset.mission, { method: 'POST' })).json();
      mmsg.textContent = r.ok ? r.msg : ('启动失败：' + (r.msg || ''));
    } catch (e) { mmsg.textContent = '断连'; }
  };
});
$('mstop').onclick = async () => {
  try { await fetch('/mission/stop', { method: 'POST' }); mmsg.textContent = '已停止'; }
  catch (e) { mmsg.textContent = '断连'; }
};
$('mreload').onclick = async () => {
  try {
    const r = await (await fetch('/mission/reload', { method: 'POST' })).json();
    mmsg.textContent = r.ok ? ('已重新加载：' + (r.api || 'mission.py 编译通过'))
                            : ('加载失败：' + (r.error || r.api || ''));
  } catch (e) { mmsg.textContent = '断连'; }
};
$('lfon').onclick = async () => {
  try { await fetch('/lf/start', { method: 'POST' }); mmsg.textContent = '基础循迹已开启（下位机）'; }
  catch (e) { mmsg.textContent = '断连'; }
};
$('lfoff').onclick = async () => {
  try { await fetch('/lf/stop', { method: 'POST' }); mmsg.textContent = '循迹已停'; }
  catch (e) { mmsg.textContent = '断连'; }
};

/* ---------------- 升降 ---------------- */
document.querySelectorAll('[data-lift]').forEach(b => {
  b.onclick = async () => {
    const act = b.dataset.lift;
    let url = '/lift?action=' + act;
    if (act === 'move') url += '&mm=' + (parseInt($('lmm').value, 10) || 0);
    try { await fetch(url, { method: 'POST' }); } catch (e) { }
  };
});
async function liftJog(pwm) {
  try { await fetch('/lift?action=jog&pwm=' + pwm, { method: 'POST' }); } catch (e) { }
}
$('ljog').oninput = () => { $('ljogv').textContent = $('ljog').value + '‰'; };
function bindHold(el, dir) {
  let t = 0;
  const start = e => {
    e.preventDefault();
    const pwm = dir * (parseInt($('ljog').value, 10) || 600);
    liftJog(pwm);
    t = setInterval(() => liftJog(pwm), 100);
  };
  const stop = () => { clearInterval(t); t = 0; liftJog(0); };
  el.addEventListener('pointerdown', start);
  el.addEventListener('pointerup', stop);
  el.addEventListener('pointerleave', stop);
  el.addEventListener('pointercancel', stop);
}
bindHold($('lup'), +1);
bindHold($('ldn'), -1);

/* ---------------- 录制（浏览器端，只有画面） ---------------- */
const recBtn = $('rec'), recMsg = $('recmsg');

// 画环开关：只影响网页叠加，不影响检测和对准（服务端一个全局量）
const ringov = $('ringov');
if (ringov) {
  ringov.onchange = async () => {
    try { await fetch('/overlay?rings=' + (ringov.checked ? 1 : 0), {method: 'POST'}); }
    catch (e) {}
  };
}
let recActive = null, recChunks = [], recStartT = 0, recTimerId = 0, recRafId = 0;

function recPickType() {
  const cands = ['video/mp4;codecs=avc1.42E01E', 'video/mp4',
                 'video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'];
  for (const t of cands) { if (window.MediaRecorder && MediaRecorder.isTypeSupported(t)) return t; }
  return '';
}
function recStamp() {
  const d = new Date(), p = n => String(n).padStart(2, '0');
  return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}${p(d.getSeconds())}`;
}
function recTick() {
  if (!recActive) return;
  recMsg.textContent = `录制中 ${((Date.now() - recStartT) / 1000).toFixed(1)}s（纯画面）`;
  recTimerId = setTimeout(recTick, 500);
}
function recStop() {
  if (!recActive) return;
  const r = recActive; recActive = null;
  clearTimeout(recTimerId);
  cancelAnimationFrame(recRafId); recRafId = 0;
  recBtn.textContent = '● 录制'; recBtn.classList.remove('on');
  recMsg.textContent = '保存中…';
  try { r.stop(); } catch (e) { recMsg.textContent = '停止失败：' + e; }
}
recBtn.onclick = () => {
  if (recActive) { recStop(); return; }
  if (!window.MediaRecorder) { recMsg.textContent = '这个浏览器不支持录制'; return; }
  const img = $('cam');
  const W = img.naturalWidth || img.width, H = img.naturalHeight || img.height;
  if (!W || !H) { recMsg.textContent = '还没有画面'; return; }
  const canvas = document.createElement('canvas');
  canvas.width = W; canvas.height = H;
  const ctx = canvas.getContext('2d');
  const draw = () => { try { ctx.drawImage(img, 0, 0, W, H); } catch (e) { } recRafId = requestAnimationFrame(draw); };
  draw();
  const type = recPickType();
  let rec;
  try {
    rec = new MediaRecorder(canvas.captureStream(25),
      { mimeType: type || undefined, videoBitsPerSecond: 4000000 });
  } catch (e) {
    cancelAnimationFrame(recRafId); recRafId = 0;
    recMsg.textContent = '录制启动失败：' + e; return;
  }
  const mime = rec.mimeType || type || 'video/webm';
  recChunks = [];
  rec.ondataavailable = e => { if (e.data && e.data.size) recChunks.push(e.data); };
  rec.onstop = () => {
    const blob = new Blob(recChunks, { type: mime });
    recChunks = [];
    const ext = mime.indexOf('mp4') >= 0 ? 'mp4' : 'webm';
    const name = 'robot_' + recStamp() + '.' + ext;
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
    recMsg.textContent = `已保存到下载：${name}（${(blob.size / 1048576).toFixed(1)} MB）`;
    recMsg.className = 'muted ok';
  };
  rec.start(1000);
  recActive = rec; recStartT = Date.now();
  recBtn.textContent = '■ 停止录制'; recBtn.classList.add('on');
  recMsg.className = 'muted warn';
  recTick();
};

/* 初始模式 */
modeKnob();
</script>
</body></html>
"""


CALIB_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>标定</title>
<style>
 body{margin:0;padding:12px;background:#111;color:#ddd;font-family:system-ui,sans-serif;max-width:640px}
 h2{font-size:16px;color:#8fd18f;margin:16px 0 6px}
 .box{border:1px solid #333;border-radius:8px;padding:10px;margin-bottom:12px;background:#161616}
 .num{font-family:ui-monospace,monospace;font-size:20px;color:#4fc3f7;font-variant-numeric:tabular-nums}
 .row{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}
 input{background:#111;color:#ddd;border:1px solid #444;border-radius:6px;padding:8px;font-size:15px;width:110px}
 button{background:#222;color:#ddd;border:1px solid #444;border-radius:6px;padding:9px 14px;font-size:15px}
 button:active{background:#333}
 .hint{font-size:12px;color:#888;line-height:1.6}
 .ok{color:#4caf50}.warn{color:#e0a030}
</style></head><body>
<div class="box">
  <div>编码器实时值</div>
  <div class="num">L <span id="el">—</span>　R <span id="er">—</span></div>
  <div class="hint" id="lnk">未连接</div>
</div>

<h2>标定总览（这个页面上所有标定的当前状态）</h2>
<div class="box" id="ovBox"><div class="hint">读取中…</div></div>
<div class="hint" style="margin-top:-6px">"未标"不代表不能用，只代表用的是 <code>params.py</code> 里的默认值——
默认值是按模型/上一次实测推算的，换了轮子或改了相机支架就会偏。</div>

<h2>🎨 物料颜色标定（B 区，现采 HSV）</h2>
<div class="box">
  <div class="hint">把<b>绿 / 深蓝 / 浅蓝</b>物料放进画面中央虚线方框，点对应按钮。
  只统计框内 S≥70、V≥40 的像素，取 H/S/V 的 p2/p98 后自动留余量，
  写进 <code>host/color_calib.json</code>，<b>B 区卡片下一帧生效</b>（不用重启）。</div>
  <div style="position:relative;width:100%;max-width:420px;margin:10px auto 0">
    <img id="calCam" src="/video" alt="camera"
         style="width:100%;height:auto;display:block;border-radius:6px;background:#05070a">
    <!-- 中央框和 /calib/color 的 ROI 完全一致：left/top 30%，宽/高 40% -->
    <div style="position:absolute;left:30%;top:30%;width:40%;height:40%;
                border:2px dashed rgba(255,255,255,.8);border-radius:4px;
                background:rgba(79,195,247,.10);pointer-events:none"></div>
  </div>
  <div class="hint" id="calCamHint">相机画面加载中…（看不到画面时检查启动参数 --camera）</div>
  <div class="row">
    <button id="cal-g">绿色</button>
    <button id="cal-db">深蓝</button>
    <button id="cal-lb">浅蓝</button>
    <button id="cal-reset">恢复默认</button>
  </div>
  <div class="hint" id="colorOut" style="color:#4fc3f7;font-size:14px;margin-top:8px">—</div>
  <div class="hint" id="colorMsg"></div>
</div>

<h2>⓪ 相机标定（测距用，有 fx 就不用管下面这步）</h2>
<div class="box">
  <div class="hint">棋盘格标定给出像素焦距 <b>fx</b>，测距就是
  <b>Z = fx × 实物宽 / 像素宽</b>。和单点标定不同：换分辨率 fx 按比例缩放、
  换物料只改实物宽，都不用重标。</div>
  <div class="hint">标定在命令行跑一次（<b>不是点下面的按钮</b>）。它调的是
  <code>rm_cube_vision/tools/calib_board.py</code>，结果自动落到
  <code>host/calibration_result.npz</code>：<br>
  <code>python tools/calibrate_camera.py</code>　默认相机索引沿用启动器上次选的<br>
  <code>python tools/calibrate_camera.py --index 1</code>　指定相机<br>
  <code>python tools/calibrate_camera.py --images D:\\imgs</code>　用现成图片标定<br>
  标定完回这个页面点「重新读取」，上面的 fx 变了就是接上了（不用重启服务）。</div>
  <div class="num" id="camOut">—</div>
  <div class="hint" id="camHint"></div>
  <div class="hint">相机是<b>斜装</b>的，宽度公式算出来的是光轴斜距、不是地面距离（350mm 处只读 300），
  所以 B 区触发用的是下面的<b>地面标定</b>：把物料摆在 3 个距离各读一次底边行号，
  拟合出来的映射顺便把俯角、安装高度都吸收了。<br>
  <code>python tools/calib_floor.py</code>　三个距离默认 300/400/500mm</div>
  <div class="hint" id="floorOut">地面标定 —</div>
  <div class="row"><button id="camRe">重新读取</button></div>
</div>

<h2>① 标 TICKS_PER_METER（车自己直行）</h2>
<div class="box">
  <div class="hint">地面贴一条胶带做标记。点「前进」，<b>车自己走</b>（不用手推，打滑会算错），
  停下后用卷尺量<b>实际走了多少 mm</b>。</div>
  <div class="hint">影响：<b>走多远、转多少度</b>（原地左转的角度就是用它换算的）。
  换轮子、轮胎磨损明显、换了场地地面材质，都要重标。</div>
  <div class="hint" id="tpmNow"></div>
  <div class="row">
    <button id="go1">前进 2 秒</button>
    <button id="m0">记起点</button>
    <button id="m1">记终点</button>
  </div>
  <div class="row">实际走了 <input id="dist" type="number" value="400" step="5"> mm</div>
  <div class="num" id="tpmOut">—</div>
  <div class="hint" id="tpmHint"></div>
</div>

<h2>② 标 WHEEL_BASE（车自己转一圈）</h2>
<div class="box">
  <div class="hint">在车头正对的地面贴一条胶带。点「转一圈」，车自己转完停下，
  再点「记终点」。<b>看车头最后偏了多少</b>，填进去。</div>
  <div class="hint">影响：<b>原地转角</b>（转 90° 准不准）和推块圆弧的角度。
  改了轮距、换了底盘结构才需要重标。</div>
  <div class="hint" id="wbNow"></div>
  <div class="row">
    <button id="go2">原地转一圈</button>
    <button id="r0">记起点</button>
    <button id="r1">记终点</button>
  </div>
  <div class="row">实际转了 <input id="deg" type="number" value="360" step="1"> 度</div>
  <div class="num" id="wbOut">—</div>
  <div class="hint" id="wbHint"></div>
</div>

<h2>③ 标升降 counts_per_mm</h2>
<div class="box">
  <div class="hint">点动走一段（<b>不需要先标定</b>，点动是直接给占空比的），
  停下后用尺子量载物台实际升了多少 mm。</div>
  <div class="hint">影响：<b>升降抬到某个高度的准头</b>（铲物料抬 40mm、放下降到 0）。
  换丝杆、换升降电机后重标。</div>
  <div class="hint" id="liftNow"></div>
  <div class="hint" id="lst">升降 —</div>
  <div class="row">
    <button id="ljup">↑ 点动上升</button>
    <button id="ljdn">↓ 点动下降</button>
    <button id="ljstop">停</button>
  </div>
  <div class="row">
    占空比 <input id="lduty" type="number" value="600" step="50" min="100" max="1000"> ‰
  </div>
  <div class="row">
    <button id="l0">记起点</button>
    <button id="l1">记终点</button>
    <input id="lmm" type="number" value="30" step="1"> mm
  </div>
  <div class="num" id="cpmOut">—</div>
  <div class="hint" id="cpmHint"></div>
  <div class="row">
    行程上限 <input id="lmaxmm" type="number" value="70" step="1" min="10" max="100"> mm
    <button id="lapply">下发标定并设零</button>
  </div>
  <div class="hint" id="lapplyMsg"></div>
</div>

<h2>④ 保存</h2>
<div class="box">
  <div class="hint">写到 host/params.json，下次启动自动生效。</div>
  <div class="row"><button id="save">保存到 params.json</button><button id="halt">停车</button></div>
  <div class="hint" id="saveMsg"></div>
</div>

<script>
let cur={el:0,er:0}, m0=null, m1=null, r0=null, r1=null;
const $=id=>document.getElementById(id);
const TPM0=__TPM__, WB0=__WB__;

// ---- 标定总览 ---------------------------------------------------------
async function loadOverview(){
  try{
    const r = await (await fetch('/calib/overview')).json();
    const items = r.items || [];
    const val = it => Array.isArray(it.value)
        ? (it.value.join('~') + (it.unit ? (' ' + it.unit) : ''))
        : (it.value === null || it.value === undefined
            ? '—' : it.value + (it.unit ? (' ' + it.unit) : ''));
    $('ovBox').innerHTML = items.map(it=>{
      const mark = it.calibrated
        ? '<span class="ok">&#10004; 已标</span>' : '<span class="warn">&#9888; 未标</span>';
      return '<div style="margin:8px 0;padding-bottom:6px;border-bottom:1px solid #262626">'
        + mark + ' <b>' + it.key + '</b> = <span class="num" style="font-size:16px">' + val(it) + '</span>'
        + (it.source ? ' <span class="hint">' + it.source + '</span>' : '')
        + '<div class="hint">' + it.what + '　·　什么时候重标：' + it.when + '</div></div>';
    }).join('')
      + (r.undistort
          ? '<div class="hint ok">已开启去畸变：画面先拉直再检测（四角圆环/tag 才认得准）</div>'
          : '<div class="hint warn">未去畸变：四角畸变会让圆环被拉成椭圆、tag 角点变弯；标定完会自动开启</div>');
    const by = {};
    items.forEach(it => by[it.key] = it);
    if (by['TICKS_PER_METER']) $('tpmNow').textContent =
      '当前：TICKS_PER_METER = ' + by['TICKS_PER_METER'].value
      + '（' + by['TICKS_PER_METER'].source + '）';
    if (by['WHEEL_BASE']) $('wbNow').textContent =
      '当前：WHEEL_BASE = ' + by['WHEEL_BASE'].value + ' m（' + by['WHEEL_BASE'].source + '）';
    if (by['LIFT_COUNTS_PER_MM']) $('liftNow').textContent =
      '当前：' + by['LIFT_COUNTS_PER_MM'].value + ' counts/mm，行程上限 '
      + r.lift_max + ' mm（' + by['LIFT_COUNTS_PER_MM'].source + '）';
  }catch(e){ $('ovBox').innerHTML = '<div class="hint">读取失败：' + e + '</div>'; }
}
loadOverview();

async function tick(){
  try{
    const r=await (await fetch('/enc')).json();
    cur={el:r.enc_l,er:r.enc_r};
    $('el').textContent=r.enc_l; $('er').textContent=r.enc_r;
    $('lnk').textContent = r.online ? '在线' : '离线（等遥测）';
    $('lnk').className = r.online ? 'ok' : 'warn';
  }catch(e){ $('lnk').textContent='断连'; }
}
setInterval(tick,100); tick();

// 相机标定状态：进页面读一次，标定完点「重新读取」（服务端只 stat 文件，不用重启）
async function camStatus(){
  try{
    const r=await (await fetch('/calib/status')).json();
    // 颜色标定卡片：有相机就提示把物料放框里，没有就提示怎么开
    const hasCam = r.camera !== false;
    const calCam = $('calCam'), calHint = $('calCamHint');
    // 画面始终显示：没相机时 /video 给的是 "no camera" 占位图，
    // 下面再用文字说明怎么开相机；不把 <img> 藏掉，免得相机刚启动
    // 还没出第一帧时页面看起来像坏了。
    if(calCam) calCam.style.display = 'block';
    if(calHint){
      calHint.textContent = hasCam
        ? '把物料放进中央虚线框再点颜色按钮（框和采样 ROI 一致）'
        : '没有相机画面：启动时加 --camera 0 / uvc，或检查摄像头连接';
      calHint.className = hasCam ? 'hint' : 'hint warn';
    }
    if(r.ok){
      $('camOut').textContent='fx '+r.fx.toFixed(0)+'　'+r.width+'x'+r.height;
      let hint='重投影误差 '+(r.mean_error===null?'?':r.mean_error.toFixed(2))+' px　'
        +'文件 '+r.file.split(/[\\/]/).pop()+'　'+r.mtime;
      const b=r.floor_band;
      if(b) hint+='　地面可见 '+(b[1]===null?('>'+b[0]):(b[0]+'~'+b[1]))+'mm';
      $('camHint').textContent=hint;
    }else{
      $('camOut').textContent='未标定';
      $('camHint').textContent=r.error||'没有标定文件';
    }
    const f=r.floor||{};
    $('floorOut').textContent = f.ok
      ? '地面标定 '+f.points+' 点，残差 '+f.rms_mm+'mm，'+f.updated
      : '地面标定：'+(f.error||'未做（宽度公式会虚高/偏低 15%+）');
  }catch(e){ $('camHint').textContent='读取失败（服务端没起来？）'; }
}
$('camRe').onclick=()=>{ camStatus(); loadOverview(); };
camStatus();

async function move(v,w,ms){
  await fetch('/calib/move?v='+v+'&w='+w+'&ms='+ms,{method:'POST'});
}
$('halt').onclick=()=>move(0,0,0);
$('go1').onclick=()=>move(0.20,0,2000);       // 2 秒 × 0.2m/s ≈ 400mm
$('go2').onclick=()=>move(0,1.0,6300);        // 1.0 rad/s × 6.3s ≈ 一圈

$('m0').onclick=()=>{ m0={...cur}; $('tpmHint').textContent='起点已记，点「前进」让车走'; };
$('m1').onclick=()=>{
  m1={...cur};
  if(!m0){ $('tpmHint').textContent='先记起点'; return; }
  const cnt=(Math.abs(m1.el-m0.el)+Math.abs(m1.er-m0.er))/2;
  const mm=parseFloat($('dist').value)||400;
  const tpm=cnt/(mm/1000);
  $('tpmOut').textContent='TICKS_PER_METER = '+tpm.toFixed(0);
  $('tpmHint').textContent='编码器走了 '+cnt.toFixed(0)+'（左右平均），实际 '+mm+'mm';
  window._tpm=tpm;
};

$('r0').onclick=()=>{ r0={...cur}; $('wbHint').textContent='起点已记，点「转一圈」'; };
$('r1').onclick=()=>{
  r1={...cur};
  if(!r0){ $('wbHint').textContent='先记起点'; return; }
  const dr=r1.er-r0.er, dl=r1.el-r0.el;
  const tpm=window._tpm||TPM0;
  const deg=parseFloat($('deg').value)||360;
  const rad=deg*Math.PI/180;
  // 原地转 θ：左右轮反向各走 (WB/2)·θ 米，编码器差 |dr-dl| = WB·θ·TPM
  //   ⇒ WB = |dr-dl| / (TPM · θ)
  // 旧公式先把差除以 2 再除 θ，算出来正好是 WB/2，表现就是 turn_left /
  // push_arc 填 180° 只转 90°（角度全变成实际值的 2 倍）。
  const wb=Math.abs(dr-dl)/(tpm*rad);
  $('wbOut').textContent='WHEEL_BASE = '+wb.toFixed(4)+' m';
  $('wbHint').textContent='差速 '+Math.abs(dr-dl).toFixed(0)+' 计数，每轮走 '
    +(Math.abs(dr-dl)/2/tpm).toFixed(3)+'m，实转 '+deg+'° ⇒ WB='+wb.toFixed(3)+'m';
  window._wb=wb;
};

$('save').onclick=async()=>{
  const q=new URLSearchParams();
  if(window._tpm) q.set('tpm', window._tpm.toFixed(1));
  if(window._wb) q.set('wb', window._wb.toFixed(4));
  if(![...q].length){ $('saveMsg').textContent='还没有可保存的值'; return; }
  const r=await (await fetch('/calib/save?'+q,{method:'POST'})).json();
  $('saveMsg').textContent = r.ok ? ('已写入 '+r.path) : ('失败：'+r.msg);
  $('saveMsg').className = r.ok ? 'ok' : 'warn';
};

// ---- 升降标定 ----------------------------------------------------------
let l0enc=null, ljTimer=null;

function liftText(l){
  if(!l){ return '升降 —'; }
  return '升降 '+l.state_cn+'  位置 '+l.pos.toFixed(1)+'mm  编码器 '+l.enc
       + (l.referenced?'  已设零':'  未设零')
       + (l.fault ? ('  ⚠ '+l.fault_cn) : '');
}
async function liftTick(){
  try{
    const s=await (await fetch('/state')).json();
    if(s.lift){ $('lst').textContent=liftText(s.lift); window._lenc=s.lift.enc; }
  }catch(e){}
}
setInterval(liftTick,300); liftTick();

async function jog(pwm){ await fetch('/lift?action=jog&pwm='+pwm,{method:'POST'}); }
function hold(btn,sign){
  const start=()=>{ if(ljTimer) return;
    const duty=parseInt($('lduty').value,10)||600;
    jog(sign*duty); ljTimer=setInterval(()=>jog(sign*duty),100); };
  const stop=()=>{ if(ljTimer){ clearInterval(ljTimer); ljTimer=null; } jog(0); };
  btn.addEventListener('pointerdown',e=>{e.preventDefault();start();});
  ['pointerup','pointercancel','pointerleave'].forEach(k=>btn.addEventListener(k,stop));
}
hold($('ljup'),+1); hold($('ljdn'),-1);
$('ljstop').onclick=()=>{ if(ljTimer){clearInterval(ljTimer);ljTimer=null;} jog(0); };

$('l0').onclick=()=>{ l0enc=window._lenc; $('cpmHint').textContent='起点编码器 '+l0enc; };
$('l1').onclick=()=>{
  const e1=window._lenc, mm=parseFloat($('lmm').value)||30;
  if(l0enc===null){ $('cpmHint').textContent='先记起点'; return; }
  const d=Math.abs(e1-l0enc);
  if(!d){ $('cpmHint').textContent='编码器没动，检查点动和接线'; return; }
  const cpm=d/mm;
  $('cpmOut').textContent='COUNTS_PER_MM = '+cpm.toFixed(2);
  $('cpmHint').textContent='编码器走了 '+d+'，实际 '+mm+'mm';
  window._cpm=cpm;
};
$('lapply').onclick=async()=>{
  const cpm=window._cpm;
  const mx=parseFloat($('lmaxmm').value)||70;
  if(!cpm){ $('lapplyMsg').textContent='先量出 counts_per_mm'; return; }
  const post = async url => await (await fetch(url,{method:'POST'})).json();
  // 固件要求先 config 再 zero；失败时把原因和固件状态都写出来，别只显示"未标定"
  const r1 = await post('/lift?action=config&cpm='+cpm.toFixed(2)+'&max='+mx);
  if(!r1.ok){
    $('lapplyMsg').textContent='下发标定失败：'+(r1.msg||'');
    $('lapplyMsg').className='warn';
    return;
  }
  await new Promise(r=>setTimeout(r,400));
  const r2 = await post('/lift?action=zero');
  await post('/calib/save?cpm='+cpm.toFixed(2)+'&liftmax='+mx);
  const L = (r2 && r2.lift) || (r1 && r1.lift) || {};
  $('lapplyMsg').textContent = (r2.ok ? '已下发并存盘：' : '标零失败：')
    + cpm.toFixed(2) + ' counts/mm，行程 ' + mx + 'mm'
    + '；固件：' + (L.state_cn || '?')
    + '，参数' + (L.configured ? '已配置' : '未配置')
    + '，零点' + (L.referenced ? '已标' : '未标')
    + (L.result_cn && L.result_cn !== '接受' ? '，上一条指令被拒：' + L.result_cn : '');
  $('lapplyMsg').className = r2.ok ? 'ok' : 'warn';
};

// ---- 物料颜色标定（写 color_calib.json，B 区下一帧生效） -----------------
const COLOR_CN = {green:'绿色', darkblue:'深蓝', lightblue:'浅蓝'};

async function calColor(name){
  const out=$('colorOut'), msg=$('colorMsg');
  out.textContent='采集中…'; msg.textContent=''; msg.className='hint';
  try{
    const r=await (await fetch('/calib/color?name='+encodeURIComponent(name))).json();
    if(!r.ok){
      out.textContent='—';
      msg.textContent=r.msg||'采样失败';
      msg.className='hint warn';
      return;
    }
    const lo=r.lower||[], hi=r.upper||[], med=r.median||[];
    out.textContent=(COLOR_CN[name]||name)+'  H '+lo[0]+'~'+hi[0]
      +'　S '+lo[1]+'~'+hi[1]+'　V '+lo[2]+'~'+hi[2];
    msg.textContent='已保存，B 区卡片下一帧生效（中位 H/S/V = '+med.join('/')
      +'，像素 '+r.pixels+'）';
    msg.className='hint ok';
  }catch(e){
    out.textContent='—';
    msg.textContent='请求失败：'+e;
    msg.className='hint warn';
  }
}
$('cal-g').onclick=()=>calColor('green');
$('cal-db').onclick=()=>calColor('darkblue');
$('cal-lb').onclick=()=>calColor('lightblue');

$('cal-reset').onclick=async()=>{
  const out=$('colorOut'), msg=$('colorMsg');
  try{
    const r=await (await fetch('/calib/color/reset')).json();
    out.textContent='—';
    msg.textContent=r.ok?'已恢复默认 HSV 范围（已删 color_calib.json）':('恢复失败：'+(r.msg||''));
    msg.className='hint '+(r.ok?'ok':'warn');
  }catch(e){
    msg.textContent='请求失败：'+e;
    msg.className='hint warn';
  }
};

const calCam=$('calCam');
if(calCam) calCam.addEventListener('error',()=>{
  const h=$('calCamHint');
  if(h){ h.textContent='相机画面断了（检查 --camera / 摄像头连接）'; h.className='hint warn'; }
  window.setTimeout(()=>{ calCam.src='/video?r='+Date.now(); },2000);
});
</script></body></html>
"""


DEMO_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>中期考核 · 实时检测</title>
<style>
:root{
  --bg:#0e1114; --panel:#161b20; --panel2:#1b2128; --line:#2a323a;
  --text:#dfe6ee; --muted:#8a97a3; --accent:#3f9bfa;
  --ok:#3ddc84; --warn:#f0b429; --bad:#ff5c52; --radius:14px;
}
*{box-sizing:border-box}
html,body{margin:0;min-height:100%}
body{background:var(--bg);color:var(--text);
  font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
  padding:10px;max-width:1500px;margin:0 auto;padding-bottom:24px;
  display:flex;flex-direction:column;gap:10px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;
  background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:10px 14px;position:sticky;top:0;z-index:20}
header .t{font-size:16px;font-weight:700;letter-spacing:.5px}
header .sp{flex:1}
.pill{font-size:12px;padding:3px 9px;border-radius:999px;background:var(--panel2);
  color:var(--muted);border:1px solid var(--line);white-space:nowrap;
  font-variant-numeric:tabular-nums}
a.pill{text-decoration:none;cursor:pointer;font-size:13px;padding:5px 12px}
a.pill:hover{color:var(--text);border-color:#3b4753}
/* 严格检测开关：放在头部，评委一眼能看到现在用的是哪套规则 */
.switch{display:inline-flex;align-items:center;gap:7px;font-size:13px;
  color:var(--muted);background:var(--panel2);border:1px solid var(--line);
  border-radius:999px;padding:4px 11px;cursor:pointer;user-select:none;
  white-space:nowrap}
.switch input{width:15px;height:15px;margin:0;accent-color:var(--accent);
  cursor:pointer}
.switch.on{color:var(--text);border-color:#3b5a7a;background:#152433}
/* 检测开关条：视频下面一条，六项 + 全开/全关；关掉的项页面显示「未启用」 */
.detectbar{display:flex;align-items:center;gap:7px;flex-wrap:wrap;margin-top:8px;
  padding:7px 9px;background:var(--panel2);border:1px solid var(--line);
  border-radius:10px}
.detectbar .dt-title{font-size:12px;color:var(--muted);font-weight:650;
  margin-right:2px}
.detectbar .switch{padding:2px 8px;font-size:12px;gap:5px}
.detectbar .switch input{width:13px;height:13px}
.detectbar .dt-sp{flex:1}
.dt-btn{font:inherit;font-size:12px;color:var(--text);background:var(--panel);
  border:1px solid var(--line);border-radius:999px;padding:3px 10px;
  cursor:pointer;white-space:nowrap}
.dt-btn:hover{color:var(--text);border-color:#3b4753}
.pill.ok{color:#b9f5cf;border-color:#2c5b3c;background:#15261c}
.pill.bad{color:#ffc9c4;border-color:#5e2a26;background:#2a1716}
main{display:grid;gap:10px;grid-template-columns:1fr;align-items:start}
@media(min-width:980px){main{grid-template-columns:minmax(0,1.05fr) minmax(0,1fr)}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
  padding:12px;min-width:0}
/* 宽屏时视频跟着滚动停在顶部，评委看下面卡片时画面一直在 */
@media(min-width:980px){.card.video{position:sticky;top:74px}}
#cam{width:100%;aspect-ratio:16/9;object-fit:contain;background:#05070a;
  border-radius:10px;display:block}
/* 车道线画布：盖在视频上，只画画、不吃鼠标事件 */
.cambox{position:relative;line-height:0;border-radius:10px;overflow:hidden}
#lane-canvas{position:absolute;left:0;top:0;width:100%;height:100%;
  pointer-events:none}
.statusbar{display:flex;gap:16px;flex-wrap:wrap;align-items:baseline;margin-top:10px;
  font-size:13px;color:var(--muted)}
.statusbar b{color:var(--text);font-variant-numeric:tabular-nums;font-size:15px;
  font-weight:600}
.statusbar .err b{color:var(--warn);font-size:12px;font-weight:500;word-break:break-all}
.vismeta{margin-top:6px;font-size:12px;color:var(--muted);line-height:1.7;
  font-variant-numeric:tabular-nums}
.foot{margin-top:6px;font-size:12px;color:#5f6b76;font-variant-numeric:tabular-nums}
.grid{display:grid;grid-template-columns:1fr;gap:10px}
@media(min-width:820px){.grid{grid-template-columns:1fr 1fr}}
.grid > .wide{grid-column:1/-1}
.cardhead{display:flex;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}
.cardhead h2{margin:0;font-size:13px;font-weight:650;letter-spacing:.4px}
.cardhead .score{font-size:11px;color:var(--muted);border:1px solid var(--line);
  border-radius:999px;padding:1px 7px}
.cardhead .sp{flex:1}
.badge{font-size:13px;font-weight:700;padding:4px 12px;border-radius:999px;
  border:1px solid var(--line);background:var(--panel2);color:var(--muted);
  white-space:nowrap;font-variant-numeric:tabular-nums}
.badge.ok{background:#153a25;border-color:#2f7a4c;color:#8cf2b4}
.badge.warn{background:#2f2713;border-color:#7a6320;color:#ffe1a3}
.badge.bad{background:#331a18;border-color:#7a3730;color:#ffc9c4}
.badge.idle{background:#1b2128;border-color:var(--line);color:var(--muted)}
.kv{display:flex;align-items:baseline;gap:8px;margin-top:7px;font-size:13px;color:var(--muted)}
.kv .k{flex:0 0 auto;min-width:72px}
.kv .v{margin-left:auto;color:var(--text);font-variant-numeric:tabular-nums;
  font-size:17px;font-weight:650;text-align:right}
.kv .v.small{font-size:13px;font-weight:500}
.kv .v.bad{color:var(--bad)}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
.rowline{display:grid;grid-template-columns:1fr 1fr;gap:4px 16px}
@media(max-width:520px){.rowline{grid-template-columns:1fr}}
.chips{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
.chip{flex:1 1 92px;min-width:92px;border:1px solid var(--line);border-radius:10px;
  padding:8px 10px;background:var(--panel2)}
.chip .cname{font-size:12px;color:var(--muted);display:flex;align-items:center;gap:6px}
.chip .dot{width:10px;height:10px;border-radius:50%;background:#3a444e;display:inline-block}
.chip.green .dot{background:#22c55e}
.chip.darkblue .dot{background:#1d4ed8}
.chip.lightblue .dot{background:#7dd3fc}
.chip .cstate{font-size:13px;font-weight:650;margin-top:4px;color:var(--muted)}
.chip.on{border-color:#2f7a4c}
.chip.on .cstate{color:#8cf2b4}
.chip .cnum{font-size:11px;color:var(--muted);margin-top:2px;
  font-variant-numeric:tabular-nums}
.bar{height:6px;border-radius:999px;background:#0b0f13;border:1px solid var(--line);
  overflow:hidden;margin-top:8px}
.bar > i{display:block;height:100%;width:0;background:var(--warn);
  transition:width .18s linear}
.bar.done > i{background:var(--ok)}
.timer{font-size:12px;color:var(--muted);font-variant-numeric:tabular-nums;margin-top:6px}
table{width:100%;border-collapse:collapse;margin-top:4px;font-size:13px}
th,td{text-align:right;padding:6px 4px;border-bottom:1px solid var(--line);
  font-variant-numeric:tabular-nums}
th{font-size:11px;font-weight:600;color:var(--muted);letter-spacing:.3px}
th:first-child,td:first-child{text-align:left}
td.big{font-size:15px;font-weight:600}
td.miss{color:#6b7783}
</style></head>
<body>
<header>
  <span class="t">算法组中期考核 · 实时检测</span>
  <span id="clock" class="pill">—</span>
  <span class="sp"></span>
  <label class="switch on" id="strict-wrap"
         title="严格检测：只显示能凑齐 1/2/3、证据够硬的圆环，以及宽度/置信度合格的双边线；切换不影响剧本">
    <input type="checkbox" id="strict" checked>严格检测
  </label>
  <span id="net" class="pill bad">离线</span>
  <a class="pill" href="/">← 返回遥控</a>
</header>

<main>
  <section class="card video">
    <div class="cambox">
      <img id="cam" src="/video" alt="camera">
      <canvas id="lane-canvas"></canvas>
    </div>
    <div class="detectbar" id="detect-bar">
      <span class="dt-title">检测开关</span>
      <label class="switch on" id="det-qr-wrap"
             title="二维码只在启动区扫一次，拿到就不再扫">
        <input type="checkbox" id="det-qr" checked>二维码 QR
      </label>
      <label class="switch" id="det-line-wrap"
             title="视觉循迹线；A~C 区靠下位机红外，一般不用开">
        <input type="checkbox" id="det-line">循迹 line
      </label>
      <label class="switch" id="det-tags-wrap" title="AprilTag 路标">
        <input type="checkbox" id="det-tags">Tag
      </label>
      <label class="switch" id="det-blocks-wrap" title="B 区三色物料">
        <input type="checkbox" id="det-blocks">B 物料
      </label>
      <label class="switch" id="det-rings-wrap" title="C 区圆环">
        <input type="checkbox" id="det-rings">C 圆环
      </label>
      <label class="switch" id="det-lanes-wrap" title="D 区双边车道线">
        <input type="checkbox" id="det-lanes">D 双边
      </label>
      <span class="dt-sp"></span>
      <button type="button" class="dt-btn" id="det-all">全开</button>
      <button type="button" class="dt-btn" id="det-none">全关</button>
    </div>
    <div class="statusbar">
      <span>模式 <b id="st-mode">—</b></span>
      <span>视觉年龄 <b id="st-age">—</b></span>
      <span class="err">最后错误 <b id="st-err">无</b></span>
    </div>
    <div class="vismeta" id="vismeta">等待视觉数据…</div>
    <div class="foot" id="extra"></div>
  </section>

  <div class="grid">
    <section class="card">
      <div class="cardhead">
        <h2>① 启动区二维码</h2><span class="score">5 分</span>
        <span class="sp"></span><span id="qr-badge" class="badge idle">等待</span>
      </div>
      <div class="kv"><span class="k">原始字符串</span>
        <span class="v small mono" id="qr-raw">—</span></div>
      <div class="kv"><span class="k">解析颜色</span>
        <span class="v small" id="qr-colors">—</span></div>
      <div class="kv"><span class="k">放置圆环</span>
        <span class="v small mono" id="qr-rings">—</span></div>
      <div class="timer">连续稳定 <b id="qr-timer">0.0 / 5.0 s</b></div>
      <div class="bar" id="qr-bar"><i></i></div>
    </section>

    <section class="card">
      <div class="cardhead">
        <h2>② D 区双边车道线</h2><span class="score">5 分</span>
        <span class="sp"></span><span id="lane-badge" class="badge bad">未检测</span>
      </div>
      <div class="rowline">
        <div class="kv"><span class="k">左线</span><span class="v" id="lane-left">—</span></div>
        <div class="kv"><span class="k">右线</span><span class="v" id="lane-right">—</span></div>
        <div class="kv"><span class="k">中心</span><span class="v" id="lane-center">—</span></div>
        <div class="kv"><span class="k">宽度</span><span class="v" id="lane-width">—</span></div>
        <div class="kv"><span class="k">置信度</span><span class="v" id="lane-conf">—</span></div>
        <div class="kv"><span class="k">行数</span><span class="v" id="lane-rows">—</span></div>
      </div>
      <div class="timer">连续稳定 <b id="lane-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="lane-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>③ B 区三色物料</h2><span class="score">10 分</span>
        <span class="sp"></span><span id="blk-badge" class="badge idle">0 / 3 种</span>
      </div>
      <div class="chips">
        <div class="chip green" data-color="green">
          <div class="cname"><i class="dot"></i>绿色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
        <div class="chip darkblue" data-color="darkblue">
          <div class="cname"><i class="dot"></i>深蓝色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
        <div class="chip lightblue" data-color="lightblue">
          <div class="cname"><i class="dot"></i>浅蓝色</div>
          <div class="cstate">未看到</div><div class="cnum">数量 0 · offset —</div>
        </div>
      </div>
      <div class="timer">三种齐全 <b id="blk-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="blk-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>④ C 区数字与圆心</h2><span class="score">15 分</span>
        <span class="sp"></span><span id="ring-badge" class="badge idle">0 / 3</span>
      </div>
      <table>
        <thead><tr><th>编号</th><th>cx</th><th>cy</th><th>radius</th><th>dist</th></tr></thead>
        <tbody id="ring-rows">
          <tr><td class="miss">#1 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
          <tr><td class="miss">#2 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
          <tr><td class="miss">#3 · 缺失</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>
        </tbody>
      </table>
      <div class="timer">三个数字稳定 <b id="ring-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="ring-bar"><i></i></div>
    </section>

    <section class="card wide">
      <div class="cardhead">
        <h2>⑤ 串口通讯</h2><span class="score">上限 15 分</span>
        <span class="sp"></span><span id="ser-badge" class="badge bad">离线</span>
      </div>
      <div class="rowline">
        <div class="kv"><span class="k">在线</span><span class="v small" id="ser-online">离线</span></div>
        <div class="kv"><span class="k">模式</span><span class="v small" id="ser-mode">—</span></div>
        <div class="kv"><span class="k">TX sent</span><span class="v" id="ser-sent">0</span></div>
        <div class="kv"><span class="k">RX frames</span><span class="v" id="ser-frames">0</span></div>
        <div class="kv"><span class="k">CRC errors</span><span class="v" id="ser-crc">0</span></div>
        <div class="kv"><span class="k">enc_l / enc_r</span><span class="v" id="ser-enc">0 / 0</span></div>
        <div class="kv"><span class="k">v_l / v_r</span><span class="v" id="ser-v">0.0 / 0.0</span></div>
        <div class="kv"><span class="k">tick</span><span class="v small" id="ser-tick">0 ms</span></div>
      </div>
      <div class="timer">RX 持续增长 <b id="ser-timer">0.0 / 1.0 s</b></div>
      <div class="bar" id="ser-bar"><i></i></div>
    </section>
  </div>
</main>

<script>
"use strict";
var MODE_CN = {0: "待机", 1: "循迹", 2: "手动", 3: "急停"};
var COLOR_CN = {green: "绿色", darkblue: "深蓝色", lightblue: "浅蓝色"};
var COLOR_ORDER = ["green", "darkblue", "lightblue"];
var QR_NEED = 5.0;
var HOLD_NEED = 1.0;
var POLL_MS = 200;

function $(id) { return document.getElementById(id); }
function clampNum(v, lo, hi) { return Math.min(hi, Math.max(lo, v)); }

function num(v, dflt) {
  if (v === null || v === undefined || v === "" || typeof v === "boolean") {
    return dflt === undefined ? 0 : dflt;
  }
  var x = Number(v);
  return isFinite(x) ? x : (dflt === undefined ? 0 : dflt);
}

function fixed(v, n) {
  if (v === null || v === undefined || v === "" || typeof v === "boolean") return "—";
  var x = Number(v);
  return isFinite(x) ? x.toFixed(n === undefined ? 2 : n) : "—";
}

function setText(id, text) {
  var el = $(id);
  if (el) el.textContent = text;
}

function setBadge(id, text, kind) {
  var el = $(id);
  if (!el) return;
  el.textContent = text;
  el.className = "badge " + kind;
}

function setBar(id, frac, done) {
  var el = $(id);
  if (!el) return;
  var fill = el.firstElementChild;
  if (fill) fill.style.width = (clampNum(frac, 0, 1) * 100).toFixed(1) + "%";
  el.classList.toggle("done", !!done);
}

function parseQr(text) {
  var m = /^(\d{3})\+(\d{3})$/.exec(String(text || "").trim());
  if (!m) return null;
  var cmap = {"1": "green", "2": "darkblue", "3": "lightblue"};
  var colors = m[1].split("").map(function (c) { return cmap[c]; });
  if (colors.some(function (c) { return !c; })) return null;
  // 放置环号：和后端 vision.qr.RING_ORDER = "reversed" 保持一致
  var rings = m[2].split("").map(function (c) { return parseInt(c, 10); }).reverse();
  return {colors: colors, rings: rings};
}

var T = {
  qr: {sec: 0, key: ""},
  lane: {sec: 0},
  blocks: {sec: 0},
  rings: {sec: 0},
  serial: {sec: 0, lastFrames: -1}
};
var lastTs = performance.now();
var lastLanes = null;
var lastLaneReady = true;
var lastFrameW = 0;
var lastFrameH = 0;

// 严格检测开关：默认开，初始化/轮询时以 /demo/data 的 strict 字段为准。
// 只影响本页显示和视频标注，后端的剧本数据不受影响。
var strictMode = true;
var strictEl = null;
var strictWrap = null;

function setStrict(on) {
  strictMode = !!on;
  if (strictEl) strictEl.checked = strictMode;
  if (strictWrap) strictWrap.classList.toggle("on", strictMode);
}

// 检测开关：初始状态从 /demo/data 的 detect 读，切换时先改后端再立刻 pollOnce。
// 关掉的项视觉线程根本不跑，结果一定是空的，页面不能显示成「未检测」。
var DET_FEATURES = ["line", "tags", "qr", "blocks", "rings", "lanes"];
var detectCfg = {line: false, tags: false, qr: true,
                 blocks: false, rings: false, lanes: false};

function setDetect(cfg) {
  DET_FEATURES.forEach(function (f) {
    var on = !!(cfg && cfg[f]);
    detectCfg[f] = on;
    var el = $("det-" + f);
    if (el) el.checked = on;
    var wrap = $("det-" + f + "-wrap");
    if (wrap) wrap.classList.toggle("on", on);
  });
}

async function onDetectChange(feature) {
  var el = $("det-" + feature);
  var on = !!(el && el.checked);
  detectCfg[feature] = on;
  var wrap = $("det-" + feature + "-wrap");
  if (wrap) wrap.classList.toggle("on", on);
  try {
    await fetch("/demo/detect?" + feature + "=" + (on ? "1" : "0"),
                {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

async function onDetectAll(on) {
  var want = {};
  DET_FEATURES.forEach(function (f) { want[f] = on; });
  setDetect(want);                       // 先乐观更新，后端失败下一轮会纠正
  var q = DET_FEATURES.map(function (f) {
    return f + "=" + (on ? "1" : "0");
  }).join("&");
  try {
    await fetch("/demo/detect?" + q, {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

// ---- 视频上的车道线画布 ----
// 共享视频上不画直线（主页面 / 也用这一路流），车道线在这里用检测内点描出来：
// 后端给的是「原始画面像素坐标」，按 video 的 naturalWidth/Height 和
// object-fit:contain 的实际显示区域换算，换分辨率/窗口大小都能对齐。
function drawLaneNote(ctx, text, color) {
  ctx.font = "bold 15px system-ui, -apple-system, 'Segoe UI', sans-serif";
  ctx.textBaseline = "middle";
  var tw = ctx.measureText(text).width;
  ctx.fillStyle = "rgba(8,12,16,0.62)";
  if (ctx.roundRect) {
    ctx.beginPath();
    ctx.roundRect(12, 12, tw + 22, 30, 9);
    ctx.fill();
  } else {
    ctx.fillRect(12, 12, tw + 22, 30);
  }
  ctx.fillStyle = color;
  ctx.fillText(text, 23, 28);
}

function drawLaneSide(ctx, pts, color, ox, oy, sx, sy) {
  var mapped = [];
  for (var i = 0; i < pts.length; i += 1) {
    var p = pts[i];
    if (!p || p.length < 2) continue;
    var x = Number(p[0]);
    var y = Number(p[1]);
    if (!isFinite(x) || !isFinite(y)) continue;
    mapped.push([ox + x * sx, oy + y * sy]);
  }
  if (!mapped.length) return;
  mapped.sort(function (a, b) { return a[1] - b[1]; });
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.beginPath();
  ctx.moveTo(mapped[0][0], mapped[0][1]);
  for (var j = 1; j < mapped.length; j += 1) ctx.lineTo(mapped[j][0], mapped[j][1]);
  ctx.stroke();
  ctx.fillStyle = color;
  for (var k = 0; k < mapped.length; k += 1) {
    ctx.beginPath();
    ctx.arc(mapped[k][0], mapped[k][1], 2.4, 0, Math.PI * 2);
    ctx.fill();
  }
}

function drawLanes(lanes, ready) {
  if (!laneCanvas || !camEl) return;
  try {
    var ew = camEl.clientWidth;
    var eh = camEl.clientHeight;
    if (!ew || !eh) return;
    var dpr = window.devicePixelRatio || 1;
    var pxw = Math.max(1, Math.round(ew * dpr));
    var pxh = Math.max(1, Math.round(eh * dpr));
    if (laneCanvas.width !== pxw || laneCanvas.height !== pxh) {
      laneCanvas.width = pxw;
      laneCanvas.height = pxh;
    }
    var ctx = laneCanvas.getContext("2d");
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, ew, eh);

    var nw = camEl.naturalWidth || 0;
    var nh = camEl.naturalHeight || 0;
    var left = (lanes && Array.isArray(lanes.left_pts)) ? lanes.left_pts : [];
    var right = (lanes && Array.isArray(lanes.right_pts)) ? lanes.right_pts : [];
    if (!detectCfg.lanes) {
      // 检测项关着：画布上也写「未启用」，别让人误以为车道线丢了
      drawLaneNote(ctx, "未启用", "rgba(138,151,163,0.95)");
      return;
    }
    if (!nw || !nh || (!left.length && !right.length)) {
      drawLaneNote(ctx, ready === false ? "双边线未就绪" : "未检测",
        ready === false ? "rgba(138,151,163,0.95)" : "rgba(255,92,82,0.95)");
      return;
    }
    // object-fit:contain 会把视频按 naturalWidth/Height 居中缩放；
    // 但 left_pts/right_pts 是原始检测帧（v.w × v.h，如 1280×720）坐标，
    // 而 /video 流会缩到 640×360，不能直接用 naturalWidth 当分母，否则整条线会放大 2 倍跑偏。
    var imgScale = Math.min(ew / nw, eh / nh);
    var dispW = nw * imgScale;
    var dispH = nh * imgScale;
    var ox = (ew - dispW) / 2;
    var oy = (eh - dispH) / 2;
    var vw = (lastFrameW > 0) ? lastFrameW : nw;
    var vh = (lastFrameH > 0) ? lastFrameH : nh;
    var sx = dispW / vw;
    var sy = dispH / vh;
    drawLaneSide(ctx, left, "#3ddc84", ox, oy, sx, sy);
    drawLaneSide(ctx, right, "#7dd3fc", ox, oy, sx, sy);
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

function ringRow(n, r) {
  if (!r) {
    var label = n ? "#" + n + " · 缺失" : "#? · 缺失";
    return '<tr><td class="miss">' + label + '</td><td class="miss">—</td>'
      + '<td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>';
  }
  var tag = n ? "#" + n : "#?";
  var dist = (r.dist === null || r.dist === undefined) ? "—" : num(r.dist, 0) + " mm";
  return '<tr><td class="big">' + tag + '</td>'
    + '<td class="big">' + fixed(r.cx, 0) + '</td>'
    + '<td>' + fixed(r.cy, 0) + '</td>'
    + '<td>' + fixed(r.radius, 1) + '</td>'
    + '<td>' + dist + '</td></tr>';
}

// 检测项关着时 C 卡片的占位行：三行都写「未启用」，不写「缺失」
function ringRowNA(n) {
  return '<tr><td class="miss">#' + n + ' · 未启用</td><td class="miss">—</td>'
    + '<td class="miss">—</td><td class="miss">—</td><td class="miss">—</td></tr>';
}

function render(d, ok, now) {
  var dt = clampNum((now - lastTs) / 1000, 0, 1.0);
  lastTs = now;

  var has = !!(ok && d && typeof d === "object");
  var v = (has && d.vision && typeof d.vision === "object") ? d.vision : {};
  var s = (has && d.serial && typeof d.serial === "object") ? d.serial : {};
  var online = !!(has && d.online);

  var net = $("net");
  if (net) {
    net.textContent = ok ? (has ? (online ? "在线" : "离线") : "无数据") : "数据中断";
    net.className = "pill " + ((has && online) ? "ok" : "bad");
  }
  setText("clock", new Date().toLocaleTimeString("zh-CN", {hour12: false}));

  var mode = has ? num(d.mode, -1) : -1;
  setText("st-mode", mode >= 0 ? (MODE_CN[mode] || ("模式 " + mode)) : "—");
  var age = num(v.age, -1);
  setText("st-age", (age >= 0 && age < 1e8) ? fixed(age, 2) + " s" : "—");
  var err = String(v.err || (has && d.error) || "");
  setText("st-err", err || "无");

  var w = num(v.w, 0), h = num(v.h, 0);
  if (w > 0 && h > 0) {
    lastFrameW = w;
    lastFrameH = h;
  }
  var nBlocks = Array.isArray(v.blocks) ? v.blocks.length : 0;
  var nRings = Array.isArray(v.rings) ? v.rings.length : 0;
  setText("vismeta", "画面 " + ((w && h) ? w + " × " + h : "—")
    + " · 线 offset " + fixed(v.line, 3)
    + " · conf " + fixed(v.conf, 2)
    + " · curve " + fixed(v.curve, 2)
    + " · 物料 " + nBlocks + " · 圆环 " + nRings);

  var m = (has && d.mission && typeof d.mission === "object") ? d.mission : {};
  var lift = (has && d.lift && typeof d.lift === "object") ? d.lift : null;
  setText("extra", "剧本 " + (m.active ? ((m.name || "运行中") + " " + fixed(m.t, 1) + "s") : "未运行")
    + (m.note ? "（" + m.note + "）" : "")
    + " · 升降 " + (lift ? ((lift.state_cn || "?") + " " + fixed(lift.pos, 1) + " mm") : "未上报"));

  // ---- ① 启动区二维码 ----
  var qrOn = !!detectCfg.qr;
  var qrRaw = String(v.qr || "");
  var qrTask = (v.qr_task && typeof v.qr_task === "object") ? v.qr_task : null;
  var qrParsed = qrTask || parseQr(qrRaw);
  var qColors = (qrParsed && Array.isArray(qrParsed.colors)) ? qrParsed.colors : [];
  var qRings = (qrParsed && Array.isArray(qrParsed.rings)) ? qrParsed.rings : [];
  var qrOk = !!(qrOn && qrRaw && qColors.length === 3 && qRings.length === 3);
  var qrSec = 0;
  if (qrOk) {
    if (T.qr.key !== qrRaw) { T.qr.key = qrRaw; T.qr.sec = 0; }
    T.qr.sec = T.qr.sec + dt;
    qrSec = T.qr.sec;
  } else {
    T.qr.key = "";
    T.qr.sec = 0;
  }
  setText("qr-raw", qrRaw || "—");
  setText("qr-colors", qColors.length
    ? qColors.map(function (c) { return COLOR_CN[c] || c; }).join(" → ")
    : (qrRaw ? "无法解析" : "—"));
  setText("qr-rings", qRings.length ? qRings.join(" → ") : (qrRaw ? "无法解析" : "—"));
  setText("qr-timer", qrOn ? Math.min(qrSec, QR_NEED).toFixed(1) + " / 5.0 s" : "—");
  setBar("qr-bar", qrOn ? qrSec / QR_NEED : 0, qrOn && qrSec >= QR_NEED);
  if (!qrOn) setBadge("qr-badge", "未启用", "idle");
  else if (qrSec >= QR_NEED) setBadge("qr-badge", "✓ 已锁定", "ok");
  else if (qrOk) setBadge("qr-badge", "识别中", "warn");
  else if (qrRaw) setBadge("qr-badge", "格式不对", "bad");
  else setBadge("qr-badge", "等待二维码", "idle");

  // ---- ② D 区双边车道线 ----
  var laneOn = !!detectCfg.lanes;
  var lanes = (v.lanes && typeof v.lanes === "object") ? v.lanes : null;
  var laneReady = v.lanes_ready !== false;
  var lLeft = lanes ? lanes.left : null;
  var lRight = lanes ? lanes.right : null;
  var hasL = lLeft !== null && lLeft !== undefined;
  var hasR = lRight !== null && lRight !== undefined;
  var dual = !!(lanes && hasL && hasR);
  var single = !!(lanes && !dual && (hasL || hasR));
  // 严格模式未通过过滤时整张卡片按「没有车道线」处理：数值清空、画布也不描，
  // 避免上一帧/异常字段残留成「单边」误导评委。
  var laneShown = (!laneOn || (strictMode && !dual)) ? null : lanes;
  T.lane.sec = (laneOn && dual) ? T.lane.sec + dt : 0;
  var laneSec = T.lane.sec;
  setText("lane-left", (laneShown && hasL) ? fixed(lLeft, 3) : "—");
  setText("lane-right", (laneShown && hasR) ? fixed(lRight, 3) : "—");
  setText("lane-center", laneShown ? fixed(laneShown.center, 3) : "—");
  setText("lane-width", laneShown ? fixed(laneShown.width, 3) : "—");
  setText("lane-conf", laneShown ? fixed(laneShown.confidence, 2) : "—");
  setText("lane-rows", (laneShown && laneShown.rows !== null
      && laneShown.rows !== undefined) ? String(laneShown.rows) : "—");
  setText("lane-timer", laneOn ? Math.min(laneSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("lane-bar", laneOn ? laneSec / HOLD_NEED : 0, laneOn && laneSec >= HOLD_NEED);
  if (!laneOn) setBadge("lane-badge", "未启用", "idle");
  else if (!laneReady) setBadge("lane-badge", "双边线未就绪", "idle");
  else if (strictMode) {
    // 严格模式：后端只放行证据够硬的双边线，没放行就是「未检测」，
    // 不再显示容易让人误判的「单边」。宽松模式保留旧的三态显示。
    setBadge("lane-badge", dual
      ? (laneSec >= HOLD_NEED ? "✓ 双边" : "双边")
      : "未检测", dual ? "ok" : "bad");
  }
  else if (dual) setBadge("lane-badge", laneSec >= HOLD_NEED ? "✓ 双边" : "双边", "ok");
  else if (single) setBadge("lane-badge", "单边", "warn");
  else setBadge("lane-badge", "未检测", "bad");
  lastLanes = laneShown;
  lastLaneReady = laneReady;
  drawLanes(laneShown, laneReady);

  // ---- ③ B 区三色物料 ----
  var blocks = Array.isArray(v.blocks) ? v.blocks : [];
  var byColor = {green: [], darkblue: [], lightblue: []};
  blocks.forEach(function (b) {
    if (b && byColor[b.color]) byColor[b.color].push(b);
  });
  var blkOn = !!detectCfg.blocks;
  var nColor = 0;
  COLOR_ORDER.forEach(function (color) {
    var list = byColor[color];
    if (!blkOn) {
      // 检测项关着：显示「未启用」，别伪装成「没看到物料」
      var offChip = document.querySelector('.chip[data-color="' + color + '"]');
      if (offChip) {
        offChip.classList.remove("on");
        var offSt = offChip.querySelector(".cstate");
        var offInfo = offChip.querySelector(".cnum");
        if (offSt) offSt.textContent = "未启用";
        if (offInfo) offInfo.textContent = "数量 — · offset —";
      }
      return;
    }
    if (list.length) nColor += 1;
    var chip = document.querySelector('.chip[data-color="' + color + '"]');
    if (!chip) return;
    chip.classList.toggle("on", list.length > 0);
    var st = chip.querySelector(".cstate");
    var info = chip.querySelector(".cnum");
    if (st) st.textContent = list.length ? ("已看到 ×" + list.length) : "未看到";
    if (info) {
      if (!list.length) {
        info.textContent = "数量 0 · offset —";
      } else {
        var near = list[0];
        list.forEach(function (b) {
          if (num(b.bottom, 0) > num(near.bottom, 0)) near = b;
        });
        info.textContent = "数量 " + list.length + " · offset " + fixed(near.offset, 2);
      }
    }
  });
  var allThree = nColor === 3;
  T.blocks.sec = (blkOn && allThree) ? T.blocks.sec + dt : 0;
  var blkSec = T.blocks.sec;
  setText("blk-timer", blkOn ? Math.min(blkSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("blk-bar", blkOn ? blkSec / HOLD_NEED : 0, blkOn && blkSec >= HOLD_NEED);
  if (!blkOn) setBadge("blk-badge", "未启用", "idle");
  else if (allThree && blkSec >= HOLD_NEED) setBadge("blk-badge", "✓ 三色齐全", "ok");
  else if (allThree) setBadge("blk-badge", "三色齐全 " + blkSec.toFixed(1) + "s", "warn");
  else setBadge("blk-badge", nColor + " / 3 种", "idle");

  // ---- ④ C 区数字与圆心 ----
  var rings = Array.isArray(v.rings) ? v.rings : [];
  var ringOn = !!detectCfg.rings;
  var found = {};
  var extras = [];
  if (ringOn) rings.forEach(function (r) {
    if (!r) return;
    var n = num(r.number, 0) | 0;
    if (n >= 1 && n <= 3) { if (!found[n]) found[n] = r; }
    else extras.push(r);
  });
  var nSeen = 0;
  var rows = [];
  var haveAll = true;
  [1, 2, 3].forEach(function (n) {
    if (!ringOn) {
      rows.push(ringRowNA(n));
      haveAll = false;
      return;
    }
    if (found[n]) nSeen += 1; else haveAll = false;
    rows.push(ringRow(n, found[n]));
  });
  // 严格模式只显示 1/2/3 三行，不出现 #?；宽松模式保留旧的可选行。
  if (!strictMode) {
    extras.slice(0, 3).forEach(function (r) { rows.push(ringRow(0, r)); });
  }
  var tbody = $("ring-rows");
  if (tbody) tbody.innerHTML = rows.join("");
  T.rings.sec = (ringOn && haveAll) ? T.rings.sec + dt : 0;
  var ringSec = T.rings.sec;
  setText("ring-timer", ringOn ? Math.min(ringSec, HOLD_NEED).toFixed(1) + " / 1.0 s" : "—");
  setBar("ring-bar", ringOn ? ringSec / HOLD_NEED : 0, ringOn && ringSec >= HOLD_NEED);
  if (!ringOn) setBadge("ring-badge", "未启用", "idle");
  else if (haveAll && ringSec >= HOLD_NEED) setBadge("ring-badge", "✓ 1/2/3 齐全", "ok");
  else if (haveAll) setBadge("ring-badge", "齐全 " + ringSec.toFixed(1) + "s", "warn");
  else setBadge("ring-badge", nSeen + " / 3", "idle");

  // ---- ⑤ 串口通讯 ----
  var sOnline = (s.online === undefined) ? online : !!s.online;
  var frames = num(s.frames, 0);
  if (sOnline) {
    if (T.serial.lastFrames < 0 || frames < T.serial.lastFrames) {
      T.serial.lastFrames = frames;
      T.serial.sec = 0;
    } else if (frames > T.serial.lastFrames) {
      T.serial.sec = T.serial.sec + dt;
      T.serial.lastFrames = frames;
    } else {
      T.serial.sec = Math.max(0, T.serial.sec - dt);
    }
  } else {
    T.serial.lastFrames = -1;
    T.serial.sec = 0;
  }
  var commOk = sOnline && T.serial.sec >= HOLD_NEED;
  setBadge("ser-badge", commOk ? "✓ 通讯正常" : (sOnline ? "在线 · 等数据" : "离线"),
    commOk ? "ok" : (sOnline ? "warn" : "bad"));
  setText("ser-online", sOnline ? "在线" : "离线");
  var sMode = num(s.mode, -1);
  setText("ser-mode", sMode >= 0 ? (MODE_CN[sMode] || ("模式 " + sMode)) : "—");
  setText("ser-sent", String(num(s.sent, 0)));
  setText("ser-frames", String(frames));
  var crc = num(s.crc_errors, 0);
  var crcEl = $("ser-crc");
  if (crcEl) {
    crcEl.textContent = String(crc);
    crcEl.className = "v" + (crc > 0 ? " bad" : "");
  }
  setText("ser-enc", num(s.enc_l, 0) + " / " + num(s.enc_r, 0));
  setText("ser-v", fixed(s.v_l, 1) + " / " + fixed(s.v_r, 1));
  setText("ser-tick", num(s.tick_ms, 0) + " ms");
  setText("ser-timer", Math.min(T.serial.sec, HOLD_NEED).toFixed(1) + " / 1.0 s");
  setBar("ser-bar", T.serial.sec / HOLD_NEED, commOk);
}

async function pollOnce() {
  var data = null;
  var good = false;
  try {
    var res = await fetch("/demo/data?t=" + Date.now(), {cache: "no-store"});
    if (!res.ok) throw new Error("HTTP " + res.status);
    data = await res.json();
    good = !!(data && typeof data === "object");
  } catch (e) {
    good = false;
    data = null;
  }
  // 服务端的 strict 是权威值：页面刷新、别人切换过都能对齐过来
  if (good && data && typeof data.strict === "boolean") {
    setStrict(data.strict);
  }
  // 检测开关同理：后端是权威值，别人切过 / 页面刷新后都能对齐
  if (good && data && data.detect && typeof data.detect === "object") {
    setDetect(data.detect);
  }
  try {
    render(data, good, performance.now());
  } catch (e) {
    // 渲染异常绝不能停掉轮询：页面保持最后一帧，不白屏
    if (window.console && console.error) console.error(e);
  }
}

async function poll() {
  await pollOnce();
  window.setTimeout(poll, POLL_MS);
}

// 勾选/取消「严格检测」：先改后端，再立刻拉一次数据，不用等下一轮 200ms
async function onStrictChange() {
  var on = !!(strictEl && strictEl.checked);
  setStrict(on);
  try {
    await fetch("/demo/strict?on=" + (on ? "1" : "0"), {cache: "no-store"});
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
  try {
    await pollOnce();
  } catch (e) {
    if (window.console && console.error) console.error(e);
  }
}

var camEl = $("cam");
var laneCanvas = $("lane-canvas");
if (camEl) {
  camEl.addEventListener("error", function () {
    window.setTimeout(function () { camEl.src = "/video?r=" + Date.now(); }, 2000);
  });
  // 视频第一帧到了才知道 naturalWidth/Height，这时按它重算一次画布
  camEl.addEventListener("load", function () { drawLanes(lastLanes, lastLaneReady); });
}
window.addEventListener("resize", function () { drawLanes(lastLanes, lastLaneReady); });

strictEl = $("strict");
strictWrap = $("strict-wrap");
if (strictEl) strictEl.addEventListener("change", onStrictChange);
setStrict(true);

DET_FEATURES.forEach(function (f) {
  var el = $("det-" + f);
  if (el) el.addEventListener("change", function () { onDetectChange(f); });
});
(function () {
  var all = $("det-all");
  var none = $("det-none");
  if (all) all.addEventListener("click", function () { onDetectAll(true); });
  if (none) none.addEventListener("click", function () { onDetectAll(false); });
})();

render(null, true, performance.now());
poll();
</script>
</body></html>
"""


class Handler(BaseHTTPRequestHandler):
    """极简 HTTP：一个页面 + 两个接口。故意不做鉴权——只在局域网内用。"""

    # BaseHTTPRequestHandler 默认是 HTTP/1.0，每个请求都会新建一条 TCP 连接。
    # 前端 20Hz 轮询 = 每秒 20 次三次握手，在省电 Wi-Fi 上会被放大成严重卡顿。
    # 改成 HTTP/1.1 后连接复用，握手一次就够。
    protocol_version = "HTTP/1.1"

    max_v = 0.4
    max_w = 1.5
    lift_cpm = 0.0
    lift_max = 0
    lf_speed = 200.0
    lift_duty_max = 1000
    mcu: MCU | None = None

    def log_message(self, *args) -> None:  # 静音，别刷屏
        pass

    def _send(self, code: int, body: bytes, ctype: str = "text/plain; charset=utf-8") -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        if self.path in ("/", "/index.html"):
            html = (
                PAGE.replace("__MAXV__", str(self.max_v))
                .replace("__MAXW__", str(self.max_w))
                .replace("__LIFTCPM__", f"{self.lift_cpm:g}" if self.lift_cpm else "")
                .replace("__LIFTMAX__", str(self.lift_max) if self.lift_max else "")
            )
            self._send(200, html.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path.split("?")[0] == "/demo":
            # 中期考核展示页：考核表五项集中在一页，给评委看
            self._send(200, DEMO_PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path.split("?")[0] == "/demo/data":
            # 字段固定、null 安全。这里再兜一层：_demo_payload 万一抛异常，
            # 也给页面一份结构齐全的空数据，绝不回 500 让页面白屏。
            try:
                body = json.dumps(_demo_payload(self.mcu), ensure_ascii=False)
            except Exception as exc:  # noqa: BLE001
                body = json.dumps(_demo_empty(f"{type(exc).__name__}: {exc}"),
                                  ensure_ascii=False)
            self._send(200, body.encode("utf-8"), "application/json; charset=utf-8")
        elif self.path.split("?")[0] == "/demo/detect":
            # 检测项开关：?line=1&tags=0...（只传变化的那几项也行）。
            # 值认不出来/参数不认识的直接忽略；任何异常都回 JSON，绝不 500。
            try:
                detect = _apply_detect_query(urlparse(self.path).query)
                body = {"ok": True, "detect": detect}
            except Exception as exc:  # noqa: BLE001 - 回 JSON，别让页面白屏
                body = {"ok": False, "detect": _detect_snapshot(),
                        "error": f"{type(exc).__name__}: {exc}"}
            self._send(200,
                       json.dumps(body, ensure_ascii=False).encode("utf-8"),
                       "application/json; charset=utf-8")
        elif self.path.split("?")[0] == "/demo/strict":
            # 考核页「严格检测」开关。GET 而不用 POST：手机上直接改 URL 也能切。
            # on 缺省/不认识时只回当前状态，不改任何东西。
            global _strict_display
            q = parse_qs(urlparse(self.path).query)
            raw = (q.get("on") or [""])[0].strip().lower()
            if raw in ("1", "true", "on", "yes"):
                _strict_display = True
            elif raw in ("0", "false", "off", "no"):
                _strict_display = False
            self._send(200,
                       json.dumps({"strict": bool(_strict_display)}).encode(),
                       "application/json; charset=utf-8")
        elif self.path.split("?")[0] == "/lf":
            # 循迹模块的轻量快照：页面按 60Hz 轮询，所以只回五个字段
            st = self.mcu.state if self.mcu else None
            body = {
                "mask": int(st.line_mask) if st else 0,
                "state": int(st.lf_state) if st else -1,
                "err": round(float(st.lf_error), 2) if st else 0.0,
                "t": int(st.tick_ms) if st else 0,
            }
            self._send(200, json.dumps(body).encode(), "application/json")
        elif self.path == "/state":
            st = self.mcu.state if self.mcu else None
            data = {
                "online": bool(self.mcu and self.mcu.is_online()),
                "mode": st.mode if st else -1,
                "lf_state": st.lf_state if st else -1,
                "v_l": st.v_l if st else 0,
                "v_r": st.v_r if st else 0,
                "error": _state.get("error", ""),
                "lift": _lift_payload(self.mcu),
                "mission": _mission_payload(),
                "vision": _vision_payload(),
            }
            self._send(200, json.dumps(data).encode(), "application/json")
        elif self.path.split("?")[0] == "/calib/overview":
            # 标定总览：所有标定项的值、来源、是否已标（GET，标定页打开就读）
            self._send(200, json.dumps(_calib_overview(), ensure_ascii=False).encode(),
                       "application/json")
        elif self.path.split("?")[0] == "/calib/status":
            # 相机标定状态（fx / 分辨率 / 重投影误差）+ 地面标定状态。标定页
            # 进来读一次，标完不用重启：distance 那边每次只 stat 一下文件。
            try:
                from vision import distance as _distance

                body = _distance.status()
                body["floor"] = _distance.floor_status()
            except Exception as exc:  # noqa: BLE001
                body = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
            # 标定页用它给「物料颜色标定」卡片显示提示文案；
            # 判断标准是视觉线程有没有在产出 raw_small（没接相机就是 False）。
            body["camera"] = _vision_snapshot().get("raw_small") is not None
            self._send(200, json.dumps(body, ensure_ascii=False).encode(), "application/json")
        elif self.path.split("?")[0] == "/calib/color":
            # 现采物料 HSV：取视觉线程缓存的去畸变小图，只统计中央 ROI，
            # 写 host/color_calib.json 并立即更新 vision.blocks.COLOR_RANGES。
            # 没有相机/像素太少都回 200 + {ok:false,msg}，绝不 500。
            q = parse_qs(urlparse(self.path).query)
            name = (q.get("name") or [""])[0].strip().lower()
            try:
                import vision.blocks as _blocks
            except Exception as exc:  # noqa: BLE001
                body = {"ok": False, "msg": f"物料模块不可用：{type(exc).__name__}: {exc}"}
            else:
                if name not in _blocks.BC_COLORS:
                    body = {"ok": False,
                            "msg": "name 只能是 green / darkblue / lightblue"}
                else:
                    snap = _vision_snapshot()
                    result = _color_range_from_roi(snap.get("raw_small"))
                    if not result.get("ok"):
                        body = result
                    else:
                        saved, save_msg = _blocks.save_color_range(
                            name, result["lower"], result["upper"])
                        body = {
                            "ok": bool(saved),
                            "name": name,
                            "lower": result["lower"],
                            "upper": result["upper"],
                            "median": result["median"],
                            "pixels": int(result["pixels"]),
                            "msg": save_msg,
                        }
            self._send(200, json.dumps(body, ensure_ascii=False).encode(),
                       "application/json; charset=utf-8")
        elif self.path.split("?")[0] == "/calib/color/reset":
            # 恢复出厂 HSV 范围并删掉 color_calib.json（可选功能，按钮在标定页）
            try:
                import vision.blocks as _blocks

                ok, msg = _blocks.reset_color_ranges()
                ranges = {
                    color: [[list(lo), list(hi)] for lo, hi in segments]
                    for color, segments in _blocks.COLOR_RANGES.items()
                }
                body = {"ok": bool(ok), "msg": msg, "ranges": ranges}
            except Exception as exc:  # noqa: BLE001
                body = {"ok": False,
                        "msg": f"恢复默认失败：{type(exc).__name__}: {exc}"}
            self._send(200, json.dumps(body, ensure_ascii=False).encode(),
                       "application/json; charset=utf-8")
        elif self.path.split("?")[0] == "/calib":
            html = CALIB_PAGE.replace("__TPM__", f"{params.TICKS_PER_METER:g}").replace(
                "__WB__", f"{params.WHEEL_BASE:g}"
            )
            self._send(200, html.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path.split("?")[0] == "/enc":
            st = self.mcu.state if self.mcu else None
            data = {
                "online": bool(self.mcu and self.mcu.is_online()),
                "enc_l": st.enc_l if st else 0,
                "enc_r": st.enc_r if st else 0,
            }
            self._send(200, json.dumps(data).encode(), "application/json")
        elif self.path.split("?")[0] == "/video":
            self._stream_video()
        elif self.path.split("?")[0] in ("/snapshot", "/jpg"):
            self._send_snapshot()
        else:
            self._send(404, b"not found")

    # -- 视频流 ---------------------------------------------------------
    def _write_part(self, data: bytes) -> None:
        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ")
        self.wfile.write(str(len(data)).encode())
        self.wfile.write(b"\r\n\r\n")
        self.wfile.write(data)
        self.wfile.write(b"\r\n")

    def _stream_video(self) -> None:
        """MJPEG 流。浏览器用 <img src="/video"> 就能直接显示。"""
        import cv2

        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

        global _video_clients
        with _video_lock:
            _video_clients += 1
        last = -1
        try:
            while True:
                snap = _vision_snapshot()
                frame = snap.get("frame")
                if frame is None:
                    self._write_part(_placeholder_jpeg())
                    time.sleep(0.5)
                    continue
                if snap["seq"] == last:
                    time.sleep(0.02)
                    continue
                last = snap["seq"]
                h, w = frame.shape[:2]
                if w > 640:
                    frame = cv2.resize(frame, (640, max(1, int(h * 640 / w))))
                ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                if not ok:
                    continue
                self._write_part(buf.tobytes())
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with _video_lock:
                _video_clients -= 1

    def _send_snapshot(self) -> None:
        """单张 JPEG，方便用脚本抓图看检测效果。"""
        import cv2

        snap = _vision_snapshot()
        frame = snap.get("frame")
        if frame is None:
            self._send(200, _placeholder_jpeg(), "image/jpeg")
            return
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            self._send(500, b"encode failed")
            return
        self._send(200, buf.tobytes(), "image/jpeg")

    def do_POST(self) -> None:  # noqa: N802
        u = urlparse(self.path)
        q = parse_qs(u.query)

        if u.path == "/estop":
            with _lock:
                _state.update(v=0.0, w=0.0, t=time.monotonic(), estop=True, lf=False)
            if self.mcu:
                self.mcu.estop()
            self._send(200, b'{"ok":true}')
            return

        if u.path == "/overlay":
            # 网页上的「画环」勾选框：只影响叠加，不影响检测和对准
            global DRAW_RING_OVERLAY
            DRAW_RING_OVERLAY = q.get("rings", ["1"])[0] != "0"
            self._send(
                200,
                json.dumps({"ok": True, "rings": DRAW_RING_OVERLAY}).encode(),
                "application/json",
            )
            return

        if u.path == "/limits":
            # 运行中改限幅：服务端仍然是最权威的一道夹子
            try:
                vmax = float(q.get("vmax", [str(self.max_v)])[0])
                wmax = float(q.get("wmax", [str(self.max_w)])[0])
                lmax = int(float(q.get("liftmax", ["1000"])[0]))
            except ValueError:
                self._send(400, json.dumps({"ok": False, "msg": "参数不对"}).encode(), "application/json")
                return
            vmax = max(0.05, min(2.0, vmax))
            wmax = max(0.1, min(4.0, wmax))
            lmax = max(100, min(1000, lmax))
            Handler.max_v = vmax
            Handler.max_w = wmax
            Handler.lift_duty_max = lmax
            self._send(
                200,
                json.dumps({"ok": True, "v_max": vmax, "w_max": wmax, "lift_max": lmax}).encode(),
                "application/json",
            )
            return

        if u.path == "/calib/move":
            # 车自己走/自己转，手不用碰车，轮子不会打滑
            try:
                v = float(q.get("v", ["0"])[0])
                w = float(q.get("w", ["0"])[0])
                ms = float(q.get("ms", ["1500"])[0])
            except ValueError:
                self._send(400, json.dumps({"ok": False, "msg": "参数不对"}).encode(), "application/json")
                return
            ms = max(100.0, min(15000.0, ms))
            with _calib_lock:
                _calib.update(v=v, w=w, until=time.monotonic() + ms / 1000.0)
            self._send(200, json.dumps({"ok": True, "v": v, "w": w, "ms": ms}).encode(), "application/json")
            return

        if u.path == "/calib/save":
            # 写 host/params.json：params.load_override() 启动时读它，
            # 所以标定结果不用改代码就能生效。
            data = {}
            if "tpm" in q:
                try:
                    data["TICKS_PER_METER"] = float(q["tpm"][0])
                except ValueError:
                    pass
            if "wb" in q:
                try:
                    data["WHEEL_BASE"] = float(q["wb"][0])
                except ValueError:
                    pass
            if "cpm" in q:
                try:
                    data["LIFT_COUNTS_PER_MM"] = float(q["cpm"][0])
                except ValueError:
                    pass
            if "liftmax" in q:
                try:
                    data["LIFT_MAX_MM"] = int(float(q["liftmax"][0]))
                except ValueError:
                    pass
            if not data:
                self._send(400, json.dumps({"ok": False, "msg": "没有数据"}).encode(), "application/json")
                return
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "params.json")
            old = {}
            try:
                with open(path, encoding="utf-8") as fh:
                    old = json.load(fh)
            except Exception:  # noqa: BLE001
                old = {}
            old.update(data)
            try:
                with open(path, "w", encoding="utf-8") as fh:
                    json.dump(old, fh, ensure_ascii=False, indent=2)
            except Exception as exc:  # noqa: BLE001
                self._send(500, json.dumps({"ok": False, "msg": str(exc)}).encode(), "application/json")
                return
            self._send(200, json.dumps({"ok": True, "path": path, "data": old}).encode(), "application/json")
            return

        if u.path == "/mission/reload":
            # 前端「重新加载」按钮：强制热加载 api.py，并试编译一遍 mission.py
            ok, msg = _reload_api(force=True)
            err = ""
            try:
                _load_mission("a", check_only=True)
            except RuntimeError as exc:
                err = str(exc)
            self._send(
                200,
                json.dumps({"ok": ok and not err, "api": msg, "error": err},
                           ensure_ascii=False).encode(),
                "application/json",
            )
            return

        if u.path == "/mission":
            # 跑剧本：mission.py 里的 start_a / start_b / ... 由用户自己写
            name = q.get("name", [""])[0].strip()
            if name not in MissionLink.FUNCS:
                self._send(
                    400,
                    json.dumps({"ok": False, "msg": f"没有这个剧本：{name}"}, ensure_ascii=False).encode(),
                    "application/json",
                )
                return
            ok, msg = _mission_start(name)
            self._send(
                200,
                json.dumps({"ok": ok, "msg": msg, "mission": _mission_payload()},
                           ensure_ascii=False).encode(),
                "application/json",
            )
            return

        if u.path == "/mission/stop":
            _mission_stop("网页停止")
            self._send(
                200,
                json.dumps({"ok": True, "mission": _mission_payload()}).encode(),
                "application/json",
            )
            return
        if u.path == "/lf/start":
            # 基础循迹：把控制权交给下位机循迹模块（原来的「基础」区）
            if not self.mcu:
                self._send(200, json.dumps({"ok": False, "msg": "没有链路"}).encode(), "application/json")
                return
            self.mcu.start_line_follow()
            with _lock:
                _state["lf"] = True
            self._send(200, json.dumps({"ok": True}).encode(), "application/json")
            return

        if u.path == "/lf/stop":
            with _lock:
                _state["lf"] = False
            if self.mcu:
                self.mcu.stop()
            self._send(200, json.dumps({"ok": True}).encode(), "application/json")
            return

        if u.path == "/lift":
            if not self.mcu:
                self._send(
                    200, json.dumps({"ok": False, "msg": "没有链路"}).encode(), "application/json"
                )
                return
            action = q.get("action", [""])[0]
            try:
                if action == "move":
                    self.mcu.lift_move(int(round(float(q.get("mm", ["0"])[0]))))
                elif action == "zero":
                    # 固件要求先下发标定才允许标零，否则回「未标定」。
                    # 页面上直接点「标零」时这里兜底补一条 config，别让人白点。
                    lift = self.mcu.lift
                    if lift is None or not getattr(lift, "configured", False):
                        if params.LIFT_COUNTS_PER_MM > 0 and params.LIFT_MAX_MM > 0:
                            self.mcu.lift_config(
                                params.LIFT_COUNTS_PER_MM, params.LIFT_MAX_MM
                            )
                            time.sleep(0.25)  # 给固件一拍时间把 config 落下去
                    self.mcu.lift_set_zero()
                elif action == "stop":
                    self.mcu.lift_stop()
                elif action == "jog":
                    pwm = int(round(float(q.get("pwm", ["0"])[0])))
                    self.mcu.lift_jog(max(-1000, min(1000, pwm)))
                elif action == "config":
                    cpm = float(q.get("cpm", ["0"])[0])
                    max_mm = int(round(float(q.get("max", ["0"])[0])))
                    if cpm <= 0 or max_mm <= 0:
                        raise ValueError("counts/mm 和行程都要大于 0")
                    self.mcu.lift_config(cpm, max_mm)
                else:
                    self._send(
                        400, json.dumps({"ok": False, "msg": "未知动作"}).encode(), "application/json"
                    )
                    return
            except (TypeError, ValueError) as exc:
                self._send(
                    200, json.dumps({"ok": False, "msg": str(exc)}).encode(), "application/json"
                )
                return
            # 回复里带的是上一帧状态（新指令的结果要等下一帧 0x82 才回来）
            self._send(
                200,
                json.dumps({"ok": True, "lift": _lift_payload(self.mcu)}).encode(),
                "application/json",
            )
            return

        if u.path == "/cmd":
            try:
                v = float(q.get("v", ["0"])[0])
                w = float(q.get("w", ["0"])[0])
                dead = q.get("dead", ["0"])[0] == "1"
                cid = q.get("cid", [""])[0][:16]
            except ValueError:
                self._send(400, b'{"ok":false}')
                return

            now = time.monotonic()

            # 单主控仲裁：避免两个页面同时 20Hz 上报互相覆盖。
            # 但只要当前主控处于空闲/停机（v=w=0 或 estop），另一页一推杆（非零且非 dead）
            # 必须立刻无缝接管，绝不能被后台空转页永久锁死。
            active_drive = (not dead) and (abs(v) > 1e-6 or abs(w) > 1e-6)
            with _lock:
                cur_idle = (
                    (abs(_state["v"]) < 1e-6 and abs(_state["w"]) < 1e-6)
                    or bool(_state["estop"])
                    or (now - _state["t"]) >= CMD_TIMEOUT
                )
                if cid and _active["cid"] and cid != _active["cid"]:
                    if (now - _active["t"] < TAKEOVER_S) and not (active_drive and cur_idle):
                        self._send(
                            200,
                            json.dumps(
                                {
                                    "ok": True,
                                    "ignored": True,
                                    "online": bool(self.mcu and self.mcu.is_online()),
                                    "lift": _lift_payload(self.mcu),
                                }
                            ).encode(),
                            "application/json",
                        )
                        return
                if cid:
                    _active["cid"] = cid
                _active["t"] = now

            # 服务端二次限幅：前端被改也超不过上限
            v = max(-self.max_v, min(self.max_v, v))
            w = max(-self.max_w, min(self.max_w, w))
            if dead:
                v = w = 0.0

            # 摇杆一动就抢回控制权：区域任务/剧本跑着的时候人手推杆必须能接管。
            # 注意这里必须真的**动了杆**（v/w 非零）才抢，否则网页 20Hz 的
            # 空闲上报（v=w=0）会每秒几十次把刚启动的剧本打掉。
            if v or w:
                with _lock:
                    _state["lf"] = False
                _mission_stop("摇杆接管，剧本已停止")

            with _lock:
                _state["v"] = v
                _state["w"] = w
                _state["t"] = time.monotonic()
                # 只有用户真正操作（dead=0）才解除急停锁存；
                # 急停期间前端一直发 dead=1，锁存得以保持。
                if not dead:
                    _state["estop"] = False

            online = bool(self.mcu and self.mcu.is_online())
            self._send(
                200,
                json.dumps(
                    {
                        "ok": online,
                        "online": online,
                        "error": _state.get("error", ""),
                        "lift": _lift_payload(self.mcu),
                                        "mission": _mission_payload(),
                        "vision": _vision_payload(),
                    }
                ).encode(),
                "application/json",
            )
            return

        self._send(404, b"not found")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="android", help="串口：android / /dev/ttyUSB0 / sim")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--v-max", type=float, default=0.40, help="线速度上限 m/s")
    ap.add_argument("--w-max", type=float, default=1.50, help="角速度上限 rad/s")
    ap.add_argument("--lift-cpm", type=float, default=0.0, help="升降标定值 counts/mm，0 表示还没标")
    ap.add_argument("--lift-max", type=int, default=0, help="升降软件行程上限 mm，0 表示还没标")
    ap.add_argument("--lf-speed", type=float, default=120.0, help="循迹模块前进速度 mm/s，默认与固件一致")
    ap.add_argument("--save-frames", default="", help="每隔 --save-every 帧把检测输入画面存到该目录（默认去畸变后；--no-undistort 时是相机原图）")
    ap.add_argument("--save-every", type=int, default=10, help="--save-frames 的抽帧间隔（帧），默认 10")
    ap.add_argument(
        "--camera",
        default="",
        help="相机：uvc（USB 摄像头走 libuvc）/ 0（本机 V4L2）/ MJPEG URL / 本地视频文件（循环，测试用）；不给就不开视觉",
    )
    ap.add_argument(
        "--undistort",
        dest="undistort",
        action="store_true",
        default=None,
        help="强制开启去畸变（默认：有标定文件且畸变系数非零就自动开）",
    )
    ap.add_argument(
        "--no-undistort",
        dest="undistort",
        action="store_false",
        help="关闭去畸变（调试用：想看到原始画面时）",
    )
    ap.add_argument(
        "--no-ring-overlay",
        dest="ring_overlay",
        action="store_false",
        help="网页画面上不画圆环（默认只画控制器会用到的三个）",
    )
    ap.add_argument(
        "--cam-size",
        default="1280x720",
        help="相机分辨率 WxH，要和标定一致（默认 1280x720；设备不支持时会退回它自己的默认）",
    )
    args = ap.parse_args()

    global DRAW_RING_OVERLAY
    DRAW_RING_OVERLAY = args.ring_overlay

    try:
        cam_w, cam_h = (int(v) for v in args.cam_size.lower().replace("*", "x").split("x"))
    except Exception:  # noqa: BLE001
        raise SystemExit(f"--cam-size 格式不对：{args.cam_size}（应该像 1280x720）")

    params.load_override()
    # 轮距只影响上位机换算转角；差一倍的话 turn_left(90) 会转成 45/180
    if not (0.17 <= params.WHEEL_BASE <= 0.35):
        print(f"  [warn] WHEEL_BASE={params.WHEEL_BASE:.4f} m 看起来不对"
              "（模型值 0.252）：转角会差一倍，先量两轮接地点中心距", flush=True)

    link = link_mod.open_link(args.port, args.baud)
    mcu = MCU(link, params.WHEEL_BASE)

    Handler.max_v = args.v_max
    Handler.max_w = args.w_max
    Handler.lift_cpm = args.lift_cpm
    Handler.lift_max = args.lift_max
    Handler.lf_speed = args.lf_speed
    Handler.mcu = mcu

    # ---- 手机 IMU：btbridge 在 9000 端口顺带转发 FB_IMU ----
    global _yaw
    from imu import YawTracker

    _yaw = YawTracker()

    # ---- 剧本：mission.py 里的 start_xxx() 由 api.py 的原语拼出来 ----
    global _mission_link, _api_mtime
    _mission_link = MissionLink(mcu, default_lf_speed=args.lf_speed)
    import api as api_mod

    api_mod.bind(_mission_link)
    try:  # 记下当前 api.py 的时间戳，之后变了就热加载
        _api_mtime = os.path.getmtime(api_mod.__file__)
    except OSError:
        _api_mtime = None

    # ---- 视觉线程：只有给了 --camera 才开，否则区域任务只能靠红外 ----
    cam = None
    vision_stop = threading.Event()
    if args.camera:
        try:
            from vision import BlockDetector, Camera, LineDetector, QRReader
            from vision.rings import RingDetector
            from vision.tags import TagDetector

            # uvc = USB 摄像头走 libuvc；数字 = 本机 V4L2；其它当 URL 处理
            if args.camera.lower() in ("uvc", "usb"):
                from vision.uvc import UvcCamera

                cam = UvcCamera(width=cam_w, height=cam_h)
            elif args.camera.isdigit():
                cam = Camera(int(args.camera), width=cam_w, height=cam_h)
            else:
                cam = Camera(args.camera)

            # 去畸变不在这里建：要等第一帧拿到真实分辨率（见 _build_undistorter）
            threading.Thread(
                target=_vision_worker,
                args=(cam, LineDetector(), BlockDetector(), RingDetector(),
                      TagDetector(), QRReader(), args.undistort, vision_stop,
                      args.save_frames, args.save_every),
                name="vision",
                daemon=True,
            ).start()
        except Exception as exc:  # noqa: BLE001
            print(f"  [warn] 视觉不可用，区域任务只能靠红外：{exc}", flush=True)
            cam = None

    httpd = ThreadingHTTPServer(("0.0.0.0", args.http_port), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    mcu.set_mode(p.MODE_MANUAL)
    print(f"遥控已启动：http://<本机IP>:{args.http_port}")
    print(f"  线速度上限 {args.v_max} m/s，角速度上限 {args.w_max} rad/s")
    print("  Ctrl-C 退出")

    last_print = time.monotonic()
    t_loop = time.monotonic()
    last_lf_speed: float | None = None
    lift_cfg_sent = False
    errors = 0
    while True:
        try:
            now = time.monotonic()
            dt = max(1e-3, now - t_loop)
            t_loop = now

            with _lock:
                fresh = (now - _state["t"]) < CMD_TIMEOUT
                latched = _state["estop"]
                v = _state["v"] if fresh else 0.0
                w = _state["w"] if fresh else 0.0
                lf_active = bool(_state.get("lf", False))

            with _calib_lock:
                calib_active = now < _calib["until"]
                calib_v, calib_w = _calib["v"], _calib["w"]

            # 手机 IMU：投影到重力方向积分成航向（装歪了也能用）
            if _yaw is not None:
                imu_sample = getattr(link, "imu", None)
                if imu_sample is not None:
                    try:
                        _yaw.update(imu_sample)
                    except Exception:  # noqa: BLE001 - IMU 坏了不能拖垮控制回路
                        pass

            # 升降标定：链路上线就下发一次，别等到进区/进剧本才发。
            # 固件要求先 config 才允许 set_zero / move，否则回「未标定」。
            if not lift_cfg_sent and params.LIFT_COUNTS_PER_MM > 0 and mcu.is_online():
                mcu.lift_config(params.LIFT_COUNTS_PER_MM, params.LIFT_MAX_MM)
                lift_cfg_sent = True

            if latched:
                # 急停锁定中：只发零速，不碰模式，MCU 停在 ESTOP。
                # 正在跑的剧本也趁机叫停（它会抛 Stopped 退出，不会卡着）。
                if _mission_link is not None and _mission_link.active():
                    _mission_stop("急停")
                link.send_vel(0.0, 0.0)
            elif calib_active:
                # 标定运动优先：车自己走，不用手推，不会打滑
                mcu.manual(calib_v, calib_w)
            elif _mission_link is not None and _mission_link.active():
                # 剧本模式：剧本只改期望值，真正下发在这里（50Hz 不中断，
                # 剧本 wait 多久都不会让下位机看门狗刹车）
                _mission_link.pump(mcu)
            elif lf_active:
                # 基础循迹：主循环只补发 line follow，绝不能被下面的 manual 覆盖
                mcu.start_line_follow()
            else:
                # MANUAL 模式按设计就是 50Hz 持续下发，不做去重——
                # 去重会导致"从急停恢复后模式切不回来"
                mcu.manual(v, w)

            mcu.poll()
            mcu.keepalive()

            if now - last_print > 2.0:
                last_print = now
                st = mcu.state
                if st is not None:
                    print(f"  {st.describe()}", flush=True)
                elif not mcu.is_online():
                    print("  等下位机遥测中…（检查接线/波特率/是否已烧录）", flush=True)

            if errors:
                print(f"  链路已恢复（此前连续失败 {errors} 次）", flush=True)
                errors = 0
            _state["error"] = ""

            time.sleep(0.02)

        except KeyboardInterrupt:
            print("\n退出中…", flush=True)
            break
        except Exception as exc:  # noqa: BLE001
            # 单次 USB/串口异常不能让整个进程退出：http.server 是 daemon 线程，
            # 主线程一死服务就没了，浏览器看到的就是"断连"。
            errors += 1
            msg = f"{type(exc).__name__}: {exc}"
            _state["error"] = msg
            print(f"  [异常 {errors}] {msg}", flush=True)
            if errors >= 40:
                print("连续失败过多，退出（检查和下位机的连线）", flush=True)
                break
            time.sleep(0.1)

    # 收尾：先急停、再切 IDLE，最后才关串口
    try:
        mcu.estop()
        mcu.stop()
    except Exception:  # noqa: BLE001
        pass
    vision_stop.set()
    if cam is not None:
        try:
            cam.close()
        except Exception:  # noqa: BLE001
            pass
    httpd.shutdown()
    link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

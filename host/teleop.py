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
from collections import deque
import json
import os

# 限制底层 OpenMP / BLAS 线程数，避免在手机 8 核大小核架构下与 OpenCV/Python 争抢导致发热降频
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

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
    #: 手动「基础循迹」模式下脱线超时是否自动停车并用相机限角找线
    "lf_recover": False,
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
QR_EVERY = 10

#: 视觉线程目标帧率（Hz）：有任意检测开启或有人看视频时保持 20Hz 低延迟，
#: 全关且无人看画面时降到 5Hz 让手机降温省电。
VISION_ACTIVE_FPS = 20.0
VISION_IDLE_FPS = 5.0

#: UVC 摄像头断流自动重连阈值与重试冷却时间（秒）：USB 闪断重枚举后自动恢复。
VISION_REOPEN_TIMEOUT = 4.0
VISION_REOPEN_COOLDOWN = 3.0

#: 网页 /video MJPEG 推流帧率上限（Hz），与视觉检测线程完全解耦。
VIDEO_STREAM_FPS = 10.0

#: OpenCV 内部工作线程数上限（手机 ARM 大小核推荐 2，避免 8 线程争抢）。
OPENCV_NUM_THREADS = max(1, int(os.environ.get("OPENCV_NUM_THREADS", "2")))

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
    #: 抗干扰单黑胶带检测结果（vision.line.LineBand），随 "line" 开关一起更新。
    "line_band": None,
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
    #: 去畸变后的干净原始画面引用（零拷贝），标定页现采 HSV 时按需缩放。
    "raw_frame": None,
    #: 兼容旧字段：标定页现采 HSV 缓存小图，不再在视觉线程每帧无条件缩放。
    "raw_small": None,
    #: 视觉线程这一帧用的检测开关快照（vision.detect_config.snapshot()）。
    #: 页面据此区分「没开」和「开了但没检测到」。
    "detect": dict(_DETECT_DEFAULT),
}
_vision_lock = threading.Lock()

#: 正在看视频流的客户端数。没人看就跳过画框拷贝与 JPEG 编码，省 CPU。
_video_clients = 0
_video_lock = threading.Lock()
#: 多端共享的 /video JPEG 编码缓存，同一帧 seq 只缩放编码一次。
_video_jpeg_cache: dict = {"seq": -1, "data": b""}
_placeholder_cache: bytes | None = None

#: 清除二维码缓存触发事件：调用 _clear_qr() 后视觉线程下一帧立刻清空 qr_text 并重扫。
_qr_reset_event = threading.Event()

#: 轻量“黑匣子”环形事件缓冲（10Hz × 300 帧 ≈ 最近 30 秒关键状态，赛场排错用）。
_blackbox: deque[dict] = deque(maxlen=300)
_blackbox_lock = threading.Lock()


def _clear_qr() -> None:
    """清除已缓存的任务二维码，通知视觉线程重新扫描。"""
    _qr_reset_event.set()
    with _vision_lock:
        _vision["qr"] = ""


def _faults_payload(mcu: "MCU | None") -> dict:
    """提取下位机状态字中的关键故障/告警标志（低电压/堵转/看门狗/急停/编码器）。

    注意：STM32 固件 app_comm.c 中 ST_ENCODER（bit 0 = 1）表示编码器正常启用，
    因此仅在下位机在线且 ST_ENCODER 为 0 时才标记 encoder_err=True。

    参数：
        mcu：MCU 控制器实例，可为 None。
    返回：
        dict：包含 low_volt / stall / watchdog / estop / encoder_ok / encoder_err / status。
    """
    st = mcu.state if mcu is not None else None
    online = bool(mcu is not None and mcu.is_online() and st is not None)
    bits = int(st.status) if st is not None else 0
    encoder_ok = bool(bits & p.ST_ENCODER)
    return {
        "status": bits,
        "low_volt": bool(bits & p.ST_LOW_VOLT),
        "stall": bool(bits & p.ST_STALL),
        "watchdog": bool(bits & p.ST_WATCHDOG),
        "estop": bool(bits & p.ST_ESTOP),
        "encoder_ok": encoder_ok,
        "encoder_err": bool(online and not encoder_ok),
    }


def _blackbox_record(mcu: "MCU | None") -> None:
    """按 10Hz 向内存环形缓冲区记录一条紧凑遥测，供异常复盘导出。"""
    st = mcu.state if mcu is not None else None
    snap = _vision_snapshot()
    m = _mission_payload()
    corner_obj = snap.get("corner")
    lanes_obj = snap.get("lanes")
    entry = {
        "ts": round(time.time(), 3),
        "mode": int(st.mode) if st is not None else -1,
        "v_l": round(float(st.v_l), 3) if st is not None else 0.0,
        "v_r": round(float(st.v_r), 3) if st is not None else 0.0,
        "enc_l": int(st.enc_l) if st is not None else 0,
        "enc_r": int(st.enc_r) if st is not None else 0,
        "ir": int(st.line_mask) if st is not None else 0,
        "status": int(st.status) if st is not None else 0,
        "yaw": round(_yaw.yaw_deg(), 2) if _yaw is not None else 0.0,
        "mission": m["name"] if m["active"] else "",
        "note": m["note"],
        "blocks": len(snap.get("blocks") or []),
        "rings": len(snap.get("rings") or []),
        "corner": None if corner_obj is None else str(corner_obj.direction),
        "lanes": None if lanes_obj is None else round(float(_obj_get(lanes_obj, "center", 0.0) or 0.0), 3),
    }
    with _blackbox_lock:
        _blackbox.append(entry)


def _blackbox_dump(reason: str = "manual") -> tuple[str, int]:
    """把最近 30 秒的黑匣子环形缓冲落盘到 host/logs/ 目录（JSONL 格式）。

    参数：
        reason：触发导出原因标签（用于文件名）。
    返回：
        (保存文件路径字符串, 导出条数)；无数据或写入失败时路径为空串。
    """
    with _blackbox_lock:
        rows = list(_blackbox)
    if not rows:
        return "", 0
    safe_reason = "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in str(reason))[:24] or "dump"
    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_dir = Path(__file__).resolve().with_name("logs")
    try:
        log_dir.mkdir(parents=True, exist_ok=True)
        out_path = log_dir / f"blackbox_{stamp}_{safe_reason}.jsonl"
        text = "\n".join(json.dumps(r, ensure_ascii=False) for r in rows) + "\n"
        out_path.write_text(text, encoding="utf-8")
        return str(out_path.name), len(rows)
    except OSError:
        return "", 0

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
_lane_warned: set[str] = set()


def _dual_detect(frame):
    """跑一遍 D 区双边车道线检测；出错返回 None，不影响视觉线程。"""
    try:
        from vision.line import detect_dual_lanes

        return detect_dual_lanes(frame)
    except Exception as exc:  # noqa: BLE001
        if "detect" not in _lane_warned:
            _lane_warned.add("detect")
            print(f"  [warn] 双边线 detect 出错（只提示一次）：{type(exc).__name__}: {exc}", flush=True)
        return None


def _finish_detect(frame):
    """D 区蓝色启停区检测（仅开 lanes 时顺带运行，<1ms）；出错返回 None。"""
    try:
        from vision.line import detect_finish_zone

        return detect_finish_zone(frame)
    except Exception as exc:  # noqa: BLE001
        if "finish" not in _lane_warned:
            _lane_warned.add("finish")
            print(f"  [warn] 蓝色启停区检测出错（只提示一次）：{type(exc).__name__}: {exc}", flush=True)
        return None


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

    # 限制 OpenCV 内部线程池规模，防止手机端多线程并发调用触发大小核调度风暴
    try:
        cv2.setNumThreads(OPENCV_NUM_THREADS)
    except Exception:  # noqa: BLE001
        pass

    last_seq = -1
    last_frame_t = time.monotonic()
    last_reopen_t = 0.0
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
        t_frame = time.monotonic()
        try:
            if _qr_reset_event.is_set():
                _qr_reset_event.clear()
                qr_text = ""
            frame, seq = cam.read()
            if frame is None or seq == last_seq:
                if (
                    hasattr(cam, "reopen")
                    and (t_frame - last_frame_t) >= VISION_REOPEN_TIMEOUT
                    and (t_frame - last_reopen_t) >= VISION_REOPEN_COOLDOWN
                ):
                    last_reopen_t = t_frame
                    print(
                        f"  [warn] 相机连续 {t_frame - last_frame_t:.1f}s 无新帧，尝试自动重连…",
                        flush=True,
                    )
                    try:
                        cam.reopen()
                        last_seq = -1
                        last_frame_t = time.monotonic()
                        with _vision_lock:
                            _vision["err"] = ""
                        print("  [info] 相机自动重连成功", flush=True)
                    except Exception as reopen_exc:  # noqa: BLE001
                        msg = f"相机重连失败：{reopen_exc}"
                        print(f"  [warn] {msg}", flush=True)
                        with _vision_lock:
                            _vision["err"] = msg
                stop_evt.wait(0.01)
                continue
            last_seq = seq
            last_frame_t = t_frame
            frame_no += 1
            # 每帧只读一次检测开关快照和视频客户端状态：网页切开关，下一帧就生效。
            cfg = detect_config.snapshot()
            has_viewers = _video_clients > 0
            any_detect = bool(
                cfg["line"]
                or cfg["lanes"]
                or cfg["blocks"]
                or cfg["rings"]
                or cfg["tags"]
                or (cfg["qr"] and not qr_text)
            )
            need_undist = any_detect or has_viewers or (save_dir is not None)
            # 第一帧到了才知道相机真实分辨率，去畸变器按它建（不是按标定尺寸）
            if need_undist and not und_tried and undistort is not False:
                und_tried = True
                undist = _build_undistorter(frame, undistort)
            # 先拉直再检测：圆环才像圆、tag 角点才不弯、横向偏移才和角度成正比；
            # 空闲且无人看画面时跳过 720p remap，让手机快速散热。
            if need_undist and undist is not None:
                frame = undist(frame)
            if save_dir is not None and (frame_no - 1) % save_every == 0:
                ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                if ok:
                    buf.tofile(str(save_dir / f"frame_{frame_no:06d}.jpg"))
            det = line_det.detect(frame) if cfg["line"] else None
            # LineDetector.detect() 已统一走抗干扰黑带检测，避免重复跑一遍全分辨率阈值
            band_det = det if (det is not None and hasattr(det, "y_bottom")) else None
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
            # 无人看 /video 时跳过画框与整图拷贝；有人看时只在对应列表非空才叠加绘制。
            if has_viewers:
                shown_rings = ([] if not DRAW_RING_OVERLAY
                               else sorted(rings_display, key=lambda r: r.radius,
                                           reverse=True)[:3])
                annotated = frame
                if blocks:
                    annotated = draw_blocks(annotated, blocks)
                if shown_rings:
                    annotated = draw_rings(annotated, shown_rings)
                if tags:
                    annotated = draw_tags(annotated, tags)
            else:
                annotated = frame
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
                    line_band=band_det,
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
                    raw_frame=frame,
                    raw_small=None,
                )
            # 动态节奏：有检测或视频观看时 20Hz 保低延迟，全关且无人看画面时降到 5Hz 降温
            target_fps = VISION_ACTIVE_FPS if (any_detect or has_viewers) else VISION_IDLE_FPS
            remain = (1.0 / max(1.0, target_fps)) - (time.monotonic() - t_frame)
            if remain > 0.002:
                stop_evt.wait(remain)
        except Exception as exc:  # noqa: BLE001
            with _vision_lock:
                _vision["err"] = f"{type(exc).__name__}: {exc}"
            stop_evt.wait(0.2)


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
        # 顺手处理参数文件变更（若主循环还没轮到），再只读 JSON 做来源标注
        _reload_params(mcu=_mission_link.mcu if _mission_link is not None else None)
        over = params.read_override() or {}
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


def _gyro_turn_enabled() -> bool:
    """判断当前是否启用了手机陀螺仪转向。

    参数：
        无。
    返回：
        bool：params.TURN_SENSOR 非 "encoder" 时返回 True，否则返回 False。
    """
    mode = str(getattr(params, "TURN_SENSOR", "encoder")).strip().lower()
    return mode != "encoder"


def _set_gyro_turn(enabled: bool) -> str:
    """切换转向传感器模式（WebUI 陀螺仪开关调用）。

    参数：
        enabled：True 切为 "gyro"（优先陀螺仪，离线自动退回编码器）；
                 False 切为 "encoder"（强制使用编码器）。
    返回：
        str：切换后的 params.TURN_SENSOR 字符串值。
    """
    global _turn_sensor_runtime
    mode = "gyro" if enabled else "encoder"
    params.TURN_SENSOR = mode
    _turn_sensor_runtime = mode
    return mode


def _imu_payload() -> dict | None:
    """手机 IMU 的航向摘要（给网页显示）。没 IMU 就是 None。

    返回：
        dict | None：含 yaw/age/ready/bias_dps/sign/use_gyro；从未收到 IMU 帧时 age 为 None。
    """
    if _yaw is None:
        return None
    age = _yaw.age()
    return {
        "yaw": round(_yaw.yaw_deg(), 1),
        "age": None if age >= 1e6 else round(age, 2),
        "ready": _yaw.ready(),
        "bias_dps": round(__import__("math").degrees(_yaw.bias), 2),
        "sign": 1 if _yaw.sign > 0 else -1,
        "use_gyro": _gyro_turn_enabled(),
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

#: params.py / params.json 的 mtime 快照；None 表示还没建立基准
_params_stamp: tuple[int | None, int | None] | None = None
#: 每次参数重载成功加一；主循环据此重发升降标定
_params_generation = 0
#: 参数重载的串行锁（主循环、HTTP 线程都可能触发）
_params_check_lock = threading.RLock()
#: 最近一次参数重载失败原因（空=正常）
_params_reload_error = ""
#: WebUI 陀螺仪开关是运行时状态：如果 params 文件没改 TURN_SENSOR，重载后保留它
_turn_sensor_runtime: str | None = None
_turn_sensor_file: str = "encoder"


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


def _params_stamp_now() -> tuple[int | None, int | None]:
    """返回 params.py / params.json 的纳秒 mtime；缺文件用 None。"""
    py_file = getattr(params, "__file__", None)
    if not py_file:
        return (None, None)
    py = Path(py_file)

    def mtime(p: Path) -> int | None:
        try:
            return p.stat().st_mtime_ns
        except OSError:
            return None

    return (mtime(py), mtime(py.with_name("params.json")))


def _remember_params_stamp() -> None:
    """启动时记下参数文件基准，避免把刚加载的文件再 reload 一次。"""
    global _params_stamp, _turn_sensor_file
    _params_stamp = _params_stamp_now()
    _turn_sensor_file = str(getattr(params, "TURN_SENSOR", "encoder"))


def _apply_reloaded_params(mcu=None) -> None:
    """把新参数同步到启动时已经缓存旧值的运行时对象。

    - MCU.wheel_base 是构造时传进去的旧轮距，必须改；
    - api.py 顶层有 CORNER_* 等按 params 算出的常量，由 _reload_params 重建 API；
    - 升降标定只下发一次，重置标记让新值重新下发；
    - WebUI 的陀螺仪开关是运行时选择：只要文件里的 TURN_SENSOR 没变就保留。
    """
    global _params_generation, _turn_sensor_runtime, _turn_sensor_file
    file_mode = str(getattr(params, "TURN_SENSOR", "encoder"))
    if _turn_sensor_runtime is not None and file_mode == _turn_sensor_file:
        params.TURN_SENSOR = _turn_sensor_runtime
    elif file_mode != _turn_sensor_file:
        _turn_sensor_runtime = None
    _turn_sensor_file = file_mode
    if mcu is not None:
        try:
            mcu.wheel_base = float(params.WHEEL_BASE)
        except Exception as exc:  # noqa: BLE001
            print(f"  [参数] 同步 MCU.wheel_base 失败：{exc}", flush=True)
    link = _mission_link
    if link is not None:
        link._lift_cfg = False
    _params_generation += 1


def _reload_params(force: bool = False, mcu=None) -> tuple[bool, str]:
    """params.py / params.json 变了就热重载，并把新值同步到 MCU / API。

    主循环每 0.5s 查一次 mtime；mission 启动和 /mission/reload 也走这里。
    出错时 params.reload() 保留旧值，这里记下这次失败（不每拍重试，等文件再变）。
    """
    global _params_stamp, _params_reload_error
    with _params_check_lock:
        stamp = _params_stamp_now()
        if not force:
            if _params_stamp is None:
                _params_stamp = stamp
                return True, ""
            if stamp == _params_stamp:
                return True, ""
        try:
            result = params.reload()
        except Exception as exc:  # noqa: BLE001
            _params_stamp = stamp
            _params_reload_error = f"params 没加载上（继续用旧值）：{type(exc).__name__}: {exc}"
            print("  [参数] " + _params_reload_error, flush=True)
            return False, _params_reload_error
        _params_stamp = stamp
        _params_reload_error = ""
        changed = result.get("changed") or []
        _apply_reloaded_params(mcu)
        msg = "params 已热加载" + (f"：{', '.join(changed)}" if changed else "")
        # api.py 顶层有由 params 生成的 CORNER_* 常量与默认参数，必须重建；
        # 正在跑的剧本还持有旧 api 模块对象，下一次启动才会拿到新的。
        if _mission_link is not None:
            api_ok, api_msg = _reload_api(force=True)
            if not api_ok:
                _params_reload_error = api_msg
                print("  [参数] " + api_msg, flush=True)
                return False, api_msg
            msg += "（api 已同步）"
        print("  [参数] " + msg, flush=True)
        return True, msg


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

    def reset_qr(self) -> None:
        """清除已缓存的任务二维码，让视觉线程重新扫描。"""
        _clear_qr()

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
        band_obj = snap.get("line_band")
        band_dict = None
        if band_obj is not None:
            band_dict = {
                "offset": float(band_obj.offset),
                "far_offset": float(band_obj.far_offset),
                "y_bottom": float(band_obj.y_bottom),
                "y_top": float(band_obj.y_top),
                "span_y": float(band_obj.span_y),
                "width_frac": float(band_obj.width_frac),
                "angle_deg": float(band_obj.angle_deg),
                "conf": float(band_obj.confidence),
                "rows": int(band_obj.rows),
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
            "line_band": band_dict,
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
        # 参数文件改过也在这里热加载（会顺带重建 api），再重新编译剧本
        ok, msg = _reload_params(mcu=self.mcu)
        if not ok:
            return False, msg
        # 再看看 api.py 有没有单独改过（改了就热加载），再重新编译剧本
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

    def start_guarded_lf(self) -> tuple[bool, str]:
        """启动带「脱线自动相机找线」保护的手动基础循迹线程。

        返回：
            (ok, msg)：启动是否成功与提示文案。
        """
        ok, msg = _reload_params(mcu=self.mcu)
        if not ok:
            return False, msg
        ok, msg = _reload_api()
        if not ok:
            return False, msg
        api_mod = sys.modules.get("api")
        if api_mod is None or not hasattr(api_mod, "track_guarded"):
            return False, "api.track_guarded 不可用"
        self.stop("")
        self._stop_reason = ""
        self._sent_lf_speed = None
        self._alive.set()
        with _mission_lock:
            _mission.update(
                name="lf_guard",
                active=True,
                note="保护循迹已启动（脱线自动相机找线）",
                t0=time.monotonic(),
            )
        func = lambda: api_mod.track_guarded(lost_sec=0.7, max_deg=105.0, max_retries=2)
        self._thread = threading.Thread(
            target=self._run, args=(func,), name="mission-lf-guard", daemon=True
        )
        self._thread.start()
        return True, "保护循迹已启动（脱线自动相机找线）"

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
        if text.startswith(("中止", "出错")):
            fname, cnt = _blackbox_dump("abort" if text.startswith("中止") else "error")
            if fname:
                print(f"  [黑匣子] 已自动保存 {cnt} 条遥测 → logs/{fname}", flush=True)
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
        "faults": _faults_payload(None),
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

    # 严格模式下用 lanes_display（证据不足的误报已被 _strict_lanes 过滤成 None）。
    lanes = _lane_dict(snap.get("lanes_display"))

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
            "lanes_ready": True,
            "blocks": blocks,
            "rings": rings,
        },
        "serial": serial,
        "faults": _faults_payload(mcu),
        "lift": _lift_payload(mcu),
        "imu": _imu_payload(),
        "mission": _mission_payload(),
    }


# Web 页面模板拆分在同目录 web_pages.py，这里原名导出保持外部引用兼容
from web_pages import CALIB_PAGE, DEMO_PAGE, PAGE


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
                "lf": {
                    "mask": int(st.line_mask) if st else 0,
                    "state": int(st.lf_state) if st else -1,
                    "err": round(float(st.lf_error), 2) if st else 0.0,
                    "t": int(st.tick_ms) if st else 0,
                },
                "faults": _faults_payload(self.mcu),
                "error": _state.get("error", ""),
                "lift": _lift_payload(self.mcu),
                "mission": _mission_payload(),
                "vision": _vision_payload(),
                "imu": _imu_payload(),
                "use_gyro": _gyro_turn_enabled(),
                "lf_recover": bool(_state.get("lf_recover", False)),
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
            # 判断标准是视觉线程有没有产出画面（兼容 raw_frame 与旧字段 raw_small）。
            snap = _vision_snapshot()
            body["camera"] = (snap.get("raw_frame") is not None
                              or snap.get("raw_small") is not None)
            self._send(200, json.dumps(body, ensure_ascii=False).encode(), "application/json")
        elif self.path.split("?")[0] == "/calib/color":
            # 现采物料 HSV：按需将去畸变原图缩到短边 360，只统计中央 ROI，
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
                    small = snap.get("raw_small")
                    if small is None:
                        small = _small_frame(snap.get("raw_frame"))
                    result = _color_range_from_roi(small)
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

    @staticmethod
    def _encode_video_jpeg(frame, seq: int) -> bytes | None:
        """按 seq 复用 JPEG 编码结果，避免多个浏览器页签重复缩放和软编。

        参数：
            frame：当前标注画面（BGR ndarray）。
            seq：视觉帧号，同一 seq 直接命中缓存。
        返回：
            bytes | None：JPEG 字节流，编码失败返回 None。
        """
        import cv2

        with _video_lock:
            if _video_jpeg_cache["seq"] == seq and _video_jpeg_cache["data"]:
                return _video_jpeg_cache["data"]

        h, w = frame.shape[:2]
        if w > 640:
            frame = cv2.resize(frame, (640, max(1, int(h * 640 / w))))
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            return None
        data = buf.tobytes()
        with _video_lock:
            _video_jpeg_cache["seq"] = seq
            _video_jpeg_cache["data"] = data
        return data

    def _stream_video(self) -> None:
        """MJPEG 流（限帧 VIDEO_STREAM_FPS + 多客户端共享缓存）。浏览器用 <img src="/video"> 显示。"""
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
        min_interval = 1.0 / max(1.0, float(VIDEO_STREAM_FPS))
        last_sent = 0.0
        try:
            while True:
                now = time.monotonic()
                wait_s = min_interval - (now - last_sent)
                if wait_s > 0.002:
                    time.sleep(wait_s)
                snap = _vision_snapshot()
                frame = snap.get("frame")
                if frame is None:
                    self._write_part(_placeholder_jpeg())
                    last_sent = time.monotonic()
                    time.sleep(0.5)
                    continue
                seq = int(snap["seq"])
                if seq == last:
                    time.sleep(0.02)
                    continue
                last = seq
                data = self._encode_video_jpeg(frame, seq)
                if not data:
                    continue
                self._write_part(data)
                last_sent = time.monotonic()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with _video_lock:
                _video_clients = max(0, _video_clients - 1)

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
            was_mission = _mission_link is not None and _mission_link.active()
            with _lock:
                _state.update(v=0.0, w=0.0, t=time.monotonic(), estop=True, lf=False)
            if self.mcu:
                self.mcu.estop()
            if was_mission:
                fname, cnt = _blackbox_dump("estop")
                if fname:
                    print(f"  [黑匣子] 急停已自动保存 {cnt} 条遥测 → logs/{fname}", flush=True)
            self._send(200, b'{"ok":true}')
            return

        if u.path == "/qr/clear":
            _clear_qr()
            self._send(200, json.dumps({"ok": True, "qr": ""}).encode(), "application/json")
            return

        if u.path == "/blackbox/dump":
            fname, cnt = _blackbox_dump("manual")
            self._send(
                200,
                json.dumps({"ok": bool(fname), "file": fname, "count": cnt}, ensure_ascii=False).encode(),
                "application/json; charset=utf-8",
            )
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

        if u.path == "/imu/gyro":
            # 网页上的「使用陀螺仪转向」勾选框：默认关闭（编码器），勾选后切到 gyro
            raw = q.get("on", ["0"])[0].strip().lower()
            on = raw in ("1", "true", "on", "yes")
            mode = _set_gyro_turn(on)
            self._send(
                200,
                json.dumps({"ok": True, "use_gyro": on, "turn_sensor": mode}).encode(),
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
            # 立即热加载刚写的 params.json，让 MCU/API 同步；失败给出原因但仍保留文件
            ok, msg = _reload_params(force=True, mcu=self.mcu)
            self._send(200, json.dumps({"ok": ok, "path": path, "data": old, "reload": msg},
                                       ensure_ascii=False).encode(), "application/json")
            return

        if u.path == "/mission/reload":
            # 前端「重新加载」按钮：强制热加载 params + api，并试编译一遍 mission.py
            ok, msg = _reload_params(force=True, mcu=self.mcu)
            api_msg = msg
            if ok and _mission_link is None:
                # 极端情况（还没建 MissionLink）：params 重载没有顺带刷新 api
                ok, api_msg = _reload_api(force=True)
            err = ""
            try:
                _load_mission("a", check_only=True)
            except RuntimeError as exc:
                err = str(exc)
            self._send(
                200,
                json.dumps({"ok": ok and not err, "params": msg, "api": api_msg, "error": err},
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
        if u.path == "/lf/recover":
            # 手动基础循迹的「脱线相机找线」开关：运行时切换也会无缝更新当前循迹模式
            parsed = _parse_onoff(q.get("on", [""])[0])
            if parsed is None:
                self._send(400, json.dumps({"ok": False, "msg": "参数 on 需要 0 或 1"}).encode(),
                           "application/json")
                return
            with _lock:
                _state["lf_recover"] = bool(parsed)
                lf_running = bool(_state.get("lf", False))
            if parsed and lf_running and _mission_link is not None:
                with _lock:
                    _state["lf"] = False
                ok, msg = _mission_link.start_guarded_lf()
                self._send(200, json.dumps({"ok": ok, "lf_recover": True, "msg": msg}).encode(),
                           "application/json")
                return
            if not parsed and _mission_link is not None and _mission_link.active():
                if _mission_payload().get("name") == "lf_guard":
                    _mission_stop("切回普通循迹")
                    if self.mcu:
                        self.mcu.start_line_follow()
                        with _lock:
                            _state["lf"] = True
            self._send(200, json.dumps({"ok": True, "lf_recover": bool(parsed)}).encode(),
                       "application/json")
            return

        if u.path == "/lf/start":
            # 基础循迹：未开「脱线找线」直接交下位机；开启时走 api.track_guarded 保护线程
            if not self.mcu:
                self._send(200, json.dumps({"ok": False, "msg": "没有链路"}).encode(), "application/json")
                return
            with _lock:
                want_recover = bool(_state.get("lf_recover", False))
            if want_recover and _mission_link is not None:
                with _lock:
                    _state["lf"] = False
                ok, msg = _mission_link.start_guarded_lf()
                self._send(200, json.dumps({"ok": ok, "lf_recover": True, "msg": msg}).encode(),
                           "application/json")
                return
            if _mission_link is not None and _mission_link.active():
                _mission_stop("切入基础循迹")
            self.mcu.start_line_follow()
            with _lock:
                _state["lf"] = True
            self._send(200, json.dumps({"ok": True, "lf_recover": False}).encode(), "application/json")
            return

        if u.path == "/lf/stop":
            with _lock:
                _state["lf"] = False
            if _mission_link is not None and _mission_link.active():
                if _mission_payload().get("name") == "lf_guard":
                    _mission_stop("循迹停")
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
    _remember_params_stamp()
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
                # 网页显示层已有 _hold_numbered_rings(0.5s) 防闪；检测器本身关闭 hold_seconds
                # 避免转动时把 0.25s 前的旧三环坐标喂给 align_three 造成过冲打摆。
                args=(cam, LineDetector(), BlockDetector(),
                      RingDetector(hold_seconds=0.0, smooth_alpha=0.85),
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
    last_bb = 0.0
    t_loop = time.monotonic()
    last_lf_speed: float | None = None
    lift_cfg_sent = False
    lift_cfg_gen = -1
    params_check_at = 0.0
    errors = 0
    while True:
        try:
            now = time.monotonic()
            dt = max(1e-3, now - t_loop)
            t_loop = now

            # params.py / params.json 改了自动热重载（0.5s 检查一次）
            if now >= params_check_at:
                params_check_at = now + 0.5
                _reload_params(mcu=mcu)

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
            if ((not lift_cfg_sent or lift_cfg_gen != _params_generation)
                    and params.LIFT_COUNTS_PER_MM > 0 and mcu.is_online()):
                mcu.lift_config(params.LIFT_COUNTS_PER_MM, params.LIFT_MAX_MM)
                lift_cfg_sent = True
                lift_cfg_gen = _params_generation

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

            if now - last_bb >= 0.10:
                last_bb = now
                _blackbox_record(mcu)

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

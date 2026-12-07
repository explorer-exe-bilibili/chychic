#!/usr/bin/env python3
"""网页遥控：手机（或树莓派）在车上跑这个，笔记本浏览器打开就能开。

    python3 teleop.py --port android
    # 然后在笔记本浏览器里打开  http://<车上设备的IP>:8000

为什么做成网页而不是终端键盘：
    MT 管理器的终端对方向键支持很差，而且手机夹在车上根本看不见。
    网页方案不依赖任何第三方库（用标准库 http.server），笔记本/平板/另一台手机
    都能当遥控器。

安全设计：
    - 浏览器 20Hz 持续上报，超过 400ms 没有任何指令就自动停车（拔网线/关网页都安全）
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
import zones
from line_follow import LineConfig, LineFollower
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
}
_lock = threading.Lock()

#: 当前主控页面。多个页面同时打开时，只有最后一个操作过的那页能下发指令，
#: 否则两个 20Hz 的数据流会互相覆盖，车在两个速度之间来回跳。
_active = {"cid": "", "t": 0.0}

#: 另一页要接管，必须等当前页静默这么久（秒）
TAKEOVER_S = 0.5

#: 二维码每隔几帧找一次。QRCodeDetector 一次二三十毫秒，每帧都找会把
#: 视觉线程的节奏拖垮；而且只在启动区需要，拿到一次就不再找了。
QR_EVERY = 5

#: 视觉线程的最新结果。主循环只读，绝不在控制回路里做图像处理。
_vision = {
    "line": None,
    "conf": 0.0,
    "blocks": [],
    "rings": [],
    "tags": [],
    "qr": "",
    "seq": 0,
    "w": 640,
    "h": 480,
    "t": 0.0,
    "err": "",
    "frame": None,
}
_vision_lock = threading.Lock()

#: 正在看视频流的客户端数。没人看就不编码 JPEG，省 CPU。
_video_clients = 0
_video_lock = threading.Lock()
_placeholder_cache: bytes | None = None

#: 区域任务的运行状态。zone_obj 是 zones.Zone 实例。
_run = {
    "zone": "",
    "active": False,
    "note": "",
    "t0": 0.0,
    "task": None,
    "obj": None,
    "done": False,
    "queue": [],
}
_run_lock = threading.Lock()


#: 标定用的定时运动。非空时主循环优先执行它，忽略摇杆。
_calib = {"v": 0.0, "w": 0.0, "until": 0.0}
_calib_lock = threading.Lock()


def _vision_snapshot() -> dict:
    """拿一份视觉结果的拷贝，顺带算一下这帧有多旧。"""
    with _vision_lock:
        snap = dict(_vision)
    snap["age"] = time.monotonic() - snap.get("t", 0.0) if snap.get("t") else 1e9
    return snap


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
                   undistort, stop_evt: threading.Event) -> None:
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

    last_seq = -1
    qr_text = ""
    frame_no = 0
    undist = None
    und_tried = False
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
            det = line_det.detect(frame)
            blocks = block_det.detect(frame)
            rings = ring_det.detect(frame)
            tags = tag_det.detect(frame) if tag_det is not None else []
            if qr_reader is not None and not qr_text and frame_no % QR_EVERY == 0:
                qr_text = qr_reader.read(frame) or ""
            # 画好再存：网页上看到的就是「检测结果」，不用再猜它认到了什么
            annotated = draw_tags(draw_rings(draw_blocks(frame, blocks), rings), tags)
            annotated = _overlay(annotated, det)
            with _vision_lock:
                _vision.update(
                    line=det.offset if det else None,
                    conf=det.confidence if det else 0.0,
                    blocks=blocks,
                    rings=rings,
                    tags=tags,
                    qr=qr_text,
                    seq=seq,
                    h=frame.shape[0],
                    w=frame.shape[1],
                    t=time.monotonic(),
                    err="",
                    frame=annotated,
                )
        except Exception as exc:  # noqa: BLE001
            with _vision_lock:
                _vision["err"] = f"{type(exc).__name__}: {exc}"
            time.sleep(0.2)
        time.sleep(0.005)


def _overlay(frame, det):
    """在画面上叠一行 ASCII 状态。cv2.putText 画不了中文，别用。"""
    import cv2

    h, w = frame.shape[:2]
    if det is not None:
        x = int((det.offset * 0.5 + 0.5) * w)
        cv2.line(frame, (x, 0), (x, h), (0, 255, 0), 2)
        text = f"line {det.offset:+.2f}  conf {det.confidence:.2f}"
    else:
        text = "line ---  conf 0.00"
    cv2.putText(frame, text, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    return frame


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
    return {
        "line": None if snap["line"] is None else round(snap["line"], 3),
        "conf": round(snap["conf"], 2),
        "blocks": len(snap["blocks"]),
        "rings": len(snap["rings"]),
        "tags": [t.tag_id for t in snap.get("tags") or []],
        "qr": snap.get("qr", ""),
        "dist": None if dist is None else int(round(dist)),
        "age": round(snap["age"], 2),
        "err": snap["err"],
    }


def _run_payload() -> dict:
    with _run_lock:
        return {
            "zone": _run["zone"],
            "active": _run["active"],
            "note": _run["note"],
            "done": _run["done"],
            "t": round(time.monotonic() - _run["t0"], 1) if _run["active"] else 0.0,
            "task": _task_text(_run["task"]),
        }


def _task_text(task) -> str:
    if task is None:
        return ""
    colors = "/".join(getattr(task, "colors", []) or [])
    rings = "".join(str(r) for r in (getattr(task, "rings", []) or []))
    return f"{colors} → {rings}"


def _start_zone(name: str) -> bool:
    """起一个区。放在模块级是为了「整个任务」也能复用。"""
    if Handler.follower is None or name not in zones.ZONES:
        return False
    zone = zones.make_zone(name, Handler.follower, Handler.zone_params)
    with _run_lock:
        _run.update(
            zone=name,
            active=True,
            note=f"{zones.ZONE_TITLES[name]} 启动",
            t0=time.monotonic(),
            obj=zone,
            done=False,
        )
    with _lock:
        _state.update(v=0.0, w=0.0, estop=False, t=0.0)
    return True


def _stop_zone(reason: str = "") -> None:
    with _run_lock:
        _run["active"] = False
        _run["obj"] = None
        if reason:
            _run["note"] = reason


# ---------------------------------------------------------------- 剧本（mission.py）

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

    def __init__(self, mcu) -> None:
        self.mcu = mcu
        self._lock = threading.Lock()
        self._mode = "stop"  # manual / track / stop
        self._v = 0.0
        self._w = 0.0
        self._lf_speed: float | None = None
        self._lift_cfg = False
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
            if speed_mm_s is not None:
                self._lf_speed = float(speed_mm_s)

    def halt(self) -> None:
        with self._lock:
            self._mode, self._v, self._w = "stop", 0.0, 0.0

    def enc(self) -> tuple[int, int]:
        st = self.mcu.state
        return (st.enc_l, st.enc_r) if st else (0, 0)

    def line_mask(self) -> int:
        """五路红外位图（bit0 最左，1 = 压到黑线）。没遥测就是 0。"""
        st = self.mcu.state
        return int(getattr(st, "line_mask", 0)) if st else 0

    def lift_to(self, mm: int) -> None:
        self.mcu.lift_move(int(mm))

    def lift_state(self) -> int:
        return int(getattr(self.mcu.lift, "state", -1))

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
        rings = [
            {
                "number": int(r.number),
                "cx": float(r.cx),
                "cy": float(r.cy),
                "radius": float(r.radius),
                "circles": int(r.circles),
                "score": float(r.score),
                "offset": r.offset(w),
            }
            for r in snap["rings"]
        ]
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
                mcu.set_lf_speed(float(lf))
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
    _stop_zone("剧本接管")  # 剧本一跑，老的区域相位机就让位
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


PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>遥控</title>
<style>
  body{margin:0;background:#111;color:#ddd;font-family:system-ui,sans-serif;
       display:flex;flex-direction:column;align-items:center;min-height:100vh;padding-bottom:2vh}
  #pad{position:relative;width:min(70vw,52vh);aspect-ratio:1;margin-top:2vh;
       border-radius:50%;background:#1b1b1b;border:2px solid #333;touch-action:none}
  #knob{position:absolute;width:22%;aspect-ratio:1;border-radius:50%;
        background:#3a7bd5;left:39%;top:39%;transition:background .15s}
  #readout{margin-top:2vh;font-size:15px;color:#888;font-variant-numeric:tabular-nums}
  #modebar{display:flex;gap:10px;margin-top:1.2vh}
  .mbtn{padding:7px 16px;font-size:14px}
  .mbtn.on{background:#1f5f2a;border-color:#3a8f4a;color:#dff}
  #dpad{display:none;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,72px);
        gap:8px;margin-top:2vh;touch-action:none}
  #dpad button{width:72px;height:72px;border-radius:12px;font-size:26px;padding:0;
               background:#1b1b1b;border:1px solid #444;color:#ccc;touch-action:none}
  #dpad button:active{background:#2a4a6a;border-color:#4a8fd0}
  #sliders{display:none;flex-direction:column;gap:10px;margin-top:2vh;width:min(86vw,420px)}
  .srow{display:flex;align-items:center;gap:10px}
  .slab{width:38px;font-size:14px;color:#999}
  .sval{width:40px;text-align:right;font-size:14px;color:#4fc3f7;font-variant-numeric:tabular-nums}
  .hslider{flex:1;height:36px}
  .vslider{flex:1;height:36px}
  #limitbar{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:1.5vh;
            font-size:13px;color:#999}
  #limitbar input{width:64px;background:#111;color:#ddd;border:1px solid #444;
                  border-radius:5px;padding:5px;font-size:13px}
  #limitbar button{padding:5px 10px;font-size:13px}
  #footbar{margin:2vh 0 3vh}
  .linkbtn{display:inline-block;text-decoration:none;color:#ddd;background:#222;
           border:1px solid #444;border-radius:8px;padding:10px 18px;font-size:15px}
  #hz{font-size:13px;color:#666;margin-top:6px;font-variant-numeric:tabular-nums}
  #row{display:flex;gap:12px;margin-top:2vh;align-items:center}
  button{background:#222;color:#ddd;border:1px solid #444;border-radius:8px;
         padding:10px 18px;font-size:16px}
  button:active{background:#333}
  #stop{background:#7a2020;border-color:#a33}
  .ok{color:#4caf50}.bad{color:#e05a5a}
  #cambox{margin-top:1vh;width:min(94vw,520px);border:1px solid #333;border-radius:10px;
          padding:6px 10px;background:#121212}
  #cambox summary{cursor:pointer;color:#bbb;font-size:15px;outline:none}
  #cambox summary::-webkit-details-marker{display:none}
  #cam{display:block;width:100%;height:auto;max-height:34vh;object-fit:contain;
       background:#000;border-radius:6px;margin-top:6px}
  #camstate{color:#888;font-size:13px;margin-left:8px}
  #liftbox{margin-top:1.5vh;width:min(92vw,520px);border:1px solid #333;
           border-radius:10px;padding:8px 12px;background:#181818}
  #liftbox summary{cursor:pointer;color:#bbb;font-size:15px;outline:none}
  #liftbox summary::-webkit-details-marker{display:none}
  #runbox{margin-top:1vh;width:min(92vw,520px);border:1px solid #2d4a2d;
          border-radius:10px;padding:8px 12px;background:#141a14}
  #runbox summary{cursor:pointer;color:#bbb;font-size:15px;outline:none}
  #runbox summary::-webkit-details-marker{display:none}
  .zbtn{padding:8px 14px;font-size:15px}
  .zbtn.on{background:#1f5f2a;border-color:#3a8f4a;color:#dff}
  #rstate,#mstate{color:#888;font-size:14px;margin-left:8px}
  #rmsg,#mmsg{font-size:13px;color:#8fd18f;margin-top:6px;min-height:16px}
  #mnote{font-size:13px;color:#7f9f8f;margin-top:4px;font-variant-numeric:tabular-nums}
  #rvis{font-size:12px;color:#7f9f8f;margin-top:4px;font-variant-numeric:tabular-nums}
  .lrow{display:flex;gap:8px;margin-top:8px;align-items:center}
  .lrow input{flex:1;min-width:0;background:#111;color:#ddd;border:1px solid #444;
              border-radius:6px;padding:8px;font-size:15px}
  .lrow button{padding:8px 12px;font-size:15px}
  #lstate{color:#888;font-size:14px;margin-left:8px;font-variant-numeric:tabular-nums}
  #lmsg{font-size:13px;color:#e0a030;margin-top:6px;min-height:16px}
</style>
</head>
<body>
  <details id="cambox" open>
    <summary>摄像头 <span id="camstate">连接中…</span></summary>
    <img id="cam" src="/video" alt="camera">
  </details>
  <div id="pad"><div id="knob"></div></div>
  <div id="sliders">
    <div class="srow">
      <span class="slab">前进</span>
      <input id="sv" type="range" min="-100" max="100" step="5" value="0" class="vslider">
      <span class="sval" id="svv">0</span>
    </div>
    <div class="srow">
      <span class="slab">转向</span>
      <input id="sw" type="range" min="-100" max="100" step="5" value="0" class="hslider">
      <span class="sval" id="swv">0</span>
    </div>
  </div>
  <div id="modebar">
    <button id="m-knob" class="mbtn on">圆盘</button>
    <button id="m-dpad" class="mbtn">双滑块</button>
  </div>
  <div id="limitbar">
    <label>v-max <input id="lv" type="number" step="0.05" min="0.05" max="2" value="__MAXV__"></label>
    <label>w-max <input id="lw" type="number" step="0.1" min="0.1" max="4" value="__MAXW__"></label>
    <label>升降上限 <input id="ll" type="number" step="50" min="100" max="1000" value="1000"></label>
    <button id="lapply">应用</button>
    <span id="lmsg"></span>
  </div>
  <div id="readout">拖动摇杆，或用 W A S D / 方向键</div>
  <div id="hz">上报 0.0 Hz</div>
  <div id="row">
    <button id="stop">急停</button>
    <span id="link" class="bad">未连接</span>
  </div>
  <details id="liftbox">
    <summary>升降台 <span id="lstate">无数据</span></summary>
    <div class="lrow">
      <input id="lmm" type="number" min="0" step="1" value="70" inputmode="numeric" aria-label="目标高度">
      <button data-lift="move">移到</button>
      <button data-lift="zero">设零</button>
      <button data-lift="stop">停</button>
    </div>
    <div class="lrow">
      <input id="ljog" type="range" min="100" max="1000" step="50" value="600" style="flex:3">
      <span id="ljogv" style="min-width:52px;text-align:right;color:#bbb;font-size:14px">600‰</span>
    </div>
    <div class="lrow">
      <button id="lup">↑ 点动上升</button>
      <button id="ldn">↓ 点动下降</button>
      <span style="font-size:12px;color:#777">按住才转，松手自停</span>
    </div>
    <div id="lmsg"></div>
  </details>
  <details id="runbox" open>
    <summary>区域任务 <span id="rstate">未运行</span></summary>
    <div class="lrow" id="zrow">
      <button class="zbtn" data-zone="line">基础</button>
      <button class="zbtn" data-zone="a">A</button>
      <button class="zbtn" data-zone="b">B</button>
      <button class="zbtn" data-zone="c">C</button>
      <button class="zbtn" data-zone="d">D</button>
    </div>
    <div class="lrow">
      <input id="rcode" placeholder="任务码，例如 123+123" value="__TASK__">
      <button id="rparse">解析</button>
    </div>
    <div class="lrow">
      <button id="rstart">启动</button>
      <button id="rstop">停止</button>
      <button id="rall">整个任务</button>
    </div>
    <div id="rmsg"></div>
    <div id="rvis">视觉 未启动</div>
  </details>
  <details id="missionbox">
    <summary>剧本 <span id="mstate">未运行</span></summary>
    <div class="lrow" id="mrow">
      <button class="zbtn" data-mission="a">A 区</button>
      <button class="zbtn" data-mission="b">B 区</button>
      <button class="zbtn" data-mission="c">C 区</button>
      <button class="zbtn" data-mission="d">D 区</button>
      <button class="zbtn" data-mission="all">整个任务</button>
    </div>
    <div class="lrow">
      <button id="mstop">停止剧本</button>
      <button id="mreload">重新加载</button>
    </div>
    <div id="mmsg">跑 mission.py 里的 start_a / start_b / …，函数体自己写；改完保存点「重新加载」即可，不用重启服务</div>
    <div id="mnote"></div>
  </details>
  <div id="footbar">
    <a href="/calib" class="mbtn linkbtn">标定页 →</a>
  </div>
<script>
const pad=document.getElementById('pad'),knob=document.getElementById('knob'),
      out=document.getElementById('readout'),linkEl=document.getElementById('link');
let v=0,w=0,active=false,dead=false;
const MAXV0=__MAXV__,MAXW0=__MAXW__;
let MAXV=MAXV0, MAXW=MAXW0;

function setKnob(x,y){ // x,y in [-1,1]
  knob.style.left=(39+x*39)+'%'; knob.style.top=(39-y*39)+'%';
}
function apply(x,y){
  v=y*MAXV; w=-x*MAXW;
  setKnob(x,y);
  out.textContent=`前进 ${v.toFixed(2)} m/s   转向 ${w.toFixed(2)} rad/s`;
}
function center(){v=0;w=0;setKnob(0,0);out.textContent='已回中';}

function pos(e){
  const r=pad.getBoundingClientRect();
  const t=e.touches?e.touches[0]:e;
  let x=(t.clientX-r.left)/r.width*2-1;
  let y=-((t.clientY-r.top)/r.height*2-1);
  const m=Math.hypot(x,y); if(m>1){x/=m;y/=m;}
  return [x,y];
}
pad.addEventListener('pointerdown',e=>{active=true;dead=false;apply(...pos(e));pad.setPointerCapture(e.pointerId)});
pad.addEventListener('pointermove',e=>{if(active&&!dead)apply(...pos(e))});
pad.addEventListener('pointerup',()=>{active=false;center()});
pad.addEventListener('pointercancel',()=>{active=false;center()});

document.addEventListener('keydown',e=>{
  const k=e.key.toLowerCase();
  if(k==='w'||k==='arrowup'){v=MAXV;}
  else if(k==='s'||k==='arrowdown'){v=-MAXV;}
  else if(k==='a'||k==='arrowleft'){w=MAXW;}
  else if(k==='d'||k==='arrowright'){w=-MAXW;}
  else if(k===' '){dead=true;v=0;w=0;}
});
document.addEventListener('keyup',e=>{
  const k=e.key.toLowerCase();
  if(['w','s','a','d','arrowup','arrowdown','arrowleft','arrowright'].includes(k)){v=0;w=0;}
});

document.getElementById('stop').onclick=()=>{
  dead=true;v=0;w=0;center();
  fetch('/estop',{method:'POST'});
};

// ---- 圆盘 / 十字 切换 --------------------------------------------------
// 十字模式下 v 和 w 互斥：要么只直行（w=0），要么只原地转（v=0）。
// 模拟摇杆很难把 w 精确压到 0，走不直；十字直接给满幅单轴，正好是
// 「只走直线」「只转弯」这两个最常用的动作。
const padEl=document.getElementById('pad'), dpadEl=document.getElementById('sliders');
const btnKnob=document.getElementById('m-knob'), btnDpad=document.getElementById('m-dpad');
const sv=document.getElementById('sv'), sw=document.getElementById('sw');
const svv=document.getElementById('svv'), swv=document.getElementById('swv');
let ctrlMode='knob', liftMaxDuty=1000;

function setCtrlMode(m){
  ctrlMode=m;
  v=0; w=0; dead=false;
  padEl.style.display = (m==='knob') ? 'block' : 'none';
  dpadEl.style.display = (m==='dpad') ? 'flex' : 'none';
  btnKnob.classList.toggle('on', m==='knob');
  btnDpad.classList.toggle('on', m==='dpad');
  if(m==='knob'){ setKnob(0,0); out.textContent='拖动摇杆，或用 W A S D'; }
  else { sv.value=0; sw.value=0; svv.textContent='0'; swv.textContent='0';
         out.textContent='上下=直行，左右=转向，松开回中'; }
}
btnKnob.onclick=()=>setCtrlMode('knob');
btnDpad.onclick=()=>setCtrlMode('dpad');

// 两个一维滑块：竖直管 v，水平管 w。松开自动回中，所以「只直行」就是
// 转向滑块停在 0 —— 这是模拟摇杆做不到的。
function applySliders(){
  const pv=parseInt(sv.value,10)/100, pw=parseInt(sw.value,10)/100;
  v=pv*MAXV; w=-pw*MAXW;      // 滑块向右 = 右转 = w 为负
  svv.textContent=sv.value; swv.textContent=sw.value;
  out.textContent=`前进 ${v.toFixed(2)} m/s   转向 ${(-w).toFixed(2)} rad/s`;
}
function recenter(){ sv.value=0; sw.value=0; applySliders(); }
sv.addEventListener('input',applySliders);
sw.addEventListener('input',applySliders);
['pointerup','pointercancel','pointerleave'].forEach(k=>{
  sv.addEventListener(k,recenter); sw.addEventListener(k,recenter);
});

// ---- 限幅配置 ----------------------------------------------------------
// 服务端也会再夹一次，前端改了超不过去；这里同步是为了滑块量程跟着变。
document.getElementById('lapply').onclick=async()=>{
  const lv=document.getElementById('lv'), lw=document.getElementById('lw');
  const ll=document.getElementById('ll'), msg=document.getElementById('lmsg');
  const q=new URLSearchParams({vmax:lv.value, wmax:lw.value, liftmax:ll.value});
  try{
    const r=await (await fetch('/limits?'+q,{method:'POST'})).json();
    if(r.ok){
      MAXV=r.v_max; MAXW=r.w_max; liftMaxDuty=r.lift_max;
      msg.textContent='已应用'; msg.className='ok';
    }else{ msg.textContent=r.msg||'失败'; msg.className='bad'; }
  }catch(e){ msg.textContent='断连'; msg.className='bad'; }
};

// ---- 升降台 --------------------------------------------------------------
const lstate=document.getElementById('lstate'), lmsg=document.getElementById('lmsg'),
      lmm=document.getElementById('lmm');

function showLift(l){
  if(!l){lstate.textContent='无数据';lstate.className='';return;}
  let t='升降 '+l.state_cn+'  '+l.pos.toFixed(1)+'mm';
  if(l.state===2) t+=' → '+l.target+'mm';
  if(!l.referenced) t+='  (未设零)';
  lstate.textContent=t;
  lstate.className=l.fault?'bad':(l.referenced?'ok':'');
  if(l.fault) lmsg.textContent='故障：'+l.fault_cn;
  else if(l.result) lmsg.textContent='指令被拒：'+l.result_cn;
  else lmsg.textContent='';
}

document.querySelectorAll('[data-lift]').forEach(b=>{
  b.onclick=async()=>{
    const a=b.dataset.lift, q=new URLSearchParams({action:a});
    if(a==='move') q.set('mm', lmm.value);
    try{
      const r=await fetch('/lift?'+q,{method:'POST'});
      const j=await r.json();
      if(!j.ok) lmsg.textContent=j.msg||'下发失败';
      else if(j.lift) showLift(j.lift);
    }catch(e){lmsg.textContent='断连';}
  };
});

// ---- 升降点动：直接给占空比，不需要标定 ----
const ljog=document.getElementById('ljog'), ljogv=document.getElementById('ljogv');
let jogTimer=null;

function jogLabel(){ ljogv.textContent=ljog.value+'‰'; }
ljog.oninput=jogLabel;
jogLabel();

async function jogOnce(pwm){
  try{ await fetch('/lift?action=jog&pwm='+pwm,{method:'POST'}); }catch(e){}
}
function startJog(sign){
  if(jogTimer) return;
  const pwm=sign*parseInt(ljog.value,10);
  jogOnce(pwm);
  // 固件 300ms 收不到新指令就自停，所以 10Hz 重发
  jogTimer=setInterval(()=>jogOnce(pwm),100);
}
function stopJog(){
  if(jogTimer){ clearInterval(jogTimer); jogTimer=null; }
  jogOnce(0);
}
function bindHold(el,sign){
  el.addEventListener('pointerdown',e=>{e.preventDefault();startJog(sign);});
  el.addEventListener('pointerup',stopJog);
  el.addEventListener('pointercancel',stopJog);
  el.addEventListener('pointerleave',stopJog);
}
bindHold(document.getElementById('lup'),+1);
bindHold(document.getElementById('ldn'),-1);

// ---- 区域任务 ------------------------------------------------------------
const rstate=document.getElementById('rstate'), rmsg=document.getElementById('rmsg'),
      rcode=document.getElementById('rcode');
let curZone='line';

function markZone(name){
  curZone=name;
  document.querySelectorAll('[data-zone]').forEach(x=>x.classList.toggle('on', x.dataset.zone===name));
}
markZone('line');

document.querySelectorAll('[data-zone]').forEach(b=>{ b.onclick=()=>markZone(b.dataset.zone); });

document.getElementById('rparse').onclick=async()=>{
  try{
    const r=await fetch('/task?code='+encodeURIComponent(rcode.value),{method:'POST'});
    const j=await r.json();
    rmsg.textContent=j.ok?('任务：'+j.task):('解析失败：'+(j.msg||''));
  }catch(e){rmsg.textContent='断连';}
};

document.getElementById('rstart').onclick=async()=>{
  try{
    const r=await fetch('/run?zone='+curZone,{method:'POST'});
    const j=await r.json();
    rmsg.textContent=j.ok?'已启动':'启动失败：'+(j.msg||'');
  }catch(e){rmsg.textContent='断连';}
};

document.getElementById('rstop').onclick=async()=>{
  try{ await fetch('/stoprun',{method:'POST'}); rmsg.textContent='已停止'; }catch(e){}
};

document.getElementById('rall').onclick=async()=>{
  try{
    const r=await fetch('/runall?zones=line,a,b,c,d',{method:'POST'});
    const j=await r.json();
    rmsg.textContent=j.ok?('整个任务已启动：'+j.queue.join(' → ')):('启动失败：'+(j.msg||''));
  }catch(e){ rmsg.textContent='断连'; }
};

function showRun(r){
  if(!r) return;
  if(r.active){
    markZone(r.zone);   // 刷新页面或从别处启动时，高亮也要跟得上
    rstate.textContent='运行中 '+r.zone+' '+r.t.toFixed(1)+'s';
    rstate.className='ok';
    rmsg.textContent=r.note||'';
  }else{
    rstate.textContent=r.done?'已结束':'未运行';
    rstate.className=r.done?'ok':'';
    if(r.note) rmsg.textContent=r.note;
  }
}

// ---- 剧本（mission.py）--------------------------------------------------
const mstate=document.getElementById('mstate'), mmsg=document.getElementById('mmsg'),
      mnote=document.getElementById('mnote');
document.querySelectorAll('[data-mission]').forEach(b=>{
  b.onclick=async()=>{
    mmsg.textContent='启动中…';
    try{
      const r=await (await fetch('/mission?name='+b.dataset.mission,{method:'POST'})).json();
      mmsg.textContent=r.ok?r.msg:('失败：'+(r.msg||''));
    }catch(e){ mmsg.textContent='断连'; }
  };
});
document.getElementById('mstop').onclick=async()=>{
  try{ await fetch('/mission/stop',{method:'POST'}); mmsg.textContent='已停止'; }
  catch(e){ mmsg.textContent='断连'; }
};
document.getElementById('mreload').onclick=async()=>{
  try{
    const r=await (await fetch('/mission/reload',{method:'POST'})).json();
    mmsg.textContent = r.ok
      ? ('已重新加载：'+(r.api||'mission.py 编译通过'))
      : ('加载失败：'+(r.error||r.api||''));
  }catch(e){ mmsg.textContent='断连'; }
};
function showMission(m){
  if(!m) return;
  if(m.active){
    mstate.textContent='运行中 '+m.name+' '+m.t.toFixed(1)+'s';
    mstate.className='ok';
  }else{
    mstate.textContent=m.name?('已停止 '+m.name):'未运行';
    mstate.className='';
  }
  if(m.note) mnote.textContent=m.note;
}

const rvis=document.getElementById('rvis');
const camstate=document.getElementById('camstate');
function showVision(v){
  if(!v){rvis.textContent='视觉 未启动';return;}
  if(v.age>3){
    rvis.textContent='视觉 无画面'+(v.err?(' · '+v.err):'');
    rvis.className='bad';
    camstate.textContent='无画面';
    camstate.className='bad';
    return;
  }
  rvis.className='';
  camstate.className='';
  camstate.textContent=(v.age*1000|0)+'ms';
  const line=(v.line===null||v.line===undefined)?'—':(v.line>=0?'+':'')+v.line.toFixed(2);
  rvis.textContent='视觉 线 '+line+' (置信 '+v.conf.toFixed(2)+')  块 '+v.blocks+'  环 '+v.rings
                   +(v.tags&&v.tags.length?('  tag'+v.tags.join(',')):'')
                   +(v.qr?('  码 '+v.qr):'')
                   +(v.dist?'  距 '+v.dist+'mm':'')
                   +'  '+(v.age*1000|0)+'ms';
}

const hzEl=document.getElementById('hz');
// 每个页面一个随机 id：服务端据此仲裁，避免两个页面同时上报互相覆盖
const CID=Math.random().toString(36).slice(2,10);
let lastT=0, hz=0;

// 页面切到后台时浏览器会把定时器限到 1Hz。与其让车"动一下停一下"，
// 不如干净地停住；回到前台后需要重新推摇杆才继续。
document.addEventListener('visibilitychange',()=>{
  if(document.hidden){
    dead=true; v=0; w=0; setKnob(0,0);
    hzEl.textContent='页面在后台，已主动停车';
    send();
  }else{
    dead=false;
    hzEl.textContent='已回前台，推动摇杆继续';
  }
});

async function send(){
  const now=performance.now();
  if(lastT && !document.hidden){
    hz = hz ? hz*0.8 + (1000/(now-lastT))*0.2 : 1000/(now-lastT);
    hzEl.textContent='上报 '+hz.toFixed(1)+' Hz'+(hz<10?'  ⚠ 被限频':'');
  }
  lastT=now;
  try{
    const r=await fetch('/cmd?v='+v+'&w='+w+'&dead='+(dead?1:0)+'&cid='+CID,{method:'POST'});
    const s=await r.json();
    if(s.ignored){linkEl.textContent='已被另一页接管';linkEl.className='bad';return;}
    if(s.error){linkEl.textContent='链路异常';linkEl.className='bad';}
    else{linkEl.textContent=s.online?'在线':'离线';linkEl.className=s.online?'ok':'bad';}
    if(!s.ok){linkEl.textContent='下位机无响应';linkEl.className='bad';}
    showLift(s.lift);
    showRun(s.run);
  showMission(s.mission);
    showVision(s.vision);
  }catch(e){linkEl.textContent='断连';linkEl.className='bad';}
}
setInterval(send,50);
</script>
</body>
</html>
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
  const diff=Math.abs(dr-dl)/2;
  const tpm=window._tpm||TPM0;
  const arc=diff/tpm;
  const deg=parseFloat($('deg').value)||360;
  // 轮子走 arc 米、车头转 deg 度 ⇒ WB = arc / (deg 换算成弧度)
  const wb=arc/(deg*Math.PI/180);
  $('wbOut').textContent='WHEEL_BASE = '+wb.toFixed(4)+' m';
  $('wbHint').textContent='差速 '+Math.abs(dr-dl).toFixed(0)+'，每轮弧长 '+arc.toFixed(3)+'m，实转 '+deg+'°';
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
       + (l.referenced?'  已设零':'  未设零');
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
  await fetch('/lift?action=config&cpm='+cpm.toFixed(2)+'&max='+mx,{method:'POST'});
  await new Promise(r=>setTimeout(r,400));
  await fetch('/lift?action=zero',{method:'POST'});
  // 顺手写进 params.json，下次启动自动下发，不用每次上电重标
  await fetch('/calib/save?cpm='+cpm.toFixed(2)+'&liftmax='+mx,{method:'POST'});
  $('lapplyMsg').textContent='已下发并存盘：'+cpm.toFixed(2)+' counts/mm，行程 '+mx+'mm';
  $('lapplyMsg').className='ok';
};
</script></body></html>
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
    task_text = ""
    follower: LineFollower | None = None
    zone_params: zones.ZoneParams | None = None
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
                .replace("__TASK__", self.task_text)
            )
            self._send(200, html.encode("utf-8"), "text/html; charset=utf-8")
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
                "run": _run_payload(),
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
            self._send(200, json.dumps(body, ensure_ascii=False).encode(), "application/json")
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
                _state.update(v=0.0, w=0.0, t=time.monotonic(), estop=True)
            if self.mcu:
                self.mcu.estop()
            self._send(200, b'{"ok":true}')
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

        if u.path == "/run":
            name = q.get("zone", [""])[0]
            if name not in zones.ZONES:
                self._send(
                    400, json.dumps({"ok": False, "msg": f"没有这个区：{name}"}).encode(), "application/json"
                )
                return
            if self.follower is None:
                self._send(
                    200, json.dumps({"ok": False, "msg": "循迹控制器没初始化"}).encode(), "application/json"
                )
                return
            zone = zones.make_zone(name, self.follower, self.zone_params)
            with _run_lock:
                _run.update(
                    zone=name,
                    active=True,
                    note=f"{zones.ZONE_TITLES[name]} 启动",
                    t0=time.monotonic(),
                    obj=zone,
                    done=False,
                )
            # 启动区域任务时顺手解除急停锁存，并让手动摇杆的旧指令失效
            with _lock:
                _state.update(v=0.0, w=0.0, estop=False, t=0.0)
            self._send(
                200, json.dumps({"ok": True, "run": _run_payload()}).encode(), "application/json"
            )
            return

        if u.path == "/runall":
            # 整个任务：按顺序跑完基础→A→B→C→D，一个区结束自动接下一个
            order = q.get("zones", ["line,a,b,c,d"])[0]
            names = [n.strip() for n in order.split(",") if n.strip() in zones.ZONES]
            if not names:
                self._send(400, json.dumps({"ok": False, "msg": "没有有效的区"}).encode(), "application/json")
                return
            with _run_lock:
                _run["queue"] = names[1:]
            if not _start_zone(names[0]):
                self._send(200, json.dumps({"ok": False, "msg": "起不来"}).encode(), "application/json")
                return
            self._send(
                200, json.dumps({"ok": True, "queue": names, "run": _run_payload()}).encode(), "application/json"
            )
            return

        if u.path == "/stoprun":
            _stop_zone("手动停止")
            _mission_stop("网页停止")
            self._send(200, json.dumps({"ok": True}).encode(), "application/json")
            return

        if u.path == "/task":
            code = q.get("code", [""])[0].strip()
            task = None
            if code:
                try:
                    from vision.qr import parse_task

                    task = parse_task(code)
                except Exception as exc:  # noqa: BLE001
                    self._send(
                        200,
                        json.dumps({"ok": False, "msg": f"{type(exc).__name__}: {exc}"}).encode(),
                        "application/json",
                    )
                    return
            if task is None:
                self._send(
                    200,
                    json.dumps({"ok": False, "msg": "任务码格式不对，应该是 123+123 这种"}).encode(),
                    "application/json",
                )
                return
            with _run_lock:
                _run["task"] = task
            Handler.task_text = code
            self._send(
                200, json.dumps({"ok": True, "task": _task_text(task)}).encode(), "application/json"
            )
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

            # 单主控仲裁：避免两个页面同时 20Hz 上报互相覆盖
            with _lock:
                if cid and _active["cid"] and cid != _active["cid"]:
                    if now - _active["t"] < TAKEOVER_S:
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
                if _run["active"]:
                    _stop_zone("摇杆接管，区域任务已停止")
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
                        "run": _run_payload(),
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
    ap.add_argument(
        "--camera",
        default="",
        help="相机：uvc（USB 摄像头走 libuvc）/ 0（本机 V4L2）/ MJPEG URL；不给就不开视觉",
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
        "--cam-size",
        default="1280x720",
        help="相机分辨率 WxH，要和标定一致（默认 1280x720；设备不支持时会退回它自己的默认）",
    )
    args = ap.parse_args()

    try:
        cam_w, cam_h = (int(v) for v in args.cam_size.lower().replace("*", "x").split("x"))
    except Exception:  # noqa: BLE001
        raise SystemExit(f"--cam-size 格式不对：{args.cam_size}（应该像 1280x720）")

    params.load_override()

    link = link_mod.open_link(args.port, args.baud)
    mcu = MCU(link, params.WHEEL_BASE)
    follower = LineFollower(LineConfig(v_cruise=params.V_CRUISE))

    Handler.max_v = args.v_max
    Handler.max_w = args.w_max
    Handler.lift_cpm = args.lift_cpm
    Handler.lift_max = args.lift_max
    Handler.lf_speed = args.lf_speed
    Handler.follower = follower
    Handler.zone_params = zones.ZoneParams()
    Handler.mcu = mcu

    # ---- 剧本：mission.py 里的 start_xxx() 由 api.py 的原语拼出来 ----
    global _mission_link, _api_mtime
    _mission_link = MissionLink(mcu)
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
                      TagDetector(), QRReader(), args.undistort, vision_stop),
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

            with _run_lock:
                zone_active = _run["active"]
                zone = _run["obj"]
                run_t0 = _run["t0"]
                task = _run["task"]

            with _calib_lock:
                calib_active = now < _calib["until"]
                calib_v, calib_w = _calib["v"], _calib["w"]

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
            elif zone_active and zone is not None:
                if not lift_cfg_sent and params.LIFT_COUNTS_PER_MM > 0 and mcu.is_online():
                    mcu.lift_config(params.LIFT_COUNTS_PER_MM, params.LIFT_MAX_MM)
                    lift_cfg_sent = True
                snap = _vision_snapshot()
                st = mcu.state
                ctx = zones.Ctx(
                    dt=dt,
                    t=now - run_t0,
                    ir=st.line_mask if st else 0,
                    line=snap["line"],
                    conf=snap["conf"],
                    blocks=snap["blocks"],
                    rings=snap["rings"],
                    lift=mcu.lift,
                    task=task,
                    frame_w=snap["w"],
                    frame_h=snap["h"],
                    enc_l=st.enc_l if st else 0,
                    enc_r=st.enc_r if st else 0,
                )
                cmd = zone.step(ctx)
                # 升降动作由 Zone 提出请求、这里真正下发，Zone 本身不碰串口
                lift_mm = getattr(zone, "lift_request", lambda: None)()
                if lift_mm is not None:
                    mcu.lift_move(int(lift_mm))
                lower_mm = getattr(zone, "lower_request", lambda: None)()
                if lower_mm is not None:
                    mcu.lift_move(int(lower_mm))
                # 跟踪段交给下位机的循迹模块，只有动作段才由上位机接管
                if cmd.mode == "track":
                    want = zone.track_speed if zone.track_speed is not None else Handler.lf_speed
                    if want and want != last_lf_speed:
                        mcu.set_lf_speed(float(want))
                        last_lf_speed = want
                    mcu.start_line_follow()
                elif cmd.mode == "stop":
                    mcu.stop()
                else:
                    mcu.manual(cmd.v, cmd.w)
                with _run_lock:
                    _run["note"] = cmd.note
                if cmd.done:
                    with _run_lock:
                        queue = list(_run.get("queue") or [])
                    if queue:
                        # 「整个任务」模式：跑完一个区自动接下一个
                        nxt = queue.pop(0)
                        with _run_lock:
                            _run["queue"] = queue
                        _start_zone(nxt)
                    else:
                        _stop_zone(cmd.note)
                        with _run_lock:
                            _run["done"] = True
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

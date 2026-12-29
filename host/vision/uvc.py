"""UVC 摄像头：用 libuvc 直接读 USB 摄像头，完全绕开内核 V4L2。

为什么要绕开内核
    这台手机的内核没编 uvcvideo，`/dev/video*` 只有内置 ISP 的节点，
    OpenCV 打不开；Camera2 的 HAL 也没开外接相机。但 UVC 协议本身不依赖
    内核——libuvc 用 libusb 直接和摄像头说话，AUSBC 用的就是这套。

为什么要用独立子进程隔离 libuvc
    Ubuntu 22.04 arm64 仓库里的 libuvc 0.0.6 在 USB 等时传输异常停流后，
    调用 `uvc_stop_streaming()` 会无限阻塞在 `pthread_cond_wait` 等待已
    取消的 URB 回调，导致整个视觉线程永久卡死、无法重连，接口也一直锁在
    altsetting=7。把 libuvc 放进轻量独立子进程（不导入 cv2/numpy）后：
    1. 正常关闭/重连先发 SIGTERM 等优雅退出，超时（0.4s）直接 SIGKILL；
    2. 内核立即回收子进程并关闭 usbfs 句柄、归零 altsetting，彻底杜绝死锁；
    3. 子进程启动时设置 Linux PR_SET_PDEATHSIG=SIGKILL，主进程异常退出时
       不会遗留孤儿进程占用摄像头；
    4. 若重连后仍打不开或持续无帧，自动通过 sysfs `authorized` 0→1 做
       USB 软复位再重开，无需拔插线缆。

依赖
    chroot 里 `apt install libuvc-dev` 就有了 libuvc.so.0。
    用 UvcCamera 之前要先把 AUSBC 之类的 App 关掉，USB 设备同一时刻
    只能被一个进程占用，否则会报 UVC_ERROR_BUSY。
"""

from __future__ import annotations

import argparse
import atexit
import ctypes
import os
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

#: uvc_frame_format 枚举里 MJPEG 的值（见 libuvc.h，0=ANY/1=UNCOMPRESSED/…/7=MJPEG）。
UVC_FRAME_FORMAT_MJPEG = 7

#: 默认摄像头 USB VID/PID（0bda:3031）。换摄像头时改这两个，或在构造时传进来。
DEFAULT_VID = 0x0BDA
DEFAULT_PID = 0x3031

#: 子进程与主进程之间专用管道协议的消息头格式：小端 <消息类型 uint32, 负载字节数 uint32>。
_MSG_HEADER = struct.Struct("<II")
#: 子进程就绪消息负载格式：小端 <宽 uint32, 高 uint32, 帧率 uint32>。
_READY_PAYLOAD = struct.Struct("<III")
#: 协议消息类型：1=就绪，2=错误文本，3=单帧 MJPEG 原始字节。
_MSG_READY = 1
_MSG_ERROR = 2
_MSG_FRAME = 3
#: 单帧最大允许字节数（8 MiB），防止管道异常时分配超大内存。
_MAX_PAYLOAD_BYTES = 8 * 1024 * 1024

#: 启动子进程并等待 UVC 就绪的最大超时时间（秒）。
_START_TIMEOUT_S = 6.0
#: 优雅关闭子进程（SIGTERM）的等待上限（秒），超时则直接 SIGKILL 破除 libuvc 死锁。
_STOP_GRACE_S = 0.4
#: Linux prctl(PR_SET_PDEATHSIG, ...) 常量，父进程死亡时内核自动向子进程发信号。
_PR_SET_PDEATHSIG = 1

#: USB 设备 sysfs 根目录，用于按 VID/PID 定位设备并执行 authorized 0→1 软复位。
_USB_SYSFS_DIR = Path("/sys/bus/usb/devices")


class _StreamCtrl(ctypes.Structure):
    """uvc_stream_ctrl_t 对 Python 是不透明的，留够字节让 C 去填。"""

    _fields_ = [("raw", ctypes.c_ubyte * 64)]


class _Frame(ctypes.Structure):
    """uvc_frame_t 的前半段，只取我们读得到的字段。

    字段顺序必须和 libuvc.h 一致：注意 width/height 是 uint32 而不是
    size_t，写错会读出一堆垃圾。
    """

    _fields_ = [
        ("data", ctypes.c_void_p),
        ("data_bytes", ctypes.c_size_t),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("frame_format", ctypes.c_int),
        ("step", ctypes.c_size_t),
        ("sequence", ctypes.c_uint32),
        ("capture_time_s", ctypes.c_long),
        ("capture_time_us", ctypes.c_long),
        ("source", ctypes.c_void_p),
        ("library_owns_data", ctypes.c_uint8),
    ]


_CALLBACK = ctypes.CFUNCTYPE(None, ctypes.POINTER(_Frame), ctypes.c_void_p)


def _is_valid_mjpeg(frame_bytes: bytes) -> bool:
    """快速校验一帧 MJPEG 字节是否包含完整的 JPEG 起始标记（SOI）和结束标记（EOI）。

    USB 等时传输在偶发丢包时会产生半截帧，提前丢弃可减少 libjpeg 刷屏告警
    以及花屏帧对二维码/圆环/车道线检测的干扰。

    参数：
        frame_bytes：从 libuvc 回调拷贝出的原始帧字节。
    返回：
        bool：True 表示以 0xFFD8 开头且末尾 32 字节内含 0xFFD9；False 表示截断/坏帧。
    """
    if len(frame_bytes) < 64:
        return False
    if frame_bytes[:2] != b"\xff\xd8":
        return False
    return b"\xff\xd9" in frame_bytes[-32:]


def _write_all(file_desc: int, data: bytes) -> None:
    """向底层文件描述符循环写入全部字节，处理短写情况。

    参数：
        file_desc：可写管道的文件描述符编号。
        data：待发送的完整字节串。
    返回：
        无；管道对端关闭时抛出 BrokenPipeError / OSError。
    """
    view = memoryview(data)
    written = 0
    total = len(view)
    while written < total:
        n = os.write(file_desc, view[written:])
        if n <= 0:
            raise BrokenPipeError("uvc 管道写入返回 0")
        written += n


def _send_packet(file_desc: int, msg_type: int, payload: bytes) -> None:
    """按固定帧头格式向专用管道发送一条完整消息。

    参数：
        file_desc：可写管道的文件描述符编号。
        msg_type：消息类型常量（_MSG_READY / _MSG_ERROR / _MSG_FRAME）。
        payload：消息体字节串。
    返回：
        无；管道断开时抛出 OSError。
    """
    header = _MSG_HEADER.pack(msg_type, len(payload))
    _write_all(file_desc, header)
    if payload:
        _write_all(file_desc, payload)


def _read_exact_fd(file_desc: int, length: int, deadline: float | None = None) -> bytes | None:
    """从可读管道文件描述符精确读取指定字节数，可选带截止时间。

    参数：
        file_desc：可读管道的文件描述符编号。
        length：期望读取的字节数。
        deadline：可选的 time.monotonic() 截止时间；None 表示阻塞直到读满或 EOF。
    返回：
        bytes | None：读满时返回长度为 length 的字节串；遇到 EOF 返回 None；
        超时抛出 TimeoutError。
    """
    if length == 0:
        return b""
    chunks: list[bytes] = []
    remaining = length
    while remaining > 0:
        if deadline is not None:
            wait_s = deadline - time.monotonic()
            if wait_s <= 0:
                raise TimeoutError("等待 UVC 子进程消息超时")
            ready, _, _ = select.select([file_desc], [], [], wait_s)
            if not ready:
                raise TimeoutError("等待 UVC 子进程消息超时")
        chunk = os.read(file_desc, remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return chunks[0] if len(chunks) == 1 else b"".join(chunks)


def _read_packet_fd(
    file_desc: int, deadline: float | None = None
) -> tuple[int, bytes] | None:
    """从专用管道读取一条完整消息（类型 + 负载）。

    参数：
        file_desc：可读管道的文件描述符编号。
        deadline：可选的 time.monotonic() 截止时间。
    返回：
        (int, bytes) | None：成功返回 (msg_type, payload)；EOF 返回 None；
        超时抛出 TimeoutError；包长异常抛出 RuntimeError。
    """
    raw_header = _read_exact_fd(file_desc, _MSG_HEADER.size, deadline=deadline)
    if raw_header is None:
        return None
    msg_type, payload_len = _MSG_HEADER.unpack(raw_header)
    if payload_len > _MAX_PAYLOAD_BYTES:
        raise RuntimeError(f"UVC 管道帧长度异常：{payload_len}")
    payload = _read_exact_fd(file_desc, payload_len, deadline=deadline)
    if payload is None:
        return None
    return msg_type, payload


def _set_parent_death_signal() -> None:
    """在 Linux 子进程中注册 PR_SET_PDEATHSIG=SIGKILL，避免主进程崩掉后残留孤儿进程。

    参数：
        无。
    返回：
        无（非 Linux 或调用失败时静默忽略）。
    """
    if not sys.platform.startswith("linux"):
        return
    try:
        libc = ctypes.CDLL("libc.so.6")
        libc.prctl(_PR_SET_PDEATHSIG, signal.SIGKILL, 0, 0, 0)
    except Exception:  # noqa: BLE001
        pass


def _find_usb_sysfs_paths(vid: int, pid: int, sysfs_dir: Path = _USB_SYSFS_DIR) -> list[Path]:
    """在 sysfs 中查找匹配目标 VID/PID 的所有 USB 设备目录。

    参数：
        vid：USB 厂商 ID（如 0x0BDA）。
        pid：USB 产品 ID（如 0x3031）。
        sysfs_dir：sysfs USB 设备根目录，默认 /sys/bus/usb/devices（测试可注入）。
    返回：
        list[Path]：匹配到的设备目录列表（可能为空）。
    """
    want_vid = f"{vid:04x}"
    want_pid = f"{pid:04x}"
    matched: list[Path] = []
    if not sysfs_dir.is_dir():
        return matched
    try:
        entries = list(sysfs_dir.iterdir())
    except OSError:
        return matched
    for dev_dir in entries:
        vid_file = dev_dir / "idVendor"
        pid_file = dev_dir / "idProduct"
        if not (vid_file.is_file() and pid_file.is_file()):
            continue
        try:
            got_vid = vid_file.read_text(encoding="ascii").strip().lower()
            got_pid = pid_file.read_text(encoding="ascii").strip().lower()
        except OSError:
            continue
        if got_vid == want_vid and got_pid == want_pid:
            matched.append(dev_dir)
    return matched


def _reset_usb_device(vid: int, pid: int, sysfs_dir: Path = _USB_SYSFS_DIR) -> bool:
    """通过 sysfs `authorized` 0→1 对目标 USB 摄像头执行免拔插软复位。

    当摄像头固件本身卡死（仅杀死 libuvc 进程重开仍无帧或报 IO 错误）时，
    写 `authorized=0` 再写 `1` 会让内核重新配置并枚举该设备。

    参数：
        vid：USB 厂商 ID。
        pid：USB 产品 ID。
        sysfs_dir：sysfs USB 设备根目录，默认 /sys/bus/usb/devices。
    返回：
        bool：至少成功复位了一个匹配设备返回 True，否则返回 False。
    """
    reset_any = False
    for dev_dir in _find_usb_sysfs_paths(vid, pid, sysfs_dir=sysfs_dir):
        auth_file = dev_dir / "authorized"
        if not auth_file.is_file():
            continue
        try:
            auth_file.write_text("0\n", encoding="ascii")
            time.sleep(0.3)
            auth_file.write_text("1\n", encoding="ascii")
            reset_any = True
        except OSError:
            continue
    if reset_any:
        time.sleep(0.6)
    return reset_any


def _parse_size_list(raw_text: str) -> list[tuple[int, int, int]]:
    """解析命令行传入的候选分辨率列表，格式为 `WxH@FPS,WxH@FPS`。

    参数：
        raw_text：逗号分隔的分辨率描述字符串。
    返回：
        list[tuple[int, int, int]]：解析出的 (width, height, fps) 列表。
    """
    sizes: list[tuple[int, int, int]] = []
    for item in raw_text.split(","):
        item = item.strip()
        if not item:
            continue
        wh_part, _, fps_part = item.partition("@")
        w_part, _, h_part = wh_part.lower().partition("x")
        sizes.append((int(w_part), int(h_part), int(fps_part or "30")))
    return sizes


def _format_size_list(sizes: list[tuple[int, int, int]]) -> str:
    """把 (width, height, fps) 列表格式化为命令行传递字符串。

    参数：
        sizes：分辨率元组列表。
    返回：
        str：逗号分隔的 `WxH@FPS` 字符串。
    """
    return ",".join(f"{w}x{h}@{fps}" for (w, h, fps) in sizes)


class _DirectLibuvcWorker:
    """运行在隔离子进程里的 libuvc 采帧器。

    libuvc 回调线程只做内存拷贝与最新帧替换（不阻塞在管道写入上），
    子进程主线程负责把最新一帧 MJPEG 写入专用管道，并在收到 SIGTERM
    或管道断开时尝试优雅释放句柄。
    """

    def __init__(
        self,
        pipe_fd: int,
        vid: int,
        pid: int,
        attempts: list[tuple[int, int, int]],
    ) -> None:
        self._pipe_fd = pipe_fd
        self._vid = vid
        self._pid = pid
        self._attempts = attempts
        self._lib = None
        self._ctx = None
        self._devh = None
        self._streaming = False
        self._size = attempts[0]
        #: 条件变量保护最新待发送 MJPEG 帧与退出标志，防止回调线程阻塞。
        self._cond = threading.Condition()
        self._pending_frame: bytes | None = None
        self._stop_requested = False
        #: 连续收到未含 EOI 帧的计数：超过阈值时兜底放行，避免兼容奇葩相机时永远丢帧。
        self._consecutive_no_eoi = 0
        self._cb = _CALLBACK(self._on_frame)

    def request_stop(self) -> None:
        """在信号处理函数里无锁置位退出标志，避免与主线程条件变量锁重入死锁。"""
        self._stop_requested = True

    def _bind_prototypes(self) -> None:
        """声明 libuvc C 函数签名，确保 64 位指针参数不被 ctypes 截断。"""
        lib = self._lib
        lib.uvc_init.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p]
        lib.uvc_init.restype = ctypes.c_int
        lib.uvc_find_device.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_void_p),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_char_p,
        ]
        lib.uvc_find_device.restype = ctypes.c_int
        lib.uvc_open.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
        lib.uvc_open.restype = ctypes.c_int
        lib.uvc_get_stream_ctrl_format_size.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_StreamCtrl),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_int,
        ]
        lib.uvc_get_stream_ctrl_format_size.restype = ctypes.c_int
        lib.uvc_start_streaming.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_StreamCtrl),
            _CALLBACK,
            ctypes.c_void_p,
            ctypes.c_uint8,
        ]
        lib.uvc_start_streaming.restype = ctypes.c_int
        lib.uvc_stop_streaming.argtypes = [ctypes.c_void_p]
        lib.uvc_close.argtypes = [ctypes.c_void_p]
        lib.uvc_exit.argtypes = [ctypes.c_void_p]
        lib.uvc_strerror.argtypes = [ctypes.c_int]
        lib.uvc_strerror.restype = ctypes.c_char_p

    def _err(self, code: int) -> str:
        """把 libuvc 错误码转为可读字符串。"""
        return f"{code} {self._lib.uvc_strerror(code).decode(errors='replace')}"

    def _open_and_start(self) -> None:
        """初始化 libuvc、打开目标设备并按候选分辨率启动 MJPEG 等时流。"""
        try:
            self._lib = ctypes.CDLL("libuvc.so.0")
        except OSError as exc:
            raise RuntimeError(
                "找不到 libuvc.so.0，先在 chroot 里 apt install libuvc-dev"
            ) from exc
        self._bind_prototypes()

        lib = self._lib
        self._ctx = ctypes.c_void_p()
        code = lib.uvc_init(ctypes.byref(self._ctx), None)
        if code != 0:
            self._ctx = None
            raise RuntimeError(f"uvc_init 失败：{self._err(code)}")

        dev = ctypes.c_void_p()
        code = lib.uvc_find_device(self._ctx, ctypes.byref(dev), self._vid, self._pid, None)
        if code != 0:
            self.close()
            raise RuntimeError(
                f"没找到 UVC 摄像头 {self._vid:04x}:{self._pid:04x}（{self._err(code)}）。"
                "检查：USB 插好没有；AUSBC 之类占用摄像头的 App 是不是还开着"
            )

        self._devh = ctypes.c_void_p()
        code = lib.uvc_open(dev, ctypes.byref(self._devh))
        if code != 0:
            self._devh = None
            self.close()
            raise RuntimeError(
                f"uvc_open 失败：{self._err(code)}（多半是设备被别的 App 占着）"
            )

        last_err = ""
        for (width, height, fps) in self._attempts:
            ctrl = _StreamCtrl()
            code = lib.uvc_get_stream_ctrl_format_size(
                self._devh,
                ctypes.byref(ctrl),
                UVC_FRAME_FORMAT_MJPEG,
                width,
                height,
                fps,
            )
            if code != 0:
                last_err = f"{width}x{height}@{fps}: {self._err(code)}"
                continue
            code = lib.uvc_start_streaming(
                self._devh, ctypes.byref(ctrl), self._cb, None, 0
            )
            if code != 0:
                last_err = f"{width}x{height}@{fps} start: {self._err(code)}"
                continue
            self._size = (width, height, fps)
            self._streaming = True
            return

        self.close()
        raise RuntimeError(f"没有一个分辨率能开起来，最后一次：{last_err}")

    def _on_frame(self, frame_ptr, _user) -> None:
        """libuvc 帧回调：仅拷贝有效 MJPEG 字节并覆盖单槽缓冲，绝不做管道 I/O。"""
        frame = frame_ptr.contents
        if not frame.data or frame.data_bytes == 0 or frame.data_bytes > _MAX_PAYLOAD_BYTES:
            return
        try:
            buf = ctypes.string_at(frame.data, frame.data_bytes)
        except Exception:  # noqa: BLE001
            return
        if _is_valid_mjpeg(buf):
            self._consecutive_no_eoi = 0
        else:
            # 丢弃偶发 USB 丢包导致的截断帧；若连续 15 帧都无 EOI 再兜底放行，避免死等
            self._consecutive_no_eoi += 1
            if self._consecutive_no_eoi <= 15 or buf[:2] != b"\xff\xd8":
                return
        with self._cond:
            self._pending_frame = buf
            self._cond.notify()

    def run(self) -> int:
        """子进程主流程：启动流 -> 发就绪包 -> 持续推送最新帧 -> 退出清理。

        参数：
            无。
        返回：
            int：进程退出码（0 表示正常结束，1 表示启动失败）。
        """
        try:
            self._open_and_start()
        except Exception as exc:  # noqa: BLE001
            try:
                _send_packet(self._pipe_fd, _MSG_ERROR, str(exc).encode("utf-8", "replace"))
            except OSError:
                pass
            return 1

        try:
            _send_packet(self._pipe_fd, _MSG_READY, _READY_PAYLOAD.pack(*self._size))
            while not self._stop_requested:
                with self._cond:
                    while self._pending_frame is None and not self._stop_requested:
                        self._cond.wait(timeout=0.05)
                    if self._stop_requested:
                        break
                    frame_bytes = self._pending_frame
                    self._pending_frame = None
                if frame_bytes is not None:
                    _send_packet(self._pipe_fd, _MSG_FRAME, frame_bytes)
        except OSError:
            # 父进程关闭管道时直接进入退出流程
            pass
        finally:
            self.close()
        return 0

    def close(self) -> None:
        """优雅关闭 libuvc 流、设备与上下文（若卡死在 libuvc 内部，由父进程 SIGKILL 兜底）。"""
        lib = self._lib
        if lib is None:
            return
        if self._streaming and self._devh:
            self._streaming = False
            lib.uvc_stop_streaming(self._devh)
        if self._devh:
            devh = self._devh
            self._devh = None
            lib.uvc_close(devh)
        if self._ctx:
            ctx = self._ctx
            self._ctx = None
            lib.uvc_exit(ctx)


def _run_worker_cli(argv: list[str]) -> int:
    """隔离 UVC 采帧子进程的 CLI 入口（由 UvcCamera 通过 subprocess 拉起）。

    参数：
        argv：命令行参数列表（不含脚本名）。
    返回：
        int：子进程退出码。
    """
    parser = argparse.ArgumentParser(description="libuvc 隔离采帧子进程")
    parser.add_argument("--worker", action="store_true", required=True)
    parser.add_argument("--fd", type=int, required=True)
    parser.add_argument("--vid", type=int, required=True)
    parser.add_argument("--pid", type=int, required=True)
    parser.add_argument("--sizes", type=str, required=True)
    args = parser.parse_args(argv)

    _set_parent_death_signal()
    attempts = _parse_size_list(args.sizes)
    worker = _DirectLibuvcWorker(args.fd, args.vid, args.pid, attempts)

    def _handle_term(_signum, _frame) -> None:
        worker.request_stop()

    signal.signal(signal.SIGTERM, _handle_term)
    signal.signal(signal.SIGINT, _handle_term)
    try:
        return worker.run()
    finally:
        try:
            os.close(args.fd)
        except OSError:
            pass


class UvcCamera:
    """和 vision.Camera 同样的接口：read() 返回 (最新帧, 帧序号)。

    底层 libuvc 隔离在独立子进程里运行，通过专用管道推送最新完整 MJPEG 帧；
    主进程读线程只保存最新原始字节，真正需要消费时才在 read() 里按需软解为 BGR 图：
    - 避免 30fps 无效解码把手机 CPU 打满，视觉线程永远拿到最新帧；
    - USB 停流触发 reopen() 时，若 libuvc 0.0.6 在 uvc_stop_streaming 死锁，
      0.4s 后直接 SIGKILL 子进程，内核立即释放 USB 接口与 altsetting，绝不卡死主进程；
    - 若仅重启子进程仍无法恢复，自动通过 sysfs authorized 0→1 复位 USB 摄像头再重试。
    """

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        vid: int = DEFAULT_VID,
        pid: int = DEFAULT_PID,
        fallback_sizes: tuple[tuple[int, int, int], ...] = (
            (640, 480, 30),
            (1280, 720, 30),
        ),
    ) -> None:
        import cv2  # 延迟导入：没有视觉依赖时也能 import 本模块
        import numpy as np

        self._cv2 = cv2
        self._np = np
        self._lock = threading.Lock()
        self._want_size = (int(width), int(height), int(fps))
        self._vid = int(vid)
        self._pid = int(pid)
        self._fallback_sizes = tuple((int(w), int(h), int(f)) for (w, h, f) in fallback_sizes)

        #: 最新一帧原始 MJPEG 字节，由管道读线程写入、read() 按需软解。
        self._raw_buf: bytes | None = None
        #: 跨 reopen 单调递增的帧号，避免下游视觉缓存 seq 冲突。
        self._seq = 0
        #: 最近一次已尝试解码的帧号：坏帧只试解一次，防止断流时死循环刷日志。
        self._tried_seq = 0
        self._decoded_seq = 0
        self._decoded_frame = None
        self._decode_errors = 0
        #: 累计收到的回调帧数（含跨 reopen）。
        self._frames_cb = 0
        #: 当前这一轮子进程启动以来收到的帧数，用于判断是否需要 USB 软复位。
        self._frames_since_open = 0
        self._reopens = 0
        self._usb_resets = 0
        self._forced_kills = 0
        self._size = self._want_size

        #: 当前运行中的采帧子进程对象、专用读管道文件描述符与后台读线程。
        self._proc: subprocess.Popen | None = None
        self._pipe_r: int | None = None
        self._reader_thread: threading.Thread | None = None
        self._closing = False

        atexit.register(self.close)
        self._open_device_and_stream(allow_usb_reset=True)

    def _candidate_sizes(self) -> list[tuple[int, int, int]]:
        """生成按优先级去重后的候选分辨率列表。"""
        return [self._want_size] + [s for s in self._fallback_sizes if s != self._want_size]

    def _spawn_worker_once(self) -> None:
        """拉起一次 UVC 隔离采帧子进程，并等待其在超时内回传就绪消息。

        参数：
            无。
        返回：
            无；超时或子进程报错时强制清理子进程并抛出 RuntimeError。
        """
        r_fd, w_fd = os.pipe()
        cmd = [
            sys.executable,
            "-B",
            str(Path(__file__).resolve()),
            "--worker",
            "--fd",
            str(w_fd),
            "--vid",
            str(self._vid),
            "--pid",
            str(self._pid),
            "--sizes",
            _format_size_list(self._candidate_sizes()),
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                pass_fds=(w_fd,),
            )
        except Exception:
            os.close(r_fd)
            os.close(w_fd)
            raise
        # 父进程不再持有写端，确保子进程异常退出时读端能立刻收到 EOF
        os.close(w_fd)

        deadline = time.monotonic() + _START_TIMEOUT_S
        try:
            pkt = _read_packet_fd(r_fd, deadline=deadline)
        except Exception as exc:
            self._terminate_process(proc, r_fd)
            raise RuntimeError(f"UVC 采帧子进程启动超时或异常：{exc}") from exc

        if pkt is None:
            code = proc.poll()
            self._terminate_process(proc, r_fd)
            raise RuntimeError(f"UVC 采帧子进程提前退出（exit={code}）")

        msg_type, payload = pkt
        if msg_type == _MSG_ERROR:
            err_text = payload.decode("utf-8", "replace")
            self._terminate_process(proc, r_fd)
            raise RuntimeError(err_text)

        if msg_type != _MSG_READY or len(payload) != _READY_PAYLOAD.size:
            self._terminate_process(proc, r_fd)
            raise RuntimeError(f"UVC 采帧子进程握手异常（type={msg_type}, len={len(payload)}）")

        self._size = _READY_PAYLOAD.unpack(payload)
        self._proc = proc
        self._pipe_r = r_fd
        self._frames_since_open = 0
        self._closing = False
        self._reader_thread = threading.Thread(
            target=self._reader_loop,
            args=(r_fd,),
            name="uvc-reader",
            daemon=True,
        )
        self._reader_thread.start()

    def _open_device_and_stream(self, allow_usb_reset: bool = False) -> None:
        """打开 UVC 摄像头并启动隔离采帧子进程；可选在失败时做一次 USB 软复位重试。

        参数：
            allow_usb_reset：首次打开失败时是否尝试通过 sysfs authorized 0→1 复位后再试一次。
        返回：
            无；仍失败时抛出 RuntimeError。
        """
        try:
            self._spawn_worker_once()
            return
        except RuntimeError:
            if not allow_usb_reset:
                raise
            if not _reset_usb_device(self._vid, self._pid):
                raise
            self._usb_resets += 1
            self._spawn_worker_once()

    def _reader_loop(self, pipe_r: int) -> None:
        """后台轻量读线程：持续排空专用管道并只保留最新一帧 MJPEG 字节。

        参数：
            pipe_r：专用管道读端文件描述符。
        返回：
            无（管道关闭、EOF 或异常时退出）。
        """
        try:
            while True:
                pkt = _read_packet_fd(pipe_r)
                if pkt is None:
                    break
                msg_type, payload = pkt
                if msg_type != _MSG_FRAME or not payload:
                    continue
                with self._lock:
                    self._raw_buf = payload
                    self._seq += 1
                    self._frames_cb += 1
                    self._frames_since_open += 1
        except OSError:
            pass
        finally:
            try:
                os.close(pipe_r)
            except OSError:
                pass

    def _terminate_process(self, proc: subprocess.Popen | None, pipe_r: int | None) -> None:
        """先优雅停止子进程，超时则 SIGKILL 强制回收，彻底避免 libuvc 死锁。

        参数：
            proc：待回收的子进程对象。
            pipe_r：若读线程尚未启动，需要这里一并关闭的读端 fd（读线程已启动时传 None）。
        返回：
            无。
        """
        if pipe_r is not None:
            try:
                os.close(pipe_r)
            except OSError:
                pass
        if proc is None:
            return
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=_STOP_GRACE_S)
            except subprocess.TimeoutExpired:
                # 典型场景：libuvc 0.0.6 卡死在 uvc_stop_streaming 的 pthread_cond_wait
                self._forced_kills += 1
                try:
                    proc.kill()
                    proc.wait(timeout=1.5)
                except Exception:  # noqa: BLE001
                    pass
            except Exception:  # noqa: BLE001
                pass

    # -- 对外接口 -------------------------------------------------------
    def read(self):
        """按需解码并返回 (最新 BGR 帧, 帧序号)，和 vision.Camera 接口一致。

        参数：
            无。
        返回：
            (np.ndarray | None, int)：最新解码画面与递增帧号；无画面或解码失败返回上次帧或 (None, 0)。
        """
        with self._lock:
            raw_buf = self._raw_buf
            seq = self._seq
        if raw_buf is None or seq == 0:
            return None, 0
        # 同一帧号（无论上次成功还是坏帧失败）都不重复软解，避免断流后死循环刷日志
        if seq == self._tried_seq:
            return self._decoded_frame, self._decoded_seq
        self._tried_seq = seq
        try:
            img = self._cv2.imdecode(
                self._np.frombuffer(raw_buf, self._np.uint8),
                self._cv2.IMREAD_COLOR,
            )
        except Exception:  # noqa: BLE001
            self._decode_errors += 1
            return self._decoded_frame, self._decoded_seq
        if img is None:
            self._decode_errors += 1
            return self._decoded_frame, self._decoded_seq
        self._decoded_frame = img
        self._decoded_seq = seq
        return img, seq

    def reopen(self) -> None:
        """在 USB 闪断/等时停流后，终止旧采帧子进程并重新打开 UVC 视频流。

        若上一轮子进程自启动后一帧都没收到（或被强制 SIGKILL 后直接重开失败），
        会自动通过 sysfs `authorized` 0→1 对摄像头做一次 USB 软复位再重开。

        参数：
            无。
        返回：
            无；重开失败时抛出 RuntimeError，由视觉线程按冷却间隔继续重试。
        """
        had_no_frames = self._frames_since_open == 0
        self.close()
        with self._lock:
            self._raw_buf = None
            cur_seq = self._seq
        self._decoded_frame = None
        self._tried_seq = cur_seq
        self._decoded_seq = cur_seq
        if had_no_frames:
            if _reset_usb_device(self._vid, self._pid):
                self._usb_resets += 1
            self._open_device_and_stream(allow_usb_reset=False)
        else:
            self._open_device_and_stream(allow_usb_reset=True)
        self._reopens += 1

    @property
    def size(self) -> tuple[int, int, int]:
        """返回当前协商成功的 (width, height, fps)。"""
        return self._size

    @property
    def stats(self) -> dict:
        """返回摄像头运行统计，便于现场排错。"""
        proc = self._proc
        return {
            "size": self._size,
            "frames": self._frames_cb,
            "decode_errors": self._decode_errors,
            "reopens": self._reopens,
            "usb_resets": self._usb_resets,
            "forced_kills": self._forced_kills,
            "worker_alive": proc is not None and proc.poll() is None,
        }

    def close(self) -> None:
        """停止采帧子进程并回收读线程，绝不会因 libuvc 死锁而无限阻塞。"""
        if self._closing:
            return
        self._closing = True
        proc = self._proc
        reader = self._reader_thread
        self._proc = None
        self._pipe_r = None
        self._reader_thread = None

        # 先终止子进程（超时则 SIGKILL），写端随之关闭，读线程立刻收到 EOF 退出
        self._terminate_process(proc, None)
        if reader is not None and reader.is_alive() and reader is not threading.current_thread():
            reader.join(timeout=1.0)


if __name__ == "__main__":
    raise SystemExit(_run_worker_cli(sys.argv[1:]))

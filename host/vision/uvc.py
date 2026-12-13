"""UVC 摄像头：用 libuvc 直接读 USB 摄像头，完全绕开内核 V4L2。

为什么要绕开内核
    这台手机的内核没编 uvcvideo，`/dev/video*` 只有内置 ISP 的节点，
    OpenCV 打不开；Camera2 的 HAL 也没开外接相机。但 UVC 协议本身不依赖
    内核——libuvc 用 libusb 直接和摄像头说话，AUSBC 用的就是这套。

为什么不用 pyusb
    这个摄像头的视频端点只有等时（isochronous）传输，而 pyusb 只支持
    bulk/interrupt。libuvc 内部实现了等时传输，所以只能靠它。
    （串口的 CH340 是 bulk，那条路 pyusb 就够了。）

依赖
    chroot 里 `apt install libuvc-dev` 就有了 libuvc.so.0。
    用 UvcCamera 之前要先把 AUSBC 之类的 App 关掉，USB 设备同一时刻
    只能被一个进程占用，否则会报 UVC_ERROR_BUSY。
"""

from __future__ import annotations

import ctypes
import threading

import numpy as np

#: uvc_frame_format 枚举里 MJPEG 的值（见 libuvc.h，0=ANY/1=UNCOMPRESSED/…/7=MJPEG）。
UVC_FRAME_FORMAT_MJPEG = 7

#: 默认摄像头。换摄像头时改这两个，或者在构造时传进来。
DEFAULT_VID = 0x0BDA
DEFAULT_PID = 0x3031


class _StreamCtrl(ctypes.Structure):
    """uvc_stream_ctrl_t 对 Python 是不透明的，留够字节让 C 去填。"""

    _fields_ = [("raw", ctypes.c_ubyte * 64)]


class _Frame(ctypes.Structure):
    """uvc_frame_t 的前半段，只取我们读得到的字段。

    字段顺序必须和 libuvc.h 一致：注意 width/height 是 uint32 而不是
    size_t，写错会读出一堆垃圾（第一次就是这么翻车的）。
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


class UvcCamera:
    """和 vision.Camera 同样的接口：read() 返回 (最新帧, 帧序号)。

    libuvc 回调线程只保存最新一帧的原始 MJPEG 字节，真正需要消费时才在
    read() 里按需软解为 BGR 图：既避免 30fps 无效解码把手机 CPU 打满，
    又保证视觉线程永远拿到最新一帧、不排队积压。
    """

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        vid: int = DEFAULT_VID,
        pid: int = DEFAULT_PID,
        fallback_sizes: tuple[tuple[int, int, int], ...] = ((640, 480, 30), (1280, 720, 30)),
    ) -> None:
        import cv2  # 延迟导入：没有视觉依赖时也能 import 本模块

        self._cv2 = cv2
        self._lock = threading.Lock()
        self._raw_buf: bytes | None = None
        self._seq = 0
        self._decoded_seq = 0
        self._decoded_frame: np.ndarray | None = None
        self._decode_errors = 0
        self._frames_cb = 0

        try:
            self._lib = ctypes.CDLL("libuvc.so.0")
        except OSError as exc:  # 没装 libuvc
            raise RuntimeError(
                "找不到 libuvc.so.0，先在 chroot 里 apt install libuvc-dev"
            ) from exc

        self._bind_prototypes()
        lib = self._lib

        self._ctx = ctypes.c_void_p()
        self._check(lib.uvc_init(ctypes.byref(self._ctx), None), "uvc_init")

        dev = ctypes.c_void_p()
        code = lib.uvc_find_device(self._ctx, ctypes.byref(dev), vid, pid, None)
        if code != 0:
            lib.uvc_exit(self._ctx)
            raise RuntimeError(
                f"没找到 UVC 摄像头 {vid:04x}:{pid:04x}（{self._err(code)}）。"
                "检查：USB 插好没有；AUSBC 之类占用摄像头的 App 是不是还开着"
            )

        self._devh = ctypes.c_void_p()
        code = lib.uvc_open(dev, ctypes.byref(self._devh))
        if code != 0:
            lib.uvc_exit(self._ctx)
            raise RuntimeError(f"uvc_open 失败：{self._err(code)}（多半是设备被别的 App 占着）")

        self._cb = _CALLBACK(self._on_frame)
        self._streaming = False
        self._open_stream((width, height, fps), fallback_sizes)

    # -- 初始化细节 -----------------------------------------------------
    def _bind_prototypes(self) -> None:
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
        return f"{code} {self._lib.uvc_strerror(code).decode(errors='replace')}"

    def _check(self, code: int, what: str) -> None:
        if code != 0:
            raise RuntimeError(f"{what} 失败：{self._err(code)}")

    def _open_stream(self, want: tuple[int, int, int], fallbacks) -> None:
        lib = self._lib
        attempts = [want] + [s for s in fallbacks if s != want]
        last = ""
        for (w, h, fps) in attempts:
            ctrl = _StreamCtrl()
            code = lib.uvc_get_stream_ctrl_format_size(
                self._devh, ctypes.byref(ctrl), UVC_FRAME_FORMAT_MJPEG, w, h, fps
            )
            if code != 0:
                last = f"{w}x{h}@{fps}: {self._err(code)}"
                continue
            code = lib.uvc_start_streaming(self._devh, ctypes.byref(ctrl), self._cb, None, 0)
            if code != 0:
                last = f"{w}x{h}@{fps} start: {self._err(code)}"
                continue
            self._size = (w, h, fps)
            self._streaming = True
            return
        self.close()
        raise RuntimeError(f"没有一个分辨率能开起来，最后一次：{last}")

    # -- libuvc 回调（跑在 libuvc 自己的线程里）--------------------------
    def _on_frame(self, frame_ptr, _user) -> None:
        """libuvc 帧回调：仅拷贝压缩后的 MJPEG 字节，避免在 30fps 回调里做无效软解。"""
        frame = frame_ptr.contents
        if not frame.data or frame.data_bytes == 0:
            return
        self._frames_cb += 1
        try:
            buf = ctypes.string_at(frame.data, frame.data_bytes)
        except Exception:  # noqa: BLE001
            self._decode_errors += 1
            return
        with self._lock:
            self._raw_buf = buf
            self._seq += 1

    # -- 对外接口 -------------------------------------------------------
    def read(self) -> tuple[np.ndarray | None, int]:
        """按需解码并返回 (最新 BGR 帧, 帧序号)，和 vision.Camera 接口一致。

        参数：
            无。
        返回：
            (np.ndarray | None, int)：最新解码画面与递增帧号；无画面或解码失败返回 (None, 0)。
        """
        with self._lock:
            raw_buf = self._raw_buf
            seq = self._seq
        if raw_buf is None or seq == 0:
            return None, 0
        if seq == self._decoded_seq and self._decoded_frame is not None:
            return self._decoded_frame, seq
        try:
            img = self._cv2.imdecode(np.frombuffer(raw_buf, np.uint8), self._cv2.IMREAD_COLOR)
        except Exception:  # noqa: BLE001
            self._decode_errors += 1
            return self._decoded_frame, self._decoded_seq
        if img is None:
            self._decode_errors += 1
            return self._decoded_frame, self._decoded_seq
        self._decoded_frame = img
        self._decoded_seq = seq
        return img, seq

    @property
    def size(self) -> tuple[int, int, int]:
        return self._size

    @property
    def stats(self) -> dict:
        return {
            "size": self._size,
            "frames": self._frames_cb,
            "decode_errors": self._decode_errors,
        }

    def close(self) -> None:
        lib = getattr(self, "_lib", None)
        if lib is None:
            return
        if getattr(self, "_streaming", False):
            lib.uvc_stop_streaming(self._devh)
            self._streaming = False
        if getattr(self, "_devh", None):
            lib.uvc_close(self._devh)
            self._devh = None
        if getattr(self, "_ctx", None):
            lib.uvc_exit(self._ctx)
            self._ctx = None

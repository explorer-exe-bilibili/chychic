"""摄像头：独立线程抓帧，主循环永远拿最新一帧，绝不阻塞。

算法侧最怕 ``cap.read()`` 卡住——一旦卡 2 秒，下位机看门狗就刹车了。
"""

from __future__ import annotations

import os
import threading
import time

import numpy as np


class Camera:
    """摄像头源。

    source 支持三种写法：

        Camera(0)                                    # 本机 USB 相机 / 树莓派 CSI
        Camera("http://127.0.0.1:8080/video")        # MJPEG 流（手机当主控时用这个）
        Camera("/dev/video0")                        # Linux V4L2 设备节点
        Camera("logs/race.mp4")                      # 本地视频文件，循环播放（测试/演示）

    手机方案下，内置摄像头由 App 在本地开 MJPEG 服务，OpenCV 直接读 HTTP，
    不经过 USB，绕开 Android 内核没有 UVC 驱动的问题。
    代价是延迟（典型 60-120ms），所以循迹 PID 应该放在下位机跑。
    """

    def __init__(
        self,
        source: int | str = 0,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        fourcc: str | None = None,
    ) -> None:
        import cv2  # 延迟导入

        self._cv2 = cv2
        # 字符串既可能是设备名，也可能是 MJPEG 地址。名字要换成索引，
        # 因为 OpenCV 只认下标，而下标会随插拔/虚拟摄像头变化。
        # 本地视频文件：直接交给 OpenCV，循环播放；不能当摄像头名字去枚举
        self._video_file = (
            isinstance(source, str)
            and "://" not in source
            and not source.startswith("/dev/")
            and os.path.isfile(source)
        )
        if self._video_file:
            self.source = source
            self.source_name = os.path.basename(source)
        elif isinstance(source, str) and "://" not in source and not source.startswith("/dev/"):
            index = self.resolve_name(source)
            if index is None:
                names = self.list_devices()
                raise RuntimeError(
                    f"找不到名字含 {source!r} 的摄像头。当前可用：{names or '（枚举失败，试着传数字）'}"
                )
            self.source = index
            self.source_name = source
        else:
            self.source = source
            self.source_name = str(source)

        self.cap = self._open(cv2, self.source)
        if not self.cap.isOpened():
            raise RuntimeError(f"打不开视频/摄像头 source={source!r}")
        self._video_fps = float(fps)
        if self._video_file:
            try:
                actual_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
            except Exception:
                actual_fps = 0.0
            if 1.0 <= actual_fps <= 240.0:
                self._video_fps = actual_fps

        # 网络流不支持这些属性，设了也无害（返回 False）
        if not isinstance(source, str) or source.startswith("/dev/"):
            if fourcc:
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # 关键：别让缓冲区堆积
        else:
            # MJPEG 流：让 OpenCV 用 FFMPEG 后端并尽量少缓冲
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self._frame: np.ndarray | None = None
        self._seq = 0
        self._alive = True
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._loop, name="camera", daemon=True)
        self._thread.start()

    @staticmethod
    def list_devices() -> list[str]:
        """列出 DirectShow 里的摄像头名字，顺序就是 OpenCV 的下标顺序。

        依赖 pygrabber（`pip install pygrabber`）。没有它返回空列表，
        那就只能按数字下标选。
        """
        try:
            from pygrabber.dshow_graph import FilterGraph
        except Exception:  # noqa: BLE001
            return []
        try:
            return list(FilterGraph().get_input_devices())
        except Exception:  # noqa: BLE001
            return []

    @classmethod
    def resolve_name(cls, name: str) -> int | None:
        """按名字（不区分大小写，子串匹配）找设备下标。找不到返回 None。"""
        target = name.strip().lower()
        for i, dev in enumerate(cls.list_devices()):
            if target in (dev or "").lower():
                return i
        return None

    @staticmethod
    def _open(cv2, source):
        """打开摄像头。Windows 上优先 DirectShow。

        Windows 默认走 MSMF 后端，打开 USB 摄像头经常卡两三秒，有些型号
        干脆打不开；DirectShow 稳得多。失败再退回默认后端。
        """
        import os

        if isinstance(source, int) and os.name == "nt":
            cap = cv2.VideoCapture(source, cv2.CAP_DSHOW)
            if cap.isOpened():
                return cap
            cap.release()
        return cv2.VideoCapture(source)

    def _loop(self) -> None:
        while self._alive:
            ok, frame = self.cap.read()
            if not ok:
                if self._video_file:
                    # 视频文件播到结尾：回到第一帧循环，方便无硬件演示
                    self.cap.set(self._cv2.CAP_PROP_POS_FRAMES, 0)
                    time.sleep(0.01)
                    continue
                time.sleep(0.005)
                continue
            with self._lock:
                self._frame = frame
                self._seq += 1
            if self._video_file:
                time.sleep(1.0 / max(1.0, self._video_fps))

    def read(self) -> tuple[np.ndarray | None, int]:
        """返回 (最新帧, 帧序号)。帧序号用来判断视觉是否卡住。

        _loop 每次 cap.read() 都会产出新数组且不就地修改旧帧，下游也按只读使用，
        因此直接返回引用避免 720p 每帧无意义整图拷贝。
        """
        with self._lock:
            if self._frame is None:
                return None, 0
            return self._frame, self._seq

    def close(self) -> None:
        self._alive = False
        self._thread.join(timeout=1.0)
        self.cap.release()

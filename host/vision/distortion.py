"""去畸变：把画面拉直后再做检测/测距。

为什么要做
----------
这颗相机四角桶形畸变很明显（广角镜头的通病）。它对三件事影响最大：

1. **圆环检测**：圆环被拉成椭圆，Hough 的圆判据直接把它们丢掉，画面边角
   三个环里往往只剩中间一个能检到；
2. **AprilTag**：角点被拉弯，检测率下降，角点精度也差——直角转弯的定位会飘；
3. **对准和测距**：横向偏移和「物体在画面里多宽」都不再和角度成正比，
   控制律里按比例给的转向增益在大偏角处会过头/不足。

做法
----
标准一步：用标定出来的 K、D 建一次重映射表（``initUndistortRectifyMap``），
之后每帧 ``remap``（1280x720 约 2~3ms），比每帧调 ``cv2.undistort`` 快。

``alpha=0`` 表示裁掉黑边、把有效区域放大填满画面。**注意等效内参变了**：
fx 会变大，所以测距必须用 ``newK`` 的 fx，这里把它暴露成 ``.k``，
teleop 启动时会 ``distance.set_matrix_override(k)`` 同步过去。
"""

from __future__ import annotations

import numpy as np


def needed(calib) -> bool:
    """这份标定的畸变系数值不值得去畸变（全是 0 就跳过，白省 3ms）。"""
    try:
        dist = np.asarray(calib.dist, dtype=float).reshape(-1)
    except Exception:  # noqa: BLE001
        return False
    return bool(np.any(np.abs(dist) > 1e-6))


class Undistorter:
    """把一帧拉直。构造时算一次映射表，之后调用是纯 remap。"""

    def __init__(self, calib, alpha: float = 0.0, size: tuple[int, int] | None = None) -> None:
        import cv2

        self._cv2 = cv2
        h = int(size[1]) if size else int(calib.h or 720)
        w = int(size[0]) if size else int(calib.w or 1280)
        K = np.asarray(calib.camera_matrix, dtype=np.float64).copy()
        D = np.asarray(calib.dist, dtype=np.float64).reshape(1, -1)

        # 标定分辨率和实际画面不一致时，先把内参按比例缩放到实际画面。
        # 不做这一步的话，映射表按标定尺寸建，画面却小一圈——内容会缩在
        # 左上角、其余全黑（就是 640x480 相机配 1280x720 标定的样子）。
        if calib.w and calib.h and (calib.w != w or calib.h != h):
            sx, sy = w / float(calib.w), h / float(calib.h)
            K[0, 0] *= sx
            K[0, 2] *= sx
            K[1, 1] *= sy
            K[1, 2] *= sy

        # alpha=0：裁掉黑边，尽量放大有效区域填满画面
        new_k, roi = cv2.getOptimalNewCameraMatrix(K, D, (w, h), alpha, (w, h))
        self.k = new_k
        self.roi = roi
        self.size = (w, h)
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            K, D, None, new_k, (w, h), cv2.CV_16SC2
        )

    def __call__(self, frame):
        return self._cv2.remap(frame, self.map1, self.map2, self._cv2.INTER_LINEAR)

    @property
    def fx(self) -> float:
        return float(self.k[0, 0])

    def scale_vs(self, calib) -> float:
        """去畸变后的 fx 相对原始 fx 放大了多少（写日志/提示用）。"""
        try:
            return self.fx / float(calib.fx)
        except Exception:  # noqa: BLE001
            return 1.0

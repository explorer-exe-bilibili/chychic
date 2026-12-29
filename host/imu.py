"""手机 IMU → 车体航向（偏航角）。

为什么用手机陀螺仪
------------------
编码器算转角依赖 `WHEEL_BASE` 和轮胎不打滑；陀螺仪测的是车体真实角速度，
和地面、轮子都无关。实测编码器在滑地面上能差几度，而陀螺仪 90° 转一圈
误差在 1~2°。

两个必须处理的事
----------------
1. **零点漂移**：手机厂商出厂校准过标度因数，但零偏还会随温度变（0.02~
   0.1°/s）。上电静置时自动估一次零偏，之后减掉。
2. **安装轴向**：手机不一定装平，不能直接取某一个轴。这里用加速度计
   估出重力方向（低通），把陀螺向量投影到**竖直轴**上再积分——装歪多少
   都能算。

正负号
------
手机坐标系是右手系，车体朝上又和手机朝向不一定一致，所以"左转为正"
要靠实测确定。`YawTracker.sign` 默认 +1，可以在第一次转向时自动校正
（`api.turn_left` 里做：命令左转后看 yaw 朝哪边走，反了就把 sign 翻过来）。
"""

from __future__ import annotations

import math
import time


class YawTracker:
    """把 FB_IMU 序列积分成航向角（度，左转为正）。"""

    def __init__(self, alpha: float = 0.98) -> None:
        self.alpha = alpha          # 重力方向的低通系数（越大越稳、越慢）
        self.sign = 1.0             # 左转是不是正方向；实测错了改这里
        self.bias = 0.0             # 零偏（rad/s），上电静置估出来
        self._g = None              # 重力方向单位向量（手机坐标系）
        self._yaw = 0.0             # 累计航向（度）
        self._t_ms: int | None = None
        self._updated = 0.0         # 最后一次更新的单调时钟（秒）
        self._bias_samples: list[float] = []

    # -- 积分 ----------------------------------------------------------
    def update(self, imu) -> None:
        """喂一拍 IMU。imu 要有 ax/ay/az/gx/gy/gz/tick_ms。"""
        import numpy as np

        tick_ms = int(imu.tick_ms)
        # 主循环每 20ms 会重复读取同一份 link.imu；旧帧直接跳过，
        # 防止断流后假刷新 _updated 导致假在线超时，并避免旧样本灌满零偏缓冲。
        if self._t_ms is not None and tick_ms == self._t_ms:
            return

        acc = np.array([imu.ax, imu.ay, imu.az], dtype=float)
        gyr = np.array([imu.gx, imu.gy, imu.gz], dtype=float)
        mag = float(np.linalg.norm(acc))
        if not (1.0 < mag < 30.0):      # 明显不是重力，丢掉（剧烈冲击/丢帧）
            return

        # Android 的加速度计在静止时读的是「反作用力」，方向朝**上**
        # （手机平放屏幕朝上时 z ≈ +9.8），所以 u 是竖直向上的单位向量
        u = acc / mag
        if self._g is None:
            self._g = u
        else:
            g = self.alpha * self._g + (1.0 - self.alpha) * u
            n = float(np.linalg.norm(g))
            if n > 1e-6:
                self._g = g / n

        # 绕竖直向上轴的角速度（右手系正方向）
        rate = float(np.dot(gyr, self._g))

        if self._t_ms is not None:
            dt = ((tick_ms - self._t_ms) & 0xFFFFFFFF) / 1000.0
            # 间隔合理才积分：断线/重启时 dt 会跳变，别把垃圾积进去
            if 0.0 < dt < 0.4:
                self._yaw += math.degrees((rate - self.bias) * dt) * self.sign
        self._t_ms = tick_ms
        self._updated = time.monotonic()

        # 静置时估零偏：角速度很小就攒样本
        if abs(rate) < 0.15 and len(self._bias_samples) < 400:
            self._bias_samples.append(rate)
            if len(self._bias_samples) == 400:
                self.bias = sum(self._bias_samples) / len(self._bias_samples)
                self._bias_samples.clear()

    # -- 查询 ----------------------------------------------------------
    def yaw_deg(self) -> float:
        return self._yaw

    def reset(self, yaw_deg: float = 0.0) -> None:
        self._yaw = float(yaw_deg)

    def age(self) -> float:
        """最后一次 IMU 更新到现在多少秒（没收到过就是很大）。"""
        if not self._updated:
            return 1e9
        return time.monotonic() - self._updated

    def ready(self, max_age: float = 0.3) -> bool:
        """IMU 数据够不够新、能不能用来闭环。"""
        return self.age() <= max_age

    def describe(self) -> str:
        return (f"IMU yaw={self._yaw:+.1f}° 零偏={math.degrees(self.bias):+.2f}°/s "
                f"年龄={self.age():.2f}s")

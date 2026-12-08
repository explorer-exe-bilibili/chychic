"""全车硬件参数 —— **实测后只改这一个文件**。

这里的值同时被上位机和（人工同步到）下位机使用，两边必须一致：

    params.WHEEL_BASE  ==  firmware/App/Src/app.c 的 APP_WHEEL_BASE
    params.TICKS_PER_METER == firmware/App/Src/app.c 的 APP_TICKS_PER_METER

不标定就上场，等于闭着眼睛调 PID。
标定流程：``python3 tools/bringup.py --port /dev/ttyUSB0``
"""

from __future__ import annotations

import json
from pathlib import Path

# ==========================================================================
#  待实测（先用模型值占位，量完改成实测值）
# ==========================================================================

#: 轮距，左右驱动轮接地点中心距（米）
#: 模型 x=±126 → 0.252；换 80mm 橡胶轮后必须重新量
WHEEL_BASE = 0.252

#: 轮子转 1 米对应的编码器计数（4 倍频累计）
#: 计算公式：PPR * 4 * 减速比 / (pi * 轮径)
#: 实测轮径 68mm：11*4*30 / (3.14159*0.068) = 1320 / 0.2136 = 6180
#: **这个是公式推算值，还要用标定页的「推车一米」实测**，
#: 因为 PPR/减速比/4 倍频这三个假设没逐个验证过。
TICKS_PER_METER = 6180.0

#: 轮径（米），换轮时才改。实测 68mm。
WHEEL_DIAMETER = 0.068

#: 相机安装参数（标定后填）
#: 高度：镜头光心距地面（米）
CAM_HEIGHT = 0.110
#: 俯角：光轴与水平面夹角（度），向前下方为正。
#: 实测「与竖直方向偏 55°」→ 与水平方向就是 35°（2026-12 实测口径）。
#: 这个值只用来算「画面能看到多远处的地面」（vision.distance.visible_floor_mm）
#: 和写注释，**测距本身不依赖它**——地面标定是经验拟合，俯角/高度都被吸收掉了。
CAM_PITCH_DEG = 35.0

# ---- 相机标定（测距用） ----
#: 标定文件路径。用 tools/calibrate_camera.py 生成，里面最关键是 fx：
#:
#:     Z = fx × W_真实 / w_像素
#:
#: 文件不存在时测距退化成 zones.py 时代的单点参数（b_ref_mm/b_ref_px）
#: （只有「量一次、一个物料、一个分辨率」能用），所以还是花 5 分钟标一下。
CALIB_FILE = Path(__file__).with_name("calibration_result.npz")

#: 转向用哪个传感器闭环：
#:   "auto"    有新鲜手机 IMU 就用陀螺仪，否则用编码器（默认）
#:   "gyro"    尽量用陀螺仪；拿不到 IMU 时自动退回编码器并在状态栏提示
#:   "encoder" 只用编码器
#: 用电脑直连蓝牙（--port ble）时没有手机 IMU，auto 会自然退回编码器；
#: 跑在手机 chroot 里（socket://127.0.0.1:9000）时才会用到陀螺仪。
TURN_SENSOR = "auto"

#: 被测物料的真实宽度（毫米，量最宽处）。B/C 区哑铃物料实测约 39mm。
#: 换物料只改这个，fx 不用重新标。
MATERIAL_WIDTH_MM = 39.0

#: 地面标定文件（tools/calib_floor.py 生成）。
#: 相机斜装时，用「物料底边行号」比用宽度准得多：底边落在地面上哪一行，
#: 只由它在地面上的位置决定，和物料大小、偏左偏右都无关。三个实测距离
#: 拟合出来的映射，顺便把俯角和安装高度也吸收进去了。
FLOOR_CALIB_FILE = Path(__file__).with_name("floor_calib.json")

# ==========================================================================
#  循迹由谁做 —— 两种架构共用一套代码，只切这一个开关
# ==========================================================================
#: True  : MCU 自主循迹（app_line_follow），上位机只切模式，不插手速度
#: False : 上位机做循迹（摄像头方案），MANUAL 模式下每帧下发 (v, w)
#:
#: 五路红外不好用、改摄像头循迹时把这里改成 False 即可，其他代码不用动。
LINE_FOLLOW_ON_MCU = True

# ==========================================================================
#  控制参数（地面实测调，不用改上面的）
# ==========================================================================

#: 直道巡航速度 m/s。从 0.25 起，稳了再往上加
V_CRUISE = 0.30

#: 下位机看门狗超时，必须和固件 APP_WDOG_TIMEOUT_MS 一致（秒）
WDOG_TIMEOUT = 0.200

# 升降标定（标定页第③步会写进 params.json，启动时自动下发）
#: 每毫米多少个编码器计数，0 表示还没标
LIFT_COUNTS_PER_MM = 0.0
#: 升降软件行程上限，毫米
LIFT_MAX_MM = 70

#: 转角标定系数。编码器算出来的角度 × 这个系数才是真实转角。
#: 命令转 100° 实际只转了 60°，就填 0.6。TICKS_PER_METER / WHEEL_BASE
#: 没实测之前，这个系数是唯一能让「转多少度」准起来的旋钮。
TURN_GAIN = 1.0


def as_dict() -> dict:
    return {
        "WHEEL_BASE": WHEEL_BASE,
        "TICKS_PER_METER": TICKS_PER_METER,
        "WHEEL_DIAMETER": WHEEL_DIAMETER,
        "CAM_HEIGHT": CAM_HEIGHT,
        "CAM_PITCH_DEG": CAM_PITCH_DEG,
        "V_CRUISE": V_CRUISE,
    }


def load_override(path: str | Path = "params.json") -> dict:
    """如果同目录有 params.json，用它的值覆盖（不改代码就能换车）。"""
    p = Path(path)
    if not p.exists():
        return {}
    data = json.loads(p.read_text(encoding="utf-8"))
    g = globals()
    for k, v in data.items():
        if k in g:
            g[k] = v
    return data

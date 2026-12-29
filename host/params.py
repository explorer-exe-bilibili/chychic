"""全车硬件参数 —— **默认值在这里，实测值由 params.json 覆盖**。

这里的值同时被上位机和（人工同步到）下位机使用，两边必须一致。底盘换算宏在
``stm32/app/Inc/chassis_config.h``，通信看门狗在 ``stm32/app/Inc/app_comm.h``；换算关系是：

    params.WHEEL_BASE      = CHASSIS_TRACK_WIDTH_MM / 1000
    params.TICKS_PER_METER = 1000 / MOTOR_DISTANCE_PER_COUNT_MM

前一个是「两驱动轮中心距，毫米 → 米」；后一个固件给的是「每个编码器计数走
多少毫米」，和「每米多少计数」正好互为倒数（1 米 = 1000 毫米）。
这两行是换算约定，不代表当前默认值已经和固件一致：本车实测值由同目录的
params.json 覆盖（启动时 load_override），改完记得两边一起同步。

不标定就上场，等于闭着眼睛调 PID。
标定流程：``python3 tools/bringup.py --port /dev/ttyUSB0``
"""

from __future__ import annotations

import json
import threading
from pathlib import Path

#: params.reload 用的锁：reload 会清空模块里的旧常量，但绝不能把锁对象本身换掉。
#: 用 RLock，load_override 可以在已持锁的 reload 里重入调用。
_reload_lock = globals().get("_reload_lock") or threading.RLock()

# ==========================================================================
#  实测标定值（params.json 会覆盖；换车/换轮后重新标）
# ==========================================================================

#: 轮距，左右驱动轮接地点中心距（米）
#: 本车实测标定值，和 params.json 一致；模型值 0.252、固件理论值 0.234 只作参考
WHEEL_BASE = 0.237

#: 轮子转 1 米对应的编码器计数（4 倍频累计）
#: 计算公式：PPR * 4 * 减速比 / (pi * 轮径)
#: 本车实测标定值，和 params.json 一致；公式 11*4*30/(pi*0.068)=6180 是旧假设，
#: 固件按 35:1 算是约 7209，实测以 7357.9 为准。
#: 换轮或换电机后重新做一次「推车一米」标定。
TICKS_PER_METER = 7357.9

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
#: 文件不存在时测距退化成早期单点标定的参数（b_ref_mm/b_ref_px）
#: （只有「量一次、一个物料、一个分辨率」能用），所以还是花 5 分钟标一下。
CALIB_FILE = Path(__file__).with_name("calibration_result.npz")

#: 转向用哪个传感器闭环（可在 WebUI 实时切换）：
#:   "encoder" 只用编码器（默认）
#:   "gyro"    优先用手机陀螺仪；拿不到 IMU 时自动退回编码器并在状态栏提示
#:   "auto"    有新鲜手机 IMU 就用陀螺仪，否则用编码器
TURN_SENSOR = "encoder"

#: 被测物料的真实宽度（毫米，量最宽处）。B/C 区哑铃物料实测约 39mm。
#: 换物料只改这个，fx 不用重新标。
MATERIAL_WIDTH_MM = 39.0

#: 地面标定文件（tools/calib_floor.py 生成）。
#: 相机斜装时，用「物料底边行号」比用宽度准得多：底边落在地面上哪一行，
#: 只由它在地面上的位置决定，和物料大小、偏左偏右都无关。三个实测距离
#: 拟合出来的映射，顺便把俯角和安装高度也吸收进去了。
FLOOR_CALIB_FILE = Path(__file__).with_name("floor_calib.json")

# ==========================================================================
#  控制参数（地面实测调，不用改上面的）
# ==========================================================================

#: 直道巡航速度 m/s。从 0.25 起，稳了再往上加
V_CRUISE = 0.30

#: 下位机通信看门狗超时，必须和固件 APP_COMM_WATCHDOG_MS 一致（秒）
WDOG_TIMEOUT = 0.300

# 升降标定（标定页第③步会写进 params.json，启动时自动下发）
#: 每毫米多少个编码器计数，本车实测 88.04（和 params.json 一致）
LIFT_COUNTS_PER_MM = 88.04
#: 升降软件行程上限，毫米；本车实测 90（和 params.json 一致）
LIFT_MAX_MM = 90

#: 转角标定系数。编码器算出来的角度 × 这个系数才是真实转角。
#: 命令转 100° 实际只转了 60°，就填 0.6。TICKS_PER_METER / WHEEL_BASE
#: 没实测之前，这个系数是唯一能让「转多少度」准起来的旋钮。
TURN_GAIN = 1.0

# ==========================================================================
#  赛场高频微调参数（集中管理，也可在 params.json 中覆盖，换场地无需改剧本）
# ==========================================================================

#: B→C 90° 直角弯逼近与稳线时的下位机循迹速度（mm/s）
CORNER_TRACK_SPEED_MM_S = 100.0
#: B→C 直角弯地面标定触发距离（mm）
CORNER_TRIGGER_DIST_MM = 220.0
#: B→C 直角弯无地面标定时的兜底触发纵坐标下限（0~1）
CORNER_TRIGGER_MIN_Y = 0.52
#: 叉子前端（地面标定 0 点）到驱动轮轴心的距离（mm，实测值）
CORNER_AXLE_OFFSET_MM = 130.0
#: 视觉延迟与减速余量补偿（mm）
CORNER_LATENCY_COMP_MM = 15.0
#: 无地面标定时触发直角后默认直行对轴距离（mm）
CORNER_FALLBACK_FORWARD_MM = 320.0

#：A 区推块时的线速度（m/s）
A_V = 0.30
#：A 区推块时的角速度（rad/s）
A_W = 0.45

#: A→B 过渡段：绕过右下 90° 圆弧弯的触发净转角（度，留余量防打滑漂移）
AB_TURN_DEG = 50.0
#: A→B 过渡段：判定过弯前的最小行驶里程（mm），防起步或回正残留晃动误触
AB_MIN_MM = 250.0
#: A→B 过渡段：过弯兜底最大行驶里程（mm），防极端打滑死等冲过 B 区
AB_MAX_MM = 1300.0
#: A→B 过渡段：过弯达标后额外沿黑线循迹的距离（mm，默认 0 即刻交接 B 区）
AB_AFTER_TURN_MM = 0.0

#： B 区抓物料后倒车时的线速度（m/s）
B_V = 0.03
#： B 区抓物料后倒车时的角速度（rad/s）
B_W = 0.15

#: C 区三环对准停车距离（环近边到车，mm，需在地面标定有效区 >=150mm）
C_STOP_NEAR_MM = 250.0
#: C 区对准后相对 STOP_NEAR_MM 扣减的放置偏置（mm），盲走距离 = C_STOP_NEAR_MM - C_PUSH_OFFSET_MM
C_PUSH_OFFSET_MM = 12.0

#: D 区入蓝色启停区无标定时的兜底补直行距离（mm）
D_FINISH_EXTRA_MM = 120.0
#: D 区至少沿双线走过该距离后才允许触发蓝区归位（mm）
D_MIN_LANE_MM = 400.0


def as_dict() -> dict:
    return {
        "WHEEL_BASE": WHEEL_BASE,
        "TICKS_PER_METER": TICKS_PER_METER,
        "WHEEL_DIAMETER": WHEEL_DIAMETER,
        "CAM_HEIGHT": CAM_HEIGHT,
        "CAM_PITCH_DEG": CAM_PITCH_DEG,
        "V_CRUISE": V_CRUISE,
    }


def _override_path(path: str | Path | None = None) -> Path:
    return Path(path) if path is not None else Path(__file__).with_name("params.json")


def read_override(path: str | Path | None = None) -> dict:
    """只读 params.json 的覆盖字典，不改模块变量（展示/预览用）。"""
    p = _override_path(path)
    if not p.exists():
        return {}
    data = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("params.json 顶层必须是对象")
    return data


def load_override(path: str | Path | None = None) -> dict:
    """读取 params.json 覆盖默认值；path 不给就找 params.py 同目录那份（不依赖 cwd）。"""
    with _reload_lock:
        data = read_override(path)
        g = globals()
        for k, v in data.items():
            if k in g:
                g[k] = v
        return data


def reload() -> dict:
    """热重载 params.py 默认值，并重新叠加 params.json。

    不换模块对象：所有 ``import params`` / ``import params as _params`` 的引用
    继续指向同一个模块，只替换模块里的常量。先读源码和 JSON 并编译，校验通过
    才替换；任何一步失败都回滚旧值并抛出，调用方可以继续用旧参数。

    返回:
        {"changed": [发生变化的常量名...], "overrides": params.json 的 dict}
    """
    path = Path(__file__)
    with _reload_lock:
        source = path.read_text(encoding="utf-8")
        code = compile(source, str(path), "exec")   # 语法错误在动旧值之前就抛出
        overrides = read_override()                 # 坏 JSON 同样在动旧值之前抛出
        old = dict(globals())
        g = globals()
        try:
            # 保留模块元信息（__file__ 等）和锁对象；其余旧常量全部清掉，
            # 这样 params.py 里删掉的键不会残留在模块里。
            for k in list(g):
                if k.startswith("__") or k == "_reload_lock":
                    continue
                del g[k]
            exec(code, g)  # noqa: S102 - 跑的是项目自己的 params.py
            for k, v in overrides.items():
                if k in g:
                    g[k] = v
        except BaseException:
            g.clear()
            g.update(old)
            raise
        changed = sorted(
            k for k, old_value in old.items()
            if k.isupper() and not k.startswith("__") and k in g and old_value != g[k]
        )
        return {"changed": changed, "overrides": dict(overrides)}

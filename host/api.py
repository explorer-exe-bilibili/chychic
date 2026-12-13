"""比赛剧本原语 —— ``mission.py`` 里 ``from api import *`` 只调这些。

分三类：

1. **动作**（全部阻塞、可打断）：``go`` / ``stop`` / ``track`` / ``wait`` /
   ``turn_left`` / ``push_arc`` / ``arc_back`` / ``approach_until`` /
   ``follow_for`` / ``lift_to`` / ``lift_wait``
2. **感知**（取最新一帧，不等）：``blocks`` / ``find_block`` / ``wait_block`` /
   ``rings`` / ``line`` / ``dist_of`` / ``enc`` / ``turned_deg`` / ``vision_age``
3. **杂项**：``note``（打到网页状态栏）、``log``、``alive``（手动检查是否该退出）

两个约定，剧本里照做就行：

- 所有动作原语内部都在轮询「停止事件」。摇杆一动、急停一按、网页点停止，
  正在跑的原语会立刻抛 ``Stopped``，剧本线程直接结束，车停住。
  所以**不要写 ``while True: pass`` 这种自旋**，要么调原语，要么循环里
  每圈调一次 ``alive()``。
- 剧本里不要碰串口、不要直接给下位机发东西。速度只通过这里的函数设一个
  「期望值」，真正 50Hz 下发的是 teleop 的主循环——剧本 ``wait(3)`` 睡三秒
  期间，主循环照常发包，下位机 200ms 看门狗不会刹车。
"""

from __future__ import annotations

import math
import threading
import time

# 异常类放在 api_errors.py 里：那个文件不参与热加载，所以 reload 本模块时
# 它们的身份不会变，teleop 里的 except 一直接得住。
from api_errors import Aborted, Stopped

# ==========================================================================
#  绑定：teleop 启动时把「车」注入进来
# ==========================================================================

#: 由 teleop 注入的控制器，提供 go/track/halt/snapshot 等。没注入时不能跑剧本。
_ctl = None

#: 「找到线」只认**最中间那一路**红外（bit2）。
#:
#: 为什么这么严：边上两路（bit0/bit4）贴着车头两侧，车斜着扫线时经常单独
#: 亮，甚至蹭到别处的黑边也亮；中间两路（bit1/bit3）在车还明显斜着的时候
#: 也能压上。只有正中那一路压线，才说明车头基本正对黑线，这时候把方向交给
#: 循迹模块才不会被带偏。
LINE_BITS: tuple[int, ...] = (2,)


class AlignResult:
    """``align_*`` 的返回结果。**bool() 为 True 表示到位**，脚本照旧写 if。

    为什么要返回值对象而不是 True/False：对准失败有好几种，处理方式完全不同。

    ============== ================================================
    reason         含义 / 脚本该干什么
    ============== ================================================
    ``ok``         到位了，可以进叉/放下
    ``close_misaligned`` 已经开到跟前但横向偏了，退了几次还对不上。
                   这时**绝对不能继续往前**（会撞倒物料），应该后退、
                   重新用视觉对，或者干脆放弃这一个
    ``lost``       目标在画面里消失了（被挡住/开过头）
    ``timeout``    时间用完还没到位
    ============== ================================================
    """

    __slots__ = ("ok", "reason", "offset", "retries", "elapsed")

    def __init__(self, ok: bool, reason: str, offset: float = 0.0,
                 retries: int = 0, elapsed: float = 0.0) -> None:
        self.ok = bool(ok)
        self.reason = reason
        self.offset = float(offset)
        self.retries = int(retries)
        self.elapsed = float(elapsed)

    def __bool__(self) -> bool:
        return self.ok

    def __repr__(self) -> str:
        return (f"AlignResult({'ok' if self.ok else 'fail'}:{self.reason} "
                f"off={self.offset:+.2f} 退{self.retries}次 {self.elapsed:.1f}s)")


def bind(ctl) -> None:
    """把控制器交给原语层。teleop 启动时调一次，剧本不用管。"""
    global _ctl
    _ctl = ctl


def _c():
    if _ctl is None:
        raise RuntimeError("api 还没绑定到车上：剧本只能由 teleop 启动（/mission）来跑")
    return _ctl


def alive() -> None:
    """检查剧本是否还该继续；被叫停就抛 Stopped。

    自己写 ``while`` 循环时，每圈至少调一次，否则摇杆接管不了。
    """
    ctl = _c()
    if not ctl.running():
        raise Stopped("剧本已停止")


# ==========================================================================
#  杂项
# ==========================================================================


def note(text: str) -> None:
    """把当前进度打到网页状态栏。卡住时看它就知道停在哪一步。"""
    _c().set_note(str(text))


def log(*args) -> None:
    """打印到控制台（带《剧本》前缀），不影响网页。"""
    print("  [剧本]", *args, flush=True)


# ==========================================================================
#  动作原语
# ==========================================================================


def go(v: float, w: float = 0.0) -> None:
    """设期望速度（m/s, rad/s），主循环会一直按这个速度发。

    调用后立刻返回，**车速是保持的**，直到你再调一次 go/stop/track。
    """
    alive()
    _c().go(float(v), float(w))


def stop() -> None:
    """立刻停车（下位机进 STOP）。"""
    _c().halt()


def track(speed_mm_s: float | None = None) -> None:
    """把控制权交回下位机循迹模块。speed 单位 mm/s，None 表示用默认。"""
    alive()
    _c().track(None if speed_mm_s is None else float(speed_mm_s))


def wait(sec: float) -> None:
    """等一段时间（可打断）。"""
    t0 = time.monotonic()
    end = t0 + float(sec)
    while time.monotonic() < end:
        alive()
        time.sleep(0.02)


def follow_for(sec: float, speed_mm_s: float | None = None) -> None:
    """循迹开一段时间，然后停车。D 区那种「压着速度跑完一段」最省事。"""
    track(speed_mm_s)
    wait(sec)
    stop()


def follow_vision(mm: float, target_offset: float = -0.15, v: float = 0.08,
                  k: float = 0.9, w_max: float = 0.6, conf_min: float = 0.30,
                  handover: bool = True, timeout: float | None = None) -> float:
    """用**相机看到的那条线**走一段距离，而不是交给下位机循迹模块。

    为什么需要这个：C 区放完物料往回走时，赛道线和放置区离得太近——循迹
    模块一接管就贴着线走，叉子会把刚放好的物料推倒。这段路先用视觉把线
    保持在画面**偏左**的位置（``target_offset`` 为负），走 10~15cm 离开放置
    区，再 ``track()`` 交回循迹模块就安全了。

    和 ``track()`` 的区别：``track`` 是下位机五路红外，贴线走、不太管横向；
    这里是上位机拿相机那条线的偏移做闭环，可以故意**不走在正中**。

    参数
    ----
    mm            : 走多远（毫米）。正数前进、负数后退。
    target_offset : 想让线停在画面横向的哪个位置：-1 最左、0 正中、+1 最右。
                    负值 = 线偏左 = 车偏在线右侧，离左侧放置区更远。
    v             : 速度（m/s，给正数，方向由 mm 的正负决定）
    k, w_max      : 偏移 → 角速度的增益和限幅
    conf_min      : 线的置信度低于这个就当没看到，保持上一拍的转向（别乱打）
    handover      : 走完是否 ``track()`` 交回下位机循迹模块（默认是）

    返回
    ----
    实际走的距离（毫米，带符号）。
    """
    if abs(mm) < 1.0:
        return 0.0
    sign = 1.0 if mm > 0 else -1.0
    target = abs(float(mm))
    speed = max(0.02, abs(float(v)))
    limit = (timeout if timeout is not None
             else target / 1000.0 / speed * 2.5 + 2.0)

    t0 = time.monotonic()
    enc0 = enc()
    last_w = 0.0
    travelled = 0.0
    while True:
        alive()
        travelled = moved_mm(enc0) * sign
        if travelled >= target:
            break
        if time.monotonic() - t0 > limit:
            note(f"视觉循迹超时：{travelled:.0f}/{target:.0f}mm")
            break
        off, conf = line()
        if off is not None and conf >= conf_min:
            # 线比目标位置偏右 → 需要右转把它拉左（_steer 里已经带了负号）
            last_w = _steer(float(off) - target_offset, k, w_max)
        _c().go(sign * speed, last_w)
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    if handover:
        track()
    return moved_mm(enc0)


# ---- 直线走距离（编码器闭环）-----------------------------------------

#: 一个编码器计数对应多少毫米（左右轮平均的位移）
def _mm_per_tick() -> float:
    from params import TICKS_PER_METER

    return 1000.0 / max(1e-6, TICKS_PER_METER)


def moved_mm(enc0: tuple[int, int] | None = None) -> float:
    """相对 ``enc0`` 走了多少毫米（前进为正，后退为负）。

    enc0 不给自己取当前值为起点。左右轮取平均，转弯时这个值只是近似
    （外侧轮走得多），所以转弯请用 ``turn_left`` / ``turned_deg``。
    """
    e = enc()
    l0, r0 = enc0 if enc0 is not None else e
    ticks = ((e[0] - l0) + (e[1] - r0)) / 2.0
    return ticks * _mm_per_tick()


def go_mm(mm: float, v: float = 0.15, w: float = 0.0,
          tol_mm: float = 6.0, timeout: float | None = None) -> float:
    """**按编码器走指定距离**（毫米）：``mm > 0`` 前进，``mm < 0`` 后退。

    和 ``go(v)`` 的区别：``go`` 只是设一个持续的速度，走多久靠你自己
    ``wait`` 掐时间（速度/电量/地面一变就走偏）；这个是编码器闭环，
    到点自己停，和 ``turn_left`` 一样靠谱。

    参数
    ----
    mm      : 距离（毫米）。正数前进、负数后退——**后退就是走负数**，
              也可以继续用 ``go(-0.10, 0)`` 那种负速度的写法。
    v       : 速度（m/s，给正数就行，方向由 mm 决定）
    w       : 走的时候的角速度，一般留 0
    tol_mm  : 到位判据（毫米），默认 6mm
    timeout : 兜底秒数；默认按距离估一个（距离/速度 × 2 + 2s）

    返回
    ----
    实际走的距离（毫米，带符号）。

    实现上的两个细节：最后 60mm 会减速到 40%~100%，但**不会低于底盘死区**
    （0.05 m/s），不然轮子不转、看起来像卡住；中途被叫停会抛 Stopped。
    """
    target = abs(float(mm))
    if target < 1.0:
        return 0.0
    sign = 1.0 if mm > 0 else -1.0
    speed = max(0.02, abs(float(v)))

    if timeout is None:
        timeout = target / 1000.0 / speed * 2.0 + 2.0

    enc0 = enc()
    t0 = time.monotonic()
    travelled = 0.0
    while True:
        alive()
        travelled = moved_mm(enc0) * sign        # 沿目标方向走了多少（正数）
        remain = target - travelled
        if remain <= tol_mm:
            break
        if time.monotonic() - t0 > timeout:
            note(f"走距离超时：{travelled:.0f}/{target:.0f}mm")
            break
        # 最后一段减速，但留一档不低于死区；快到时最多给 40%
        factor = max(0.4, min(1.0, remain / 60.0))
        w_cmd = float(w)
        if abs(w_cmd) < 1e-6:
            # 编码器航向保持：左右轮速不均（如右轮偏快导致直行左偏）时自动纠偏
            drift_deg = turned_deg(enc0)
            if abs(drift_deg) > 0.3:
                w_cmd = max(-0.35, min(0.35, -2.5 * math.radians(drift_deg)))
        _c().go(sign * speed * factor, w_cmd)
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    return moved_mm(enc0)


def follow_vision(mm: float | None = None, sec: float | None = None,
                  v: float = 0.08, target: float = -0.10, k: float = 0.9,
                  w_max: float = 0.6, conf_min: float = 0.25,
                  lost_time: float = 0.6, timeout: float | None = None,
                  then_track: bool = True) -> float:
    """**用相机看到的线**短距离循迹，走完再交回循迹模块。

    为什么需要这一步：B/C 区放置区那段黑线离托盘太近，下位机循迹会把车
    压到线正中，铲子就扫到物料。用视觉循迹让车保持「线在画面偏左」的
    偏置，安全走过 10~15cm，再交回 ``track()``。

    参数
    ----
    mm      : 走多远（毫米，编码器闭环）；不给就看 ``sec``
    sec     : 走多久（秒）
    v       : 前进速度 m/s
    target  : 让黑线落在画面的哪个横向位置（-1 最左 … 0 正中 … +1 最右）。
              B/C 区建议 -0.1~-0.2：线偏左 = 车相对线偏右，铲子离托盘更远。
    k       : 横向误差 → 角速度的增益
    conf_min: 相机线置信度低于这个就当没看到
    lost_time: 连续丢线超过这么久就停车退出
    then_track: 走完是否直接 ``track()`` 交回循迹模块

    返回
    ----
    实际走的距离（毫米，带符号）。丢线/超时提前退出时也返回这个值，
    剧本里可以拿来判断有没有走够。

    注意：这是**上位机闭环**，50Hz 下发，靠的是相机 + 编码器，不依赖
    下位机循迹模块的线型；走完调用 ``track()`` 时下位机要重新抓线，
    所以别在弯道中间切回，直线段再切。
    """
    if mm is None and sec is None:
        raise ValueError("follow_vision 至少给 mm 或 sec")
    if timeout is None:
        span = abs(mm) / 1000.0 / max(0.02, v) if mm is not None else float(sec or 0.0)
        timeout = span * 2.5 + 3.0

    t0 = time.monotonic()
    enc0 = enc()
    lost_since: float | None = None

    while True:
        alive()
        off, conf = line()
        if off is None or conf < conf_min:
            _c().go(0.0, 0.0)           # 丢线先停，等下一帧，别盲开
            if lost_since is None:
                lost_since = time.monotonic()
            elif time.monotonic() - lost_since > lost_time:
                note("视觉循迹：丢线太久，停车")
                break
        else:
            lost_since = None
            err = off - target
            # 偏得多就减速，先回正；偏得少就正常速度
            speed = v * (1.0 - 0.6 * min(1.0, abs(err) / 0.6))
            _c().go(max(0.03, speed), max(-w_max, min(w_max, -k * err)))

        if mm is not None and abs(moved_mm(enc0)) >= abs(mm):
            break
        if sec is not None and time.monotonic() - t0 >= sec:
            break
        if time.monotonic() - t0 > timeout:
            note(f"视觉循迹超时（走了 {abs(moved_mm(enc0)):.0f}mm）")
            break
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    if then_track:
        track()
    return moved_mm(enc0)


def enter_finish_zone(
    v: float = 0.09,
    k: float = 1.6,
    w_max: float = 0.55,
    stop_top_y: float = 0.72,
    extra_mm: float = 120.0,
    seek_mm: float = 220.0,
    max_mm: float = 650.0,
    timeout: float = 12.0,
) -> float:
    """**视觉瞄准蓝色启停区归位**（D 区双线结束后调用，需保持 ``"lanes"`` 开启）。

    为什么不能只盲走直行：D 区双黑线宽 350mm 且右线末端外撇，而蓝色启停区仅
    300×300mm 并贴齐左侧边界——沿双线正中走到黑线消失时，蓝区中心在画面偏左、
    且铲子刚摸到蓝区前边沿。这里分两段完成精准入框：

    1. **视觉对中推进**：实时锁定蓝色启停区质心 ``offset`` 纠偏，边往蓝区中心开边
       观察蓝区远端上沿 ``top_y``；若刚退出双线时还没看到蓝区，先直行最多 ``seek_mm``
       等蓝区进画面；当远端上沿下移到 ``stop_top_y``（约距铲子 125mm）或蓝区从画面
       底边滑出车底时结束本段；
    2. **定距落座**：此时车头已正对蓝区中心且距蓝区远边约 125mm，再直行 ``nudge``
       （优先按地面标定 ``far_dist - 15mm``，否则用 ``extra_mm``）让整车稳稳停在
       300×300mm 蓝框内部。

    返回：
        float：本函数总共前进的距离（毫米）。
    """
    speed = max(0.05, abs(float(v)))
    enc0 = enc()
    t0 = time.monotonic()
    seen = False
    lost_at: float | None = None
    last_top_y = 0.0
    last_far_dist: float | None = None
    off_filt: float | None = None
    stop_hits = 0

    note("D 区：视觉瞄准蓝色启停区入框")
    while True:
        alive()
        now = time.monotonic()
        moved = moved_mm(enc0)
        if moved >= float(max_mm):
            note(f"D 区入框：达到上限距离 {moved:.0f}mm，停车")
            break
        if (now - t0) > float(timeout):
            note(f"D 区入框超时（走了 {moved:.0f}mm）")
            break

        fz = finish_zone()
        if fz is None:
            if not seen:
                if moved >= float(seek_mm):
                    note(f"D 区入框：未见蓝区，走满 {moved:.0f}mm 停止")
                    break
                _c().go(speed, 0.0)
                time.sleep(0.02)
                continue
            # 曾看到蓝区且远边已经压到中下部，说明车身已压上蓝区，蓝区滑入车底
            if last_top_y >= 0.45:
                if lost_at is None:
                    lost_at = now
                if (now - lost_at) >= 0.25:
                    note(f"D 区入框：蓝区已入车底（走了 {moved:.0f}mm）")
                    break
                _c().go(speed * 0.7, 0.0)
            else:
                _c().go(0.0, 0.0)
                if lost_at is None:
                    lost_at = now
                if (now - lost_at) >= 0.6:
                    note("D 区入框：丢失蓝区，停车")
                    break
            time.sleep(0.02)
            continue

        seen = True
        lost_at = None
        off = float(fz["offset"])
        top_y = float(fz["top_y"])
        last_top_y = max(last_top_y, top_y)
        if fz.get("far_dist") is not None:
            last_far_dist = float(fz["far_dist"])

        if top_y >= float(stop_top_y):
            stop_hits += 1
            if stop_hits >= 2:
                note(f"D 区入框：远边到位 top_y={top_y:.2f}（走了 {moved:.0f}mm）")
                break
        else:
            stop_hits = 0

        off_filt = off if off_filt is None else (0.6 * off + 0.4 * off_filt)
        w_cmd = max(-float(w_max), min(float(w_max), -float(k) * off_filt))
        vv = speed * (1.0 - 0.55 * min(1.0, abs(off_filt) / 0.45))
        vv = max(min(speed, 0.05), vv)
        _c().go(vv, w_cmd)
        time.sleep(0.02)

    _c().go(0.0, 0.0)

    # 第二段：根据远边余量补最后一段直行，把整车坐进 300x300mm 蓝框内部
    moved_now = moved_mm(enc0)
    if seen and moved_now < float(max_mm):
        if last_far_dist is not None and last_top_y >= 0.50:
            # 远边前留 ~15mm 余量，避免车头冲出蓝框外沿
            nudge = max(0.0, min(200.0, last_far_dist - 15.0))
        else:
            nudge = max(0.0, float(extra_mm))
        nudge = min(nudge, max(0.0, float(max_mm) - moved_now))
        if nudge >= 10.0:
            note(f"D 区入框：对中完成，补直行 {nudge:.0f}mm 停稳")
            go_mm(nudge, v=min(speed, 0.08))

    stop()
    return moved_mm(enc0)


# ---- 转向（编码器闭环）-----------------------------------------------


def _deg_per_tick() -> float:
    """一个编码器计数对应多少度车体转角。"""
    from params import TICKS_PER_METER, WHEEL_BASE

    return math.degrees(1.0 / max(1e-6, TICKS_PER_METER * WHEEL_BASE))


def enc() -> tuple[int, int]:
    """当前左右编码器累计值。"""
    return _c().enc()


def turned_deg(enc0: tuple[int, int] | None = None) -> float:
    """相对 enc0 转过多少度（左转为正）。enc0 不给自己取当前值为起点。"""
    e = enc()
    l0, r0 = enc0 if enc0 is not None else e
    return (_deg_per_tick()) * ((e[1] - r0) - (e[0] - l0))


# ---- IMU 航向 --------------------------------------------------------


def yaw_deg() -> float:
    """手机陀螺积分出的航向（度，左转为正）。没 IMU 时恒为 0。"""
    return float(_c().yaw()[0])


def yaw_age() -> float:
    """IMU 数据有多旧（秒）。> 0.3 就别信它了。"""
    return float(_c().yaw()[1])


def yaw_ready(max_age: float = 0.3) -> bool:
    """IMU 在线且数据够新，可以拿它闭环转向。"""
    try:
        return bool(_c().yaw_ready(max_age))
    except Exception:  # noqa: BLE001
        return False


def reset_yaw(deg: float = 0.0) -> None:
    """把当前航向记作 ``deg``（默认清零）。"""
    _c().yaw_reset(deg)


def _spin_gyro(deg: float, w: float, timeout: float, sign: float) -> float:
    """陀螺闭环转向：积分到 ``deg`` 度就停。

    和编码器闭环的区别：不依赖 WHEEL_BASE、不怕地面打滑。第一次用会自动
    判断方向——命令左转后 yaw 反而变小，就翻一次符号。
    """
    y0 = yaw_deg()
    t0 = time.monotonic()
    flipped = False
    got = 0.0
    while True:
        alive()
        got = (yaw_deg() - y0) * sign
        if not flipped and time.monotonic() - t0 > 0.25 and got < -0.5:
            # 方向反了（手机装反/坐标系不同）：翻符号，重新取基准
            _c().yaw_flip()
            y0 = yaw_deg()
            flipped = True
            got = 0.0
            note("IMU 转向方向反了，已自动翻转符号")
            continue
        if got >= deg:
            break
        if time.monotonic() - t0 > timeout:
            note(f"陀螺转向超时：{got:.1f}/{deg:.1f}°")
            break
        remain = math.radians(max(0.0, deg - got))
        _c().go(0.0, sign * min(w, max(0.35, remain / 0.25)))
        time.sleep(0.02)
    _c().go(0.0, 0.0)
    return got


def turn_sensor() -> str:
    """这一拍转向会用哪个传感器："gyro" 还是 "encoder"。

    读 ``params.TURN_SENSOR``（auto/gyro/encoder），再结合 IMU 是否新鲜：
    - auto    : 有新鲜 IMU 用陀螺，否则编码器
    - gyro    : 想用陀螺，但 IMU 不在线时自动退回编码器并提示
    - encoder : 强制编码器
    """
    try:
        from params import TURN_SENSOR

        mode = str(TURN_SENSOR).strip().lower()
    except Exception:  # noqa: BLE001
        mode = "auto"
    if mode == "encoder":
        return "encoder"
    if yaw_ready():
        return "gyro"
    if mode == "gyro":
        note("IMU 不可用（电脑直连/没转发），这次转向退回编码器")
    return "encoder"


def _spin(deg: float, w: float, timeout: float, sign: float,
          gyro: bool | None = None) -> float:
    """原地转 ``deg`` 度（sign=+1 左转、-1 右转），返回实际转角。

    有手机 IMU 且数据新鲜时走**陀螺闭环**（不怕打滑、不依赖 WHEEL_BASE），
    否则退回编码器闭环。快到位时都按剩余角度减速。
    """
    if gyro is None:
        gyro = turn_sensor() == "gyro"
    if gyro:
        return _spin_gyro(deg, w, timeout, sign)

    enc0 = enc()
    t0 = time.monotonic()
    got = 0.0
    while True:
        alive()
        got = turned_deg(enc0) * sign
        if got >= deg:
            break
        if time.monotonic() - t0 > timeout:
            note(f"转向超时：只转了 {got:.0f}/{deg:.0f}°")
            break
        remain = math.radians(max(0.0, deg - got))
        _c().go(0.0, sign * min(w, max(0.35, remain / 0.25)))
        time.sleep(0.02)
    _c().go(0.0, 0.0)
    return got


def turn_left(deg: float = 90.0, w: float = 0.9, timeout: float | None = None) -> float:
    """原地左转，编码器闭环。返回实际转过的度数。"""
    return _spin(float(deg), float(w), float(timeout if timeout is not None else 6.0), +1.0)


def turn_right(deg: float = 90.0, w: float = 0.9, timeout: float | None = None) -> float:
    """原地右转，编码器闭环。"""
    return _spin(float(deg), float(w), float(timeout if timeout is not None else 6.0), -1.0)


def turn_until_line(direction: str = "right", min_deg: float = 65.0, max_deg: float = 105.0,
                    w: float = 0.8, timeout: float | None = None,
                    handover: bool = True, bits: tuple[int, ...] = LINE_BITS,
                    need_all: bool = False, gyro: bool | None = None) -> float:
    """原地转向过直角 + 转够最小角度后红外一压线就停手。

    为什么比纯盲转 ``turn_right(90)`` 稳：车轮打滑或轮距误差会让 90° 盲转
    偏差 ±10°；这里前 ``min_deg``（默认 65°）忽略红外、防止被拐角前的黑线
    误停，超过 ``min_deg`` 后降速搜线，正中红外一压到新直道黑线就立刻停转并
    交回循迹模块。

    参数：
        direction：转向方向，"right"（默认，B→C 右转）或 "left"。
        min_deg：至少转过这个角度（度）后才开始认红外线。
        max_deg：最大允许转角（度），到上限不管压没压线都停手。
        w：基础原地角速度幅值（rad/s，给正数）。
        timeout：超时秒数；None 表示默认 8.0s。
        handover：停转后是否立刻调用 ``track()`` 交回下位机循迹（默认 True）。
        bits：参与判线的红外通道，默认 ``LINE_BITS``（正中通道 2）。
        need_all：True 表示 ``bits`` 全部压线才算；默认任一路压线即算。
        gyro：是否强制用陀螺闭环；None 表示按 ``turn_sensor()`` 自动选择。
    返回：
        float：实际转过的角度（度，正数）。
    """
    dir_norm = str(direction).strip().lower()
    if dir_norm == "left":
        sign = +1.0
    elif dir_norm == "right":
        sign = -1.0
    else:
        raise ValueError(f"direction 必须是 'left' 或 'right'，收到 {direction!r}")

    if gyro is None:
        gyro = turn_sensor() == "gyro"

    min_d = max(0.0, float(min_deg))
    max_d = max(min_d + 1.0, float(max_deg))
    base_w = max(0.35, abs(float(w)))
    # 超过 min_deg 后进入抓线窗口，适当放慢转速避免冲过 18mm 细黑线
    catch_w = min(base_w, max(0.35, 0.65 * base_w))
    limit = float(timeout if timeout is not None else 8.0)

    enc0 = enc()
    y0 = yaw_deg() if gyro else 0.0
    flipped = False
    t0 = time.monotonic()
    got = 0.0
    tick = 0
    caught = False

    while True:
        alive()
        tick += 1
        if gyro:
            got = (yaw_deg() - y0) * sign
            if not flipped and time.monotonic() - t0 > 0.25 and got < -0.5:
                _c().yaw_flip()
                y0 = yaw_deg()
                flipped = True
                got = 0.0
                note("IMU 转向方向反了，已自动翻转符号")
                continue
        else:
            got = turned_deg(enc0) * sign

        mask = ir()
        if tick % 25 == 0:
            note(f"直角转弯 {got:.0f}/{min_d:.0f}° 红外 {mask:05b}")

        if got >= min_d and on_line(bits=bits, need_all=need_all):
            caught = True
            break
        if got >= max_d or time.monotonic() - t0 > limit:
            note(f"直角转弯到 {got:.0f}°（上限 {max_d:.0f}°）红外 {mask:05b}")
            break

        cur_w = catch_w if got >= min_d else base_w
        remain = math.radians(max(0.0, max_d - got))
        cmd_w = min(cur_w, max(0.35, remain / 0.25))
        _c().go(0.0, sign * cmd_w)
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    if caught:
        note(f"直角转弯 {got:.0f}° 抓到新直道")
    if handover:
        track()
    return max(0.0, float(got))


def push_arc(deg: float = 100.0, v: float = 0.20, w: float = 0.9, sign: float = 1.0,
             timeout: float | None = None) -> float:
    """边前进边转（圆弧），转到 ``deg`` 度停。推方块用这个。

    **不能原地转**：原地转时叉子原地扫过方块，方块跟着转但没有横向位移，
    推不走。必须带前进速度，叉子斜着切过去才行。sign=+1 左转圆弧，sign=-1 右转圆弧。
    """
    enc0 = enc()
    t0 = time.monotonic()
    limit = float(timeout if timeout is not None else 6.0)
    got = 0.0
    while True:
        alive()
        got = abs(turned_deg(enc0))
        if got >= deg or time.monotonic() - t0 > limit:
            break
        _c().go(v, sign * w)
        time.sleep(0.02)
    _c().go(0.0, 0.0)
    return got


def arc_back(deg: float, sign: float = 1.0, v: float = -0.16, w: float = 0.9,
             timeout: float | None = None) -> float:
    """反着走圆弧把 ``deg`` 度转回来（sign 是当初推的方向）。

    推完别原地转回来：圆弧里车已经前进了一段，原地转是回不到线上附近
    位置上的，得边退边转。
    """
    return push_arc(float(deg), v, w, -sign, timeout)


def arc_back_until_line(min_deg: float = 90.0, max_deg: float = 100.0, sign: float = 1.0,
                        v: float = -0.16, w: float = 0.9,
                        timeout: float | None = None, handover: bool = True,
                        bits: tuple[int, ...] = LINE_BITS,
                        need_all: bool = False) -> float:
    """回正圆弧 + 一看到线就收手：转够 ``min_deg`` 度后，巡线模块报「看到黑线」
    就立刻停，然后把控制权交给循迹模块。

    和 :func:`arc_back` 的区别：arc_back 必须转到指定角度才停，转完车可能
    已经跨过黑线跑到另一侧了，还得再绕回来找；这个只要转够 ``min_deg``
    （默认 90°）并且**最中间那一路红外**压上黑线，就当场停手——剩下的回线
    交给循迹模块，它本来就是干这个的。

    参数
    ----
    min_deg  : 至少回正到这个角度才开始认线（默认 90°）。没到 90° 就算
               红外已经压线也不停，否则车还是斜的就把方向交出去。
    max_deg  : 最多回正到这里（一般传推的角度），到点不管有没有线都停。
    sign     : 当初推的方向（+1 左转推、-1 右转推），回正就反着转。
    v, w     : 回正时的前进速度（负数=倒车）和角速度。
    timeout  : 兜底秒数，编码器没反馈时别死等。
    handover : 停手后是否直接 ``track()`` 把控制权交给循迹模块（默认是）。
    bits     : 认哪几路红外，默认 ``LINE_BITS``＝只有正中那一路 (2,)。想更早
               收手可以传中间三路 ``(1, 2, 3)``。
    need_all : True = ``bits`` 里几路**都**要压线；默认任一路压线就算。
    返回
    ----
    实际回正的角度（度，正数）。

    注意：「看到线」只看**最中间那一路红外**（bit2），边上两路和中间两路
    都不算（见 ``LINE_BITS``）。相机那条线（``line()``）是另一个信号，车头
    被挡/反光时容易抖，这里不用它。
    """
    enc0 = enc()
    t0 = time.monotonic()
    limit = float(timeout if timeout is not None else 8.0)
    got = 0.0
    tick = 0
    while True:
        alive()
        tick += 1
        got = abs(turned_deg(enc0))
        mask = ir()
        # 每半秒把"转了多少度 / 红外位图"打到状态栏：卡住时能一眼分清
        # 是「角度不涨」（编码器/遥测没回来）还是「红外一直 0」（找不到线）。
        if tick % 25 == 0:
            note(f"回正 {got:.0f}/{min_deg:.0f}°  红外 {mask:05b}")
        if got >= min_deg and on_line(bits=bits, need_all=need_all):
            break
        if got >= max_deg or time.monotonic() - t0 > limit:
            note(f"回正到 {got:.0f}°（上限 {max_deg:.0f}°）红外 {mask:05b}")
            break
        _c().go(v, -sign * w)
        time.sleep(0.02)
    _c().go(0.0, 0.0)
    if handover:
        track()
    return got


# ---- 对准 ------------------------------------------------------------


def _steer(offset: float, gain: float, limit: float) -> float:
    """横向偏移 → 角速度。offset>0 目标在右 → 右转 w<0。"""
    return max(-limit, min(limit, -gain * offset))


def approach_until(color: str, width_frac: float, v: float = 0.18, k: float = 0.9,
                   timeout: float | None = None, lost_time: float = 0.35) -> bool:
    """边走边瞄，直到目标颜色宽度占画面 ``width_frac`` 或看不见了。

    返回 True 表示宽度到了（贴上了），False 表示中途丢了目标/超时。
    ``lost_time`` 允许短暂单帧丢检时先停住等一等，避免偶发闪烁直接误判丢失。

    ⚠️ 这个函数**没有对准保护**：够近了但还偏着也会继续往前，B 区物料
    立在地上会被顶倒。B/C 区请用 :func:`align_material` / :func:`align_ring`，
    它们会先退后重对；这个只适合 A 区方块这种「本来就是往前推」的场合。
    """
    t0 = time.monotonic()
    limit = float(timeout if timeout is not None else 10.0)
    lost_at: float | None = None
    while True:
        alive()
        now = time.monotonic()
        if now - t0 > limit:
            _c().go(0.0, 0.0)
            return False
        snap = _c().snapshot()
        block = _find_color(snap, color)
        if block is None:
            _c().go(0.0, 0.0)
            if lost_at is None:
                lost_at = now
            if (now - lost_at) >= float(lost_time):
                return False
            time.sleep(0.02)
            continue
        lost_at = None
        if block["width"] / max(1, snap["w"]) >= width_frac:
            _c().go(0.0, 0.0)
            return True
        _c().go(v, _steer(block["offset"], k, 1.2))
        time.sleep(0.02)


# ---- 视觉对准：扫地机器人回充那种 ------------------------------------


def _servo(get, done, *, speed: float = 0.12, center_tol: float = 0.05,
           timeout: float = 20.0, w_gain: float = 1.2, w_max: float = 0.8,
           search_w: float = 0.35, lost_time: float = 1.2,
           settle: int = 3, name: str = "对准",
           backoff: bool = True, backoff_v: float = 0.09,
           backoff_mm: float = 170.0, backoff_max: int = 3,
           rotate_time: float = 1.2, big_err: float = 0.20,
           aim_first: float = 0.35) -> "AlignResult":
    """通用闭环：看着目标，把自己挪到「居中且在目标距离」。

    这就是扫地机器人回充那套行为，只是把「充电座」换成 tag/物料/圆环：

    * 目标在画面右边（offset > 0）→ 右转（w < 0）把它拉回中间
    * 偏得越多前进越慢：先摆正车头再往前挪，否则会画龙
    * **目标丢了**：先原地慢慢转着找（``search_w``），超过 ``lost_time``
      还没找到就放弃并停车
    * ``done(t)`` 成立且横向误差进 ``center_tol`` **连续 ``settle`` 帧**才算
      到位——单帧抖动不算，贴脸时会抖个不停

    * ``target["aligned"]`` 为 False 时（align_three 用）：距离到了但横向/航向
      没进容差，只原地转/后退，不判到位，也不会继续往前顶。
    
    **安全阀：够近但没对正时绝不继续往前顶。** 这一条最重要——B 区物料
    立在地上，叉子偏着顶上去会直接把它撞倒（视频里倒过两次）。所以只要
    「距离已到、横向没到」，就**先原地转正**（不前进），转 ``rotate_time``
    秒还不行再倒一小段重来；退 ``backoff_max`` 次还对不上就返回
    ``close_misaligned``，让剧本自己决定（换目标/放弃/硬上），而不是闷头
    往前撞。

    返回
    ----
    :class:`AlignResult`，``bool()`` 为 True 表示到位；``.reason`` 说明失败
    原因（``close_misaligned`` / ``lost`` / ``timeout``）。
    """
    t0 = time.monotonic()
    lost_at: float | None = None
    rotating_since: float | None = None
    ok = 0
    retries = 0
    last_err = 0.0

    def elapsed() -> float:
        return time.monotonic() - t0

    def spin_w(w: float, floor: float = 0.28) -> float:
        """原地转向时跨过底盘静摩擦死区，避免给 0.05 rad/s 轮子纹丝不动。"""
        if abs(w) < 1e-4:
            return 0.0
        lo = min(float(floor), float(w_max))
        if abs(w) < lo:
            return lo if w > 0.0 else -lo
        return w

    def turn_in_place(w: float, seconds: float) -> None:
        """原地转一小段；用于横向偏差的三点掉头。"""
        until = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < until:
            alive()
            _c().go(0.0, w)
            time.sleep(0.02)
        _c().go(0.0, 0.0)

    while True:
        alive()
        target = get()
        if target is None:
            ok = 0
            rotating_since = None
            if lost_at is None:
                lost_at = time.monotonic()
            if time.monotonic() - lost_at > lost_time:
                _c().go(0.0, 0.0)
                note(f"{name}：目标丢了")
                return AlignResult(False, "lost", last_err, retries, elapsed())
            sw = -abs(search_w) if last_err > 0.05 else abs(search_w)
            _c().go(0.0, sw)            # 原地慢慢扫，优先朝目标消失的那一侧找
        else:
            lost_at = None
            err = float(target["offset"])
            aim_err = float(target.get("aim_err", err))
            last_err = aim_err
            try:
                close = bool(done(target))
            except Exception:  # noqa: BLE001
                close = False

            is_aligned = (
                bool(target["aligned"]) if "aligned" in target
                else abs(err) <= center_tol
            )
            if close and is_aligned:
                ok += 1
                rotating_since = None
                _c().go(0.0, 0.0)       # 等连续帧数达标时先停住，别再往前蹭
                if ok >= settle:
                    note(f"{name}：到位")
                    return AlignResult(True, "ok", err, retries, elapsed())
            elif close:
                # 距离到了但没对正：**一步都不能往前**。
                # 纯航向误差（三点都在视野里且横向已对齐）→ 轻转回正（朝画面中线转，
                # 不会把靶标转出视野）；否则存在真实横向偏差 → 直接三点掉头退开重来。
                ok = 0
                pure_yaw = bool(target.get("pure_yaw", False))
                now_ts = time.monotonic()
                if pure_yaw:
                    if rotating_since is None:
                        rotating_since = now_ts
                        note(f"{name}：距离已到，纯航向微偏（{aim_err:+.2f}），点动转正")
                    if now_ts - rotating_since < max(rotate_time, 2.4):
                        # 视觉约 5~6Hz（170~200ms/帧），连续转会直接跨过 0° 窗口。
                        # 改为“小脉冲点动（0.07~0.16s）+ 停稳 0.24s 等清晰帧”闭环微调。
                        yaw_now = float(target.get("yaw_err", 0.0))
                        # u2 已居中但仍有残余倾斜时，按 -yaw_now 方向微调把三环拉平
                        rot_err = aim_err if abs(aim_err) >= 0.025 else -yaw_now
                        if abs(rot_err) >= 0.012:
                            w_step = spin_w(_steer(rot_err, w_gain, min(w_max, 0.36)), floor=0.28)
                            pulse_s = min(0.16, max(0.07, abs(rot_err) * 0.65))
                            turn_in_place(w_step, pulse_s)
                        # 停稳等一帧无模糊新画面
                        wait_until = time.monotonic() + 0.24
                        while time.monotonic() < wait_until:
                            alive()
                            _c().go(0.0, 0.0)
                            if elapsed() > timeout:
                                note(f"{name}：超时")
                                return AlignResult(False, "timeout", last_err, retries, elapsed())
                            time.sleep(0.02)
                        continue
                rotating_since = None
                if elapsed() > timeout:
                    _c().go(0.0, 0.0)
                    note(f"{name}：超时")
                    return AlignResult(False, "timeout", last_err, retries, elapsed())
                if not backoff or retries >= backoff_max:
                    _c().go(0.0, 0.0)
                    note(f"{name}：太近了还没对准（off={err:+.2f}），停")
                    return AlignResult(False, "close_misaligned", err,
                                       retries, elapsed())
                retries += 1
                note(f"{name}：贴太近没对正（off={err:+.2f}），退 {backoff_mm:.0f}mm 重来"
                     f"（{retries}/{backoff_max}）")
                # 横向偏差时：先原地反打一个可见的小角度，再**直着**倒车。
                # 直退时车尾会沿着反打后的航向横向移动；退完再反向转回，形成三点掉头。
                if "lat_basis" in target:
                    basis = float(target["lat_basis"])
                else:
                    basis = float(target.get("skew", 0.0))
                if abs(basis) < 1e-6 and int(target.get("count", 3)) < 3:
                    # 只看到 1~2 个时无三点横向估计，用可见目标的真实 offset 当反打方向。
                    basis = aim_err
                lateral_backoff = abs(basis) > max(center_tol * 1.5, 0.04)
                yaw_now = float(target.get("yaw_err", 0.0))
                if lateral_backoff:
                    turn_w = 0.45 if basis > 0 else -0.45
                    # 若当前航向与反打方向相反（如车偏左却朝右斜），必须先把当前歪角
                    # 转回 0 再多打一个侧移角，否则直退会越退越偏；退完只转回侧移角即可对正。
                    unwind = abs(yaw_now) if (basis * yaw_now > 0.0) else 0.0
                    extra = min(0.38, max(0.10, 0.90 * abs(basis)))
                    turn_time = min(2.00, (unwind + extra) / abs(turn_w))
                    back_time = min(0.95, extra / abs(turn_w))
                    note(f"{name}：横向偏 {basis:+.2f}，先反打 {turn_time:.2f}s 再倒车")
                    turn_in_place(turn_w, turn_time)
                go_mm(-abs(backoff_mm), v=abs(backoff_v), w=0.0,
                      timeout=abs(backoff_mm) / 1000.0 / abs(backoff_v) * 3.0 + 2.0)
                if lateral_backoff:
                    # 退完先停稳看一帧：若退后本身已经基本拉平（|yaw|<=0.04），别盲目转回又转歪
                    settle_until = time.monotonic() + 0.20
                    while time.monotonic() < settle_until:
                        alive()
                        _c().go(0.0, 0.0)
                        time.sleep(0.02)
                    after = get()
                    already_flat = (
                        after is not None
                        and int(after.get("count", 0)) >= 3
                        and abs(float(after.get("yaw_err", 1.0))) <= 0.04
                    )
                    if not already_flat:
                        note(f"{name}：退完转回航向再接近")
                        turn_in_place(-turn_w, back_time)
                continue
            else:
                ok = 0
                rotating_since = None
                if bool(target.get("hold_still", False)):
                    # 寻环暂停窗：停稳 0.2s 消除运动模糊，让视觉抓一帧清晰图像
                    _c().go(0.0, 0.0)
                elif abs(aim_err) > aim_first:
                    # 偏这么多还往前开容易把目标甩出视野或蹭倒：原地按 aim_err 把
                    # 目标转回视野内（不能用 err，否则对接律 err≈0 会和 v=0 死锁）。
                    w_lim = float(target.get("spin_max", w_max))
                    _c().go(0.0, spin_w(_steer(aim_err, w_gain, w_lim)))
                else:
                    # 偏得多就减速，但保留底盘最小起步速度，避免卡在死区里不动
                    v = speed * (1.0 - 0.70 * min(1.0, abs(err) / 0.55))
                    v = max(min(speed, 0.05), v)
                    _c().go(v, _steer(err, w_gain, w_max))

        if elapsed() > timeout:
            _c().go(0.0, 0.0)
            note(f"{name}：超时")
            return AlignResult(False, "timeout", last_err, retries, elapsed())
        time.sleep(0.02)


def _ring_dist(t):
    """环 dict 里的距离字段（``MissionLink.snapshot`` 算好的，没有就是 None）。"""
    return None if t is None else t.get("dist")


def _shifted(t, target: float):
    """把检测结果的横向偏移改成「相对 target」。target=0 就是相对画面中线。"""
    if t is None or not target:
        return t
    t = dict(t)
    t["offset"] = float(t["offset"]) - float(target)
    return t


def _has_calibration() -> bool:
    """有没有能测距的标定（相机内参或地面标定，有一样就行）。"""
    try:
        from vision import distance as _distance

        return _distance.load() is not None or _distance.floor_load() is not None
    except Exception:  # noqa: BLE001
        return False


def align_tag(tag_id: int | None = None, tag_mm: float = 40.0,
              dist_mm: float | None = None, size_frac: float | None = None,
              target: float = 0.0, speed: float = 0.12, center_tol: float = 0.05,
              timeout: float = 20.0) -> AlignResult:
    """对准到 tag 正前方（可选：停在距 tag ``dist_mm`` 的位置）。

    直角转弯前的定位就用它：看到 tag → 对着它开过去 → 停在固定距离。
    ``dist_mm`` 需要相机标定（``fx``）；**没标定时自动退回按大小判断**，
    并在状态栏提示，不会傻等到超时。

    够近了但横向没对上时会**先退后重对**，不会顶着 tag 继续往前；
    返回值见 :class:`AlignResult`（``bool()` 可用，``.reason`` 看原因）。
    """
    if dist_mm is not None and not _has_calibration():
        note("没相机标定，dist_mm 用不了，改成按 tag 大小判断")
        dist_mm = None
    if dist_mm is None and size_frac is None:
        size_frac = 0.25

    def done(t):
        if dist_mm is not None:
            z = tag_distance_mm(t, tag_mm)
            return z is not None and z <= dist_mm
        return t["size"] >= float(size_frac) * _frame_w()

    return _servo(lambda: _shifted(find_tag(tag_id), target), done, speed=speed,
                  center_tol=center_tol, timeout=timeout, name=f"对准tag{tag_id or ''}")


def align_material(color: str | None = None, dist_mm: float | None = None,
                   width_frac: float | None = None, target: float = 0.0,
                   speed: float = 0.12, center_tol: float = 0.05,
                   timeout: float = 20.0) -> AlignResult:
    """对准到某个颜色的物料正前方（B 区进叉前用）。

    ``dist_mm`` 需要相机标定或地面标定；**没有标定时自动退回按宽度比例**，
    并在状态栏提示。

    安全行为：开到跟前还偏着，会**先退后重对**（最多 3 次），再不行就停车
    返回 ``close_misaligned``——绝不会顶着物料往前，把哑铃撞倒。
    用法：

        res = align_material("green", width_frac=0.20)
        if not res:
            note(f"没对上：{res.reason}")     # close_misaligned / lost / timeout
            raise Aborted("B 区放弃")
    """
    if dist_mm is not None and not _has_calibration():
        note("没标定，dist_mm 用不了，改成按物料宽度判断")
        dist_mm = None
    if dist_mm is None and width_frac is None:
        width_frac = 0.25

    def get():
        return _shifted(find_block(color) if color else find_block(), target)

    def done(b):
        if dist_mm is not None:
            d = _block_dist(b, snapshot())
            return d is not None and d <= dist_mm
        return b["width"] >= float(width_frac) * _frame_w()

    return _servo(get, done, speed=speed, center_tol=center_tol,
                  timeout=timeout, name=f"对准{color or '物料'}")


def align_ring(number: int | None = None, radius_frac: float = 0.18,
               target: float = 0.0, near_mm: float | None = None,
               speed: float = 0.10, center_tol: float = 0.05,
               timeout: float = 20.0) -> AlignResult:
    """对准到圆环正中（C 区用，**单个环**）。

    number=None 时挑**画面中间最近的那个**环。

    ``radius_frac`` 是「环半径 / 画面高度」，到了这个大小就认为开到跟前的
    距离了（环的实际直径规则里写了 53/75/95mm，但相机角度不固定，用比例
    比用毫米稳）。

    ``near_mm``：有地面标定时直接按**真实距离**（环的近边到车）停，
    比 ``radius_frac`` 直观；没标定会自动退回半径比例。

    ⚠️ C 区要三个物块同时落进三个内圈时，用 :func:`align_three`，它会把
    三个环一起看（横向偏移和航向偏差分开算），比只对中间一个稳。
    """
    def get():
        snap = snapshot()
        cand = [r for r in snap["rings"] if number is None or r["number"] == number]
        if not cand:
            return None
        r = min(cand, key=lambda r: abs(float(r["offset"]) - target))
        return _shifted(r, target)

    def done(r):
        if near_mm is not None and r.get("dist") is not None:
            return float(r["dist"]) <= float(near_mm)
        return r["radius"] >= float(radius_frac) * _frame_h()

    return _servo(get, done, speed=speed, center_tol=center_tol,
                  timeout=timeout, name=f"对准环{number or ''}")


# ---- 三特征对准：三个物料 / 三个环一起看 -----------------------------


def _three_features(snap: dict, kind: str, colors, numbers):
    """挑出最多三个特征，按画面横坐标从左到右排好。

    物料优先按颜色去重（每种颜色取最宽的那个，避免同色误检挤掉第三种颜色）；
    圆环优先取已编号的环（每个环号取半径最大/置信度最高的那个，避免 #? 挤掉
    1/2/3 号环）。取完再按 cx 排序，返回顺序是「左、中、右」，长度 0~3。
    """
    if kind == "material":
        cand = [b for b in snap["blocks"] if colors is None or b["color"] in colors]
        if not cand:
            return []
        cand.sort(key=lambda f: float(f["width"]), reverse=True)
        best_sz = max(float(cand[0]["width"]), float(cand[0].get("height", 0.0)))
        cand = [
            b for b in cand
            if max(float(b["width"]), float(b.get("height", 0.0))) >= 0.45 * best_sz
        ]
        chosen = []
        seen_colors: set[str] = set()
        leftovers = []
        for b in cand:
            c = str(b.get("color", ""))
            if c and c not in seen_colors:
                seen_colors.add(c)
                chosen.append(b)
            else:
                leftovers.append(b)
        if len(chosen) < 3 and (colors is None or len(colors) <= 1):
            chosen.extend(leftovers[: 3 - len(chosen)])
        return sorted(chosen[:3], key=lambda f: float(f["cx"]))

    cand = [r for r in snap["rings"] if numbers is None or r["number"] in numbers]
    if not cand:
        return []
    cand.sort(
        key=lambda f: (float(f["radius"]), float(f.get("score", 0.0))),
        reverse=True,
    )
    best_r = float(cand[0]["radius"])
    cand = [r for r in cand if float(r["radius"]) >= 0.45 * best_r]
    numbered = []
    unnumbered = []
    seen_nums: set[int] = set()
    for r in cand:
        num = int(r.get("number") or 0)
        if num > 0:
            if num not in seen_nums:
                seen_nums.add(num)
                numbered.append(r)
        else:
            unnumbered.append(r)
    chosen = numbered[:3]
    if len(chosen) < 3:
        chosen.extend(unnumbered[: 3 - len(chosen)])
    return sorted(chosen[:3], key=lambda f: float(f["cx"]))


def _mean_skew(feats) -> tuple[float, float]:
    """三个特征 → ``(整体偏移, 透视不对称 skew)``；不足三个时退化处理。

    透视几何下，三个等距共线目标的画面坐标 ``(u1, u2, u3)`` 满足：
    ``skew = u2 − (u1 + u3)/2 ≈ (s² / f_n) · cos(pitch) · tan(phi)``，
    反映车身相对目标连线的**航向角 phi**（车头偏右时左近右远、skew > 0）；
    而纯横向平移（phi = 0）时三点等深，skew = 0，只有 ``u2 ≈ -f_n · x / Z``。
    """
    offs = [float(f["offset"]) for f in feats]
    if len(offs) >= 3:
        left, mid, right = offs[0], offs[len(offs) // 2], offs[-1]
        return (left + mid + right) / 3.0, mid - (left + right) / 2.0
    # 只见 1~2 个时**不要取平均**：一左一右两个物料平均出来是 0，看起来
    # 「正中」其实两个都没对上。这种情况由调用方挑一个基准点，这里只报 0。
    return 0.0, 0.0


def _norm_focal(frame_w: int) -> float:
    """归一化焦距 ``fx / (W/2)``，用于把像素偏移换算成角度（弧度）。"""
    try:
        from vision import distance as _distance

        calib = _distance.load()
        if calib is not None and frame_w > 0:
            fx = calib.for_width(frame_w)
            if fx > 0:
                return max(0.5, min(3.0, fx / (frame_w / 2.0)))
    except Exception:  # noqa: BLE001
        pass
    return 1.20


def align_three(kind: str = "material", colors=None, numbers=None,
                near: float | None = None, near_mm: float | None = None,
                target: float = 0.0, visible_all: bool = False,
                speed: float = 0.12, center_tol: float = 0.03, timeout: float = 25.0,
                k_mean: float = 0.5, k_skew: float = 1.0,
                backoff_mm: float = 100.0) -> AlignResult:
    """**三个特征一起对准**：B 区三个物料 ↔ 叉子三个凹槽，C 区三个环 ↔ 三个内圈。

    为什么不能只对中间那个：车在左侧斜对着中间目标时 ``u2 ≈ 0``，但车身相对
    三个目标的连线有航向角 ``phi``，直着往前开只会斜插进去。

    三点共线在斜装相机下同时给出两个互补的航向线索：

    * 水平透视不对称：``f_n · skew / s² ≈ cos(pitch) · tan(phi)``
    * 画面连线倾角：``tilt = -(y3 − y1) / (x3 − x1) ≈ sin(pitch) · tan(phi)``

    两者平方和开方得到与相机俯角无关的航向角估计 ``yaw_est ≈ tan(phi)``，再
    结合中心目标视角 ``u2 / f_n ≈ -x/Z - phi`` 分离出归一化横向偏差
    ``lat_est = -(u2/f_n + yaw_est) ≈ x/Z``。

    接近段采用平滑非完整对接律 ``err = k_a · (u2/f_n) + k_p · yaw_est``
    （保证 ``0 < k_p < k_a``），无分段跳变、不左右打摆，前进时横向误差按
    ``(Z/Z0)^α (α > 1)`` 自然收敛到 0；到位判据要求 ``|u2|``、``|skew|``、
    ``|yaw_est|`` 同时落进容差，避免横向与航向互相抵消。

    参数
    ----
    kind    : ``"material"``（B 区物料）或 ``"ring"``（C 区圆环）
    colors  : B 区要看的颜色，None = 三种都算（比如 ``order[:1]`` 只抓一个时传一个颜色）
    numbers : C 区要看的环号，None = 全部
    near    : 「够近」的指标：物料是**中间那个的下沿/画面高**（默认 0.62），
              圆环是**中间那个的半径/画面高**（默认 0.18）
    near_mm : 圆环专用：有地面标定时直接按**真实距离**（毫米）停，比半径比例直
              观。给了它就用距离，没标定自动退回 ``near``
    k_skew  : 航向矫正权重（内部限幅在稳定区间 ``< 0.7·k_a`` 内）
    k_mean  : 中心对准权重
    visible_all : True = 必须三个都看见才继续（C 区三个环用）；
                  False（默认）= 只看见 1~2 个也继续（B 区物料被挡时用）。

    返回
    ----
    :class:`AlignResult`；够近了还没对正会**先原地微调或退后重对**，不会往前顶。

    用法（B 区，一次铲三个）：
        res = align_three("material", colors=order, near=0.62)
    C 区：
        res = align_three("ring", near=0.18, visible_all=True)
    """
    is_mat = kind == "material"
    near = (0.62 if is_mat else 0.18) if near is None else float(near)
    # 稳定对接律增益：保证 0 <= k_p <= 0.70 * k_a，前进段必然横向+航向双收敛
    k_a = max(1.0, min(2.4, 3.2 * float(k_mean)))
    k_p = max(0.0, min(0.70 * k_a, 0.95 * float(k_skew)))
    yaw_tol = max(float(center_tol) * 1.6, 0.050)
    tilt_tol = 0.028

    f_n = _norm_focal(_frame_w())
    yaw_filt: list[float | None] = [None]
    last_get_ts: list[float] = [0.0]
    mid_key: list = [None]
    # 寻环防糊状态：[上一次满三环时刻, 本轮缺环起始时刻, 是否刚从满三环掉出来]
    seen3_ts: list[float] = [-1e9]
    miss_start_ts: list[float | None] = [None]
    miss_pause_first: list[bool] = [False]

    def feat_key(f):
        if is_mat:
            return f.get("color") or None
        num = int(f.get("number") or 0)
        return num if num > 0 else None

    def pick_ref(feats):
        if mid_key[0] is not None:
            for f in feats:
                if feat_key(f) == mid_key[0]:
                    return f
        return min(feats, key=lambda f: abs(float(f["offset"]) - target))

    def size_of(f) -> float:
        if is_mat:
            return float(f["bottom"]) / float(_frame_h())
        return float(f["radius"]) / float(_frame_h())

    def get():
        now = time.monotonic()
        if now - last_get_ts[0] > 0.25:
            yaw_filt[0] = None
            miss_start_ts[0] = None
        last_get_ts[0] = now

        snap = snapshot()
        fh = float(snap.get("h") or _frame_h())

        feats = _three_features(snap, "material" if is_mat else "ring", colors, numbers)
        if not feats:
            yaw_filt[0] = None
            miss_start_ts[0] = None
            return None

        if visible_all and len(feats) < 3:
            yaw_filt[0] = None
            # 近距离铲子可能会遮住边上的环：此时用离参考位置最近的那个 settle 停住。
            ref = pick_ref(feats)
            size = size_of(ref)
            dist = _ring_dist(ref) if not is_mat else None
            if near_mm is not None and dist is not None:
                close = float(dist) <= float(near_mm) * 0.90
            else:
                close = size >= near * 1.05
            if close:
                miss_start_ts[0] = None
                err = float(ref["offset"]) - target
                tilt_ok = True
                if len(feats) == 2:
                    dx2 = float(feats[1]["cx"]) - float(feats[0]["cx"])
                    if dx2 > 40.0:
                        y0 = float(feats[0]["bottom"]) if is_mat else float(feats[0]["cy"])
                        y1 = float(feats[1]["bottom"]) if is_mat else float(feats[1]["cy"])
                        tilt_ok = abs(-(y1 - y0) / dx2) <= tilt_tol
                return {
                    "offset": err, "aim_err": err, "size": size,
                    "count": len(feats), "dist": dist, "mean": err,
                    "skew": 0.0, "heading": err,
                    "aligned": (abs(err) <= center_tol and tilt_ok),
                }

            # 脉冲寻环：如果刚从 3 环掉帧（多半是转动模糊），先停稳 0.22s 抓清晰帧；
            # 否则“轻转 0.28s + 停稳 0.20s 抓清晰帧”循环，防止高速连转把环糊没。
            if miss_start_ts[0] is None:
                miss_start_ts[0] = now
                miss_pause_first[0] = (now - seen3_ts[0]) < 1.0
            dt_miss = max(0.0, now - miss_start_ts[0])
            hold_still = False
            if miss_pause_first[0]:
                if dt_miss < 0.22:
                    hold_still = True
                else:
                    phase = (dt_miss - 0.22) % 0.48
                    hold_still = phase >= 0.28
            else:
                phase = dt_miss % 0.48
                hold_still = phase >= 0.28

            # 判断缺失环在左还是在右（特别处理斜歪时环从“画面顶边”出界的情况！）
            avg_off = sum(float(f["offset"]) - target for f in feats) / len(feats)
            search_err = 0.0
            if not is_mat:
                nums = {int(f.get("number") or 0) for f in feats}
                left_off = float(feats[0]["offset"]) - target
                right_off = float(feats[-1]["offset"]) - target
                top_left = float(feats[0]["cy"]) / max(1.0, fh) < 0.26
                top_right = float(feats[-1]["cy"]) / max(1.0, fh) < 0.26
                tilt2 = 0.0
                if len(feats) == 2:
                    dx2 = float(feats[1]["cx"]) - float(feats[0]["cx"])
                    if dx2 > 40.0:
                        tilt2 = -(float(feats[1]["cy"]) - float(feats[0]["cy"])) / dx2

                if 1 not in nums and (2 in nums or 3 in nums):
                    # 若 #2/#3 整体偏右且左边贴顶（车左歪太大把 #1 顶出上边），应右转把 #1 拉下来
                    if top_left and tilt2 < -0.18 and left_off > -0.15:
                        search_err = +0.45
                    else:
                        search_err = -0.45   # 正常缺左环 #1 → 往左转（w > 0）
                elif 3 not in nums and (1 in nums or 2 in nums):
                    # 若 #1/#2 整体偏左且右边贴顶（车右歪太大把 #3 顶出上边，如实拍视频），
                    # 此时再右转只会把 #1/#2 也甩出左边，必须左转回正把 #3 拉回画面！
                    if (top_right and tilt2 > 0.18 and right_off < 0.15) or avg_off < -0.25:
                        search_err = -0.45
                    else:
                        search_err = +0.45   # 正常缺右环 #3 → 往右转（w < 0）
            if abs(search_err) < 1e-6:
                if abs(avg_off) >= 0.45:
                    search_err = avg_off
                else:
                    search_err = 0.45 if avg_off >= 0.0 else -0.45
            # 缺左环（search_err < 0）需左转（w > 0），反打基准取 -search_err
            return {
                "offset": search_err, "aim_err": search_err,
                "lat_basis": -search_err, "hold_still": hold_still,
                "spin_max": 0.40, "size": size,
                "count": len(feats), "dist": dist, "mean": search_err,
                "skew": 0.0, "heading": search_err, "aligned": False,
            }

        if len(feats) >= 3:
            seen3_ts[0] = now
            miss_start_ts[0] = None
            mean, skew = _mean_skew(feats)
            left, ref, right = feats[0], feats[len(feats) // 2], feats[-1]
            mk = feat_key(ref)
            if mk is not None:
                mid_key[0] = mk
            u1 = float(left["offset"]) - target
            u2 = float(ref["offset"]) - target
            u3 = float(right["offset"]) - target
            half_span = max(0.05, 0.5 * (u3 - u1))
            yaw_skew = f_n * skew / max(half_span * half_span, 0.06)

            dx_px = float(right["cx"]) - float(left["cx"])
            y_l = float(left["bottom"]) if is_mat else float(left["cy"])
            y_r = float(right["bottom"]) if is_mat else float(right["cy"])
            tilt = -(y_r - y_l) / dx_px if dx_px > 40.0 else 0.0

            if abs(tilt) > 1e-3:
                if yaw_skew * tilt >= 0.0:
                    sig = tilt if abs(tilt) >= 0.5 * abs(yaw_skew) else yaw_skew
                    sgn = 1.0 if sig >= 0.0 else -1.0
                    yaw_raw = sgn * math.hypot(yaw_skew, tilt)
                else:
                    # 边缘畸变导致 skew 与 tilt 反号时，tilt ≈ sin(pitch)·tan(phi) 更稳
                    yaw_raw = 1.5 * tilt
            else:
                yaw_raw = yaw_skew
            yaw_raw = max(-0.7, min(0.7, yaw_raw))

            if yaw_filt[0] is None:
                yaw_est = yaw_raw
            else:
                yaw_est = 0.45 * yaw_raw + 0.55 * yaw_filt[0]
            yaw_filt[0] = yaw_est

            u2_rad = u2 / f_n
            # lat_est ≈ x/Z：负值=车偏左、正值=车偏右
            lat_est = -(u2_rad + yaw_est)
            # 限制航向提前量，避免大歪角（>25°）时继续往歪的一侧硬转把边环甩出视野
            yaw_term = max(-0.26, min(0.26, k_p * yaw_est))
            err = k_a * u2_rad + yaw_term
            # 平滑视野护栏：边环接近 ±0.68~0.82 时线性衰减朝边上甩的转向，既防丢环又不打摆
            if u1 < -0.68 and err > 0.0:
                err *= max(0.0, (0.82 + u1) / 0.14)
            elif u3 > 0.68 and err < 0.0:
                err *= max(0.0, (0.82 - u3) / 0.14)
            aligned = (
                abs(u2) <= center_tol
                and abs(skew) <= center_tol
                and abs(yaw_est) <= yaw_tol
                and abs(tilt) <= tilt_tol
            )
            return {
                "offset": err,
                "aim_err": u2,
                "lat_basis": -lat_est,
                "yaw_err": yaw_est,
                "pure_yaw": (abs(lat_est) <= 0.075 and abs(u2) <= 0.42),
                "size": size_of(ref),
                "dist": _ring_dist(ref) if not is_mat else None,
                "count": len(feats),
                "mean": mean - target,
                "skew": skew,
                "heading": u2,
                "aligned": bool(aligned),
            }

        # 只看到 1~2 个（visible_all=False）：优先锁住已记住的中间目标，防止切到边上那个
        ref = pick_ref(feats)
        u_ref = float(ref["offset"]) - target
        if len(feats) == 2:
            left, right = feats[0], feats[1]
            dx_px = float(right["cx"]) - float(left["cx"])
            y_l = float(left["bottom"]) if is_mat else float(left["cy"])
            y_r = float(right["bottom"]) if is_mat else float(right["cy"])
            tilt = -(y_r - y_l) / dx_px if dx_px > 40.0 else 0.0
            if abs(tilt) > 1e-3:
                # 斜装相机下两点的画面连线倾角 tilt ≈ sin(pitch)·tan(phi)
                yaw_raw = max(-0.7, min(0.7, 1.6 * tilt))
                yaw_est = yaw_raw if yaw_filt[0] is None else (0.45 * yaw_raw + 0.55 * yaw_filt[0])
                yaw_filt[0] = yaw_est
                u_ref_rad = u_ref / f_n
                lat_est = -(u_ref_rad + yaw_est)
                err = k_a * u_ref_rad + k_p * yaw_est
                aligned = abs(u_ref) <= center_tol and abs(yaw_est) <= yaw_tol
                return {
                    "offset": err,
                    "aim_err": u_ref,
                    "lat_basis": -lat_est,
                    "yaw_err": yaw_est,
                    "pure_yaw": (abs(lat_est) <= 0.07 and abs(u_ref) <= 0.42),
                    "size": size_of(ref),
                    "dist": _ring_dist(ref) if not is_mat else None,
                    "count": 2,
                    "mean": u_ref,
                    "skew": 0.0,
                    "heading": u_ref,
                    "aligned": bool(aligned),
                }
        yaw_filt[0] = None
        return {
            "offset": u_ref,
            "aim_err": u_ref,
            "lat_basis": 0.0,
            "pure_yaw": (abs(u_ref) <= 0.35),
            "size": size_of(ref),
            "dist": _ring_dist(ref) if not is_mat else None,
            "count": len(feats),
            "mean": u_ref,
            "skew": 0.0,
            "heading": u_ref,
            "aligned": abs(u_ref) <= center_tol,
        }

    def done(t):
        # 只判断距离/大小；横向/航向由 aligned 单独判断，避免「够近但没对准」
        # 被当成「不近」而继续往前顶。
        # 有地面标定并且给了 near_mm，就按真实距离停；否则退回按大小比例
        if near_mm is not None and t.get("dist") is not None:
            return float(t["dist"]) <= float(near_mm)
        return t["size"] >= near

    return _servo(get, done, speed=speed, center_tol=center_tol,
                  timeout=timeout, w_max=0.55, aim_first=0.42,
                  backoff_mm=float(backoff_mm), backoff_max=10, name=f"三点对准({kind})")


# ---- 升降 ------------------------------------------------------------


def lift_ready() -> bool:
    """升降台是否已收到遥测且已完成设零（未设零时 lift_to 无法按毫米定位）。"""
    ctl = _c()
    fn = getattr(ctl, "lift_info", None)
    if callable(fn):
        info = fn()
        if info is None:
            return False
        return bool(info.get("referenced")) and int(info.get("state", -1)) not in (0, 4)
    return int(ctl.lift_state()) in (1, 2, 3)


def lift_to(mm: float) -> None:
    """抬到指定高度（毫米）。立刻返回，等不等得到看 lift_wait。"""
    alive()
    _c().lift_to(int(round(float(mm))))


def lift_wait(timeout: float = 4.0, tol_mm: float = 3.0) -> bool:
    """等升降到位（state==3）或超时。返回是否到位。

    防竞态说明：连续两次 ``lift_to()``（例如 B 区抬到 50mm 后 C 区降回 0mm）时，
    新指令发出后的前 50~100ms 下位机遥测仍可能保持上一次的 ``state==3``。
    这里同时核对下位机回传的 ``target_mm`` 与 ``position_mm``，确保真正收到新目标
    且到达目标高度后才返回 True；未设零（state==0）或故障（state==4）直接提示并返回 False。
    """
    ctl = _c()
    info_fn = getattr(ctl, "lift_info", None)
    t0 = time.monotonic()
    while time.monotonic() - t0 < float(timeout):
        alive()
        if callable(info_fn):
            info = info_fn()
            if info is not None:
                st = int(info.get("state", -1))
                if st == 0:
                    note("警告：升降台未设零，lift_to 无法执行")
                    return False
                if st == 4:
                    note(f"警告：升降台故障（code={info.get('fault', 0)}）")
                    return False
                if st == 3:
                    cmd_t = info.get("cmd_target")
                    if cmd_t is None:
                        return True
                    # 必须确认下位机已切到本次目标，且实际位置落在容差内
                    if (
                        int(info.get("target", -9999)) == int(cmd_t)
                        and abs(float(info.get("pos", 0.0)) - float(cmd_t)) <= float(tol_mm)
                    ):
                        return True
        else:
            if ctl.lift_state() == 3:
                return True
        time.sleep(0.02)
    return False


# ==========================================================================
#  感知原语
# ==========================================================================


def snapshot() -> dict:
    """最新一帧视觉结果：{blocks, rings, line, conf, w, h, age}。

    age 是这一帧有多旧（秒）。相机没开时 age 会很大、blocks 为空。
    """
    return _c().snapshot()


def blocks(color: str | None = None, min_width: float = 0.0) -> list[dict]:
    """画面里的物料列表（按面积从大到小）。color 给了就只留那个颜色。

    每个元素：{color, cx, cy, width, height, offset, bottom}，其中 offset 是
    -1（最左）~ +1（最右）的相对横向位置，bottom 是外接框下沿像素。
    """
    snap = snapshot()
    out = [dict(b) for b in snap["blocks"]]
    if color:
        out = [b for b in out if b["color"] == color]
    if min_width > 0:
        out = [b for b in out if b["width"] / max(1, snap["w"]) >= min_width]
    return out


def _find_color(snap: dict, color: str) -> dict | None:
    cand = [b for b in snap["blocks"] if b["color"] == color]
    return max(cand, key=lambda b: b["bottom"]) if cand else None


def find_block(*colors: str, min_width: float = 0.0,
               max_offset: float | None = None) -> dict | None:
    """挑一个符合条件的物料（最宽/最近的那个）。没给颜色就当任意颜色。

    ``max_offset`` 可限制只看画面中线附近（如 0.65），避免把推到赛道边沿的
    旧障碍物再次识别成前方新目标。
    """
    snap = snapshot()
    want = set(colors) if colors else None
    cand = [b for b in snap["blocks"]
            if (want is None or b["color"] in want)
            and b["width"] / max(1, snap["w"]) >= min_width
            and (max_offset is None or abs(float(b["offset"])) <= float(max_offset))]
    if not cand:
        return None
    return max(cand, key=lambda b: b["width"])


def wait_block(*colors: str, min_width: float = 0.0, seen: int = 1,
               timeout: float = 20.0, max_offset: float | None = None) -> dict | None:
    """等画面里出现符合条件的物料，返回它；超时返回 None。

    ``seen`` 表示连续看到多少拍才算数（颜色检测会闪断，单拍容易被误检带走）。
    ``max_offset`` 限制目标横向偏移绝对值上限（None = 不限制）。
    """
    t0 = time.monotonic()
    hits = 0
    last = None
    while time.monotonic() - t0 < timeout:
        alive()
        block = find_block(*colors, min_width=min_width, max_offset=max_offset)
        if block is None:
            hits = 0
        else:
            hits += 1
            last = block
            if hits >= seen:
                return block
        time.sleep(0.02)
    return None


def rings() -> list[dict]:
    """画面里的圆环：{number, cx, cy, radius, circles, score, offset}。"""
    return [dict(r) for r in snapshot()["rings"]]


# ---- AprilTag --------------------------------------------------------


def _frame_w() -> int:
    return max(1, int(snapshot().get("w") or 1))


def _frame_h() -> int:
    return max(1, int(snapshot().get("h") or 1))


def tags() -> list[dict]:
    """画面里的 AprilTag：{id, cx, cy, size, offset}，按大小从大到小。

    size 是 tag 外框的平均边长（像素），测距就用它（见 ``tag_distance_mm``）。
    """
    return [dict(t) for t in (snapshot().get("tags") or [])]


def find_tag(tag_id: int | None = None, min_size: float = 0.0) -> dict | None:
    """挑一个 tag：给了 id 就只要那个，否则取画面里最大的那个。"""
    cand = [t for t in (snapshot().get("tags") or [])
            if (tag_id is None or t["id"] == tag_id) and t["size"] >= min_size]
    return max(cand, key=lambda t: t["size"]) if cand else None


def wait_tag(tag_id: int | None = None, seen: int = 2, timeout: float = 20.0,
             min_size: float = 0.0) -> dict | None:
    """等某个 tag 出现，返回它；超时返回 None。

    tag_id : None = 任意 tag；直角转弯处建议给具体 id，免得认错
    seen   : 连续这么多帧都看到才算数（路面反光会偶发误检）
    """
    t0 = time.monotonic()
    hits = 0
    last = None
    while time.monotonic() - t0 < timeout:
        alive()
        tag = find_tag(tag_id, min_size=min_size)
        if tag is None:
            hits = 0
        else:
            hits += 1
            last = tag
            if hits >= seen:
                return tag
        time.sleep(0.02)
    return None


def tag_distance_mm(tag: dict, tag_mm: float = 40.0) -> float | None:
    """tag 离车多远（毫米）：Z = fx × tag_mm / size。

    tag_mm 是打印出来的 tag **外框**边长（毫米）。fx 来自相机标定；
    没标定就返回 None。tag 是平面的、边缘锐利，比用物料宽度测距稳。
    """
    try:
        from vision import distance as _distance

        calib = _distance.load()
        if calib is None:
            return None
        return calib.depth_mm(tag["size"], tag_mm, _frame_w())
    except Exception:  # noqa: BLE001
        return None


# ---- 二维码 ----------------------------------------------------------


def qr() -> dict | None:
    """已经扫到的任务码（解析后），还没有就是 None。

    返回 {"raw": "123+123", "colors": [...], "rings": [...]}。
    """
    raw = snapshot().get("qr") or ""
    if not raw:
        return None
    try:
        from vision.qr import parse_task

        task = parse_task(raw)
    except Exception:  # noqa: BLE001
        return None
    if task is None:
        return None
    return {"raw": raw, "colors": list(task.colors), "rings": list(task.rings)}


def wait_qr(timeout: float = 60.0, poll: float = 0.05) -> dict | None:
    """等二维码扫到并解析成任务码，超时返回 None。

    视觉线程每 5 帧找一次二维码（一次二三十毫秒，每帧找太贵），所以这里
    只是轮询最新结果，不占 CPU。拿到任务码之后视觉线程就不再扫了。
    """
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        alive()
        got = qr()
        if got is not None:
            return got
        time.sleep(poll)
    return None


# ---- 物料 ------------------------------------------------------------


def wait_material(color: str | tuple[str, ...] | None = None,
                  within_mm: float | None = None, min_width: float = 0.0,
                  seen: int = 3, timeout: float = 20.0) -> dict | None:
    """等某个颜色的哑铃物料出现（可选：近到 ``within_mm`` 以内），返回它。

    color      : 颜色名或一组颜色；None = 任意颜色
    within_mm  : 要求距离小于这个值（毫米）。距离走地面标定/fx 那套，
                 没标定时这个条件**永远不满足**——先跑 tools/calib_floor.py。
    min_width  : 至少占画面宽度这么多（0.05 = 5%），太小的当作没看见
    seen       : 连续多少帧满足才算数（颜色检测会闪断）
    """
    colors = None
    if color is not None:
        colors = (color,) if isinstance(color, str) else tuple(color)

    t0 = time.monotonic()
    hits = 0
    while time.monotonic() - t0 < timeout:
        alive()
        snap = snapshot()
        best = None
        for b in snap["blocks"]:
            if colors is not None and b["color"] not in colors:
                continue
            if b["width"] / max(1, snap["w"]) < min_width:
                continue
            if within_mm is not None:
                d = _block_dist(b, snap)
                if d is None or d > within_mm:
                    continue
            if best is None or b["width"] > best["width"]:
                best = b
        if best is None:
            hits = 0
        else:
            hits += 1
            if hits >= seen:
                return dict(best)
        time.sleep(0.02)
    return None


def _block_dist(block: dict, snap: dict) -> float | None:
    """物料到车的距离（毫米），走 vision.distance 那套；测不了返回 None。"""
    try:
        from params import MATERIAL_WIDTH_MM
        from vision.blocks import Block
        from vision.distance import block_distance_mm

        b = Block(color=block["color"], cx=block["cx"], cy=block["cy"],
                  width=int(block["width"]), height=int(block["height"]),
                  area=int(block.get("area", 0)), fill=float(block.get("fill", 1.0)))
        d, _src = block_distance_mm(b, snap["w"], snap["h"], MATERIAL_WIDTH_MM)
        return d
    except Exception:  # noqa: BLE001
        return None


def line() -> tuple[float | None, float]:
    """相机看到黑线的 (横向偏移 -1~+1, 置信度)。没看到就是 (None, 0.0)。"""
    snap = snapshot()
    return snap["line"], snap["conf"]


def corner(direction: str | None = None, min_conf: float = 0.0) -> dict | None:
    """读取最新一帧检测到的赛道 90° 直角拐角（需要打开 ``"line"`` 视觉开关）。

    参数：
        direction：限定拐弯方向，"right"、"left" 或 None（任意方向）。
        min_conf：最低置信度门限（0~1），低于此值当作没看到。
    返回：
        dict | None：包含 ``direction / x / y / x_frac / y_frac / offset /
        angle_deg / arm_ratio / conf / dist`` 的字典，未检测到返回 None。
    """
    snap = snapshot()
    if float(snap.get("age", 0.0)) > 1.0:
        return None
    raw = snap.get("corner")
    if not raw:
        return None
    if direction is not None and raw.get("direction") != str(direction).strip().lower():
        return None
    if float(raw.get("conf", 0.0)) < float(min_conf):
        return None
    return dict(raw)


def wait_corner(direction: str | None = "right", within_mm: float | None = 220.0,
                min_y: float = 0.50, min_conf: float = 0.35,
                seen: int = 3, timeout: float = 20.0) -> dict | None:
    """等待视觉检测到指定方向的 90° 直角拐角进入触发距离，超时返回 None。

    连续 ``seen`` 个**不同视觉帧**都满足条件才触发，避免单帧抖动或同一缓存帧被
    重复计数导致误触发。距离判据优先用地面标定 ``dist <= within_mm``，未标定时
    自动退回按拐点画面纵坐标 ``y_frac >= min_y`` 判断。

    参数：
        direction：期望拐弯方向，默认 "right"；传 None 表示左右都接受。
        within_mm：触发距离上限（毫米，地面标定）；None 表示仅按 ``min_y`` 判断。
        min_y：无地面标定（或 ``within_mm=None``）时的触发纵坐标下限（0~1，越大越近）。
        min_conf：直角检测最低置信度（默认 0.35）。
        seen：连续满足条件的视觉帧数（默认 3）。
        timeout：最长等待时间（秒，默认 20.0）。
    返回：
        dict | None：触发那一帧的拐角字典，超时返回 None。
    """
    want_dir = None if direction is None else str(direction).strip().lower()
    need_hits = max(1, int(seen))
    t0 = time.monotonic()
    hits = 0
    last_seq = -1
    tick = 0

    while time.monotonic() - t0 < float(timeout):
        alive()
        tick += 1
        snap = snapshot()
        seq = int(snap.get("seq", 0))
        # 当视觉线程提供递增帧号时，只在新帧到来时推进连续命中计数，避免一帧被算多拍
        if seq > 0 and seq == last_seq:
            time.sleep(0.02)
            continue
        if seq > 0:
            last_seq = seq

        raw = snap.get("corner") if float(snap.get("age", 0.0)) <= 1.0 else None
        if (
            raw is None
            or (want_dir is not None and raw.get("direction") != want_dir)
            or float(raw.get("conf", 0.0)) < float(min_conf)
        ):
            hits = 0
            time.sleep(0.02)
            continue

        dist = raw.get("dist")
        y_frac = float(raw.get("y_frac", 0.0))
        if within_mm is not None and dist is not None:
            close_ok = float(dist) <= float(within_mm)
        else:
            close_ok = y_frac >= float(min_y)

        if close_ok:
            hits += 1
            if hits >= need_hits:
                return dict(raw)
        else:
            hits = 0
            if tick % 15 == 0:
                dir_cn = "右" if raw.get("direction") == "right" else "左"
                dist_txt = f"{float(dist):.0f}mm" if dist is not None else f"y={y_frac:.2f}"
                note(f"远端看到{dir_cn}直角（{dist_txt}），继续循迹接近")
        time.sleep(0.02)
    return None


# ---- 直角转弯流程原语（封装找直角 → 直行对轴 → 原地转弯稳线） ----------
#: CORNER_TRACK_SPEED_MM_S：逼近和出弯稳线时的下位机循迹速度（mm/s，下位机合法范围 20~400）
CORNER_TRACK_SPEED_MM_S: float = 100.0
#: CORNER_TRIGGER_DIST_MM：地面标定触发距离（mm），拐点进入车头前方该距离内即锁定
CORNER_TRIGGER_DIST_MM: float = 220.0
#: CORNER_TRIGGER_MIN_Y：无地面标定时的兜底触发行号（0 顶部 ~ 1 底部，越大越近）
CORNER_TRIGGER_MIN_Y: float = 0.52
#: CORNER_AXLE_OFFSET_MM：叉子前端（地面标定 0 点）到左右驱动轮轴心的距离（mm）
CORNER_AXLE_OFFSET_MM: float = 130.0
#: CORNER_LATENCY_COMP_MM：相机延迟（约 110ms）与减速余量补偿（mm）
CORNER_LATENCY_COMP_MM: float = 15.0
#: CORNER_FALLBACK_FORWARD_MM：无地面标定时触发后默认直行到拐点上方的距离（mm）
CORNER_FALLBACK_FORWARD_MM: float = 320.0


def seek_corner(
    direction: str = "right",
    speed_mm_s: float = CORNER_TRACK_SPEED_MM_S,
    within_mm: float | None = CORNER_TRIGGER_DIST_MM,
    min_y: float = CORNER_TRIGGER_MIN_Y,
    min_conf: float = 0.35,
    seen: int = 3,
    timeout: float = 15.0,
) -> dict:
    """低速循迹逼近并锁定赛道 90° 直角拐点（调用前需已开启 ``"line"`` 检测）。

    命名说明：``seek_corner`` 表示「循迹寻找直角拐点」，负责下发低速循迹命令并阻塞
    等待拐点进入触发距离；若超时仍未检出则自动停车并抛出 ``Aborted``。

    参数：
        direction：期望拐弯方向，``"right"``（右转）或 ``"left"``（左转）。
        speed_mm_s：逼近直角时的下位机循迹速度（mm/s），默认 ``CORNER_TRACK_SPEED_MM_S``。
        within_mm：地面标定触发距离上限（mm），``None`` 时仅按 ``min_y`` 判定。
        min_y：无地面标定时的兜底触发纵坐标下限（0~1，越大越近）。
        min_conf：直角检测最低置信度门限（0~1）。
        seen：连续满足条件的不同视觉帧数，用于防抖。
        timeout：最长等待时间（秒）。
    返回：
        dict：触发那一帧的直角拐角字典（含 ``direction / dist / y_frac / conf`` 等）。
    """
    dir_norm = str(direction).strip().lower()
    if dir_norm not in ("left", "right"):
        raise ValueError(f"direction 必须是 'left' 或 'right'，收到 {direction!r}")
    dir_label = "右侧" if dir_norm == "right" else "左侧"

    note(f"低速循迹寻找{dir_label}直角")
    track(speed_mm_s=float(speed_mm_s))
    corner_hit = wait_corner(
        direction=dir_norm,
        within_mm=within_mm,
        min_y=min_y,
        min_conf=min_conf,
        seen=seen,
        timeout=timeout,
    )
    if corner_hit is None:
        stop()
        raise Aborted(f"未检测到{dir_label}直角弯")
    return corner_hit


def advance_to_corner(
    corner_hit: dict,
    axle_offset_mm: float = CORNER_AXLE_OFFSET_MM,
    latency_comp_mm: float = CORNER_LATENCY_COMP_MM,
    fallback_mm: float = CORNER_FALLBACK_FORWARD_MM,
    v: float = 0.10,
) -> float:
    """根据拐点测距直行推进，把左右驱动轮轴心送到直角交点正上方。

    命名说明：``advance_to_corner`` 表示「推进至拐点转轴位置」；有地面标定距离时按
    ``dist + axle_offset_mm - latency_comp_mm`` 计算所需直行距离，无标定时回退为
    ``fallback_mm``，再通过编码器闭环 ``go_mm`` 完成推进。

    参数：
        corner_hit：``seek_corner`` 或 ``wait_corner`` 返回的拐角检测字典。
        axle_offset_mm：叉子前端（地面标定 0 点）到驱动轮轴心的距离（mm）。
        latency_comp_mm：视觉延迟与减速余量补偿（mm）。
        fallback_mm：``corner_hit`` 不含地面标定距离 ``dist`` 时的默认直行距离（mm）。
        v：直行对轴速度（m/s，正数）。
    返回：
        float：实际直行推进的距离（mm）。
    """
    corner_dist = corner_hit.get("dist")
    if corner_dist is not None:
        forward_mm = max(
            0.0,
            float(corner_dist) + float(axle_offset_mm) - float(latency_comp_mm),
        )
        dist_desc = f"距 {float(corner_dist):.0f}mm"
    else:
        forward_mm = max(0.0, float(fallback_mm))
        dist_desc = f"y={float(corner_hit.get('y_frac', 0.0)):.2f}"

    dir_label = "右侧" if str(corner_hit.get("direction", "")).lower() == "right" else "左侧"
    note(f"检测到{dir_label}直角（{dist_desc}），直行 {forward_mm:.0f}mm 对准转轴")
    if forward_mm >= 1.0:
        return go_mm(forward_mm, v=float(v))
    stop()
    return 0.0


def turn_corner(
    direction: str = "right",
    min_deg: float = 65.0,
    max_deg: float = 105.0,
    w: float = 0.8,
    bits: tuple[int, ...] = LINE_BITS,
    stabilize_sec: float = 1.0,
    stabilize_speed_mm_s: float = CORNER_TRACK_SPEED_MM_S,
    stop_after: bool = True,
) -> float:
    """原地转过 90° 直角并由红外抓新直道黑线，随后低速循迹稳线。

    命名说明：``turn_corner`` 表示「过直角转弯并稳线」；先调用 ``turn_until_line`` 盲转过
    ``min_deg`` 避开旧线并靠红外压新线停转，随后按 ``stabilize_speed_mm_s`` 循迹稳线
    ``stabilize_sec`` 秒，最后按 ``stop_after`` 决定是否停车。

    参数：
        direction：转向方向，``"right"``（右转）或 ``"left"``（左转）。
        min_deg：至少转过的角度（度），小于此角度忽略红外以防旧线误停。
        max_deg：最大允许转角（度），到上限兜底停转。
        w：原地转向基础角速度幅值（rad/s，正数）。
        bits：抓线所用的红外通道元组，默认 ``LINE_BITS``（正中通道）。
        stabilize_sec：抓线后低速循迹稳线的时长（秒）；``<= 0`` 表示不等待。
        stabilize_speed_mm_s：稳线阶段的下位机循迹速度（mm/s）。
        stop_after：稳线结束后是否停车（默认 True）。
    返回：
        float：原地转弯阶段实际转过的角度（度，正数）。
    """
    dir_norm = str(direction).strip().lower()
    if dir_norm not in ("left", "right"):
        raise ValueError(f"direction 必须是 'left' 或 'right'，收到 {direction!r}")
    dir_label = "右" if dir_norm == "right" else "左"

    note(f"开始 90° {dir_label}转过直角，红外抓线")
    turned_angle_deg = turn_until_line(
        direction=dir_norm,
        min_deg=min_deg,
        max_deg=max_deg,
        w=w,
        bits=bits,
        handover=True,
    )
    note(f"直角{dir_label}转完成（{turned_angle_deg:.0f}°），循迹稳线")
    if float(stabilize_sec) > 0.0:
        track(speed_mm_s=float(stabilize_speed_mm_s))
        wait(float(stabilize_sec))
    if stop_after:
        stop()
    return turned_angle_deg


def vision_track(mm: float = 150.0, offset: float = -0.2, v: float = 0.08,
                 k: float = 0.9, w_max: float = 0.55, min_conf: float = 0.25,
                 lost_time: float = 0.5, timeout: float | None = None) -> float:
    """**用摄像头看着黑线走一小段**，把线保持在 ``offset`` 这个横向位置。

    为什么需要它：红外循迹是「压在线上纠偏」，车身会左右摆一下；C 区放完
    物料往外走的那一段，黑线离放置区太近，红外一纠偏铲子就把物料带倒。
    改用摄像头看到的那条线、把它稳定保持在画面偏左的位置走 10~15cm，
    等离远了再 ``track()`` 交回红外模块。

    参数
    ----
    mm        : 走多少毫米（正数前进，负数后退）
    offset    : 线应该出现在画面的横向位置，-1 最左、+1 最右。
                你的场地要「中间偏左」就给负数（默认 -0.2）
    v         : 速度 m/s
    k         : 转向增益（线偏 0.1 时给多少角速度，默认 0.9）
    w_max     : 角速度上限 rad/s（这一段要稳，别给太大）
    min_conf  : 低于这个置信度就当没看到线
    lost_time : 丢线多久后放弃（秒）

    返回
    ----
    实际走的距离（毫米，带符号）。丢线/超时提前结束时返回值小说明没走完。
    """
    target = abs(float(mm))
    if target < 1.0:
        return 0.0
    sign = 1.0 if mm > 0 else -1.0
    speed = abs(float(v))
    if timeout is None:
        timeout = target / 1000.0 / max(0.02, speed) * 2.0 + 2.0

    enc0 = enc()
    t0 = time.monotonic()
    lost_at: float | None = None
    while True:
        alive()
        travelled = moved_mm(enc0) * sign
        if travelled >= target:
            break
        if time.monotonic() - t0 > timeout:
            note(f"视觉循迹超时：{travelled:.0f}/{target:.0f}mm")
            break

        off, conf = line()
        if off is None or conf < min_conf:
            # 丢线：先停，等一小会儿；真丢了就退出去交给人/红外
            if lost_at is None:
                lost_at = time.monotonic()
            if time.monotonic() - lost_at > lost_time:
                note("视觉循迹：丢线")
                break
            _c().go(0.0, 0.0)
            time.sleep(0.02)
            continue
        lost_at = None
        # 线在 offset 右边（off > offset）→ 要往右靠 → 右转 w<0
        err = off - float(offset)
        w = max(-w_max, min(w_max, -k * err))
        # 姿态差得多就慢一点，先摆正
        vv = speed * (1.0 - 0.6 * min(1.0, abs(err) / 0.4))
        _c().go(sign * vv, w)
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    return moved_mm(enc0)


def lanes() -> dict | None:
    """D 区双边车道线检测结果（需先在剧本或网页打开 ``enable_detection("lanes")``）。

    返回字典包含 ``left / right / center / width / confidence / rows / left_pts / right_pts``；
    未开启或当前帧未检测到双/单边线时返回 ``None``。
    其中 ``left / right / center`` 为 ``-1（最左）~ +1（最右）`` 归一化横坐标，
    ``width`` 为两线间距占画面宽度的比例（也是 ``(right - left) / 2``）。
    """
    got = snapshot().get("lanes")
    return dict(got) if isinstance(got, dict) else None


def finish_zone() -> dict | None:
    """D 区终点蓝色启停区检测结果（随 ``"lanes"`` 检测开关一起运行）。

    返回 ``{"offset", "top_y", "bottom_y", "area_frac", "width_frac", "far_dist"}``；
    未看到蓝色启停区时返回 ``None``。其中 ``offset`` 为蓝区中心相对画面中线的横向偏移
    （-1 最左 ~ +1 最右），``top_y`` 为蓝区远端上沿纵坐标比例（越大越近），
    ``far_dist`` 为远端上沿到车头标定零点的估计距离（毫米，无地面标定时为 None）。
    """
    got = snapshot().get("finish")
    return dict(got) if isinstance(got, dict) else None


def wait_lanes(
    seen: int = 3,
    min_conf: float = 0.55,
    min_width: float = 0.20,
    max_width: float = 0.78,
    require_ir_lost: bool = False,
    ir_bits: tuple[int, ...] = (0, 1, 2, 3, 4),
    min_mm: float = 0.0,
    dual_memory_sec: float = 3.0,
    timeout: float = 30.0,
) -> dict | None:
    """等**双边车道线**稳定出现（用于从下位机单线 ``track()`` 无缝切入 D 区 ``follow_lanes()``）。

    单黑线循迹时 ``detect_dual_lanes`` 不会同时出左右双边；车开到 D 区双线入口、
    左右两条平行黑线同时进画面并连续满足 ``seen`` 帧即返回最新 ``lanes()`` 字典。

    参数
    ----
    seen            : 连续多少帧看到合法双边线才算进入（默认 3 帧，防偶发误检）
    min_conf        : 最低双边置信度（默认 0.55）
    min_width       : 合理车道宽度下限（默认 0.20）
    max_width       : 合理车道宽度上限（默认 0.78）
    require_ir_lost : True = 还要等底部五路红外全部脱线（单线彻底结束）再切入；
                      False（默认）= 相机连续看到双边线就立刻返回，提前接管
    min_mm          : 至少先走过这段距离（毫米）才允许触发，防半路误触发（默认 0）
    dual_memory_sec : 开启 ``require_ir_lost`` 时，单边兜底分支要求最近这么多秒内
                      曾真正看到过合法双边线（默认 3.0s），防止在 C→D 圆弧短暂脱红外
                      时被单侧黑边误触发
    timeout         : 最长等待秒数，超时返回 None
    """
    t0 = time.monotonic()
    enc0 = enc() if float(min_mm) > 0.0 else None
    hits = 0
    seen_dual_ts: float | None = None
    while (time.monotonic() - t0) < float(timeout):
        alive()
        now = time.monotonic()
        ln = lanes()
        ok = False
        ir_off = not on_line(bits=ir_bits)
        dist_ok = enc0 is None or abs(moved_mm(enc0)) >= float(min_mm)
        if isinstance(ln, dict):
            left = ln.get("left")
            right = ln.get("right")
            w_val = ln.get("width")
            conf = float(ln.get("confidence") or 0.0)
            is_dual = (
                left is not None
                and right is not None
                and w_val is not None
                and conf >= float(min_conf)
                and float(min_width) <= float(w_val) <= float(max_width)
            )
            if is_dual:
                seen_dual_ts = now
                ok = True
            elif (
                require_ir_lost
                and ir_off
                and seen_dual_ts is not None
                and (now - seen_dual_ts) <= float(dual_memory_sec)
                and conf >= float(min_conf)
                and (left is not None or right is not None)
            ):
                # 刚看到过合法双边线，脚下单黑线彻底结束（五路全脱线）且前方仍见入口边线：
                # 即使入口前几帧因太宽短暂报单边，也立刻切入 follow_lanes，防止下位机寻线乱转。
                ok = True
        if ok and require_ir_lost and not ir_off:
            ok = False
        if ok and not dist_ok:
            ok = False
        if ok:
            hits += 1
            if hits >= int(seen):
                return ln
        else:
            hits = 0
        time.sleep(0.02)
    return None


def _lane_far_x(pts, frame_w: int) -> float | None:
    """取一条边线点列最靠上方（远处前瞻）25% 点的中位归一化横坐标。"""
    if not pts or len(pts) < 4 or frame_w <= 0:
        return None
    n = max(1, len(pts) // 4)
    xs = sorted(float(pt[0]) for pt in pts[:n])
    med_x = xs[len(xs) // 2]
    half = frame_w * 0.5
    return max(-1.2, min(1.2, (med_x - half) / half))


def follow_lanes(
    mm: float | None = None,
    sec: float | None = None,
    v: float = 0.09,
    target: float = 0.0,
    k: float = 1.8,
    lookahead: float = 0.25,
    w_max: float = 0.65,
    min_conf: float = 0.25,
    default_width: float = 0.68,
    lost_time: float = 0.8,
    timeout: float | None = None,
    until_ir: bool = False,
    ir_bits: tuple[int, ...] = LINE_BITS,
    min_mm: float = 0.0,
    stop_on_finish: bool = False,
    then_track: bool = False,
) -> float:
    """**D 区双边车道线视觉循迹**（需先 ``enable_detection("lanes")``）。

    工作原理：
    * 双边都在时：用 ``center = (left + right) / 2`` 保持车身居中，并结合边线上端
      前瞻点（``lookahead``）提前压入弯道，弯越急自动减速；同时持续更新车道宽度记忆；
    * 陡弯里单侧黑线短暂出画面时：用「记忆宽度 + 另一侧黑线」推算虚拟中心
      （``left + width`` 或 ``right - width``），不丢弯、不画龙；
    * 两侧都丢失超过 ``lost_time`` 自动停车退出。

    结束条件（可组合，满足任一即停）：
    * ``mm``       : 走够指定距离（毫米，编码器闭环）
    * ``sec``      : 跑够指定时长（秒）
    * ``until_ir`` : 至少走过 ``min_mm`` 后，红外（``ir_bits``）压到黑线就停
    * 全都不给时   : 一直沿双线走到丢线（``lost_time``）或 ``timeout``（默认 30s）

    参数
    ----
    v             : 巡航前进速度 m/s（建议 D 区陡弯 0.08~0.12）
    target        : 期望车道中心落在画面的横向位置（默认 0.0 正中）
    k             : 偏差 → 角速度增益（正误差=车道中心在右 → 右转 w < 0）
    lookahead     : 远处前瞻权重（0~0.7，默认 0.35；陡弯越大越提前转）
    w_max         : 角速度上限 rad/s（默认 0.75）
    min_conf      : 置信度低于此值当作当前帧无效
    default_width : 尚未同时看到双边时的初始半宽估计（默认 0.55）
    lost_time     : 连续丢线超过多少秒退出（默认 0.8s）
    then_track    : 结束后是否自动调 ``track()`` 交回下位机红外循迹（默认 False）

    返回
    ----
    实际走的距离（毫米，带符号）。
    """
    sign = -1.0 if (mm is not None and mm < 0) else 1.0
    target_mm = abs(float(mm)) if mm is not None else None
    target_sec = float(sec) if sec is not None else None
    speed = max(0.02, abs(float(v)))
    look = max(0.0, min(0.7, float(lookahead)))
    if timeout is None:
        if target_mm is not None:
            timeout = target_mm / 1000.0 / speed * 3.0 + 4.0
        elif target_sec is not None:
            timeout = target_sec + 2.0
        else:
            timeout = 30.0

    enc0 = enc()
    t0 = time.monotonic()
    lost_at: float | None = None
    lane_w = max(0.15, min(0.85, float(default_width)))
    far_w = lane_w * 0.75
    err_filt: float | None = None
    finish_hits = 0

    while True:
        alive()
        now = time.monotonic()
        moved = moved_mm(enc0) * sign
        if target_mm is not None and moved >= target_mm:
            break
        if target_sec is not None and (now - t0) >= target_sec:
            break
        if until_ir and moved >= float(min_mm) and on_line(bits=ir_bits):
            note(f"双线循迹：红外压线结束（{moved:.0f}mm）")
            break
        if (now - t0) > float(timeout):
            note(f"双线循迹超时（走了 {moved:.0f}mm）")
            break

        snap = snapshot()
        if stop_on_finish and moved >= max(400.0, float(min_mm)):
            fz = snap.get("finish")
            if (
                isinstance(fz, dict)
                and float(fz.get("area_frac") or 0.0) >= 0.12
                and float(fz.get("bottom_y") or 0.0) >= 0.50
            ):
                finish_hits += 1
                if finish_hits >= 2:
                    note(f"双线循迹：蓝色启停区进入近端（走了 {moved:.0f}mm），切换蓝区归位")
                    break
            else:
                finish_hits = 0
        ln = snap.get("lanes")
        fw = int(snap.get("w") or _frame_w())
        valid = False
        near_c = 0.0
        far_c = 0.0

        if isinstance(ln, dict):
            conf = float(ln.get("confidence") or 0.0)
            left = ln.get("left")
            right = ln.get("right")
            if conf >= min_conf and (left is not None or right is not None):
                valid = True
                lpts = ln.get("left_pts") or ()
                rpts = ln.get("right_pts") or ()
                fl = _lane_far_x(lpts, fw)
                fr = _lane_far_x(rpts, fw)

                upper_la = ln.get("lookahead")
                if left is not None and right is not None:
                    lf, rf = float(left), float(right)
                    near_c = float(ln["center"]) if ln.get("center") is not None else 0.5 * (lf + rf)
                    cur_w = float(ln["width"]) if ln.get("width") is not None else 0.5 * (rf - lf)
                    if 0.15 <= cur_w <= 0.85:
                        lane_w = 0.25 * cur_w + 0.75 * lane_w
                    if upper_la is not None:
                        far_c = float(upper_la)
                    elif fl is not None and fr is not None:
                        far_c = 0.5 * (fl + fr)
                        cur_fw = 0.5 * (fr - fl)
                        if 0.08 <= cur_fw <= 0.85:
                            far_w = 0.25 * cur_fw + 0.75 * far_w
                    else:
                        far_c = near_c
                elif left is not None:
                    near_c = float(left) + lane_w
                    if upper_la is not None:
                        far_c = float(upper_la)
                    else:
                        far_c = (fl + far_w) if fl is not None else near_c
                else:
                    near_c = float(right) - lane_w
                    if upper_la is not None:
                        far_c = float(upper_la)
                    else:
                        far_c = (fr - far_w) if fr is not None else near_c

        if not valid:
            err_filt = None
            _c().go(0.0, 0.0)
            if lost_at is None:
                lost_at = now
            elif (now - lost_at) > float(lost_time):
                note(f"双线循迹：丢线结束（走了 {moved:.0f}mm）")
                break
            time.sleep(0.02)
            continue

        lost_at = None
        near_err = max(-1.2, min(1.2, near_c - float(target)))
        far_err = max(-1.2, min(1.2, far_c - float(target)))
        # 近处居中为主 + 适度中距前瞻（lookahead 直接决定远近权重，不做暗中倍增）：
        # 避免高延迟下过冲画龙，参数 k / lookahead 调起来所见即所得。
        raw_err = (1.0 - look) * near_err + look * far_err
        err = raw_err if err_filt is None else (0.65 * raw_err + 0.35 * err_filt)
        err_filt = err

        w_cmd = max(-float(w_max), min(float(w_max), -float(k) * err))
        vv = speed * (1.0 - 0.55 * min(1.0, abs(err) / 0.35))
        vv = max(min(speed, 0.05), vv)
        _c().go(sign * vv, w_cmd)
        time.sleep(0.02)

    _c().go(0.0, 0.0)
    if then_track:
        track()
    return moved_mm(enc0)


def enter_finish_zone(
    v: float = 0.09,
    k: float = 1.6,
    w_max: float = 0.55,
    stop_top_y: float = 0.72,
    extra_mm: float = 120.0,
    seek_mm: float = 220.0,
    max_mm: float = 650.0,
    timeout: float = 12.0,
) -> float:
    """**视觉瞄准蓝色启停区归位**（D 区双线结束后调用，需保持 ``"lanes"`` 开启）。

    为什么不能只盲走直行：D 区双黑线宽 350mm 且右线末端外撇，而蓝色启停区仅
    300×300mm 并贴齐左侧边界——沿双线正中走到黑线消失时，蓝区中心在画面偏左、
    且铲子刚摸到蓝区前边沿。这里分两段完成精准入框：

    1. **视觉对中推进**：实时锁定蓝色启停区质心 ``offset`` 纠偏，边往蓝区中心开边
       观察蓝区远端上沿 ``top_y``；若刚退出双线时还没看到蓝区，先直行最多 ``seek_mm``
       等蓝区进画面；当远端上沿下移到 ``stop_top_y``（约距铲子 125mm）或蓝区从画面
       底边滑出车底时结束本段；
    2. **定距落座**：此时车头已正对蓝区中心且距蓝区远边约 125mm，再直行 ``nudge``
       （优先按地面标定 ``far_dist - 15mm``，否则用 ``extra_mm``）让整车稳稳停在
       300×300mm 蓝框内部。

    返回：
        float：本函数总共前进的距离（毫米）。
    """
    speed = max(0.05, abs(float(v)))
    enc0 = enc()
    t0 = time.monotonic()
    seen = False
    lost_at: float | None = None
    last_top_y = 0.0
    last_far_dist: float | None = None
    off_filt: float | None = None
    stop_hits = 0

    note("D 区：视觉瞄准蓝色启停区入框")
    while True:
        alive()
        now = time.monotonic()
        moved = moved_mm(enc0)
        if moved >= float(max_mm):
            note(f"D 区入框：达到上限距离 {moved:.0f}mm，停车")
            break
        if (now - t0) > float(timeout):
            note(f"D 区入框超时（走了 {moved:.0f}mm）")
            break

        fz = finish_zone()
        if fz is None:
            if not seen:
                if moved >= float(seek_mm):
                    note(f"D 区入框：未见蓝区，走满 {moved:.0f}mm 停止")
                    break
                _c().go(speed, 0.0)
                time.sleep(0.02)
                continue
            # 曾看到蓝区且远边已经压到中下部，说明车身已压上蓝区，蓝区滑入车底
            if last_top_y >= 0.45:
                if lost_at is None:
                    lost_at = now
                if (now - lost_at) >= 0.25:
                    note(f"D 区入框：蓝区已入车底（走了 {moved:.0f}mm）")
                    break
                _c().go(speed * 0.7, 0.0)
            else:
                _c().go(0.0, 0.0)
                if lost_at is None:
                    lost_at = now
                if (now - lost_at) >= 0.6:
                    note("D 区入框：丢失蓝区，停车")
                    break
            time.sleep(0.02)
            continue

        seen = True
        lost_at = None
        off = float(fz["offset"])
        top_y = float(fz["top_y"])
        last_top_y = max(last_top_y, top_y)
        if fz.get("far_dist") is not None:
            last_far_dist = float(fz["far_dist"])

        if top_y >= float(stop_top_y):
            stop_hits += 1
            if stop_hits >= 2:
                note(f"D 区入框：远边到位 top_y={top_y:.2f}（走了 {moved:.0f}mm）")
                break
        else:
            stop_hits = 0

        off_filt = off if off_filt is None else (0.6 * off + 0.4 * off_filt)
        w_cmd = max(-float(w_max), min(float(w_max), -float(k) * off_filt))
        vv = speed * (1.0 - 0.55 * min(1.0, abs(off_filt) / 0.45))
        vv = max(min(speed, 0.05), vv)
        _c().go(vv, w_cmd)
        time.sleep(0.02)

    _c().go(0.0, 0.0)

    # 第二段：根据远边余量补最后一段直行，把整车坐进 300x300mm 蓝框内部
    moved_now = moved_mm(enc0)
    if seen and moved_now < float(max_mm):
        if last_far_dist is not None and last_top_y >= 0.50:
            # 远边前留 ~15mm 余量，避免车头冲出蓝框外沿
            nudge = max(0.0, min(200.0, last_far_dist - 15.0))
        else:
            nudge = max(0.0, float(extra_mm))
        nudge = min(nudge, max(0.0, float(max_mm) - moved_now))
        if nudge >= 10.0:
            note(f"D 区入框：对中完成，补直行 {nudge:.0f}mm 停稳")
            go_mm(nudge, v=min(speed, 0.08))

    stop()
    return moved_mm(enc0)


def ir() -> int:
    """下位机五路红外的位图：bit0 最左，1 = 那一路压到黑线。"""
    return _c().line_mask()


def ir_bits() -> list[bool]:
    """五路红外从左到右，True = 压到黑线。调试脚本时打出来看最直观。"""
    mask = ir()
    return [bool(mask & (1 << i)) for i in range(5)]


def on_line(bits: tuple[int, ...] = LINE_BITS, need_all: bool = False) -> bool:
    """循迹模块此刻是否「找到线」——默认**只认最中间那一路**（bit2）。

    边上两路（bit0/bit4）贴着车头两侧，车一斜着扫过黑线就单独亮，蹭到别处
    的黑边也亮；中间两路（bit1/bit3）在车还明显斜着的时候就能压上。只有正中
    那一路压线，才说明车头基本正对黑线，这时把方向交出去才稳。

    bits     : 参与判断的通道，默认只要最中间 (2,)
    need_all : True = 这几路**都**要压线才算；默认 False = 任一路压线就算
    """
    mask = ir()
    if need_all:
        return all(mask & (1 << i) for i in bits)
    return any(mask & (1 << i) for i in bits)


def vision_age() -> float:
    """最新视觉帧有多旧（秒）。>0.5 说明相机卡了/没开。"""
    return float(snapshot()["age"])


def dist_of(block: dict) -> float | None:
    """一个物料离车多远（毫米）。

    走 ``vision.distance`` 那套：地面标定优先，其次是相机内参 + 宽度，
    都没标就返回 None。剧本里可以用它做「开到位再转」这类判断。
    """
    snap = snapshot()
    try:
        from params import MATERIAL_WIDTH_MM
        from vision.distance import block_distance_mm
        from vision.blocks import Block

        b = Block(
            color=block["color"],
            cx=block["cx"],
            cy=block["cy"],
            width=int(block["width"]),
            height=int(block["height"]),
            area=int(block.get("area", 0)),
            fill=float(block.get("fill", 1.0)),
        )
        d, _src = block_distance_mm(b, snap["w"], snap["h"], MATERIAL_WIDTH_MM)
        return d
    except Exception:  # noqa: BLE001 - 没标定/没相机就是测不了，别让剧本挂
        return None


def dist_of_ring(ring: dict | None = None) -> float | None:
    """圆环到车的距离（毫米，**环的近边**）。不传就从快照里挑画面中间那个。

    用的是地面标定（和物料底边同一张映射表）；没标定就返回 None。
    想按「已知印刷直径」测，用 ``vision.distance.ring_size_distance_mm``。
    """
    snap = snapshot()
    if ring is None:
        cand = snap.get("rings") or []
        if not cand:
            return None
        ring = min(cand, key=lambda r: abs(r["offset"]))
    return ring.get("dist")


def offset_of(block: dict) -> float:
    """物料相对画面中线的横向偏移，-1 最左、+1 最右。"""
    return float(block["offset"])


def width_frac_of(block: dict) -> float:
    """物料宽度占画面宽度的比例（A 区判断远近就用它）。"""
    snap = snapshot()
    return block["width"] / max(1, snap["w"])


# ==========================================================================
#  小工具
# ==========================================================================


def turn_to(deg: float, w: float = 0.9, timeout: float | None = None) -> float:
    """转到「相对当前」的某个角度（正数左转、负数右转）。"""
    return turn_left(deg, w, timeout) if deg >= 0 else turn_right(-deg, w, timeout)


def sleep_check(sec: float, step: float = 0.02) -> None:
    """和 wait 一样，但用 step 控制轮询间隔。"""
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        alive()
        time.sleep(step)


__all__ = [
    "Stopped", "Aborted", "alive", "note", "log",
    "go", "stop", "track", "wait", "follow_for", "follow_vision",
    "enc", "moved_mm", "go_mm", "follow_vision", "turned_deg",
    "yaw_deg", "yaw_age", "yaw_ready", "reset_yaw", "turn_sensor", "turn_left", "turn_right", "turn_until_line", "turn_to", "push_arc",
    "arc_back", "arc_back_until_line", "approach_until", "lift_ready", "lift_to", "lift_wait",
    "snapshot", "blocks", "find_block", "wait_block", "rings", "line", "lanes", "finish_zone", "wait_lanes", "follow_lanes", "enter_finish_zone", "corner", "wait_corner",
    "CORNER_TRACK_SPEED_MM_S", "CORNER_TRIGGER_DIST_MM", "CORNER_TRIGGER_MIN_Y",
    "CORNER_AXLE_OFFSET_MM", "CORNER_LATENCY_COMP_MM", "CORNER_FALLBACK_FORWARD_MM",
    "seek_corner", "advance_to_corner", "turn_corner", "vision_track",
    "ir", "ir_bits", "on_line", "LINE_BITS", "vision_age",
    "tags", "find_tag", "wait_tag", "tag_distance_mm", "qr", "wait_qr",
    "wait_material", "align_tag", "align_material", "align_ring", "align_three", "AlignResult",
    "dist_of", "dist_of_ring", "offset_of", "width_frac_of", "sleep_check",
]

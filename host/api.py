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

# ==========================================================================
#  异常
# ==========================================================================


class Stopped(Exception):
    """剧本被打断（摇杆接管 / 急停 / 网页停止）。

    剧本里**不用捕获**：跑剧本的线程会接住它，然后停车、退出。
    """


class Aborted(Exception):
    """剧本脚本自己中止（参数不对之类），和 Stopped 分开只是为了让页面显示。"

    """


# ==========================================================================
#  绑定：teleop 启动时把「车」注入进来
# ==========================================================================

#: 由 teleop 注入的控制器，提供 go/track/halt/snapshot 等。没注入时不能跑剧本。
_ctl = None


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


def _spin(deg: float, w: float, timeout: float, sign: float) -> float:
    """原地转 ``deg`` 度（sign=+1 左转、-1 右转），返回实际转角。

    快到位时按剩余角度减速，避免冲过头；``timeout`` 是兜底，防编码器没反馈
    时死等。
    """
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


def push_arc(deg: float = 100.0, v: float = 0.20, w: float = 0.9, sign: float = 1.0,
             timeout: float | None = None) -> float:
    """边前进边转（圆弧），转到 ``deg`` 度停。推方块用这个。

    **不能原地转**：原地转时叉子原地扫过方块，方块跟着转但没有横向位移，
    推不走。必须带前进速度，叉子斜着切过去才行。sign=+1 左转（把东西往右推）。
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


# ---- 对准 ------------------------------------------------------------


def _steer(offset: float, gain: float, limit: float) -> float:
    """横向偏移 → 角速度。offset>0 目标在右 → 右转 w<0。"""
    return max(-limit, min(limit, -gain * offset))


def approach_until(color: str, width_frac: float, v: float = 0.18, k: float = 0.9,
                   timeout: float | None = None) -> bool:
    """边走边瞄，直到目标颜色宽度占画面 ``width_frac`` 或看不见了。

    返回 True 表示宽度到了（贴上了），False 表示中途丢了目标/超时。
    """
    t0 = time.monotonic()
    limit = float(timeout if timeout is not None else 10.0)
    while True:
        alive()
        snap = _c().snapshot()
        block = _find_color(snap, color)
        if block is None:
            _c().go(0.0, 0.0)
            return False
        if block["width"] / max(1, snap["w"]) >= width_frac:
            _c().go(0.0, 0.0)
            return True
        if time.monotonic() - t0 > limit:
            _c().go(0.0, 0.0)
            return False
        _c().go(v, _steer(block["offset"], k, 1.2))
        time.sleep(0.02)


# ---- 升降 ------------------------------------------------------------


def lift_to(mm: float) -> None:
    """抬到指定高度（毫米）。立刻返回，等不等得到看 lift_wait。"""
    alive()
    _c().lift_to(int(mm))


def lift_wait(timeout: float = 4.0) -> bool:
    """等升降到位（state==3）或超时。返回是否到位。"""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        alive()
        if _c().lift_state() == 3:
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


def find_block(*colors: str, min_width: float = 0.0) -> dict | None:
    """挑一个符合条件的物料（最宽/最近的那个）。没给颜色就当任意颜色。"""
    snap = snapshot()
    want = set(colors) if colors else None
    cand = [b for b in snap["blocks"]
            if (want is None or b["color"] in want)
            and b["width"] / max(1, snap["w"]) >= min_width]
    if not cand:
        return None
    return max(cand, key=lambda b: b["width"])


def wait_block(*colors: str, min_width: float = 0.0, seen: int = 1,
               timeout: float = 20.0) -> dict | None:
    """等画面里出现符合条件的物料，返回它；超时返回 None。

    ``seen`` 表示连续看到多少拍才算数（颜色检测会闪断，单拍容易被误检带走）。
    """
    t0 = time.monotonic()
    hits = 0
    last = None
    while time.monotonic() - t0 < timeout:
        alive()
        block = find_block(*colors, min_width=min_width)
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


def line() -> tuple[float | None, float]:
    """相机看到黑线的 (横向偏移 -1~+1, 置信度)。没看到就是 (None, 0.0)。"""
    snap = snapshot()
    return snap["line"], snap["conf"]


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
    "go", "stop", "track", "wait", "follow_for",
    "enc", "turned_deg", "turn_left", "turn_right", "turn_to", "push_arc", "arc_back",
    "approach_until", "lift_to", "lift_wait",
    "snapshot", "blocks", "find_block", "wait_block", "rings", "line", "vision_age",
    "dist_of", "offset_of", "width_frac_of", "sleep_check",
]

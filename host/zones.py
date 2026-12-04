"""比赛五个区各自的任务逻辑。

为什么和遥控分开
    实验室是一区一区试的：把车放到 A 区入口，网页上点「A 区 启动」，
    跑完自己停。所以每个区都是一个独立的状态机，输入一帧感知结果，
    输出一拍速度指令，不碰串口也不碰 HTTP。

统一约定（和 line_follow.py 一致，改之前先看这里）
    w > 0  逆时针，车往左转
    w < 0  顺时针，车往右转
    横向偏移 offset > 0  目标在画面右侧 → 要右转 → w = -k * offset
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from line_follow import LineFollower

# ---------------------------------------------------------------- 数据结构


@dataclass
class Ctx:
    """一帧的感知结果，由 webui 每拍填好递给 Zone.step。"""

    dt: float
    t: float  # 进入本区后经过的秒数
    ir: int  # 五路红外位掩码
    line: float | None  # 视觉横向偏移 -1..1，None 表示没看到线
    conf: float  # 视觉置信度 0..1
    blocks: list = field(default_factory=list)  # vision.blocks.Block
    rings: list = field(default_factory=list)  # vision.rings.Ring
    lift: object | None = None  # protocol.LiftState
    task: object | None = None  # fsm.Task
    frame_w: int = 640
    frame_h: int = 480
    #: 左右轮编码器累计计数，来自 FB_STATE。转弯角度靠它积分，不用定时。
    enc_l: int = 0
    enc_r: int = 0


@dataclass
class Cmd:
    """一拍的控制指令。

    mode 决定这一拍由谁开车：

        "track"   交给下位机的循迹模块（MODE_LINE_FOLLOW），v/w 不看。
                  实车上五路红外循迹跑得很好，纯跟踪段一律走这条。
        "manual"  上位机接管（MODE_MANUAL），按 v/w 走。A 区推块、B/C 区
                  对准这类动作必须自己算，循迹模块帮不上忙。
        "stop"    停车（MODE_IDLE）。
    """

    v: float = 0.0
    w: float = 0.0
    done: bool = False
    note: str = ""
    mode: str = "manual"


@dataclass
class ZoneParams:
    """所有区的可调参数。上赛道就调这一坨，代码不用动。"""

    # ---- A 区：推方块 ----
    a_trigger: float = 0.62  # 方块下沿超过画面高度的这个比例，作为「够近」的辅助判据
    a_contact: float = 0.80  # 再近到这个比例，认为铲子已经顶上
    #: 方块**宽度**占画面宽度的比例。相机是俯视的，纵向位置在很远处就已经
    #: 够了，拿它当距离判据会让车在 2 米外就开始转向。宽度随距离变化明显得多：
    #: 100mm 方块在 0.5m 处约占 17%，2m 处只有 4%。
    a_min_width: float = 0.10  # 小于这个宽度就当没看见，继续循迹
    a_contact_width: float = 0.30  # 宽到这个程度才认为铲子已经贴上
    a_approach_v: float = 0.18
    a_align_k: float = 0.9  # 对准方块时的转向增益
    a_push_v: float = 0.10
    a_push_w: float = 0.45  # 推的时候的角速度 rad/s。和 v 一起走圆弧，不能原地转
    #: 圆弧要转过的角度（度）。用编码器积分闭环，不用时间——同样的时间
    #: 电量不同转过的角度差很多。
    a_push_deg: float = 120.0
    #: 兜底：这么久还没转够就停（编码器没反馈/打滑时别卡死）
    a_push_time_max: float = 5.0
    #: 回正时的前进速度。**不能太小**：0.08 时轮子克服不了底盘死区，几乎
    #: 不往前走，而转向照转，看起来就是原地打转。和推块保持同一量级。
    a_return_v: float = 0.16
    a_settle: float = 0.35  # 回正后要稳定这么久才算回到线上
    a_cooldown: float = 1.2  # 推完这段时间内不认新方块，防止反复触发

    # ---- B/C 区共用：左转正对托盘 ----
    #: 原地左转的角速度上限（rad/s）和**目标角度（度）**。
    #: 角度用编码器积分算，不用定时：定时得随电量、地面、负载变，编码器不用。
    #: 精度只取决于 TICKS_PER_METER 和 WHEEL_BASE 标得准不准（bringup.py）。
    turn_w: float = 0.9
    turn_deg: float = 90.0
    #: 兜底：这么久还没转到位就强制结束（编码器没反馈/打滑/参数错时别卡死）。
    turn_time_max: float = 6.0

    # ---- B 区：抓取 ----
    b_seek_v: float = 0.12
    #: 物料宽度占画面宽度的比例。**B 区和 A 区不一样**：A 区方块在正前方，
    #: 宽度随距离明显变化；B 区物料偏在侧边（实测 offset 约 -0.73），车开过去
    #: 它只是往边上滑，宽度一直停在 5~8%，靠它判断远近完全不可用。
    #: 这里只当作「看清楚了吗」的门槛，真正的时机是「看见就转」。
    b_min_width: float = 0.02
    #: 单点测距标定（**兜底**）：把物料放在离车 **b_ref_mm** 的地方，看它在
    #: 画面里宽 **b_ref_px** 像素，填这两个数。之后任意宽度都能反算距离：
    #:     Z = b_ref_mm × b_ref_px / 当前像素宽
    #: 和相机内参是同一个公式，只是把 fx 和实际尺寸折进了一个常数。
    #: **有 params.CALIB_FILE 时不用它**——标定出来的 fx 换分辨率、换物料
    #: 都还能用，这个常数不能。这里只是没标定时的退路，一把尺子就够。
    b_ref_mm: float = 400.0
    b_ref_px: float = 90.0
    #: 距离多近开始左转（毫米）。想更晚转就调小。
    b_turn_dist_mm: float = 400.0
    #: 连续这么多拍都看到才转。颜色检测会闪断（实测有几秒完全检不到），
    #: 单帧触发会被误检带走。
    b_seen_ticks: int = 5
    b_contact_width: float = 0.075  # 宽到这个程度才算进到位（实测最近约 8%）
    b_align_tol: float = 0.03  # 目标横向偏移小于这个才算对准
    b_align_k: float = 0.6  # 对准增益。比 A 区低，进叉要稳
    b_grab_v: float = 0.06  # 进叉速度。必须慢，快了会把物料顶倒
    b_grab_time: float = 1.8  # 顶着往前开多久
    b_lift_mm: int = 40  # 抓起后抬到的高度
    #: 已经贴得很近却没对准时，先退回来重新对。在 5cm 距离上一边蠕行一边
    #: 转向，车身一转横向就扫过去，很容易把物料蹭倒——退开重新对才安全。
    b_backoff_v: float = 0.08
    b_backoff_time: float = 1.2  # 0.08 × 1.2 ≈ 96mm，足够退出接触
    #: 最多退几次。退完还对不上就别死循环了，按现状硬进（总比卡到超时强）。
    b_backoff_max: int = 3

    # ---- C 区：放置 ----
    c_align_tol: float = 0.06
    c_lower_mm: int = 0  # 放置时降到的高度
    c_reverse_v: float = 0.10
    c_place_time: float = 1.0  # 倒车多久把物料留下

    # ---- D 区：陡弯 ----
    #: D 区的循迹速度（m/s），比直道慢。会通过 CMD_LF_SPEED 下发给循迹模块。
    d_v_cruise: float = 0.10

    # ---- 通用 ----
    max_time: float = 45.0  # 单区最长运行时间，到点强制结束


# ---------------------------------------------------------------- 基类


class Zone:
    """所有区的基类。子类只需要实现 step()。"""

    name = "zone"
    title = "未知区域"

    def __init__(self, follower: LineFollower, params: ZoneParams | None = None) -> None:
        self.follower = follower
        self.p = params or ZoneParams()
        self.phase = "init"
        self.note = ""
        self.done = False
        self._phase_t = 0.0
        self._count = 0
        #: 本区希望的循迹前进速度（mm/s），None 表示沿用全局默认。
        self.track_speed: float | None = None
        self._enc0: tuple[int, int] | None = None

    # -- 工具 ----------------------------------------------------------
    def _set_phase(self, phase: str) -> None:
        self.phase = phase
        self._phase_t = 0.0
        self._enc0 = None  # 换相位就重新记编码器起点

    def _track(self, ctx: Ctx):
        return self.follower.update(ctx.ir, ctx.line, ctx.dt, ctx.conf)

    @staticmethod
    def _steer(offset: float, gain: float, limit: float) -> float:
        """把横向偏移变成角速度。offset>0（目标在右）→ 右转 → w<0。"""
        w = -gain * offset
        return max(-limit, min(limit, w))

    def _elapsed(self) -> float:
        return self._phase_t

    def step(self, ctx: Ctx) -> Cmd:
        raise NotImplementedError

    # -- 公共的超时兜底 ------------------------------------------------
    def _finish_if_timeout(self, ctx: Ctx) -> Cmd | None:
        if ctx.t > self.p.max_time:
            self.note = f"{self.title}超时 {self.p.max_time:.0f}s，结束"
            return Cmd(0.0, 0.0, done=True, note=self.note, mode="stop")
        return None

    # -- B/C 区共用：原地左转正对托盘 ------------------------------------
    def _enc_deg(self, ctx: Ctx) -> float:
        """本相位开始以来，编码器积分出来的车体转角（度，左转为正）。

        乘 params.TURN_GAIN 修正：TICKS_PER_METER / WHEEL_BASE 没实测时，
        公式算出来的角度和真实转角差得很远（实测命令 100° 只转了 60° 左右）。
        """
        from params import TICKS_PER_METER, TURN_GAIN, WHEEL_BASE

        if self._enc0 is None:
            self._enc0 = (ctx.enc_l, ctx.enc_r)
        dr = ctx.enc_r - self._enc0[1]
        dl = ctx.enc_l - self._enc0[0]
        raw = math.degrees(((dr - dl) / max(1.0, TICKS_PER_METER * WHEEL_BASE)))
        return raw * TURN_GAIN

    def _phase_turn(self, ctx: Ctx) -> Cmd:
        """原地左转，角度由编码器积分算出来。

        差速车原地转时，左右轮走反方向，转过的角度就是

            Δθ = (Δenc_r − Δenc_l) / (TICKS_PER_METER × WHEEL_BASE)

        比定时准得多：定时会随电量、地面摩擦、负载漂，编码器不会。代价是
        依赖 TICKS_PER_METER / WHEEL_BASE 标得准（tools/bringup.py）。

        为什么必须转：沿黑线走的时候三个位置排成一列在左边，不转就永远
        只有一个位置能对上叉子。转 90 度之后三个位置横着排开，正好对上
        叉子上三个 150mm 的缺口——「对准一个就都对准了」。
        """
        from params import TICKS_PER_METER, WHEEL_BASE

        if self._enc0 is None:
            self._enc0 = (ctx.enc_l, ctx.enc_r)

        dr = ctx.enc_r - self._enc0[1]
        dl = ctx.enc_l - self._enc0[0]
        denom = max(1.0, TICKS_PER_METER * WHEEL_BASE)
        turned_deg = math.degrees((dr - dl) / denom)

        self.note = f"左转 {turned_deg:+.0f}° / {self.p.turn_deg:.0f}°"
        if turned_deg >= self.p.turn_deg or self._phase_t >= self.p.turn_time_max:
            self._set_phase("align")
            return Cmd(0.0, 0.0, note=f"转过 {turned_deg:.0f}°，开始对准")

        # 剩余角度越大转越快，快到目标时减速，避免冲过头
        remain_rad = math.radians(self.p.turn_deg - turned_deg)
        w = min(self.p.turn_w, max(0.35, remain_rad / 0.25))
        return Cmd(0.0, w, note=self.note)


# ---------------------------------------------------------------- 基础任务


class ZoneLine(Zone):
    """基础任务：直线 + 圆弧 + 直角，纯循迹。"""

    name = "line"
    title = "基础"

    def __init__(self, follower, params=None, duration: float = 20.0) -> None:
        super().__init__(follower, params)
        self.duration = duration

    def step(self, ctx: Ctx) -> Cmd:
        if (timeout := self._finish_if_timeout(ctx)) is not None:
            return timeout
        self._phase_t += ctx.dt
        self.phase = "track"
        self.note = f"循迹模块开环行驶 {ctx.t:.1f}s"
        if ctx.t >= self.duration:
            return Cmd(0.0, 0.0, done=True, note="基础段跑完", mode="stop")
        return Cmd(mode="track", note=self.note)


# ---------------------------------------------------------------- A 区


class ZoneA(Zone):
    """A 区：把两个方块按规则推离赛道。

    规则手册 v2.4 第 157 行：红块推到右侧、黄块推到左侧（行进方向的左右）。
    几何上「把物块推到右边」要**往左转**——车头左转，物块相对车就跑到右边。
    所以转向符号 = +1（左转）对应推到右边。

    推出 100mm 的方块不需要推到载物台边缘：赛道是 18mm 的黑线，
    方块横着挪 60~100mm 就离线了，所以转 30°~40° 足够。
    """

    name = "a"
    title = "A 区"

    #: 规则规定的推移方向：红推右、黄推左。
    PUSH_TO = {"red": "right", "yellow": "left"}
    #: 推到右边要左转（w>0），推到左边要右转（w<0）。
    TURN_SIGN = {"right": +1.0, "left": -1.0}

    def __init__(self, follower, params=None) -> None:
        super().__init__(follower, params)
        self.pushed = 0
        self._cooldown = 0.0
        self._settle = 0.0
        self._target_color = ""
        self._turn = 0.0

    def step(self, ctx: Ctx) -> Cmd:
        if (timeout := self._finish_if_timeout(ctx)) is not None:
            return timeout

        self._phase_t += ctx.dt
        self._cooldown = max(0.0, self._cooldown - ctx.dt)

        if self.phase == "init":
            self._set_phase("track")

        if self.phase == "track":
            return self._phase_track(ctx)
        if self.phase == "approach":
            return self._phase_approach(ctx)
        if self.phase == "push":
            return self._phase_push(ctx)
        if self.phase == "recover":
            return self._phase_recover(ctx)

        return Cmd(0.0, 0.0, note=f"未知相位 {self.phase}")

    # -- 各相位 --------------------------------------------------------
    def _phase_track(self, ctx: Ctx) -> Cmd:
        self.note = f"循迹模块行驶 已推 {self.pushed}/2"
        if self.pushed >= 2:
            return Cmd(0.0, 0.0, done=True, note="两个方块都推完", mode="stop")
        if self._cooldown > 0.0:
            return Cmd(mode="track", note=self.note)

        block = self._pick_block(ctx)
        if block is not None:
            self._target_color = block.color
            self._turn = self.TURN_SIGN[self.PUSH_TO[block.color]]
            self._set_phase("approach")
            self.note = f"发现{self.PUSH_TO[block.color]}推块"
            return Cmd(mode="manual", note=self.note)
        return Cmd(mode="track", note=self.note)

    def _phase_approach(self, ctx: Ctx) -> Cmd:
        block = self._pick_block(ctx, prefer=self._target_color)
        if block is None:
            # 方块在视野里消失了（被挡住/已经贴住），直接进推
            self._set_phase("push")
            return Cmd(self.p.a_push_v, self._turn * self.p.a_push_w, note="贴住，开始推")

        offset = block.offset(ctx.frame_w)
        bottom_frac = block.bottom() / max(1, ctx.frame_h)
        width_frac = block.width / max(1, ctx.frame_w)
        w = self._steer(offset, self.p.a_align_k, 1.2)
        self.note = f"接近 {block.color} off={offset:+.2f} 宽={width_frac:.2f}"
        if width_frac >= self.p.a_contact_width and bottom_frac >= self.p.a_contact:
            self._set_phase("push")
        return Cmd(self.p.a_approach_v, w, note=self.note)

    def _phase_push(self, ctx: Ctx) -> Cmd:
        """顶着方块走圆弧：一边前进一边转，45° 那种。

        实测原地转推不走——车只在原地打转，叉子原地扫过方块，方块跟着
        转但没有横向位移。必须带前进速度，叉子才会斜着切过去把方块推走。
        """
        deg = abs(self._enc_deg(ctx))
        self._push_deg = deg
        self.note = f"推 {self._target_color} 走圆弧 {deg:.0f}/{self.p.a_push_deg:.0f}°"
        if deg >= self.p.a_push_deg or self._phase_t >= self.p.a_push_time_max:
            self.pushed += 1
            self._settle = 0.0
            self._set_phase("recover")
            return Cmd(0.0, 0.0, note=f"推完第 {self.pushed} 个（转了 {deg:.0f}°），回正")
        return Cmd(self.p.a_push_v, self._turn * self.p.a_push_w, note=self.note)

    def _phase_recover(self, ctx: Ctx) -> Cmd:
        """把转过的角度原路转回来，再找回黑线。

        原来用「反向转同样的时间」，但圆弧里车已经前进了，同样的时间转
        不回来（实测转过去转不回来）。现在用编码器积分读实际转了多少度，
        反着转到同样的度数为止，不依赖时间。
        """
        want = getattr(self, "_push_deg", 45.0)
        turned_back = -self._enc_deg(ctx) * self._turn  # 反着转了多少度（正数）
        self.note = f"回正 {turned_back:.0f}/{want:.0f}°"

        if turned_back < want and self._phase_t < 3.0:
            # 回正也走圆弧：边前进边转回来。原地转的话车会退到原来的位置
            # 附近打转，而拉不回线上——实测「转过去转不回来」就是这个。
            return Cmd(-self.p.a_return_v, -self._turn * self.p.a_push_w, note=self.note)

        # 角度回正了，接着往前找线
        if ctx.line is not None and abs(ctx.line) < 0.15 and ctx.conf > 0.35:
            self._settle += ctx.dt
        else:
            self._settle = 0.0
        if self._settle >= self.p.a_settle:
            self._cooldown = self.p.a_cooldown
            self._set_phase("track")
            return Cmd(0.0, 0.0, note="已回线")

        out = self._track(ctx)
        return Cmd(max(self.p.a_return_v, out.v * 0.5), out.w, note="找回黑线")

    # -- 挑选目标 ------------------------------------------------------
    def _pick_block(self, ctx: Ctx, prefer: str = ""):
        """挑一个该处理的方块。

        远近用**宽度**判断，不用下沿位置：相机俯视时下沿在很远处就已经
        偏下，拿它当距离判据会让车在两米外就开始转向（实测出现过）。
        """
        candidates = []
        for b in ctx.blocks:
            if b.color not in self.PUSH_TO:
                continue
            width_frac = b.width / max(1, ctx.frame_w)
            bottom_frac = b.bottom() / max(1, ctx.frame_h)
            if width_frac < self.p.a_min_width:
                continue
            if bottom_frac < self.p.a_trigger:
                continue
            candidates.append(b)
        if not candidates:
            return None
        if prefer:
            same = [b for b in candidates if b.color == prefer]
            if same:
                candidates = same
        return max(candidates, key=lambda b: b.width)


# ---------------------------------------------------------------- B 区


class ZoneB(Zone):
    """B 区：按二维码给的颜色顺序，把物料铲上载物台。

    二维码第一段是抓取顺序，例如 ``123`` = 绿 → 深蓝 → 浅蓝。
    顺序只影响抓取那 10 分，运输那 10 分不看顺序，所以先保证能铲起来。
    """

    name = "b"
    title = "B 区"

    def __init__(self, follower, params=None) -> None:
        super().__init__(follower, params)
        self.order: list[str] = []
        self.index = 0
        self._lift_sent = False
        self._seen = 0  # 连续看到目标物料的拍数
        self._backoffs = 0  # 已经退了几次

    def step(self, ctx: Ctx) -> Cmd:
        if (timeout := self._finish_if_timeout(ctx)) is not None:
            return timeout
        if not self.order:
            self.order = list(getattr(ctx.task, "colors", []) or [])

        self._phase_t += ctx.dt
        if self.phase == "init":
            self._set_phase("seek")
            self._lift_sent = False

        # 一次转完、一次对准、一次铲三个：叉子三个缺口正好对应托盘三个位置
        target = self.order[0] if self.order else ""

        if self.phase == "seek":
            return self._phase_seek(ctx, target)
        if self.phase == "turn":
            return self._phase_turn(ctx)
        if self.phase == "align":
            return self._phase_align(ctx, target)
        if self.phase == "backoff":
            return self._phase_backoff(ctx, target)
        if self.phase == "grab":
            return self._phase_grab(ctx, target)
        if self.phase == "lift":
            return self._phase_lift(ctx, target)
        return Cmd(0.0, 0.0, note=f"未知相位 {self.phase}")

    def _phase_seek(self, ctx: Ctx, target: str) -> Cmd:
        """沿黑线开，**一看见物料就左转**，趁还没开到跟前。

        触发必须早：等开到跟前再转，叉子已经在物料旁边了，原地一转就把它
        扫倒（视频 4:12 第一个能量单元就是这么倒的）。

        note 里把「看到几个物料」和「目标是谁」都打出来：计数一直是 0 时，
        一眼能分清是没任务码、还是颜色阈值没认出来。
        """
        # 没任务码就按三种颜色都算，否则 target 是空串、永远匹配不到
        order = self.order or ["green", "darkblue", "lightblue"]
        visible = [b for b in ctx.blocks if b.color in order]
        enough = None
        for color in order:
            cand = [b for b in visible if b.color == color
                    and b.width / max(1, ctx.frame_w) >= self.p.b_min_width]
            if cand:
                enough = max(cand, key=lambda b: b.width)
                target = color
                break

        self._seen = (self._seen + 1) if enough is not None else 0
        dist, src = self._range_mm(enough, ctx)
        if dist is None:
            far_enough = self._seen >= self.p.b_seen_ticks
            dist_text = "无标定"
        else:
            far_enough = self._seen >= self.p.b_seen_ticks and dist <= self.p.b_turn_dist_mm
            dist_text = f"{dist:.0f}mm/{src}"

        self.note = (f"找{target or '物料'}：看到 {len(visible)} 个，"
                     f"{dist_text}，合格 {self._seen}/{self.p.b_seen_ticks}")
        if far_enough:
            self._target = target
            self._set_phase("turn")
            return Cmd(0.0, self.p.turn_w, note=f"看到{target}（{dist_text}），左转")
        return Cmd(mode="track", note=self.note)

    def _range_mm(self, block, ctx) -> tuple[float | None, str]:
        """估「车到物料」的距离（毫米），顺带说明用的是哪套算法。

        优先级（``vision.distance.block_distance_mm`` 里统一实现，网页也走
        同一条路，两边读数不会打架）：

        1. ``地面``：地面标定 + 物料底边行号。相机斜装时这个才准——底边在
           画面里的行号只由它在地面上的位置决定，和物料多大、偏左偏右无关。
        2. ``fx``：相机内参 + 像素宽度。没做过地面标定时的退路。
        3. ``单点``：``b_ref_mm``/``b_ref_px`` 那个常数，两样都没有才用。

        参数
        ----
        block : vision.blocks.Block；None 时返回 (None, "")
        ctx   : zones.Ctx，需要 frame_w / frame_h

        返回
        ----
        (距离毫米, 依据)；都不可用时 (None, "")
        """
        if block is None:
            return None, ""

        try:
            from params import MATERIAL_WIDTH_MM
            from vision.distance import block_distance_mm

            z, src = block_distance_mm(block, ctx.frame_w, ctx.frame_h, MATERIAL_WIDTH_MM)
            if z:
                return z, src
        except Exception:  # noqa: BLE001 - 测距挂了不能把整个区拖死
            pass

        # 兜底：单点标定把 fx 和物料宽度折成了一个常数
        if self.p.b_ref_px > 0:
            return self.p.b_ref_mm * self.p.b_ref_px / max(1.0, block.width), "单点"
        return None, ""

    def _phase_align(self, ctx: Ctx, target: str) -> Cmd:
        """对准到缺口正上方再进叉。

        物料底部有法兰、中段是细腰。缺口必须正对物料中心（误差几个毫米），
        细腰才能进缺口、法兰才能从叉子下面滑过去。偏了就会顶在物料身上，
        力作用在重心之上，直接推倒——4:14 那段蓝料就是这么倒的。
        """
        target = getattr(self, "_target", target)
        block = _find_color(ctx.blocks, target)
        if block is None:
            # 被车头挡住说明已经贴上了
            self._set_phase("grab")
            return Cmd(self.p.b_grab_v, 0.0, note="贴住，开始进叉")
        offset = block.offset(ctx.frame_w)
        width_frac = block.width / max(1, ctx.frame_w)
        self.note = f"对准{target} off={offset:+.2f} 宽={width_frac:.2f}"
        if abs(offset) <= self.p.b_align_tol and width_frac >= self.p.b_contact_width:
            self._backoffs = 0
            self._set_phase("grab")
            return Cmd(self.p.b_grab_v, 0.0, note=f"对准了（{offset:+.2f}），进叉")

        if (width_frac >= self.p.b_contact_width
                and abs(offset) > self.p.b_align_tol
                and self._backoffs >= self.p.b_backoff_max):
            # 退满次数还对不上，别再耗了：按现状硬进，总比卡到超时强
            self._set_phase("grab")
            return Cmd(self.p.b_grab_v, 0.0, note=f"退满了还对不上（{offset:+.2f}），硬进")

        if (width_frac >= self.p.b_contact_width and abs(offset) > self.p.b_align_tol
                and self._backoffs < self.p.b_backoff_max):
            # 已经贴得很近还是偏的：退开重新对，别在物料旁边蹭
            self._set_phase("backoff")
            return Cmd(-self.p.b_backoff_v, 0.0, note="太近了还没对准，先退")

        # 还远：边走边瞄，横向误差会随前进距离收敛
        return Cmd(self.p.b_seek_v, self._steer(offset, self.p.b_align_k, 0.8), note=self.note)

    def _phase_backoff(self, ctx: Ctx, target: str) -> Cmd:
        """退后重新对准。

        退的时候顺便小幅修正航向：倒车时方向盘一转，车尾摆动的方向正好和
        前进时相反，用这个可以把横向偏差拉回来一点，退完不用从头对。
        """
        block = _find_color(ctx.blocks, target)
        w = 0.0
        if block is not None:
            # 倒车修正取反号：倒着走，车头朝向的影响是反的
            w = -self._steer(block.offset(ctx.frame_w), self.p.b_align_k * 0.5, 0.4)
        self.note = f"退后重新对准 {self._phase_t:.1f}/{self.p.b_backoff_time:.1f}s"
        if self._phase_t >= self.p.b_backoff_time:
            self._backoffs = getattr(self, "_backoffs", 0) + 1
            self._set_phase("align")
            return Cmd(0.0, 0.0, note=f"退够了（第 {self._backoffs} 次），重新对准")
        return Cmd(-self.p.b_backoff_v, w, note=self.note)

    def _phase_grab(self, ctx: Ctx, target: str) -> Cmd:
        self.note = f"铲{target} {self._phase_t:.1f}s"
        if self._phase_t >= self.p.b_grab_time:
            self._lift_sent = False
            self._set_phase("lift")
            return Cmd(0.0, 0.0, note="铲到位，抬升")
        return Cmd(self.p.b_grab_v, 0.0, note=self.note)

    def _phase_lift(self, ctx: Ctx, target: str) -> Cmd:
        """抬起来就结束：三个物料是一次铲上来的，不用再回去找下一个。"""
        self._lift_sent = True
        state = getattr(ctx.lift, "state", None)
        self.note = f"抬{target}（三个一起）"
        if state == 3 or self._phase_t > 2.5:
            return Cmd(0.0, 0.0, done=True, note=f"三个都铲起来了（{target} 起）")
        return Cmd(0.0, 0.0, note=self.note)

    def lift_request(self) -> int | None:
        """webui 每拍问一次：这一拍要不要下发抬升指令。"""
        if self.phase == "lift" and self._lift_sent and not getattr(self, "_lift_done", False):
            self._lift_done = True
            return self.p.b_lift_mm
        if self.phase != "lift":
            self._lift_done = False
        return None


# ---------------------------------------------------------------- C 区


class ZoneC(Zone):
    """C 区：按二维码给的圆环编号，把物料放进对应放置点。

    圆环编号来自 vision/rings.py，默认按规则附图从左到右 3、2、1。
    放的动作：对准 → 降到低位 → 慢慢倒车把物料留在环里。
    """

    name = "c"
    title = "C 区"

    def __init__(self, follower, params=None) -> None:
        super().__init__(follower, params)
        self.targets: list[int] = []
        self.index = 0
        self._lowered = False

    def step(self, ctx: Ctx) -> Cmd:
        if (timeout := self._finish_if_timeout(ctx)) is not None:
            return timeout
        if not self.targets:
            self.targets = list(getattr(ctx.task, "rings", []) or [])

        self._phase_t += ctx.dt
        if self.phase == "init":
            self._set_phase("seek")

        # 同样是一次转完、一次对齐，三个物料一起放下
        number = self.targets[0] if self.targets else 1

        if self.phase == "seek":
            return self._phase_seek(ctx, number)
        if self.phase == "turn":
            return self._phase_turn(ctx)
        if self.phase == "align":
            return self._phase_align(ctx, number)
        if self.phase == "place":
            return self._phase_place(ctx, number)
        return Cmd(0.0, 0.0, note=f"未知相位 {self.phase}")

    def _phase_seek(self, ctx: Ctx, number: int) -> Cmd:
        """沿黑线开到看见圆环，然后左转正对托盘。"""
        self.note = f"循迹开往 C 区（看到 {len(ctx.rings)} 个环）"
        if len(ctx.rings) >= 2:
            self._set_phase("turn")
            return Cmd(0.0, self.p.turn_w, note=f"看到 {len(ctx.rings)} 个环，左转")
        return Cmd(mode="track", note=self.note)

    def _phase_align(self, ctx: Ctx, number: int) -> Cmd:
        """把中间那个环对到画面正中，三个就一起对上了。

        转完 90 度以后三个环横着排开，间距和叉子上三个缺口一样都是 150mm，
        所以对齐中间那个，另外两个自然就对齐了。
        """
        if not ctx.rings:
            self.note = "还没看到环"
            return Cmd(0.0, 0.0, note=self.note)
        ordered = sorted(ctx.rings, key=lambda r: r.cx)
        middle = ordered[len(ordered) // 2]
        offset = middle.offset(ctx.frame_w)
        self.note = f"对齐中间环 off={offset:+.2f}"
        if abs(offset) <= self.p.c_align_tol:
            self._lowered = False
            self._set_phase("place")
            return Cmd(0.0, 0.0, note="对齐了，放下")
        # 原地慢慢修，不边冲边修
        return Cmd(0.03, self._steer(offset, 0.5, 0.6), note=self.note)

    def _phase_place(self, ctx: Ctx, number: int) -> Cmd:
        """三个一起放：降到低位，然后慢慢倒车把物料留在环里。"""
        self.note = f"放下（{self._phase_t:.1f}/{self.p.c_place_time:.1f}s）"
        if self._phase_t >= self.p.c_place_time:
            return Cmd(0.0, 0.0, done=True, note="三个都放下了")
        return Cmd(-self.p.c_reverse_v, 0.0, note=self.note)

    def lower_request(self) -> int | None:
        """webui 每拍问一次：这一拍要不要下发下降指令。"""
        if self.phase == "place" and not self._lowered:
            self._lowered = True
            return self.p.c_lower_mm
        return None


# ---------------------------------------------------------------- D 区


class ZoneD(Zone):
    """D 区：两段平行陡弯，挑一条走到底。

    陡弯要慢，所以这里不沿用全局循迹速度，而是通过 CMD_LF_SPEED 把
    下位机的循迹速度压到 d_v_cruise。车还是循迹模块在开，不是上位机。
    """

    name = "d"
    title = "D 区"

    def __init__(self, follower, params=None, duration: float = 25.0) -> None:
        super().__init__(follower, params)
        self.duration = duration
        self.track_speed = self.p.d_v_cruise * 1000.0  # 转成 mm/s

    def step(self, ctx: Ctx) -> Cmd:
        if (timeout := self._finish_if_timeout(ctx)) is not None:
            return timeout
        self._phase_t += ctx.dt
        self.phase = "track"
        self.note = f"陡弯（循迹 {self.track_speed:.0f}mm/s）{ctx.t:.1f}s"
        if ctx.t >= self.duration:
            return Cmd(0.0, 0.0, done=True, note="D 区跑完", mode="stop")
        return Cmd(mode="track", note=self.note)


# ---------------------------------------------------------------- 工具函数


def _find_color(blocks: list, color: str):
    """挑指定颜色里最靠前（下沿最低）的那个。"""
    candidates = [b for b in blocks if getattr(b, "color", "") == color]
    return max(candidates, key=lambda b: b.bottom()) if candidates else None


def _find_ring(rings: list, number: int):
    for ring in rings:
        if getattr(ring, "number", -1) == number:
            return ring
    return None


#: 网页上能选的区，顺序就是比赛顺序。
ZONES = {
    "line": ZoneLine,
    "a": ZoneA,
    "b": ZoneB,
    "c": ZoneC,
    "d": ZoneD,
}

ZONE_TITLES = {
    "line": "基础（直线/圆弧/直角）",
    "a": "A 区 推方块",
    "b": "B 区 抓物料",
    "c": "C 区 放圆环",
    "d": "D 区 陡弯",
}


def make_zone(name: str, follower: LineFollower, params: ZoneParams | None = None) -> Zone:
    """按名字造一个区。名字不认识就抛 KeyError。"""
    cls = ZONES[name]
    return cls(follower, params)

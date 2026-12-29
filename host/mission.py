"""比赛剧本 —— **你要写的部分**。

每个 ``start_xxx()`` 由网页上的按钮（或 ``/mission?name=xxx``）拉起，跑在
独立线程里，可以放心写成顺序执行的阻塞代码：``go()`` 之后 ``wait()``，
转完再走下一步，和脑子里想的顺序一样。

规矩只有三条：

1. 只用 ``api.py`` 里的函数，不碰串口、不自己开线程。
2. ``while`` 循环里每圈至少调一次 ``alive()``（或直接调原语），
   否则摇杆/急停打断不了你。
3. 函数**返回**或**抛异常**都算结束，主循环会自动停车。
   想中途放弃就 ``raise Aborted("原因")`` 或直接 ``return``。

想试一下现在这套能不能跑：先跑 ``start_a``，它就写在下面，是能用的参考实现。
"""

from __future__ import annotations

import time

# 视觉检测开关：默认只开 qr；下面几个函数是手动入口。
import params
from vision import detect_config

from api import *  # noqa: F401,F403  原语都在 api.py 里


# ==========================================================================
#  视觉检测开关（按区独占切换，完整原语速查见 API_REFERENCE.md）
# ==========================================================================
# 手机算力与电量有限：视觉线程每帧只跑打开的检测项。默认仅开 qr，
# 进入各区时调用 set_detection(...) 只保留当前区域所需项。


def set_detection(*features: str) -> dict:
    """只开给定的视觉检测项，其余全关。

    参数：
        features：要打开的检测项，可用 line / tags / qr / blocks / rings / lanes。
    返回：
        dict[str, bool]：切换后的完整开关状态。
    """
    return detect_config.enable_only(*features)


def enable_detection(*features: str) -> dict:
    """打开指定视觉检测项，其它项保持不动。

    参数：
        features：要打开的检测项名字，可一次给多个。
    返回：
        dict[str, bool]：切换后的完整开关状态。
    异常：
        ValueError：有名字不认识；此时一项都不改。
    """
    for feature in features:      # 先整体校验，别改到一半抛异常
        detect_config.enabled(feature)
    for feature in features:
        detect_config.set_enabled(feature, True)
    return detect_config.snapshot()


def disable_detection(*features: str) -> dict:
    """关闭指定视觉检测项，其它项保持不动。

    参数：
        features：要关闭的检测项名字，可一次给多个。
    返回：
        dict[str, bool]：切换后的完整开关状态。
    异常：
        ValueError：有名字不认识；此时一项都不改。
    """
    for feature in features:      # 先整体校验，别改到一半抛异常
        detect_config.enabled(feature)
    for feature in features:
        detect_config.set_enabled(feature, False)
    return detect_config.snapshot()


def detection_state() -> dict:
    """读当前视觉检测开关。

    返回：
        dict[str, bool]：{line, tags, qr, blocks, rings, lanes} 当前开关。
    """
    return detect_config.snapshot()


# ==========================================================================
#  整个任务
# ==========================================================================


def start_all() -> None:
    """「整个任务」按钮：按比赛顺序跑一遍。

    顺序按规则来（基础段 → A → B → C → D）。哪个区想跳过就注释掉那一行。
    每个区自己负责把车停稳再返回。
    """
    note("整个任务开始")
    set_detection("qr")  # 启动区只开二维码检测，关闭其余项降低手机 CPU 负载
    if not lift_ready():
        note("警告：升降台未设零，B/C 区可能无法升降")
        log("警告：升降台未设零（lift_ready=False）")
    yaw_ready()     # 等陀螺稳定
    reset_yaw(0.0)  # 先把航向归零，方便后面 turn_left/right
    wait(0.5)       # 等陀螺稳定
    # 正式比赛：先在启动区等二维码，拿到颜色顺序和环号再动
    # （若上一轮已扫过旧码想强制重扫，可在网页点「清除二维码」或在此取消注释 reset_qr()）
    # reset_qr()
    task = wait_qr(timeout=99999)
    disable_detection("qr")
    if task is None:
        raise Aborted("没扫到二维码")
    log("任务码", task["raw"], task["colors"], task["rings"])
    start_a()
    start_b(task.get("colors"))
    track()  # 交给循迹模块沿黑线开到 C 区
    start_c()
    start_d()
    note("整个任务结束")


# ==========================================================================
#  A 区：把红/黄方块推离赛道（红推右侧、黄推左侧）
# ==========================================================================


def start_a() -> None:
    """A 区清障推块任务：依次识别并推开赛道中央的两个红/黄方块后沿黑线离开。

    参数：
        无。
    返回：
        无；结束后确保关闭方块检测并停车。
    """
    note("开始A区任务")
    set_detection("blocks")  # 只开方块检测，防止默认 qr 在后台空烧 CPU
    try:
        go_mm(30, v=0.15)  # 先往前开点，避免找不到线
        stop()
        track()            # 交给下位机循迹，先沿黑线开

        # 规则：两个障碍物为 红红 / 红黄 / 黄黄 随机组合且顺序随机；
        # 红块推向右侧（sign=-1.0 右转圆弧），黄块推向左侧（sign=+1.0 左转圆弧）。
        for idx in range(1, 3):
            alive()
            block = wait_block(
                "red", "yellow",
                min_width=0.10, max_offset=0.65, seen=3, timeout=25,
            )
            if block is None:
                raise Aborted(f"A 区：第 {idx} 个方块超时未检测到")
            # color：当前检测到的方块颜色（"red" 或 "yellow"）
            color = block["color"]
            # sign：推块圆弧转向符号（红块 -1.0 右转推，黄块 +1.0 左转推）
            sign = -1.0 if color == "red" else +1.0
            # back_bits：反向圆弧回正时用于抓线的红外通道（左转推回正看 (1, 2)，右转推回正看 (2, 3)）
            back_bits = (1, 2) if sign > 0 else (2, 3)

            note(f"A 区：第 {idx} 块看到 {color}，接近")
            if not approach_until(color, width_frac=0.25, v=0.18, timeout=10.0):
                raise Aborted(f"A 区：接近第 {idx} 个方块（{color}）丢失/超时")

            note(f"A 区：推第 {idx} 块 {color}")
            v=float(getattr(params, "A_V", 0.10))
            w=float(getattr(params, "A_W", 0.45))
            got = push_arc(deg=90.0, v=v, w=w, sign=sign)
            note(f"A 区：回正（推了 {got:.0f}°）")
            back = arc_back_until_line(
                min_deg=55.0, max_deg=max(90.0, got),
                sign=sign, v=-v, w=w, bits=back_bits,track_speed_mm_s=20.0
            )
            note(f"A 区：第 {idx} 块回正 {back:.0f}° 压线，交给循迹")
            wait(0.8)  # 让循迹模块把车拉回线中央
            track(speed_mm_s=80)  # 交给下位机循迹，沿黑线开到下一个方块

        track()        # 交给下位机循迹，离开 A 区并确保车身在右侧直道拉正
        wait(0.8)      # 让循迹模块把车拉回线中央
        
        # A→B：关闭方块视觉检测，沿黑线循迹直到绕过右下 90° 圆弧弯（净转角+里程双门控），
        # 彻底替代纯时间 wait(7)，避免蓝色地面误识别且不受电量/速度/A区终点浮动影响。
        disable_detection("blocks")
        track_until_turn(
            deg=float(getattr(params, "AB_TURN_DEG", 50.0)),
            direction="right",
            min_mm=float(getattr(params, "AB_MIN_MM", 250.0)),
            max_mm=float(getattr(params, "AB_MAX_MM", 1300.0)),
            after_mm=float(getattr(params, "AB_AFTER_TURN_MM", 0.0)),
        )
    finally:
        disable_detection("blocks")
        stop()


# ==========================================================================
#  B 区：三物料同时铲上载物台 + B→C 90° 视觉直角弯
# ==========================================================================



def start_b(targets=None) -> None:
    """B 区抓取物料，并沿黑线通过 B→C 的 90° 右转直角弯。

    参数：
        targets：物料颜色抓取顺序列表；None 时使用默认 ["green", "darkblue", "lightblue"]。
    返回：
        无；完成后停稳在通往 C 区的直道黑线上。
    """
    if targets is None:
        targets = ["green", "darkblue", "lightblue"]
    set_detection("blocks")  # 只开物料检测，防止默认 qr 在后台空烧 CPU
    try:
        note("开始B区任务")
        # B 区三色位置随机且不争抓取顺序分，等任意一种最先进入视野的物料触发，
        # 避免因 targets[0] 随机排在首/尾位导致停车点沿赛道错位 ±150~300mm。
        all_colors = tuple(targets)
        track()
        # 叠加宽度上限与最小高宽比过滤，防止大片/扁平蓝色地面被误认成深蓝色立柱物料
        b = wait_material(
            all_colors, within_mm=340, min_width=0.02,
            max_width=0.25, min_aspect=0.60, seen=5, timeout=30,
        )
        if b is None:
            raise Aborted("没看到物料")
        turn_left(90)
        go_mm(-300, v=0.15)  # 先退点距离再对准
        turn_right(90)
        go_mm(500, v=0.15)
        turn_left(90)
        go(0.1, 0.0)
        wait_material(all_colors, within_mm=400, min_width=0.02, seen=5, timeout=30)
        stop()
        res = align_three("material", colors=targets, near_mm=20, target=0, speed=0.05, timeout=100, visible_all=False)
        go_mm(200, 0.03, 0.0)
        stop()
    finally:
        disable_detection("blocks")
    lift_to(50)
    lift_wait(20.0)
    note("B 区：抓完物料，准备去 C 区")
    # 黑线位于倒车顺时针约 3~6 点钟方向，3 号圆环位于车头左下方（bit0/bit1 侧）：
    # 拉高 min_deg=45° 先转离圆环区，仅认正中 bit2 并加 confirm_ticks=2（40ms）+ max_active=3，
    # 避开左下圆环误触；w=-0.15 约 8.6°/s，显式给足 timeout=16s 防止未转到线就超时退出。
    v=float(getattr(params, "B_V", 0.03))
    w=float(getattr(params, "B_W", 0.15))
    arc_back_until_line(
        min_deg=45.0, max_deg=120.0, sign=-1.0, v=-v, w=-w,
        timeout=16.0, bits=(2,), confirm_ticks=2, max_active=3, handover=False,
    )
    stop()
    if on_line(bits=(0, 1, 2, 3, 4)):
        track(speed_mm_s=80)
        wait(0.6)
    else:
        note("B 区：倒弧未压到黑线，启用相机找线")
        rejoin_line(direction="right", max_deg=100.0, stabilize_sec=0.6, stabilize_speed_mm_s=80.0)
    stop()

    # ---- B 区 → C 区：视觉检测 90° 右转直角弯 ------------------------------
    set_detection("line")  # 只开启视觉黑线与直角检测
    try:
        corner_hit = seek_corner(direction="right")
        advance_to_corner(corner_hit)
        turn_corner(direction="right")
    finally:
        disable_detection("line")


# ==========================================================================
#  C 区：三圆环精准放置并回到 C→D 单黑线
# ==========================================================================


def start_c() -> None:
    note("开始C区任务")
    set_detection("rings")  # 只开环检测，防止默认 qr 在后台空烧 CPU
    try:
        track(speed_mm_s=60)   # 低速沿黑线找环（固件合法范围 20~400 mm/s）
        t_seek = time.monotonic()
        found_rings: list[dict] = []
        while True:
            alive()
            valid = [r for r in rings() if r.get("dist") is not None]
            if len(valid) >= 2:
                found_rings = sorted(valid, key=lambda r: float(r["dist"]))
                break
            if time.monotonic() - t_seek > 30.0:
                stop()
                raise Aborted("C 区：循迹找环超时")
            wait(0.05)
        stop()
        # 按距离从近到远取第 2 个环（中环），避免二次读 rings() 越界或 dist=None 崩溃
        d = float(found_rings[1]["dist"]) + 125.0
        note(f"C 区：看到环，前进 {d:.0f}mm 后左转")
        go_mm(d, v=0.05)               # 前进一点，避免对准时撞到环
        turn_left(85)                    # 正对三个环
        go_mm(-200, v=0.05)
        note("C 区：对准环")
        # 环近边停在 C_STOP_NEAR_MM（默认 250mm）：地面标定有效（>=150mm），且铲子还没挡住靶标。
        stop_near_mm = float(getattr(params, "C_STOP_NEAR_MM", 250.0))
        push_mm = stop_near_mm - float(getattr(params, "C_PUSH_OFFSET_MM", 17.0))
        res = None
        for attempt in range(1, 3):
            res = align_three("ring", near_mm=stop_near_mm, near=0.13, k_skew=0.7, visible_all=True)
            if res:
                break
            if attempt < 2:
                note(f"C 区：第 {attempt} 次没对上（{res.reason}），停稳后重试")
                stop()
                if res.reason == "close_misaligned":
                    go_mm(-100, v=0.06)
                wait(0.4)
        if not res:                      # close_misaligned / lost / timeout
            note(f"C 区：没对上：{res.reason}")
            raise Aborted(f"C 区：对准圆环失败（{res.reason}）")
        note("C 区：对上了，降到低位")
        note(f"C 区：盲走 {push_mm:.0f}mm 到放置点")
        go_mm(push_mm, v=0.05)
        stop()
    finally:
        disable_detection("rings")
    lift_to(0)  # 降到低位
    lift_wait(10.0)
    wait(1.0)   # 放料稳住即可，避免多余等待浪费比赛时间
    note("C 区：倒车脱叉并回到 C→D 单黑线")
    go_mm(-170, v=0.05)
    turn_right(90)
    go_mm(250, v=0.1)
    turn_left(90)
    go_mm(40, v=0.1)
    # 先只原地右转不急着冲出：若前面盲走偏了几厘米，右转完黑线就在正前方偏左/偏右，
    # 停稳后一旦发现未压线立即改由相机找线并引导红外压实，避免盲目 track 脱线跑飞。
    turn_corner(direction="right", stabilize_sec=0.0, stop_after=True)
    if on_line(bits=(0, 1, 2, 3, 4)):
        track(speed_mm_s=100)
        wait(1.0)
    else:
        note("C→D：右转后未压到黑线，启用相机找线")
        if not rejoin_line(direction="auto", max_deg=90.0, stabilize_sec=0.8, stabilize_speed_mm_s=80.0):
            raise Aborted("C→D：视觉找线回线失败")
    stop()

# ==========================================================================
#  D 区：双边平行陡弯与蓝色启停区归位
# ==========================================================================


def start_d() -> None:
    """D 区：从 C→D 单黑线进入双边平行陡弯，并精准停入蓝色启停区。"""
    finish_extra_mm = float(getattr(params, "D_FINISH_EXTRA_MM", 120.0))
    min_lane_mm = float(getattr(params, "D_MIN_LANE_MM", 400.0))

    note("D 区：沿单黑线进双线")
    set_detection("lanes")
    track(speed_mm_s=100)                              # 1. 先靠下位机沿中间单黑线开到入口
    try:
        # 2. 等脚下五路红外全脱线（单黑线结束）且前方连续 3 帧（~60ms）看到 D 区双线/入口边线
        #    wait_lanes 内部要求近期曾见到合法双边线，防止 C→D 圆弧短暂脱红外时误触发
        if wait_lanes(seen=3, require_ir_lost=True, timeout=45.0) is None:
            note("D 区：等待双线入口超时")
            return
        # 3. 无缝切入双线视觉循迹；看到蓝色启停区进入近端（或双线结束）即退出交接
        note("D 区：沿双线循迹")
        moved = follow_lanes(
            v=0.09, k=1.8, lookahead=0.35, lost_time=0.8,
            stop_on_finish=True, timeout=60.0,
        )
        note(f"D 区：沿双线走了 {moved:.0f}mm")
        # 4. 视觉瞄准蓝色启停区中心纠偏并精准停入 300×300mm 蓝框内
        if moved >= min_lane_mm or finish_zone() is not None:
            enter_finish_zone(v=0.09, extra_mm=finish_extra_mm)
    finally:
        disable_detection("lanes")
        stop()

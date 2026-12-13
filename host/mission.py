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

# 视觉检测开关：默认只开 qr；下面几个函数是手动入口，start_* 里不自动切。
from vision import detect_config

from api import *  # noqa: F401,F403  原语都在 api.py 里


# ==========================================================================
#  原语速查（全部可打断，摇杆一动就停）
# ==========================================================================
#
#  运动     go(v, w) / stop() / track(速度mm/s) / wait(s) / follow_for(s)
#           go_mm(mm, v=0.15, w=0)  ← 走指定距离（编码器闭环，负数=后退）
#           follow_vision(mm, target=-0.1) ← 相机看线走一小段（线保持偏左），
#                                        走完自动 track() 交回循迹模块
#           moved_mm()              ← 从某个编码器起点至今走了多少毫米
#           vision_track(mm, offset=-0.2) ← 用摄像头看着线走一小段（线保持在偏左）
#           follow_vision(mm, target_offset=-0.15)  ← 用相机看线走一段（线偏左）
#           turn_left(deg) / turn_right(deg) / turn_to(deg)
#           turn_until_line(direction, min_deg, max_deg)  ← 原地转弯并在压到新黑线时停手
#           seek_corner / advance_to_corner / turn_corner ← 直角弯三步流程（找直角→对转轴→转弯稳线）
#           push_arc(deg, v, w, sign) / arc_back(deg, sign)
#           arc_back_until_line(min_deg, max_deg, sign)   ← 回正，中间红外压线就交给循迹
#           approach_until(颜色, width_frac)
#
#  感知     snapshot() / blocks() / find_block(*颜色) / wait_block(...)
#           rings() / line() / corner() / wait_corner(...) / ir() / ir_bits() / on_line() / vision_age()
#           dist_of(block) / width_frac_of(block) / offset_of(block)
#
#  tag      tags() / find_tag(id) / wait_tag(id, seen, timeout)
#           tag_distance_mm(tag, tag_mm) / align_tag(id, tag_mm, dist_mm)
#
#  二维码   qr()（已扫到的，解析好） / wait_qr(timeout)  → {"colors": [...], "rings": [...]}
#
#  物料     wait_material(颜色, within_mm=..., min_width=..., seen=..., timeout=...)
#           align_material(颜色, dist_mm=... 或 width_frac=...)
#
#  圆环     align_ring(number=None, radius_frac=0.18, near_mm=250)  ← 单个环
#           dist_of_ring()          ← 环到车的距离（地面标定，环的近边）
#  三点对准 align_three("material"|"ring", colors=/numbers=, near=...)
#           ← B 区三个物料对三个凹槽、C 区三个环对三个内圈，必须用这个
#
#  对准结果 align_* 返回 AlignResult（bool() 为 True 表示到位）：
#             res.reason = "ok" / "close_misaligned" / "lost" / "timeout"
#             close_misaligned = 够近了但没对正、退了几次还不行 —— 这时
#             **绝对不能再往前**（会把物料撞倒），要么放弃要么重新找。
#
#  升降     lift_to(mm) / lift_wait(timeout)
#
#  IMU      yaw_deg() 当前航向 / reset_yaw(deg) 记录基准 / yaw_ready()
#           turn_left/right 有 IMU 时自动走陀螺闭环（不怕打滑、不依赖 WHEEL_BASE），
#           没有就退回编码器，剧本不用改
#
#  杂项     note(文字) 打到网页状态栏 / alive() 手动检查是否该退出 / log(...)
#
#  对准类函数（align_*）是「扫地机器人回充」那套闭环：目标在画面右就往右转、
#  偏得多就减速、目标丢了原地慢慢转着找、连续几帧既居中又够近才算到位。
#  dist_mm / tag_mm 依赖相机标定（tools/calibrate_camera.py）和地面标定
#  （tools/calib_floor.py）；没标定会自动退回按「大小比例」判断。


# ==========================================================================
#  视觉检测开关（手动）
# ==========================================================================
#
# 手机 CPU/电有限：视觉线程每帧只跑「开着」的那几项检测。默认只开 qr，
# WebUI /demo 的「检测开关」卡片也能手动切；剧本里想改就调下面几个函数。
# 注意：start_a/b/c/d 里**不自动切**，按用户要求全部交给手动控制。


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
    enable_detection("qr")  # 确保二维码检测开启（防之前跑过 start_d 关掉 qr 后死等）
    if not lift_ready():
        note("警告：升降台未设零，B/C 区可能无法升降")
        log("警告：升降台未设零（lift_ready=False）")
    yaw_ready()     # 等陀螺稳定
    reset_yaw(0.0)  # 先把航向归零，方便后面 turn_left/right
    wait(0.5)       # 等陀螺稳定
    # 正式比赛：先在启动区等二维码，拿到颜色顺序和环号再动
    task = wait_qr(timeout=99999)
    if task is None:
        raise Aborted("没扫到二维码")
    log("任务码", task["raw"], task["colors"], task["rings"])
    start_a()
    track()  # 交给循迹模块沿黑线开到 B 区
    start_b(task.get("colors"))
    track()  # 交给循迹模块沿黑线开到 C 区
    start_c()
    start_d()
    note("整个任务结束")


# ==========================================================================
#  A 区：把方块推离赛道
# ==========================================================================
#
#  规则：红块推到右侧、黄块推到左侧（沿行进方向的左右）。
#  推块圆弧方向：红块右转圆弧推（sign=-1.0），黄块左转圆弧推（sign=+1.0）。
#
#  下面 start_a() 是早期验证过的参考实现：
#  宽度 >= 10% 才开始接近，宽度 >= 25% 认为铲子贴上了，推的时候走圆弧
#  （不能原地转），推完反向圆弧回正——转够角度后红外一压到线就停手，
#  把控制权交回循迹模块。
#  想改逻辑直接改，改坏了删掉整段也行。


def start_a() -> None:
    """A 区清障推块任务：依次识别并推开赛道中央的两个红/黄方块后沿黑线离开。

    参数：
        无。
    返回：
        无；结束后确保关闭方块检测并停车。
    """
    note("开始A区任务")
    enable_detection("blocks")  # 开方块检测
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
            got = push_arc(deg=90.0, v=0.10, w=0.45, sign=sign)
            note(f"A 区：回正（推了 {got:.0f}°）")
            back = arc_back_until_line(
                min_deg=55.0, max_deg=max(90.0, got),
                sign=sign, v=-0.10, w=0.40, bits=back_bits,
            )
            note(f"A 区：第 {idx} 块回正 {back:.0f}° 压线，交给循迹")
            wait(0.8)  # 让循迹模块把车拉回线中央

        track()        # 交给下位机循迹，离开 A 区
        wait(0.8)      # 让循迹模块把车拉回线中央
    finally:
        disable_detection("blocks")
        track()  # 离开 A 区后继续循迹
        wait(7)
        stop()


# ==========================================================================
#  B 区：把物料铲上载物台
# ==========================================================================
#
#  规则：二维码给抓取顺序（三种颜色），顺序只影响抓取分，运输分不看顺序。
#  关键几何：沿黑线走时三个托盘位置排成一列在左边，**不转就永远只有一个
#  位置能对上叉子**。转 90° 之后三个位置横着排开、间距 150mm，正好等于
#  叉子上三个缺口的间距——「对准一个就都对准了」，所以只铲一次。
#
#  现在 start_b() 的做法（可以先照着写，也能自己换）：
#    seek  : 循迹，找任务码第一个颜色，连续 5 拍看到且距离 <= 400mm → 左转
#    turn  : 原地左转 90°（编码器闭环）
#    align : 缺口要对准物料中心（偏差 <= 3%），太近还偏就先后退重对
#    grab  : 0.06 m/s 顶着走 1.8s
#    lift  : 抬到 40mm，等升降到位
#
#  用新原语大致这么写（示意，距离/比例按实测改）：
#
#      task = qr() or {}                        # 启动区扫到的任务码
#      order = task.get("colors") or ["green", "darkblue", "lightblue"]
#      target = order[0]
#
#      track()                                  # 先沿黑线往里开
#      b = wait_material(target, within_mm=400, min_width=0.02, seen=5, timeout=30)
#      if b is None: raise Aborted("没看到物料")
#
#      turn_left(90)                            # 转完三个托盘横着排开
#      res = align_three("material", colors=order, near=0.62)   # 三个物料一起对
#      if not res:
#          # close_misaligned = 够近了但三个点对不齐，转也转不正、退也退不好
#          # 这种时候**千万别再往前**，叉子会把哑铃撞倒
#          note(f"没对上：{res.reason}")
#          raise Aborted("B 区这个物料放弃")
#      go(0.06, 0.0); wait(1.8); stop()         # 慢慢进叉
#      lift_to(40); lift_wait(4.0)
#
#  常用原语：wait_material / align_material / find_block / turn_left / lift_to



def start_b(targets=None) -> None:
    """B 区抓取物料，并沿黑线通过 B→C 的 90° 右转直角弯。

    参数：
        targets：物料颜色抓取顺序列表；None 时使用默认 ["green", "darkblue", "lightblue"]。
    返回：
        无；完成后停稳在通往 C 区的直道黑线上。
    """
    if targets is None:
        targets = ["green", "darkblue", "lightblue"]
    enable_detection("blocks")  # 开物料检测
    try:
        note("开始B区任务")
        # B 区三色位置随机且不争抓取顺序分，等任意一种最先进入视野的物料触发，
        # 避免因 targets[0] 随机排在首/尾位导致停车点沿赛道错位 ±150~300mm。
        all_colors = tuple(targets)
        track()
        b = wait_material(all_colors, within_mm=340, min_width=0.02, seen=5, timeout=30)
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
    arc_back_until_line(min_deg=20.0, max_deg=120.0, sign=-1.0, v=-0.03, w=-0.15, bits=(1,))
    wait(0.5)
    stop()

    # ---- B 区 → C 区：视觉检测 90° 右转直角弯 ------------------------------
    enable_detection("line")  # 开启视觉黑线与直角检测
    try:
        corner_hit = seek_corner(direction="right")
        advance_to_corner(corner_hit)
        turn_corner(direction="right")
    finally:
        disable_detection("line")


# ==========================================================================
#  直角转弯（B 区 → C 区之间）
# ==========================================================================
#
#  规则里 D 区（从 C→D 的直角弯开始）禁止贴 tag，B→C 这个弯可以贴。
#  贴一个 tag 当路标，看到就知道弯到了：
#
#      tag = wait_tag(5, seen=2, timeout=20)    # id 换成你们实际贴的
#      if tag is None: ...                      # 没看到就按时间兜底
#      stop()                                   # 或者 align_tag(5, dist_mm=300)
#      turn_left(90)                            # 或者 turn_right，看弯的朝向
#
#  想停在 tag 前固定距离再转，用 align_tag（回充式对准，会自己摆正车头）：
#
#      align_tag(5, tag_mm=40, dist_mm=300)     # tag_mm = 打印边长的毫米数
#      turn_left(90)


# ==========================================================================
#  C 区：把物料放进圆环
# ==========================================================================
#
#  规则：二维码给环号，物料要放进对应的环。现在 start_c() 的做法：
#    seek  : 循迹，看到 >= 2 个环 → 左转 90°
#    align : 三个环一起对准，mean（整体偏移）和 skew（中 − (左+右)/2）都收敛才算对齐，
#            具体判据以 align_three 为准
#    place : 降到低位，倒车 1.0s 把物料留在环里
#
#  注意：环上的数字现在没读，rings() 里的 number 是按检测顺序硬编的
#  （RING_NUMBERS=(1,2,3)），左右顺序一反就会放错环——真要用编号得另做识别。
#
#  用新原语大致这么写：
#
#      while len(rings()) < 2:          # 沿黑线开到看见环
#          alive(); track(); wait(0.05)
#      turn_left(90)                    # 正对三个环
#      res = align_three("ring", near=0.18)   # 三个环一起对（不是只对中间）
#      if not res:                      # close_misaligned / lost / timeout
#          note(f"没对上：{res.reason}"); return
#      lift_to(0); wait(0.3)            # 降到低位
#      go(-0.10, 0.0); wait(1.0); stop()    # 倒车把物料留在环里
#
#  常用原语：rings / align_ring / turn_left / lift_to / go


def start_c() -> None:
    note("开始C区任务")
    enable_detection("rings")  # 开环检测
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
        # 环近边停在 250mm：地面标定有效（>=150mm），且铲子还没挡住靶标。
        STOP_NEAR_MM = 250.0
        # 放置点：环近边 100mm。两段差值就是盲走距离（平地近似一比一）。
        PUSH_MM = STOP_NEAR_MM - 17
        res = None
        for attempt in range(1, 3):
            res = align_three("ring", near_mm=STOP_NEAR_MM, near=0.13, k_skew=0.7, visible_all=True)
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
        note(f"C 区：盲走 {PUSH_MM:.0f}mm 到放置点")
        go_mm(PUSH_MM, v=0.05)
        stop()
    finally:
        disable_detection("rings")
    lift_to(0)  # 降到低位
    lift_wait(10.0)
    wait(5)
    note("C 区：倒车把物料留在环里")

    stop()

# ==========================================================================
#  D 区：两段平行陡弯
# ==========================================================================
#
#  陡弯要慢。循迹速度用 track(speed_mm_s) 通过 CMD_LF_SPEED 压给下位机，
#  车还是循迹模块在开，上位机不插手方向。
#
#  最简单的写法就是一行：
#      follow_for(25.0, speed_mm_s=100)
#  想按视觉判断「弯走完了」再加条件。


def start_d() -> None:
    FINISH_EXTRA_MM = 120.0   # 蓝区远边贴近车头后最后补直行落座的距离（无标定时生效，可微调）
    MIN_LANE_MM = 400.0       # 至少沿双线走过这么多才触发蓝区归位，防刚进区丢线盲冲

    note("D 区：单线进双线")
    go_mm(-170, v=0.05)
    turn_right(90)
    go_mm(250, v=0.1)
    turn_left(90)
    go_mm(40, v=0.1)
    turn_right(90)
    # arc_back_until_line(min_deg=10, max_deg=120, sign=-1.0, v=0.08, w=0.11, bits=(3,2),timeout=30)
    note("D 区：沿单黑线循迹")
    track(speed_mm_s=100)
    wait(1)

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
        if moved >= MIN_LANE_MM or finish_zone() is not None:
            enter_finish_zone(v=0.09, extra_mm=FINISH_EXTRA_MM)
    finally:
        disable_detection("lanes")
        stop()

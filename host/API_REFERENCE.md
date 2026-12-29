# `api.py` 比赛剧本函数对照手册

> 本文档面向手写 [mission.py](./mission.py) 中 `start_*` 函数的开发者，列出 `api.py` 当前**全部有效导出函数、类与常量**（已清理冗余/废弃接口）。
>
> **使用总原则**：
> 1. 所有阻塞动作原语内部都会每 20ms 轮询 `alive()`，摇杆接管、网页停止或急停都会立刻抛出 `Stopped` 并停车；
> 2. 自己写 `while` 循环时，每圈至少调用一次 `alive()`（或 `wait(...)`）；
> 3. 剧本里只调下面这些函数，不碰串口、不自己开线程；函数正常返回或抛异常均自动停车。

---

## 快速索引（按用途分类）

| 分类 | 包含函数 | 典型使用区 |
| :--- | :--- | :--- |
| **一、系统控制与日志** | `alive` / `note` / `log` / `Stopped` / `Aborted` | 全程 |
| **二、视觉开关（`mission.py`）** | `set_detection` / `enable_detection` / `disable_detection` / `detection_state` | 进/出各区 |
| **三、基础运动与编码器** | `go` / `stop` / `track` / `track_until_turn` / `track_guarded` / `wait` / `go_mm` / `enc` / `moved_mm` / `turned_deg` | 全程 |
| **四、转向、圆弧与回线** | `turn_left` / `turn_right` / `turn_until_line` / `push_arc` / `arc_back_until_line` / `rejoin_line` / `yaw_deg` / `yaw_ready` / `reset_yaw` / `turn_sensor` | 启动区 / A / B / C |
| **五、视觉接近与三点对准** | `approach_until` / `align_three` / `AlignResult` | A 区推块 / B 区抓料 / C 区放环 |
| **六、丝杆升降** | `lift_ready` / `lift_to` / `lift_wait` | B 区抬升 / C 区降落 |
| **七、二维码与目标等待** | `qr` / `reset_qr` / `wait_qr` / `blocks` / `find_block` / `wait_block` / `wait_material` / `rings` | 启动区 / A / B / C |
| **八、90° 视觉直角弯与黑带找线** | `seek_corner` / `advance_to_corner` / `turn_corner` / `corner` / `wait_corner` / `line_band` / `rejoin_line` | B→C 直角弯 / 脱线回线 |
| **九、D 区双边车道与入框** | `lanes` / `finish_zone` / `wait_lanes` / `follow_lanes` / `enter_finish_zone` | D 区陡弯与终点蓝框 |
| **十、红外与原始快照** | `ir` / `ir_bits` / `on_line` / `snapshot` | 过线/交接判断 |

---

## 一、系统控制、日志与异常

| 名称 | 签名 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `alive` | `alive()` | 检查剧本是否被叫停；被急停/摇杆/停止按钮打断时立即抛 `Stopped`。手写 `while` 循环每圈必调。 | `None` |
| `note` | `note(text)` | 把当前步骤文字推送到 WebUI 状态栏，方便现场一眼看出卡在哪一步。 | `None` |
| `log` | `log(*args)` | 带 `[剧本]` 前缀打印到控制台，不影响网页显示。 | `None` |
| `Stopped` | 异常类 | 外部强制打断（急停/摇杆/网页停止），剧本**不要捕获**，由框架自动停车退出。 | — |
| `Aborted` | 异常类 | 剧本主动放弃当前任务时抛出，例如 `raise Aborted("超时未见物料")`，框架自动停车并在网页标红原因。 | — |

---

## 二、视觉检测开关（定义在 `mission.py`）

合法检测项名称：`"qr"` / `"blocks"` / `"rings"` / `"line"` / `"lanes"` / `"tags"`（默认只开 `"qr"`）。

| 函数 | 签名 | 作用说明 | 推荐用法 |
| :--- | :--- | :--- | :--- |
| `set_detection` | `set_detection(*features)` | **只开指定项，其余全关**（强烈推荐在进区时使用，避免默认 `qr` 在后台空烧手机 CPU）。 | `set_detection("blocks")` |
| `enable_detection` | `enable_detection(*features)` | 额外打开指定项，其它项保持不变。 | `enable_detection("line")` |
| `disable_detection` | `disable_detection(*features)` | 关闭指定项，常放在 `finally:` 里确保出区/异常时释放算力。 | `disable_detection("rings")` |
| `detection_state` | `detection_state()` | 查询当前 6 项视觉开关状态字典。 | `dict[str, bool]` |

---

## 三、基础运动与编码器

| 函数 | 签名与默认参数 | 作用说明 | 返回值 / 注意事项 |
| :--- | :--- | :--- | :--- |
| `go` | `go(v, w=0.0)` | 设定期望线速度 `v`（m/s）与角速度 `w`（rad/s，左正右负），立即返回并由 50Hz 主循环持续下发。 | 车会一直按此速度走，直到再调 `go` / `stop` / `track`。 |
| `stop` | `stop()` | 立即停车（下位机切 `IDLE`）。 | `None` |
| `track` | `track(speed_mm_s=None)` | 切回 **STM32 下位机五路红外自主循迹**。`speed_mm_s` 合法范围 20~400 mm/s，`None` 用默认速度。 | 非阻塞，下位机持续自己循迹直到你调用 `stop()` / `go()` / `go_mm()`。 |
| `track_until_turn` | `track_until_turn(deg=70.0, direction='right', speed_mm_s=None, min_mm=250.0, max_mm=1300.0, after_mm=0.0, timeout=20.0, gyro=None, stop_after=False)` | **按净转角+里程门控的下位机循迹**（如 A→B 绕过右下 90° 圆弧弯）：直道微调正负抵消不累加，仅真实过弯时达标；含最小/最大里程与超时兜底，替代不安全的固定 `wait`。 | `(实际净转角_度, 实际里程_mm)` |
| `track_guarded` | `track_guarded(speed_mm_s=None, lost_sec=0.7, max_deg=105.0, max_retries=2, duration=None, stop_after=False)` | **带脱线相机找线保护的下位机循迹**：红外连续全白超过 `lost_sec` 秒立刻刹车（防下位机寻线前冲），按脱线前偏向调用 `rejoin_line` 找回黑线再恢复循迹。⚠️ 严禁用于 D 区入口等刻意脱线段。 | `True`（完成 `duration`）/ `False`（连续恢复失败已停车）；网页勾选「脱线相机找线」后点「基础循迹」即运行此函数。 |
| `wait` | `wait(sec)` | 可打断延时 `sec` 秒（内部每 20ms 查 `alive()`，主循环照常发包不触发看门狗）。 | `None` |
| `go_mm` | `go_mm(mm, v=0.15, w=0.0, tol_mm=6.0, timeout=None)` | **编码器闭环定距直行**：`mm > 0` 前进、`mm < 0` 后退。末端 60mm 自动减速，`w=0` 时自动启用编码器直行航向纠偏。 | 返回实际走过的带符号毫米数 `float`。 |
| `enc` | `enc()` | 读取左右轮当前累计编码器计数。 | `(enc_l, enc_r)` |
| `moved_mm` | `moved_mm(enc0=None)` | 计算相对起点编码器 `enc0` 走过的平均距离（mm，前进为正）。 | `float` |
| `turned_deg` | `turned_deg(enc0=None)` | 计算相对 `enc0` 用编码器差速换算出的转角（度，左转为正）。 | `float` |

---

## 四、转向、圆弧推块与回线

> 默认 `params.TURN_SENSOR = "encoder"`，转向统一走**编码器闭环**（零延迟、不受手机支架惯性晃动影响）；若在 WebUI 手动开启陀螺仪且手机 IMU 在线，则 `turn_left` / `turn_right` / `turn_until_line` 切至陀螺仪闭环。

| 函数 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `turn_left` | `turn_left(deg=90.0, w=0.9, timeout=None)` | 原地左转指定角度（度），快到位自动减速。 | 实际转过角度 `float`（度） |
| `turn_right` | `turn_right(deg=90.0, w=0.9, timeout=None)` | 原地右转指定角度（度），快到位自动减速。 | 实际转过角度 `float`（度） |
| `turn_until_line` | `turn_until_line(direction='right', min_deg=65.0, max_deg=105.0, w=0.8, timeout=None, handover=True, bits=(2,), need_all=False, gyro=None)` | 原地转向过弯：前 `min_deg` 忽略红外避开旧线，超过后降速搜线，红外 `bits` 压到新直道立刻停转，若 `handover=True` 直接 `track()` 稳线。 | 实际转过角度 `float` |
| `push_arc` | `push_arc(deg=100.0, v=0.2, w=0.9, sign=1.0, timeout=None)` | **A 区推方块专用**：边前进边转圆弧（`sign=+1` 左转把方块推向右侧，`sign=-1` 右转把方块推向左侧），转够 `deg` 度停。 | 实际转过角度 `float` |
| `arc_back_until_line` | `arc_back_until_line(min_deg=90.0, max_deg=100.0, sign=1.0, v=-0.16, w=0.9, timeout=None, handover=True, bits=(2,), need_all=False, confirm_ticks=1, max_active=5)` | 推块/抓料后的**反向圆弧回正**：按 `-sign` 方向倒转，转够 `min_deg` 且红外 `bits` 压线即停。`confirm_ticks` 为连续确认拍数（默认 1 不漏线，B 区低速可用 2）；`max_active` 可过滤 4~5 路大片黑块（如传 3）。 | 实际回正角度 `float` |
| `rejoin_line` | `rejoin_line(direction='auto', max_deg=110.0, search_w=0.50, approach_v=0.08, max_approach_mm=420.0, blind_mm=150.0, min_conf=0.30, bits=(0,1,2,3,4), confirm_ticks=2, max_active=3, stabilize_sec=0.6, stabilize_speed_mm_s=80.0, handover=True, timeout=12.0)` | **视觉限角找线上线（纯编码器控角）**：临时打开 `"line"` 开关（退出自动还原）→ 在 `±max_deg` 内脉冲慢扫找抗干扰黑胶带（防模糊与 180° 逆行）→ 原地对中 → 视觉引导前进压线（含近端盲区续行 `blind_mm`）→ 交还 `track()` 稳线。用于 B 区/C→D 回线兜底与 `track_guarded`。 | `True`（已压线）/ `False`（未找到或超时，已停车） |
| `yaw_deg` | `yaw_deg()` | 读取手机陀螺仪积分航向（度，左转为正）；无 IMU 恒为 0。 | `float` |
| `yaw_ready` | `yaw_ready(max_age=0.3)` | 判断手机 IMU 是否在线且数据新鲜（可用于闭环转向）。 | `bool` |
| `reset_yaw` | `reset_yaw(deg=0.0)` | 将当前航向重置为 `deg`（启动区归零用）。 | `None` |
| `turn_sensor` | `turn_sensor()` | 查询当前转向闭环将使用的传感器来源。 | `"gyro"` 或 `"encoder"` |

---

## 五、视觉接近与三点对准（核心视觉伺服）

| 函数 / 类 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `approach_until` | `approach_until(color, width_frac, v=0.18, k=0.9, timeout=None, lost_time=0.35)` | **A 区推块接近**：边走边按目标横向偏移转向，直到目标宽度占画面比例达到 `width_frac`。⚠️ 无防撞保护，**禁止用于 B 区立柱物料**。 | `True`（贴上）/ `False`（丢目标或超时） |
| `align_three` | `align_three(kind='material', colors=None, numbers=None, near=None, near_mm=None, target=0.0, visible_all=False, speed=0.12, center_tol=0.03, timeout=25.0, k_mean=0.5, k_skew=1.0, backoff_mm=100.0)` | **B 区三物料 & C 区三圆环统一对准核心**：融合水平不对称 `skew` 与连线倾角 `tilt` 同时收敛横向位移和航向角；支持 C 区缺环脉冲寻环、边缘视野护栏、近距防撞安全阀（纯航向点动微调 + 横向三点掉头重对，最多退 3 次）。 | `AlignResult`（可直接 `if res:` 判断） |
| `AlignResult` | 属性：`.ok` / `.reason` / `.offset` / `.retries` / `.elapsed` | `align_three` 的返回对象。`reason` 为 `"ok"` / `"close_misaligned"`（贴近仍偏、严禁再前冲）/ `"lost"` / `"timeout"`。 | `bool(res)` 等价于 `res.ok` |

**典型用法**：
```python
# B 区三物料对准（允许部分被遮挡）
res = align_three("material", colors=targets, near_mm=20, speed=0.05, visible_all=False)
# C 区三圆环对准（要求三环齐全，停在地面标定有效区 250mm 处）
res = align_three("ring", near_mm=250.0, near=0.13, k_skew=0.7, visible_all=True)
if not res:
    raise Aborted(f"对准失败：{res.reason}")
```

---

## 六、丝杆升降控制

| 函数 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `lift_ready` | `lift_ready()` | 查询丝杆是否已收到遥测并完成设零（未设零时 `lift_to` 无法定位，适合在 `start_all` 开头告警）。 | `bool` |
| `lift_to` | `lift_to(mm)` | 命令丝杆移动到绝对高度 `mm`（0=低位，50=抬起运输位）；**非阻塞立即返回**。 | `None` |
| `lift_wait` | `lift_wait(timeout=4.0, tol_mm=3.0)` | 阻塞等待丝杆到位（`state==3` 或位置误差在 `tol_mm` 内）或超时。 | `bool`（是否到位） |

---

## 七、二维码、色块与圆环感知

| 函数 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `qr` | `qr()` | 读取已扫到并解析好的任务码（不等待）。 | `{"raw": str, "colors": [...], "rings": [...]}` 或 `None` |
| `reset_qr` | `reset_qr()` | 清除已缓存的任务二维码，让视觉线程在开启 `"qr"` 时立即重新扫描。 | `None` |
| `wait_qr` | `wait_qr(timeout=60.0, poll=0.05)` | 阻塞等待扫到合法任务二维码并解析成功。 | 同 `qr()`，超时返回 `None` |
| `blocks` | `blocks(color=None, min_width=0.0)` | 读取当前帧所有色块列表（按面积从大到小）；可按颜色和最小宽度比例过滤。 | `list[dict]`（含 `color/cx/cy/width/height/offset/bottom`） |
| `find_block` | `find_block(*colors, min_width=0.0, max_offset=None)` | 挑出当前帧最宽的符合条件色块；`max_offset` 可屏蔽画面边角杂物。 | `dict | None` |
| `wait_block` | `wait_block(*colors, min_width=0.0, seen=1, timeout=20.0, max_offset=None)` | **A 区寻块**：等待指定颜色连续 `seen` 帧出现（防闪烁误触发）。 | 命中的色块 `dict` 或 `None` |
| `wait_material` | `wait_material(color=None, within_mm=None, min_width=0.0, seen=3, timeout=20.0, max_width=None, min_aspect=None)` | **B 区寻料**：等待指定颜色（可传颜色元组）进入地面标定距离 `within_mm` 且连续命中 `seen` 帧；可选 `max_width` / `min_aspect` 过滤大片或扁平蓝色地面误检。 | 命中的物料 `dict` 或 `None` |
| `rings` | `rings()` | 读取当前帧圆环靶标列表（已带地面标定距离 `dist` 和模板认号 `number`）。 | `list[dict]`（含 `number/cx/cy/radius/circles/score/offset/dist`） |

---

## 八、B→C 视觉 90° 直角弯（需先 `set_detection("line")`）

| 函数 / 常量 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `seek_corner` | `seek_corner(direction='right', speed_mm_s=100.0, within_mm=220.0, min_y=0.52, min_conf=0.35, seen=3, timeout=15.0)` | **第 1 步**：低速红外循迹并等待 90° 视觉直角进入触发距离（连续 `seen` 个不同帧号）；超时自动停车并抛 `Aborted`。 | 拐角字典 `dict` |
| `advance_to_corner` | `advance_to_corner(corner_hit, axle_offset_mm=130.0, latency_comp_mm=15.0, fallback_mm=320.0, v=0.1)` | **第 2 步**：按 `dist + axle_offset_mm - latency_comp_mm` 编码器直行，把左右驱动轮轴心精准送到拐点正上方。 | 实际推进距离 `float`（mm） |
| `turn_corner` | `turn_corner(direction='right', min_deg=65.0, max_deg=105.0, w=0.8, bits=(2,), stabilize_sec=1.0, stabilize_speed_mm_s=100.0, stop_after=True)` | **第 3 步**：调用 `turn_until_line` 原地转过直角并用中红外抓新线，再低速稳线 `stabilize_sec` 秒。 | 实际转过角度 `float`（度） |
| `corner` | `corner(direction=None, min_conf=0.0)` | 读取最新一帧的直角拐角检测结果（不等待）。 | `dict | None` |
| `wait_corner` | `wait_corner(direction='right', within_mm=220.0, min_y=0.5, min_conf=0.35, seen=3, timeout=20.0)` | `seek_corner` 底层等待函数：只对递增视觉帧号 `seq` 计数防重复。 | `dict | None` |
| `line_band` | `line_band(min_conf=0.30)` | 读取最新一帧**抗干扰黑胶带**检测结果（需开 `"line"` 开关，已统一替换旧版质心检测，滤除圆环、中心数字、彩色物料与贴边场外黑缝）。 | `dict | None`（含 `offset/far_offset/y_bottom/y_top/span_y/width_frac/angle_deg/conf/rows`） |
| `CORNER_*` 常量 | `CORNER_TRACK_SPEED_MM_S` / `CORNER_TRIGGER_DIST_MM` / `CORNER_TRIGGER_MIN_Y` / `CORNER_AXLE_OFFSET_MM` / `CORNER_LATENCY_COMP_MM` / `CORNER_FALLBACK_FORWARD_MM` | 直角弯默认参数（均统一从 `params.py` 读取，支持在 `params.json` 覆盖）。 | `float` |

**典型三行写法**：
```python
set_detection("line")
try:
    hit = seek_corner(direction="right")
    advance_to_corner(hit)
    turn_corner(direction="right")
finally:
    disable_detection("line")
```

---

## 九、D 区双边车道陡弯与蓝色启停区（需先 `set_detection("lanes")`）

| 函数 | 签名与默认参数 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `wait_lanes` | `wait_lanes(seen=3, min_conf=0.55, min_width=0.2, max_width=0.78, require_ir_lost=False, ir_bits=(0,1,2,3,4), min_mm=0.0, dual_memory_sec=3.0, timeout=30.0)` | **单线→双线交接**：等待脚下红外脱单黑线（`require_ir_lost=True`）且视觉连续 `seen` 帧稳定看到 D 区双边车道线。 | 车道字典 `dict` 或 `None` |
| `follow_lanes` | `follow_lanes(mm=None, sec=None, v=0.09, target=0.0, k=1.8, lookahead=0.25, w_max=0.65, min_conf=0.25, default_width=0.68, lost_time=0.8, timeout=None, until_ir=False, ir_bits=(2,), min_mm=0.0, stop_on_finish=False, then_track=False)` | **D 区双边视觉循迹**：双边居中 + EMA 记忆车道宽度（急弯单边出画自动重构虚拟中心）+ 中距斜率前馈与弯道降速；`stop_on_finish=True` 时看到蓝色终点区即退出交接。 | 实际走过距离 `float`（mm） |
| `enter_finish_zone` | `enter_finish_zone(v=0.09, k=1.6, w_max=0.55, stop_top_y=0.72, extra_mm=120.0, seek_mm=220.0, max_mm=650.0, timeout=12.0)` | **终点蓝框精准入框**：视觉瞄准蓝色启停区质心推进至远边到位，再按地面标定余量（或 `extra_mm`）补直行落座并停车。 | 实际前进距离 `float`（mm） |
| `lanes` | `lanes()` | 读取最新一帧双边车道线结果（含 `left/right/center/width/confidence/lookahead`）。 | `dict | None` |
| `finish_zone` | `finish_zone()` | 读取最新一帧蓝色启停区检测结果（含 `offset/top_y/bottom_y/far_dist`）。 | `dict | None` |

---

## 十、五路红外与原始快照

| 函数 / 常量 | 签名 | 作用说明 | 返回值 |
| :--- | :--- | :--- | :--- |
| `ir` | `ir()` | 下位机五路红外位图（`bit0` 最左 ~ `bit4` 最右，`1` 表示压黑线）。 | `int`（0~31） |
| `ir_bits` | `ir_bits()` | 将 `ir()` 展开成 5 个布尔值列表，调试打印更直观。 | `list[bool]` |
| `on_line` | `on_line(bits=(2,), need_all=False)` | 判断指定红外通道是否压线（默认仅认正中通道 `bit2`）；`need_all=True` 要求全部压线。 | `bool` |
| `LINE_BITS` | `(2,)` | 默认认线通道常量（正中那一路）。 | `tuple[int, ...]` |
| `snapshot` | `snapshot()` | 读取最新一帧完整视觉字典（含 `blocks/rings/tags/qr/line/line_band/lanes/finish/corner/seq/w/h/age`）。 | `dict` |

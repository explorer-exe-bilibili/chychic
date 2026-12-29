# 智能搬运小车上位机软件架构流程图与核心算法说明

> 本文档完整阐述本工程的 **五层软件架构**、**人机分工开发模式（人工手写 `mission.py::start_*` + AI 封装 `api.py` 原语）**、**多线程实时调度与热加载安全机制**，以及 **启动区 / A / B / B→C 直角弯 / C / D 区** 的详细算法原理与数学模型。  
> 若需单张独立矢量全景图作为邮件附件或直接预览，请参阅同目录 [architecture_flowchart.svg](./architecture_flowchart.svg)。

---

## 一、系统总体软件架构（人机分工双层解耦）

本系统的核心工程思想是把 **“变化快的比赛战术逻辑”** 与 **“复杂度高的底层视觉/闭环控制算法”** 彻底解耦：

- **人工编写层（`mission.py`）**：只编写 `start_all()`、`start_a()`、`start_b()`、`start_c()`、`start_d()` 等比赛剧本函数，使用直观的顺序阻塞写法组织区域流程与现场参数；
- **AI 封装原语层（`api.py`）**：提供全部可打断的动作原语与感知查询函数（编码器闭环、IMU 航向转向、三点非完整视觉伺服 `align_three`、视觉直角三步过弯、双边车道前瞻循迹等），屏蔽底层传感器融合、防撞安全阀和硬件退化策略；
- **运行时调度层（`teleop.py` + `api_errors.py`）**：统一托管 50Hz 下位机通信主循环、异步视觉推理线程、Web 调试服务、模块热加载以及急停/摇杆瞬时打断；
- **视觉感知与测距层（`vision/`）**：基于 OpenCV + NumPy 的轻量化多任务视觉流水线，配合按需开关 `detect_config` 节省边缘设备算力；
- **通信与硬件层（`mcu.py` + `protocol.py` + `STM32F103C8T6`）**：通过 CRC-16 校验二进制协议在 **MCU 五路红外自主循迹（`LINE_FOLLOW`）** 与 **上位机视觉/速度接管（`MANUAL`）** 之间无缝切换。

### 图 1：系统五层软件架构总览

```mermaid
flowchart TB
    subgraph L1["第一层：比赛策略编排层（人工手写） · mission.py"]
        direction LR
        M_ALL["start_all() 全流程调度"]
        M_A["start_a() A区推方块"]
        M_B["start_b() B区抓物料 + 直角弯"]
        M_C["start_c() C区三环放置"]
        M_D["start_d() D区双边陡弯"]
        M_CFG["enable_detection() 按需开视觉"]
    end

    subgraph L2["第二层：动作与感知原语层（AI 封装提供） · api.py"]
        direction TB
        A_MOTION["基础闭环运动：go / go_mm / track / turn_left / turn_right / push_arc / arc_back_until_line"]
        A_SERVO["视觉伺服核心：_servo 通用回充状态机 / align_three 三点几何对准 / align_material / align_ring"]
        A_NAV["复合导航原语：seek_corner + advance_to_corner + turn_corner / rejoin_line / track_guarded / follow_lanes"]
        A_PERCEPT["感知与防抖查询：wait_qr / wait_block / wait_material / wait_corner / rings / ir / dist_of"]
        A_SAFE["安全中断协议：alive() 轮询打断 + AlignResult 结构化失败原因 + api_errors.Stopped/Aborted"]
    end

    subgraph L3["第三层：运行时调度与热加载层 · teleop.py"]
        direction LR
        T_WEB["HTTP Web 控制台 (/ /demo /mission)"]
        T_ML["MissionLink 剧本线程与命令缓存桥"]
        T_HOT["隔离命名空间热加载 (_reload_api / _load_mission)"]
        T_LOOP["50Hz 实时主控循环 (急停 > 标定 > 剧本pump > 红外 > 手动)"]
        T_VIS["独立视觉推理线程 (_vision_worker)"]
    end

    subgraph L4["第四层：多模态视觉感知与测距层 · vision/"]
        direction LR
        V_PRE["camera / uvc → distortion 去畸变 → detect_config 6项开关"]
        V_DET["qr.py | blocks.py | rings.py | line.py(线/直角/双车道) | tags.py"]
        V_DIST["distance.py：FloorMapper 地面分式测距 + Calib 小孔内参测距"]
    end

    subgraph L5["第五层：通信协议与下位机硬件层 · mcu.py / STM32"]
        direction LR
        C_LINK["mcu.py + protocol.py (CRC16) → SerialLink / BleLink / Android CH340 / SimLink"]
        C_IMU["imu.py：手机陀螺仪重力投影航向积分 (FB_IMU)"]
        C_STM["STM32F103C8T6：五路红外PID循迹 / 双轮编码器闭环 / 丝杆升降 / 300ms看门狗"]
    end

    L1 -->|"仅调用高层阻塞原语 (from api import *)"| L2
    L2 -->|"读写期望速度/模式/视觉快照 (bind _ctl)"| T_ML
    T_WEB -->|"触发 start_xxx / 急停 / 切开关"| T_ML
    T_HOT -.->|"运行前自动编译替换"| L1
    T_HOT -.->|"检测mtime热更新"| L2
    T_ML -->|"50Hz pump() 持续下发"| T_LOOP
    T_VIS -->|"写线程安全快照 _vision"| T_ML
    T_VIS --> V_PRE --> V_DET --> V_DIST
    T_LOOP --> C_LINK <-->|"CMD_VEL/MODE/LIFT ↔ FB_STATE/LIFT"| C_STM
    C_LINK -->|"FB_IMU"| C_IMU --> T_LOOP
```

---

## 二、多线程并发、50Hz 实时调度与热加载安全机制

### 算法与架构设计思路

1. **为什么剧本可以写成阻塞代码而不触发看门狗？**  
   STM32 下位机配置了 **300ms 通信看门狗**（`WDOG_TIMEOUT = 0.300s`），若上位机卡在图像处理或 `sleep` 中断发包，底盘会立刻急停刹车。本系统采用 **三线程解耦**：
   - **主线程（50Hz 确定性控制环）**：每 20ms 严格执行一次优先级仲裁（`急停锁死 > 标定运动 > 剧本 pump > 红外循迹 > 摇杆手动`），并调用 `mcu.poll()` 收取编码器/红外/丝杆遥测与 `mcu.keepalive()`（20Hz 心跳）。
   - **视觉线程（异步推理环）**：独立完成取帧、去畸变、按 `detect_config` 运行视觉算法、标注画面，写入受 `_vision_lock` 保护的最新快照。即使某帧 QR 解码耗时 50ms，也完全不拖慢 50Hz 控制发包。
   - **剧本线程（`mission-xxx`）**：运行 `mission.py` 中的 `start_*` 函数，调用 `api.py` 原语时仅修改 `MissionLink` 中的期望目标（`mode / v / w / lf_speed`），由主线程按 50Hz 持续泵给下位机。

2. **摇杆/急停瞬时打断与 `api_errors.py` 独立隔离设计**  
   - `api.py` 所有循环原语每 20ms 调用一次 `alive()` 检查 `MissionLink._alive` 事件。一旦用户推动网页摇杆、按下急停或点击停止，`MissionLink.stop()` 清除事件并立刻将期望速度置零；剧本线程下一次 `alive()` 立即抛出 `Stopped` 异常并优雅退出。
   - 为支持现场改代码免重启服务，`_reload_api()` 与 `_load_mission()` 会在全新 `types.ModuleType` 命名空间中重新编译执行 `api.py` 与 `mission.py`，成功后再原子替换 `sys.modules`（避免 `importlib.reload` 残留旧函数名，且语法出错不崩主服务）。
   - **关键工程细节**：`Stopped` 和 `Aborted` 被故意抽离到永不热加载的 `api_errors.py` 中，防止热加载重建异常类对象导致 `teleop.py` 的 `except Stopped` 捕获失效。

### 图 2：多线程调度、热加载与急停打断时序流程图

```mermaid
sequenceDiagram
    participant UI as Web 控制台 / 摇杆
    participant Hot as 热加载器 (teleop)
    participant ML as MissionLink & 剧本线程
    participant Loop as 50Hz 主控循环
    participant Vis as 独立视觉线程
    participant MCU as STM32 下位机

    UI->>Hot: 点击执行 /mission?name=all
    Hot->>Hot: 检查 api.py mtime，有变更则新命名空间编译并 bind(_mission_link)
    Hot->>Hot: 新命名空间编译 mission.py，提取 start_all()
    Hot->>ML: 启动 daemon 线程 mission-all，置位 _alive Event

    par 异步视觉采集与推理
        loop 持续取帧
            Vis->>Vis: 读帧 → 去畸变 → 按 detect_config 执行检测 → 地面测距
            Vis-->>ML: 更新受锁保护的 _vision 快照 (含递增帧号 seq)
        end
    and 剧本顺序执行
        loop 原语轮询 (20ms 步进)
            ML->>ML: alive() 检查 _alive 状态
            ML->>ML: 读取 snapshot() / enc() / yaw_deg() / ir()
            ML->>ML: 计算闭环控制量并写入期望 (mode, v, w)
        end
    and 50Hz 确定性通信循环
        loop 每 20ms 严格触发
            Loop->>ML: 若 active() 则调用 pump(mcu)
            Loop->>MCU: 下发 CMD_MODE / CMD_VEL / CMD_LIFT / CMD_PING(20Hz)
            MCU-->>Loop: 回传 FB_STATE(编码器/红外/模式) + FB_LIFT_STATE + FB_IMU
        end
    end

    UI->>ML: 触发急停 / 手动摇杆接管
    ML->>ML: 清除 _alive 并立即置 mode=stop, v=0, w=0
    ML-->>ML: 剧本线程下次 alive() 抛出 api_errors.Stopped 并退出停车
    Loop->>MCU: 下发零速 / ESTOP 锁死底盘
```

---

## 三、整车比赛全流程算法决策（`mission.py::start_all`）

比赛全流程遵循 **「巡航交下位机，作业交上位机，视觉按需开关」** 原则，把有限算力集中在当前区域真正需要的检测项上。

### 图 3：比赛全流程任务执行流程图（启动区 → A → B → 直角弯 → C → D）

```mermaid
flowchart TD
    START(["start_all() 启动"]) --> IMU_INIT["等待陀螺就绪 yaw_ready() + 航向归零 reset_yaw(0.0)"]
    IMU_INIT --> QR_SCAN["启动区扫码 wait_qr(timeout=60)\n(默认仅开启 qr 检测)"]
    QR_SCAN -->|"超时未扫到"| ABORT_QR(["raise Aborted 停车"])
    QR_SCAN -->|"解析出 colors 与 rings"| ZONE_A

    subgraph ZONE_A["A 区：红黄方块清障 · start_a()"]
        direction TB
        A1["enable_detection('blocks')\ngo_mm(30) → track() 沿黑线巡航"]
        A2["wait_block('yellow', min_width=0.10, seen=3)"]
        A3["approach_until('yellow', width_frac=0.30)\n比例视觉瞄准贴近"]
        A4["push_arc(deg=90, v=0.10, w=0.45, sign=+1)\n左转圆弧将黄块推向赛道左侧"]
        A5["arc_back_until_line(min=55°, bits=(1, 2))\n反向圆弧倒回，红外压线交回 track()"]
        A6["wait_block('red') → approach_until('red')\n→ push_arc(sign=-1 右转推向右侧)\n→ arc_back_until_line(bits=(2, 3))"]
        A7["track() 稳线 0.8s → disable_detection('blocks')"]
        A1 --> A2 --> A3 --> A4 --> A5 --> A6 --> A7
    end

    ZONE_A -->|"track() 红外循迹开往 B 区"| ZONE_B

    subgraph ZONE_B["B 区：三物料抓取 + B→C 90°直角弯 · start_b(colors)"]
        direction TB
        B1["enable_detection('blocks') + track()\nwait_material(targets[0], within_mm=340, seen=5)"]
        B2["机位平移对正：turn_left(90) → go_mm(-300)\n→ turn_right(90) → go_mm(350) → turn_left(90)\n使三个托盘横向正对车头 (间距 150mm)"]
        B3["前进搜索 wait_material(within_mm=400)\n→ align_three('material', colors=targets, near_mm=20)\n三点几何同时对准三缺口"]
        B4["慢速进叉 go_mm(180, v=0.03) → stop()\ndisable_detection('blocks')"]
        B5["丝杆抬升 lift_to(50) + lift_wait(20.0)\narc_back_until_line(min=45°, bit2防圆环) 失败自动 rejoin_line 兜底"]
        B6["enable_detection('line') 视觉直角三步过弯：\n1. seek_corner('right') 低速寻直角\n2. advance_to_corner() 地面测距直行对转轴\n3. turn_corner('right') 盲转65°+中红外抓新线稳线\ndisable_detection('line')"]
        B1 --> B2 --> B3 --> B4 --> B5 --> B6
    end

    ZONE_B -->|"track() 红外循迹开往 C 区"| ZONE_C

    subgraph ZONE_C["C 区：三圆环精准放置 · start_c()"]
        direction TB
        C1["enable_detection('rings')\n低速循迹 track(5) 直到 len(rings()) >= 2"]
        C2["读取 rings()[1]['dist']+125 直行到位\nturn_left(85) 正对三个靶标 → go_mm(-200) 拉开视野"]
        C3["align_three('ring', near_mm=250, visible_all=True)\n三环同时对准 (地面标定有效区 250mm 处停稳)"]
        C4{"对准是否成功?"}
        C5["编码器直行盲走 PUSH_MM (233mm) 至放置点\nstop() → disable_detection('rings')"]
        C6["丝杆降落 lift_to(0) + lift_wait(10.0) + wait(5)\n倒车脱叉 go_mm(-200) → turn_right(90)"]
        C7["绕出物料后 turn_corner(right, stop_after=True)\n未压线自动 rejoin_line 找回 C→D 单黑线"]
        C1 --> C2 --> C3 --> C4
        C4 -->|"成功 (ok)"| C5 --> C6 --> C7
        C4 -->|"失败 (close_misaligned/lost/timeout)"| C_FAIL(["安全停车退出，不强行前冲"])
    end

    ZONE_C -->|"track() 红外循迹开往 D 区"| ZONE_D

    subgraph ZONE_D["D 区：平行双边陡弯 · start_d()"]
        direction TB
        D1["enable_detection('lanes')"]
        D2["follow_lanes(v=0.10, k=1.2, lookahead=0.35, lost_time=0.8)\n双边居中 + 宽度记忆单边容错 + 切向斜率前馈"]
        D3["disable_detection('lanes') → stop()"]
        D1 --> D2 --> D3
    end

    ZONE_D --> END(["start_all() 正常结束"])
```

---

## 四、核心运动与视觉伺服算法详解（`api.py`）

### 4.1 三点非完整视觉伺服对准（`align_three` + `_servo`）

这是整套上位机最核心的控制算法，用于解决 **B 区三叉口同时铲三物料** 与 **C 区三物料同时精准落三内环** 的耦合对准难题。

#### 1）为什么单点对准会失败？
若只让中间目标居于画面中线（$u_2 \approx 0$），小车可能位于目标连线的左侧并斜着朝右看（存在横向位移 $x \neq 0$ 与航向角 $\phi \neq 0$ 互相抵消）。此时直行必然斜插撞倒立柱物料或导致左右两侧物料偏离圆环。

#### 2）俯角无关的航向角与横向偏差解耦模型
设从左到右检出的三个等距共线特征点归一化横坐标为 $(u_1, u_2, u_3)$，像素坐标为 $(x_i, y_i)$，归一化焦距 $f_n = f_x / (W / 2)$，半跨度 $s = (u_3 - u_1) / 2$。在相机俯角 $\text{pitch}$ 下，三点同时提供两个互补的航向线索：

- **水平透视不对称度**：
  $$\text{skew} = u_2 - \frac{u_1 + u_3}{2}, \qquad \hat{\psi}_{\text{skew}} = \frac{f_n \cdot \text{skew}}{\max(s^2, 0.06)} \approx \cos(\text{pitch}) \cdot \tan(\phi)$$
- **画面连线倾角**：
  $$\text{tilt} = -\frac{y_3 - y_1}{x_3 - x_1} \approx \sin(\text{pitch}) \cdot \tan(\phi)$$

将两者正交合成，即可消去未知相机俯角 $\text{pitch}$，得到鲁棒的航向估计（边缘畸变导致两者反号时以更稳定的 `tilt` 为准），再经一阶低通滤波平滑（$\alpha = 0.45$）：
$$\hat{\psi} = \text{sgn} \cdot \sqrt{\hat{\psi}_{\text{skew}}^2 + \text{tilt}^2} \approx \tan(\phi)$$

结合中心目标视角 $u_2 / f_n \approx -x/Z - \phi$，分离出归一化横向偏移：
$$\hat{e}_{\text{lat}} = -\left(\frac{u_2}{f_n} + \hat{\psi}\right) \approx \frac{x}{Z}$$

#### 3）平滑非完整对接律与视野护栏
接近阶段采用无分段跳变的非完整对接控制律：
$$e_{\text{ctrl}} = k_a \cdot \frac{u_2}{f_n} + \text{clip}(k_p \cdot \hat{\psi},\; -0.26,\; +0.26), \qquad 0 \le k_p \le 0.70\,k_a$$
由于 $k_p < k_a$，理论上小车在逼近过程中横向误差与航向误差按 $(Z/Z_0)^\alpha\;(\alpha > 1)$ 同步指数收敛；同时设置 **边缘视野护栏**：当左侧目标 $u_1 < -0.68$ 或右侧目标 $u_3 > +0.68$ 时，线性衰减把边环甩出视野方向的转向指令，防止大角度修正丢环。

#### 4）防模糊脉冲寻环与近距防撞安全阀（`_servo` 状态机）
- **脉冲防模糊寻环**：当 C 区 `visible_all=True` 仅见 1~2 个环时，判断缺失环号与斜顶出界方向，采用 **「轻转 0.28s + 停稳 0.20s 抓清晰帧」** 的脉冲搜索，防止 5~6Hz 视觉帧率下连续高速旋转造成运动模糊。
- **近距防撞安全阀**：当距离判据 `done()` 已满足，但 `|u2|`、`|\text{skew}|`、`|\hat{\psi}|`、`|\text{tilt}|` 未全部落入容差时，**严禁继续前进**：
  - 若为**纯航向微偏**（`|\hat{e}_{\text{lat}}| \le 0.075`）：执行「小脉冲原地微调（0.07~0.16s）+ 停稳 0.24s 采清晰帧」闭环摆正；
  - 若存在**真实横向偏差**：自动执行 **三点掉头重对**（先按反打方向与当前歪角补偿原地偏转 → 编码器直退 `170mm` → 停稳看一帧决定是否回正航向 → 重新接近），最多重试 3 次，仍不达标则返回 `AlignResult(False, "close_misaligned")` 交由剧本安全决策。

### 图 4：`align_three` + `_servo` 视觉伺服与安全防撞状态机流程图

```mermaid
flowchart TD
    S_IN(["进入 align_three / _servo 闭环"]) --> S_GET["读取最新视觉快照，提取 0~3 个目标"]
    S_GET --> S_CHK0{"目标数量?"}

    S_CHK0 -->|"0 个目标"| S_LOST{"丢失时间 > lost_time?"}
    S_LOST -->|"是"| R_LOST(["停车返回 AlignResult: lost"])
    S_LOST -->|"否"| S_SWEEP["沿最后消失侧原地低速搜索 search_w"] --> S_GET

    S_CHK0 -->|"C区要求3环但仅见1~2环且未贴近"| S_PULSE["判断缺环方向(含顶部斜出界修正)\n执行脉冲寻环: 轻转0.28s + 停稳0.20s防糊"] --> S_GET

    S_CHK0 -->|"有效目标 (3点融合 / 1~2点退化)"| S_EST["计算解耦状态:\nyaw_est = hypot(yaw_skew, tilt) + EMA\nlat_est = -(u2/f_n + yaw_est)\nerr = k_a*(u2/f_n) + clip(k_p*yaw_est) + 边缘护栏"]
    S_EST --> S_DONE{"距离判据 done() 是否已够近?"}

    S_DONE -->|"未够近"| S_AIM{"|aim_err| > aim_first?"}
    S_AIM -->|"偏差过大"| S_SPIN["原地先摆正车头 spin_w(跨静摩擦死区)"] --> S_GET
    S_AIM -->|"偏差可控"| S_ADV["按误差比例降速前进 v(err) + 转向 _steer(err)"] --> S_GET

    S_DONE -->|"已够近 (禁止再前冲!)"| S_ALIGN{"aligned 全容差满足?\n(|u2|, |skew|, |yaw|, |tilt|)"}
    S_ALIGN -->|"全部满足"| S_SETTLE["停车等待连续 settle=3 帧达标"]
    S_SETTLE -->|"达标"| R_OK(["返回 AlignResult: ok"])
    S_SETTLE -->|"未满3帧"| S_GET

    S_ALIGN -->|"未对正"| S_PURE{"是否纯航向微偏?\n(|lat_est| <= 0.075)"}
    S_PURE -->|"是 (且未超微调时长)"| S_JOG["小脉冲原地微调(0.07~0.16s)\n+ 停稳0.24s等无模糊清晰帧"] --> S_GET
    S_PURE -->|"否 (存在横向偏差)"| S_RETRY{"重试次数 < backoff_max(3)?"}
    S_RETRY -->|"否"| R_MIS(["紧急停车返回: close_misaligned"])
    S_RETRY -->|"是"| S_3PT["三点掉头重对:\n1. 按 lat_basis + unwind 反打偏转\n2. 编码器直退 go_mm(-170)\n3. 停稳读帧检查是否已拉平，未平则回转"] --> S_GET
```

---

### 4.2 双传感器闭环运动原语（编码器 + 手机 IMU）

- **编码器定距直行与航向保持（`go_mm`）**：按 `TICKS_PER_METER` 实时计算左右轮平均位移，末端 60mm 内线性减速（保留 ≥40% 且高于底盘静摩擦死区），同时监控左右轮差值 `turned_deg(enc0)`，当直行航向漂移超过 `0.3°` 时自动叠加比例纠偏角速度 `w_cmd`，彻底解决两轮电机微弱不均导致的跑偏。
- **陀螺仪/编码器自适应转向（`turn_left` / `turn_right`）**：
  - `imu.py::YawTracker` 用低通滤波后的加速度计向量估计真实重力竖直轴 $\hat{g}$，将三维陀螺仪角速度投影至竖直轴 $\omega_z = \vec{\omega} \cdot \hat{g}$ 积分航向，手机斜装也能精准测角；上电静置攒 400 样本自动消除零漂；首次转向若发现方向与命令相反自动翻转 `sign`。
  - 当电脑 BLE 直连无手机 IMU 时，`turn_sensor()` 自动无缝回退至编码器差速闭环，剧本零修改。
- **A 区圆弧推块与回线（`push_arc` + `arc_back_until_line`）**：原地转无法给方块施加横向位移，因此以带线速度的圆弧切入推离赛道；推完后反向倒退圆弧，转够最小角度 `min_deg` 避免被旧线误触发，一旦指定红外通道压线即刻停车并 `track()` 交还下位机循迹。
- **抗干扰视觉限角找线上线（`rejoin_line` + `track_guarded`）**：
  - 针对 B 区抓完物料回线（防左下圆环误触）、C→D 盲走绕料回线偏移、以及网页手动基础循迹勾选「脱线相机找线」（`/lf/recover`）时的脱线自救，构建三阶段纯编码器闭环：**① 临时开启 `"line"` 开关并在 `±max_deg`（默认 90°~110°，杜绝 180° 掉头逆行）内脉冲慢扫防模糊 → ② 视觉伺服引导低速前进逼近黑胶带（黑线滑出画面底部盲区时慢补最多 150mm） → ③ 五路红外连续确认压线后交还下位机低速稳线，退出自动还原检测开关**。
  - 视觉底座 `vision/line.py::detect_line_band` 先裁 ROI 再单次缩放到 320px 宽（电脑 ~2.2ms、手机 ~7~12ms），结合单带宽度、圆环分叉行拒识、左右双侧亮白底对比度与低色度无彩色校验，彻底过滤圆环、数字 `1/2/3`、夹持中的彩色物料与场外贴边黑缝。
- **B→C 视觉直角三步闭环（`seek_corner` → `advance_to_corner` → `turn_corner`）**：
  1. 低速循迹逼近，需连续 3 个**不同视觉帧号 `seq`** 均检测到有效右直角且进入触发距离（`≤ 220mm` 或兜底 `y_frac ≥ 0.52`），避免缓存帧重复计数；
  2. 按公式 `forward_mm = dist + AXLE_OFFSET(150mm) - LATENCY_COMP(15mm)` 用 `go_mm` 精确将驱动轮轴心送至直角交点正上方；
  3. 调用 `turn_until_line` 先高速盲转 `65°` 越过旧直道，再降速搜线，正中红外（bit2）压到新直道立即停转并交回下位机稳线 1.0s。
- **D 区双边车道前瞻循迹（`follow_lanes`）**：
  - 双边同时可见时取参考行中心 `center = (left + right)/2`，并以指数滑动平均持续更新当前车道半宽记忆 `lane_w`；
  - 急弯导致单侧黑线短暂出画时，自动用 `left + lane_w` 或 `right - lane_w` 重构虚拟中心，不丢弯、不画龙；
  - 控制信号融合 **近距居中误差** 与 **中距切向斜率前馈**（`sig = 2.5 * near_err + 4.5 * lookahead * (far_err - near_err)`），并随弯道曲率自动降速至安全区间。

---

## 五、多模态视觉感知与测距流水线（`vision/`）

### 图 5：视觉线程处理与双级测距流水线流程图

```mermaid
flowchart LR
    CAM["摄像头采集\n(UVC / V4L2 / MJPEG)"] --> UND["去畸变 Undistorter\n(按首帧分辨率缩放 newK\n并同步 distance.set_matrix_override)"]
    UND --> SW{"detect_config\n线程安全按需开关"}

    SW -->|"qr=True\n(每5帧且未扫码)"| M_QR["QRReader 多级变体链\n原图 → 四边形透视矫正\n→ 2x放大/高斯/Otsu/自适应阈值\n(80ms 时间预算)"]
    SW -->|"blocks=True"| M_BLK["BlockDetector\n双段红色HSV合并\n+ 蓝区合并后按轮廓内H中位数\n稳定区分深蓝/浅蓝\n+ 面积/填充率/贴边过滤"]
    SW -->|"rings=True"| M_RNG["RingDetector\n1. 白纸低色度数字锚点\n2. 40射线最内连续环带径向验证\n3. 多角度/压缩比 24x24 模板认号\n4. 三点共线等距+EMA / 梯度投票回退"]
    SW -->|"line=True"| M_LN["LineDetector\n1. detect_line_band 320px抗干扰黑带(排圆环/物料/贴边)\n2. detect_corner L型直角四重校验\n(主干/横臂/65~115°/压线/断头白底)"]
    SW -->|"lanes=True"| M_LANE["detect_dual_lanes\n自适应Canny + 跳过车头黑块\n+ 逐行暗带追踪 + 鲁棒曲线拟合内沿\n+ 自适应参考行 + 上半画面前瞻"]
    SW -->|"tags=True"| M_TAG["TagDetector\nArUco tag36h11 + 亚像素角点精修"]

    M_BLK --> DIST
    M_RNG --> DIST
    M_LN --> DIST
    M_TAG --> DIST

    subgraph DIST["双级高精度测距 · vision/distance.py"]
        direction TB
        D1["优先：FloorMapper 地面单应分式映射\nD = (a·v + b) / (c·v + 1)\n(底边归一化行号 v，吸收斜装俯角与高度)"]
        D2["其次：Calib 小孔成像内参测距\nZ = fx · W_real / w_px\n(支持分辨率缩放与去畸变等效 fx)"]
    end

    M_QR --> SNAP["更新 _vision 快照\n+ 绘制 Web 叠加帧"]
    M_LANE --> SNAP
    DIST --> SNAP
```

### 各视觉模块关键算法亮点总结

| 模块 | 解决的赛场痛点 | 核心算法手段 |
| :--- | :--- | :--- |
| **二维码 `qr.py`** | 手机屏幕反光、摩尔纹、斜拍导致 OpenCV 直接解码失败 | 从廉价到昂贵的渐进预处理链（原图 → 定位四边形透视拉正 2x → 降采样 960 宽后依次尝试放大、高斯去摩尔纹、Otsu、多窗口自适应二值化），设置 80ms 预算不卡线程；支持官方规则映射顺序配置 `RING_ORDER`。 |
| **物块检测 `blocks.py`** | 暖白灯光下 RGB 失效；深蓝/浅蓝光照下亮度反光易混淆；高处横幅/背景误检 | 全 HSV 检测 + 红色跨 0° 双段掩膜合并；先合并蓝色掩膜避免单物体出双框，再计算轮廓内部蓝色像素 **H 色相中位数**区分深浅蓝（对乘性照度与白光反光不敏感）；支持 Web 标定页现采 `color_calib.json` 覆盖。 |
| **圆环识别 `rings.py`** | 彩色物料顶孔易被霍夫圆误认；水磨石地面斑点拉爆外半径；斜视压缩+部分遮挡 | ① 利用白纸外围低色度（chroma ≤ 52）直接从源头剔除彩色物料顶孔；② 沿 40 方向径向找暗谷并聚类取**最内侧连续环带簇**，切掉靶标外地面噪声，辅以象限覆盖与对径成对校验排除偏心点；③ 预生成 -24°~+24°、0.7~1.5 横向压缩比的 24×24 归一化数字模板，单次矩阵乘（<0.03ms）实现 1/2/3 联合认号；④ 极模糊时自动回退至低分辨率梯度投票。 |
| **直角弯与抗干扰黑带 `line.py`** | 普通拐角容易把大圆弧、十字路口或车头阴影误认为 90° 直角；脱线找线时易误认圆环、数字、彩色物料与贴边黑缝 | 直角弯：ROI 避开底部车头与顶部场外 → 底部连通竖直黑线主干 + 横臂四重校验（夹角 65°~115°、交点压线、上方白底断头、排除 T 路口）。抗干扰黑带 `detect_line_band`：先裁 ROI 缩至 320px 宽 → 宽度过滤 + 分叉行拒识圆环 + 左右双侧亮白底拒识贴边黑缝 + 低色度校验拒识彩色物料。 |
| **双边陡弯 `line.py::detect_dual_lanes`** | D 区窄走廊急弯单边出画面、底部车体黑块遮挡、断档误拼曲线 | 向量化跳过底部车体暗行 → 自适应 Canny + 逐行提取黑带内沿 → 向上追踪最长连续段做鲁棒曲线拟合 → 自底向上搜索合法双边参考行（间距 0.15~0.69），失败则保留更强单边，同时提取上半画面中距前瞻中心供急弯提前切入。 |
| **地面测距 `distance.py`** | 相机 35° 斜装时，传统宽度小孔测距存在斜距缩短与画面边缘径向虚胖误差 | 通过 3 点实测标定最小二乘拟合分式单应映射 $D = \frac{a v + b}{c v + 1}$（$v$ 为目标触地底边归一化行号），将相机高度、俯角与畸变全部隐式吸收，仅在标定有效区间内输出，越界自动返回 `None` 触发安全回退。 |

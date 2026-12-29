# 智能搬运小车上位机算法工程（Host）

本项目是基于 **STM32F103C8T6 下位机 + Python 上位机（视觉感知 / 闭环运动控制 / Web 遥控与调试）** 的竞赛智能小车上位机工程。

> **架构流程图与详细算法说明**：请参阅同目录下的 [ARCHITECTURE.md](./ARCHITECTURE.md)（含 5 张 Mermaid 架构/算法流程图与完整数学原理推导）、[API_REFERENCE.md](./API_REFERENCE.md)（`api.py` 全部剧本原语函数对照速查手册），以及可直接预览/附带提交的矢量总图 [architecture_flowchart.svg](./architecture_flowchart.svg)。

---

## 一、核心设计思想：人机分工的「双层解耦」架构

本工程在软件架构上采用 **「策略编排层（人工手写）」与「原语能力层（AI 封装提供）」严格解耦** 的设计理念：

| 分层 | 核心文件 | 维护方式 | 核心职责 |
| :--- | :--- | :--- | :--- |
| **比赛策略编排层** | `mission.py` | **人工手写 `start_*` 函数** | 负责比赛全流程与各分区（`start_all` / `start_a` / `start_b` / `start_c` / `start_d`）的任务逻辑、顺序决策与现场参数调优。代码按人类直觉写成顺序阻塞风格，不碰串口、线程或底层图像细节。 |
| **动作与感知原语层** | `api.py` | **AI 封装与迭代维护** | 对 `mission.py` 提供统一、可打断、闭环可靠的原子操作原语（如 `go_mm`、`turn_left`、`align_three`、`seek_corner`、`follow_lanes`、`wait_qr` 等），把 PID/非完整对接律、防撞保护、传感器回退和异常检测全部封装在内。 |
| **运行时调度层** | `teleop.py` + `api_errors.py` | 框架支撑 | 维护 **50Hz 下位机通信主循环**、**独立视觉推理线程**、**Web 实时监控与调参界面**、**热加载机制**（改完 `mission.py` / `api.py` 无需重启服务立即生效）以及**摇杆/急停瞬时打断机制**。 |
| **视觉感知与测距层** | `vision/*.py` | 算法模块 | 提供去畸变、按需检测开关（`detect_config`）、二维码、HSV 物块、同心圆环+数字认号、90° 直角拐点、双边车道线、AprilTag 及地面单应分式测距（`FloorMapper`）。 |
| **通信与硬件抽象层** | `mcu.py` / `protocol.py` / `link.py` / `ble_link.py` / `imu.py` | 驱动适配 | 封装大端 CRC16 二进制协议、多链路接入（BLE 蓝牙 / USB 串口 / Android 桥 / 仿真模式）及手机陀螺仪重力投影航向积分。 |

### 为什么要这样分层？

1. **赛场调试效率最大化**：比赛现场环境光照、场地摩擦力、物料间距会实时变化。选手只需专注修改 `mission.py` 中几十行直观的 `start_*` 顺序脚本，而复杂的三点视觉对准、脉冲防模糊寻环、直角拐点校验、编码器/陀螺仪自动回退全部沉淀在 `api.py` 中。
2. **阻塞式写法 + 实时不卡死**：`mission.py` 运行在独立剧本线程中，直接写 `go_mm(180)` → `wait(0.5)` → `turn_left(90)`；而 `teleop.py` 的 50Hz 主循环通过 `MissionLink.pump()` 持续向下位机发包，确保 STM32 300ms 通信看门狗绝不误刹车。
3. **热加载与安全隔离**：每次点击执行任务，`teleop.py` 自动检测 `api.py` 修改时间并在全新命名空间中热加载编译，同时将 `Stopped` / `Aborted` 异常类独立在永不热加载的 `api_errors.py` 中，保证热更新后急停/摇杆接管依然能够准确捕获并停车。
4. **上下位机职责分明**：常规黑线巡航交由 STM32 下位机五路红外 PID 自主执行（`track()`），脱离黑线的精细视觉作业（A 区推块、B 区抓取、C 区放环、D 区双边陡弯）切换至上位机闭环接管（`MANUAL` 模式），兼顾高频实时性与高层视觉智能。

---

## 二、比赛任务与核心算法总览

完整任务入口为 `mission.py::start_all()`，按赛题顺序依次执行 **启动区 → A 区 → B 区 → B→C 直角弯 → C 区 → D 区**：

| 阶段 | 入口函数 | 启用视觉项 | 核心算法思路（详见 [ARCHITECTURE.md](./ARCHITECTURE.md)） |
| :--- | :--- | :--- | :--- |
| **启动区** | `start_all()` | `qr`（默认） | 陀螺仪初始化归零（`yaw_ready` + `reset_yaw`），通过 `wait_qr()` 的多级预处理链（原图→透视矫正→放大/高斯/Otsu/自适应二值化，80ms 预算）读取任务码（如 `123+123`），解析 B 区抓取颜色顺序与 C 区圆环映射。 |
| **A 区：清障推块** | `start_a()` | `blocks` | 下位机红外循迹寻找黄/红方块（`wait_block` 连续帧防抖）→ `approach_until` 视觉比例瞄准贴近 → **圆弧推块** `push_arc`（带线速度切入避免原地转推不走，红块右转推向右、黄块左转推向左）→ **反向圆弧回正抓线** `arc_back_until_line`（转够最小角度后红外压线即交回下位机循迹）。 |
| **B 区：三物料抓取** | `start_b()` | `blocks` | 循迹接近最先入画物料（`wait_material` + 地面标定测距）→ 机位调整与 90° 左转使三托盘横向排开 → **`align_three("material")` 三点几何对准** → 编码器慢速进叉 `go_mm(200)` → 丝杆升降 `lift_to(50)` 抬起 → 反向圆弧回线（`min_deg=45°` + `bit2` 防抖避开左下圆环，未压线自动 `rejoin_line` 视觉兜底）。 |
| **B→C：90° 直角弯** | `start_b()` 尾段 | `line` | **视觉直角三步闭环**：`seek_corner`（低速循迹 + L 型黑线主干/横臂四重校验：夹角 65°~115°、交点压线、拐点上方白底断头、排除 T 路口）→ `advance_to_corner`（按地面标定距离 + 轮轴偏置 - 延迟补偿直行对准转轴）→ `turn_corner`（盲转避开旧线后正中红外压新线即停并低速稳线）。 |
| **C 区：三圆环放置** | `start_c()` | `rings` | 循迹至视野出现 ≥2 个靶标 → **白纸低色度数字锚点 + 40 方向连续环带径向验证 + 旋转/压缩模板认号**识别 1/2/3 号环 → 前移并左转正对三环 → **`align_three("ring", visible_all=True)` 三环精确对准**（含脉冲防模糊寻环、边缘视野护栏、纯航向点动微调、横向三点掉头重对）→ 在地面标定有效距离（250mm）对准后编码器盲走至放置点 → 丝杆降落 `lift_to(0)` → 倒车脱叉绕开物料后右转回线，未压线自动 `rejoin_line` 相机拉回 C→D 单黑线。 |
| **D 区：双边陡弯** | `start_d()` | `lanes` | 开启双边车道线检测 → `follow_lanes`（自适应 Canny + 逐行暗带追踪 + 二次/一次鲁棒拟合内沿）→ 双边可见时取中心并 EMA 更新车道宽度记忆，急弯单边出画时用「记忆宽度 + 可见边」重构虚拟中心，结合中距斜率前馈与弯道自动减速平稳过弯。 |

---

## 三、工程目录结构

```text
host/
├── mission.py                 # 【人工编写】比赛剧本：start_all / start_a / start_b / start_c / start_d
├── api.py                     # 【AI 封装】剧本原语库：运动控制、视觉伺服 align_three、直角弯、车道循迹、感知查询
├── api_errors.py              # 剧本控制异常（Stopped / Aborted），独立永不热加载以保证异常身份一致
├── teleop.py                  # 主入口：50Hz 控制主循环、MissionLink 桥接、视觉线程、热加载、黑匣子与 HTTP 服务
├── web_pages.py               # Web 前端页面模板（主遥控页 / 标定页 / 中期考核调试页，含视频预览开关与故障告警）
├── mcu.py                     # STM32 高层接口（IDLE / LINE_FOLLOW / MANUAL / ESTOP 模式与丝杆控制）
├── protocol.py                # 上下位机大端二进制协议与 CRC-16/CCITT-FALSE 编解码
├── link.py                    # 通信链路抽象：SerialLink（串口/TCP 桥）与 SimLink（无硬件仿真）
├── ble_link.py                # Windows/通用平台 BLE 蓝牙直连链路（asyncio 后台收发 + 自动重连）
├── android_ch340.py           # Android 端 USB CH340 串口直连驱动
├── imu.py                     # 手机 IMU 航向跟踪器（加速度计低通估重力轴 + 陀螺投影积分 + 静置零偏估计）
├── params.py / params.json    # 全车实测物理参数与赛场高频微调参数（启动自动覆盖）
├── floor_calib.json           # 地面单应分式测距标定结果（底边归一化行号 → 真实毫米距离）
├── calibration_result.npz     # 相机内参与畸变系数标定结果（OpenCV 棋盘格标定）
├── start_teleop.ps1 / .bat    # Windows 一键启动脚本（自动扫描相机并打开 Web 控制台）
├── requirements.txt           # Python 依赖清单
├── README.md                  # 本工程说明文档
├── API_REFERENCE.md           # api.py 剧本原语函数对照与速查手册
├── ARCHITECTURE.md            # 软件架构流程图（Mermaid）与详细算法思路说明
├── architecture_flowchart.svg # 独立高清晰度软件架构与算法总流程图（可直接预览/作为邮件附件）
├── vision/                    # 视觉感知子系统
│   ├── detect_config.py       # 线程安全的 6 项视觉检测按需开关（line/tags/qr/blocks/rings/lanes）
│   ├── camera.py / uvc.py     # 摄像头采集（V4L2 / DirectShow / MJPEG / libuvc）
│   ├── distortion.py          # 相机实时去畸变与等效内参同步
│   ├── distance.py            # 双级测距：FloorMapper（地面分式映射）+ Calib（小孔内参测距）
│   ├── qr.py                  # 任务二维码多级变体识别与规则解析
│   ├── blocks.py              # 多颜色 HSV 物块检测（双段红 + 轮廓内 H 中位数深浅蓝分离）
│   ├── rings.py               # C 区同心圆环靶标检测（白纸数字锚点 + 连续环带验证 + 模板认号）
│   ├── line.py                # 抗干扰单黑带检测(LineDetector) + 90° L 型直角拐点检测 + D 区双边车道线追踪
│   └── tags.py                # AprilTag (tag36h11) 检测与亚像素角点测距
└── tools/                     # 标定、自检与离线回归测试工具集
    ├── bringup.py             # 整车联调与轮距/编码器标定脚本
    ├── calibrate_camera.py    # 相机棋盘格内参/畸变标定工具
    ├── calib_floor.py         # 三点地面单应分式测距标定工具
    ├── color_tune.py          # HSV 颜色阈值现场调试工具
    ├── lift_calib.py          # 丝杆升降每毫米脉冲标定工具
    ├── ring_lab.py            # C 区圆环检测离线批量验证与可视化实验室
    ├── selfcheck.py           # 链路与遥测自检工具
    └── test_*.py              # 协议、三点对准、直角弯、双边车道、圆环、二维码等单元测试
```

---

## 四、快速开始与运行方式

### 1. 环境依赖

- Python 3.10+
- 依赖安装：

```bash
pip install -r requirements.txt
# 视觉模块依赖 OpenCV（Windows/桌面端可 pip install opencv-python；ARM64 手机建议 apt install python3-opencv）
# 若使用电脑 BLE 蓝牙直连下位机，需额外安装 bleak：
pip install bleak
```

### 2. 启动上位机服务

**Windows 一键启动（推荐，默认 BLE 直连小车并扫描相机）：**

```powershell
.\start_teleop.ps1
# 无硬件仿真预览 Web UI 与视觉：
.\start_teleop.ps1 -Port sim
# 指定 USB 串口：
.\start_teleop.ps1 -Port COM3
```

**通用命令行启动（Linux / 手机 chroot / Windows）：**

```bash
# 连接手机蓝牙桥 TCP 端口 + USB 摄像头
python3 teleop.py --port socket://127.0.0.1:9000 --camera uvc --cam-size 1280x720

# 本地仿真模式 + 测试视频回放
python3 teleop.py --port sim --camera logs/output.mp4
```

启动后在浏览器访问 `http://<本机IP>:8000/` 即可进入遥控/比赛控制台（`/demo` 页面提供实时视觉调试与 6 项检测开关控制）。

### 3. 上场前标定流程

1. **底盘与丝杆标定**：运行 `tools/bringup.py` 和 `tools/lift_calib.py`（或在 Web 标定页完成），标定结果自动写入 `params.json`（当前实测：`TICKS_PER_METER=7357.9`、`WHEEL_BASE=0.237`、`LIFT_COUNTS_PER_MM=88.04`、`LIFT_MAX_MM=90`）。
2. **相机内参标定**：运行 `tools/calibrate_camera.py` 生成 `calibration_result.npz`，`teleop.py` 启动后自动启用去畸变并同步等效内参。
3. **地面距离标定**：运行 `tools/calib_floor.py` 采集 3 个实测距离点（如 250 / 320 / 400mm），生成 `floor_calib.json`。
4. **现场色域标定**：可在 Web 标定页取样保存 `color_calib.json`，无需修改代码即可覆盖 `vision/blocks.py` 的默认 HSV 区间。

---

## 五、二次开发规范（编写 `mission.py`）

编写或修改 `mission.py` 中的 `start_*` 函数只需遵守三条规则：

1. **只调用 `api.py` 导出的原语**（以及 `enable_detection` / `disable_detection` 开关），不直接操作串口或自建线程；
2. **自定义 `while` 循环内每圈必须调用 `alive()`**（或阻塞原语），确保摇杆接管与急停能够瞬时打断；
3. **退出即停车**：函数正常 `return` 或 `raise Aborted("原因")` 均会自动触发停车并汇报状态到 Web 状态栏。

---

## 六、提交材料对照清单

根据算法部分提交要求，打包提交时可直接包含以下内容：

- [x] **代码工程文件**：完整 `host/` 上位机算法代码工程压缩包（下位机 STM32 代码单独审核，不包含在本包中）
- [x] **软件架构流程图与详细算法思路**：
  - [ARCHITECTURE.md](./ARCHITECTURE.md)（包含 5 张结构化 Mermaid 流程图与完整算法文字说明，可在 Typora / VS Code 中直接导出为 PDF）
  - [architecture_flowchart.svg](./architecture_flowchart.svg)（独立矢量软件架构总流程图，浏览器直接打开即可查看或转存高清 PNG）
- [ ] **邮件发送提醒**：发送至 `m13917054756_1@163.com`，并在邮件正文/主题中注明 **队伍名 + 成员姓名**。

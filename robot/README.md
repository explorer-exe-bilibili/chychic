# 智竞杯 · 算法骨架

针对 **第二届"智竞杯"东华大学机器人大赛 / RoboMaster 2027 机甲大师校内赛** 的算法侧起始工程。
上位机 ARM64 Linux（树莓派 / RK3588）跑视觉与决策，下位机 STM32 跑电机闭环与传感器采集。

> 这不是能直接拿冠军的成品，是一个**正确的起点**：协议、网页遥控、比赛剧本、安全兜底都在位了，
> 剧本和场地参数往里填就行，不用从零搭架子。

## 5 分钟跑起来（不用任何硬件）

```bash
cd host
pip install pyserial numpy          # 视觉部分另见 requirements.txt
python3 tools/test_protocol.py      # 先验协议，全部 PASS
python3 teleop.py --port sim --camera ""
```

浏览器打开 <http://127.0.0.1:8000>。仿真链路会假装有个下位机，用来验证
**网页遥控 + 剧本线程 + 50 Hz 下发链路**是否正常，不代表实际控制效果。

## 接上真车

```bash
python3 teleop.py --port /dev/ttyUSB0                # 正常
python3 teleop.py --port /dev/ttyUSB0 --camera 0     # 顺便开相机（uvc / 0 / MJPEG URL）
python3 teleop.py --port /dev/ttyUSB0 --camera ""    # 只跑红外，排查相机
```

手机当主控用 `--port android`，蓝牙模块直连用 `--port ble`。
浏览器里拖摇杆或按 WASD 驾驶，**急停按钮**随时停车。

## 手动遥控（建议先跑这个）

车跑起来以后，笔记本浏览器打开 `http://<车上设备IP>:8000`（本机是 `127.0.0.1:8000`）
就能开。拖摇杆或按 WASD。好处是**不依赖任何第三方库**，而且能同时验证三件事：
串口链路、电机转向、速度环。转向反了就在 `stm32/app/Inc/chassis_config.h` 里改极性，
不用等算法。

安全设计：浏览器 20 Hz 上报，**超过 0.8 s 没有指令自动停车**——拔网线、
关笔记本、切 Wi-Fi 都不会失控。服务端还有一层限幅，前端改参数也超不过
`--v-max / --w-max`。

## 目录

以下路径都相对仓库根目录。**运行路径**只有 `teleop.py` 和它 import 的模块；
`line_follow.py`、`pid.py`、`tools/lane_demo.py` 是 PC 端离线调参用的，运行时不加载。

```
robot/docs/protocol.md    通信协议（帧格式、消息、安全规则）
host/
  teleop.py               唯一运行入口：网页遥控 + 50Hz 主循环 + 剧本线程
  mission.py              比赛剧本 start_a/b/c/d/all，跑在独立线程
  api.py                  剧本原语（动作 / 感知 / 对准 / 升降），剧本只调这里
  api_errors.py           剧本用的 Aborted / Stopped 异常
  params.py               **全车硬件参数，实测后只改这里**
  protocol.py             编解码 + CRC16（与固件逐位一致）
  link.py                 串口链路 / 仿真链路
  imu.py                  手机 IMU 航向（btbridge 转发）
  android_ch340.py        Android 用户态 CH340 驱动（手机当主控时用，见 robot/docs/android-main.md）
  line_follow.py          离线调参工具（非运行路径），PC 端视觉循迹控制器
  pid.py                  离线调参工具（非运行路径），PID + 限速器
  vision/                 视觉：line / blocks / rings / qr / tags / camera / distance / distortion / uvc
  tools/                  标定与自检：bringup、calibrate_camera、calib_floor、lift_calib、
                          color_tune、cam_scan、selfcheck、test_protocol、analyze_video、lane_demo
stm32/
  app/…                   应用层（协议 / 底盘 / 循迹 / 升降 / 看门狗）
  bsp/…                   板级支持包（电机、编码器、红外、丝杆）
  tests/                  主机端单元测试
  CMakeLists.txt          CMake 构建文件（CubeMX 生成 + 手工维护）
```

## 数据流

```
浏览器（摇杆 / 剧本按钮）
        │
        ▼
   teleop.py ──► protocol ──► STM32（五路红外循迹闭环 / 轮速环 / 升降 / 看门狗）
        ▲
        │ 50Hz CMD_VEL + 20Hz CMD_PING
        │
   api.py 原语 ◄── mission.py（start_a/b/c/d/all）
        ▲
        │
   vision（物块 / 圆环 / 二维码 / tag）◄── 相机
```

剧本线程通过 `MissionLink` 只改「期望命令」，严格 50 Hz 下发的是 teleop 主循环。
方向控制全在下位机：上位机只发车体速度或切模式，循迹闭环、轮速环、升降都在 STM32 里。

## 剧本和规则的对应

规则按「启停区 → A 区 → B 区 → C 区 → D 区 → 启停区」推进，上位机这边就是
`host/mission.py` 里的一组 `start_xxx()`：网页上的按钮（或 `POST /mission?name=a`）
拉起一个，跑在独立线程里，摇杆一动或急停一按就整体退出。

| 剧本函数 | 对应任务 | 现在实现到哪 |
|---|---|---|
| `start_a` | A 区：把红 / 黄方块推离赛道 | 参考实现：找块 → 接近 → 圆弧推 → 反向圆弧压线交回循迹；只做了「推离」，没做「绕行」 |
| `start_b` | B 区：把三个物料铲上载物台 | 参考实现：找第一个颜色 → 左转 90° → 走位（距离硬编码）→ `align_three` 三点对准 → 低速进叉 → 抬升 |
| `start_c` | C 区：把物料放进对应圆环 | 做到「三个环一起对准」；降车、倒车放料那几步还注释着，没接通 |
| `start_d` | D 区：两段平行陡弯 | 还没成剧本，现在是临时动作（对准 + 直行一段） |
| `start_all` | 整场：按顺序跑 A→B→C→D | 依次调用上面四个；开局等二维码那段还是注释 |

五个函数都是**起点不是成品**：里面的距离、角度、比例按某次实测 / 视频调的，
换场地要重新标定。

## 立刻要做的三件事

1. **上车标定**（一条命令走完，输出直接抄进 `params.py`）：

   ```bash
   cd host
   python3 tools/bringup.py --port /dev/ttyUSB0
   ```

   依次验：能不能收到状态 → 编码器方向对不对 → 推车一米算 `TICKS_PER_METER`
   → 原地转一圈算 `WHEEL_BASE`。**第一次跑把车架起来**，3、4 步再落地。

2. **对拍协议**：`tools/test_protocol.py` 打的金帧，让下位机逐字节核对。
   两端 CRC 对不上时不要往下做，浪费时间。

3. **可选：PC 端调视觉循迹**（`tools/lane_demo.py`，**不在运行路径上**）：

   ```bash
   python3 tools/lane_demo.py --synthetic          # 合成画面闭环，不用硬件
   python3 tools/lane_demo.py --camera 0 --kp 1.3  # 用笔记本摄像头
   ```

   `LineConfig` 的 `v_cruise` 从 0.25 开始，`kp` 从 1.0 往上加，直到直道能压住线
   又不抖。真车的循迹参数在 `stm32/app/Inc/line_follow_config.h`，这套 PC 端
   调参不影响真车运行。

## 还没做的部分（避免误用）

- **A 区绕行**：现在只有「推离」，规则允许的「从另一侧绕行」还没写。
- **C 区放料**：三个环已能一起对准，但降车、倒车把物料留在环里那几步还没接通。
- **环内数字识别**：`rings()` 的 `number` 是按检测顺序硬编的（`vision/rings.py` 的
  `RING_NUMBERS`），二维码给的环号和画面里的环还没建立对应。
- **D 区寻路**：C→D 直角弯起到终点**禁止贴 tag**，那段只能靠编码器 + 红外；
  两条分开的陡弯怎么选、怎么重新寻路还没做。
- **麦轮平移**：底盘只有差速（`chassis_set_velocity` 的 v / w），协议里没有横向
  速度字段，要平移得先扩协议。

## 一个必须去问组委会的问题

`vision/qr.py` 里把二维码第二段的解析做成了**可切换常量**（`RING_ORDER`）。
因为规则手册的例子和文字描述互相矛盾：

> 「123+123 意为……在 C 区把绿色放 **3** 号圆环、深蓝放 **2** 号、浅蓝放 **1** 号」

按位置对应应该是 绿→1、深蓝→2、浅蓝→3，文字却是反的。
拿到官方答复后改这一个常量即可，其他代码不用动。

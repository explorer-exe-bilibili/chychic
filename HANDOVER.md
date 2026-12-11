# 中期考核上位机交接文档

> 交接对象：接手本仓库的另一个模型
> 更新时间：2026-12-11 20:24（Asia/Shanghai）
> 仓库：`D:\src\repo\.DIODE\chychic`，分支 `main`
> 当前入口：`host/teleop.py`；PC 页面 `http://127.0.0.1:8000/demo`

---

## 0. 先看这 5 件事（接手必读）

1. **PC 上现在有一个 teleop 服务在跑**：`--port sim --camera 3 --http-port 8000`，页面在 `http://127.0.0.1:8000/demo`。先不要重复启动；Windows 上会看到一个 WindowsApps python 启动器 + 一个真正的 python 子进程，这是**同一个服务**，不是两个实例。
2. **手机目前没电/离线**；手机端 App、chroot、host 都已部署过，但暂时以 PC 为准。PC 摄像头 **index 3** 是对着 C 纸板的那一路（index 0 是电脑摄像头，index 4 是 OBS 虚拟摄像头）。
3. **`host/mission.py` 有未提交改动**：用户之前的 WIP + 本次加的手动检测函数。不要在没看 diff 的情况下整文件覆盖/提交。
4. **`host/vision/rings.py` 的 C 环检测最近有兜底逻辑**；正常三环走原检测，环带验证失败时才走数字形状兜底。不要按“折叠车”的截图继续改（已确认那张是车折叠状态，不是正常姿态）。
5. 先跑：
   ```bash
   cd host
   python -B tools/selfcheck.py
   python -B tools/test_rings_partial.py
   python -B tools/test_demo_filters.py
   ```

---

## 1. 当前实时状态（交接时）

PC 服务：

```bash
cd host
python -B teleop.py --port sim --camera 3 --http-port 8000
```

页面：

```
http://127.0.0.1:8000/demo
```

交接时 `/demo/data` 摘要：

```json
{
  "strict": true,
  "detect": {"line": false, "tags": false, "qr": true,
             "blocks": true, "rings": true, "lanes": true},
  "vision": {
    "age": 0.01,
    "w": 1280, "h": 720,
    "rings": [{"number": 2, "cx": 450, "cy": 190, "radius": 60}],
    "blocks": [{"color": "green", "cx": 1162},
               {"color": "lightblue", "cx": 460}]
  }
}
```

画面：C 纸板 1 号被浅蓝物料挡住、3 号被绿色物料挡住，只剩 2 号可见，所以 C 显示 1/3 是正常的。D 未对到车道，因此 lanes=None。

Git 状态：

```
M host/mission.py
?? host/tools/_dbg_*.png
?? host/tools/_diag_*.py
```

最新提交：

```
87aa6ce fix: C区环带验证失败时按数字形状兜底输出 #2/#3
584fbf1 fix: C区编号环显示层短时保持，减少部分环闪烁
55ffc92 feat: C区多尺度数字锚点，支持部分环/单环 #1/#3
367649a fix: 蓝料颜色按S判定，V反转也稳定
64dc8ba feat: 视觉检测按项开关；mission手动函数；严格圆环逐环放行
2856cea feat: D区双边改为Canny边缘曲线跟踪+自适应参考行
e736bbc fix: 严格 C 区不再要求每环 circles>=3；浅蓝/深蓝绝对分界固定 114.5
ba56487 fix: 二维码多预处理；物料重叠框去重与蓝/浅蓝 V 复核；删物料白线
7fde24f fix: 兼容 OpenCV 4.5 的 aruco DetectorParameters API
1cb4c12 feat: 考核助手 Android App，一键启动 host 并打开 /demo
```

---

## 2. 运行环境

### 2.1 PC

- Windows，仓库 `D:\src\repo\.DIODE\chychic`。
- Python：当前用 `python` 启动（本机是 Python 3.14 core，能跑 cv2）。
- 摄像头：OpenCV DSHOW。
  - index 0：电脑自带摄像头；
  - index 3：**对着 C 纸板的 USB 摄像头**（选这个）；
  - index 4：OBS 虚拟摄像头；
  - index 1/2：空/虚拟。
- 页面服务端口：8000。

启动：

```bash
cd host
python -B teleop.py --port sim --camera 3 --http-port 8000
```

停止（PowerShell，只停 teleop）：

```powershell
Get-CimInstance Win32_Process -Filter "Name='python.exe'" |
  Where-Object { $_.CommandLine -like '*teleop.py*' } |
  ForEach-Object { Stop-Process -Id $_.ProcessId -Force }
```

注意：WindowsApps 的 `python.exe` 是启动器，会再起一个真正的 python 子进程；进程列表里两行是同一个服务。**不要开第二个服务抢摄像头/8000 端口**。

### 2.2 手机（旧方案，当前没电）

- vivo V2072A，Android 13，arm64，Magisk root。
- chroot：`/data/linux/ubuntu`。
- host 在 chroot 内：`/opt/robot/host`（Android 外部路径 `/data/linux/ubuntu/opt/robot/host`）。
- chroot Python 3.10.12，cv2 4.5.4，numpy 1.21.5，pyserial 3.5。
- USB 摄像头：0bda:3031，内核没有 UVC 驱动，必须走 libuvc；AUSBC（com.jiangdg.ausbc）也会占用同一个 USB，启动 host 前必须强行停止 AUSBC。
- 手机重启后 chroot 的 `/dev`、`/proc`、`/sys` 会丢；App 的启动脚本已加 `mount --bind`，但手动启动时要自己挂：

```sh
ROOT=/data/linux/ubuntu
mountpoint -q $ROOT/dev  || mount --bind /dev  $ROOT/dev
mountpoint -q $ROOT/proc || mount --bind /proc $ROOT/proc
mountpoint -q $ROOT/sys  || mount --bind /sys  $ROOT/sys
```

- 部署脚本：`robot/deploy/android/deploy.ps1`。注意上一轮 deploy 在 120s 超时曾把 host 删到只剩 stage，恢复路径：
  `/data/linux/ubuntu/opt/robot/host`。
- 手机 App：`robot/android/hostdemo`，包名 `com.robot.hostdemo`，已安装过；启动脚本在 App 私有目录，先挂载再 chroot。APK 在 `robot/android/hostdemo/build/hostdemo.apk`（build 目录不进 git）。
- 手机相机路径与 PC 不同：手机 `--camera uvc`；PC `--camera 3`。

---

## 3. 代码结构

```
host/
  teleop.py                  # HTTP/WebUI/视频流/视觉线程/检测开关/标定页
  api.py                     # 运动封装、align_three、servo 等
  mission.py                 # 剧本；既有用户 WIP；本次只加手动检测函数
  vision/
    camera.py                # OpenCV 摄像头（PC/文件视频；支持 mp4 循环）
    uvc.py                   # 手机 libuvc 摄像头
    line.py                  # 单线循迹 + D 区双边（Canny 曲线跟踪）
    rings.py                 # C 区圆环/数字/部分环/数字兜底
    blocks.py                # B/A 物料颜色；blue union、S 分类、去重
    qr.py                    # 二维码多预处理
    tags.py                  # AprilTag（老 cv2 兼容）
    detect_config.py         # 六项检测开关（线程安全）
    distance.py              # 地面标定/测距
  tools/
    selfcheck.py
    test_rings_partial.py    # 59 项 C 环
    test_rings.py            # 15 项旧 C 环
    test_lanes.py            # 67 项 D 双边（旧 37 项保留）
    test_demo_filters.py     # 84 项严格过滤/颜色标定
    test_qr_blocks.py        # 9 项 QR/物料
    test_detect_toggles.py   # 57 项开关/worker
    test_align.py
robot/android/hostdemo/      # 考核助手 App
robot/deploy/android/        # 手机部署/chroot 脚本
```

---

## 4. 功能现状

### 4.1 二维码（QR）

- `vision/qr.py` 的 `QRReader` 已增强：raw、2x、模糊、Otsu、自适应阈值、反色、multi、可选 wechat，80ms 预算。
- 实拍二维码 `123+123` / `123+321` 能解；页面锁定 5 秒。
- 设计：**拿到第一个有效码后不再重扫**（比赛只认启动区第一次），所以换码/拿走不会自动清空；需要重扫就重启 host。
- 页面字段：`vision.qr`、`vision.qr_task{colors,rings}`；`parse_task` 的 RING_ORDER=reversed。

### 4.2 B 区三色物料

`vision/blocks.py` 当前逻辑：

- darkblue + lightblue 先合并 blue 掩膜找轮廓，**一个蓝色物体只出一个框**；
- 再做重叠框去重（交集/较小框 >45% 或 IoU>30%，保留面积大者）；
- 蓝色按 **S 饱和度** 分深浅：
  - 深蓝 S≈228、浅蓝 S≈189；
  - 单蓝绝对 S 阈值 208；
  - 两个蓝按 S 相对排序：高 S 深蓝、低 S 浅蓝；
  - V 只作 fallback；
- 贴画面边缘（x<=2 或 x+bw>=w-2）的框丢弃（右边缘假绿色）；
- `median_v` 仍在 Block 上，S 用 bbox 内蓝色像素中位数（不依赖标定）。

颜色标定页：

- `/calib` → 「物料颜色标定」；
- 中央 40% 框；绿/深蓝/浅蓝/恢复默认；
- 采样后写 `host/color_calib.json`，立即更新 `COLOR_RANGES`；
- 已知：颜色标定只改 HSV 掩膜，**不参与 S/V 分界**；低光下单蓝仍可能被判深蓝，必要时现场采色或补光。
- 重新 deploy 会整目录替换，`color_calib.json` 可能丢；要保留先拷回 PC。

当前 PC 画面 B 显示 green/lightblue 2/3，是因为纸板上只放了这两块。

### 4.3 C 区数字/圆心

`vision/rings.py` 现状（重点）：

- `RingDetector.detect` 保留原多尺度/数字锚点/部分环检测；
- `_detect_with_digit_fallback` 是模块级兜底，最后赋给 `RingDetector.detect`：
  - 先调用原 `_ORIGINAL_RING_DETECT`；
  - 如果整幅有编号环，直接返回；
  - 如果没有编号环，但 `last_debug.digit_candidates` 里有明确数字：
    - aspect>=1.05、h>=40、score>=0.55；
    - 窄长且左右均衡 → 1；
    - 左右墨量比 <=0.70 → 3；
    - 否则 → 2；
    - 半径按 1.5*h 估，circles=0；
  - **只用于环带验证失败时的兜底；圆心可靠，radius/dist 不可靠。**
- 严格圆环：`teleop._strict_rings` 逐环保留 number 1/2/3、score>=0.55、编号唯一；不再要求三环齐全/每环 circles。#? 丢弃。
- 显示保持：`_hold_numbered_rings` 对 1/2/3 保持 0.5s；#? 不保持；只影响显示/demo，剧本用 `_vision["rings"]` 原始结果。
- 正常三环（PC 展开、正常距离）能出 #1/#2/#3；
- 当前 PC 实测：C 纸板被物料挡住 1/3，只剩 #2（cx≈450/cy≈190/radius≈60），C 1/3 是正常的；
- 之前只有 #2/只有 #3 的某些姿态是环带径向验证整组失败，数字兜底只能补 #2/#3，不能保证 #1；**不要再用“折叠车”截图作为回归**，用户已确认那是异常姿态。

测试：

```bash
cd host
python -B tools/test_rings_partial.py   # 59
python -B tools/test_rings.py           # 15
python -B tools/test_demo_filters.py    # 84
```

### 4.4 D 区双边车道线

`vision/line.py`：

- `LineDetector.detect`（A/B 单线循迹）未改；
- `detect_dual_lanes` 已重写为 **Canny 边缘 + 黑色带内外沿 + 从参考行向远近曲线跟踪 + 鲁棒二次/三次拟合**；
- 自适应参考行：从约 0.90H 向上找左右都有跟踪证据的行，真实 D 截图取约 0.567H；
- 左/右取黑带**内侧沿**；left_pts/right_pts 是整条可见曲线原始像素；
- 真实 961×570 D 截图：L=-0.663、R=+0.715、W=0.689、conf=0.996，严格通过；
- 合成 S/连续 S/大摆幅 + 旧 37 项：`test_lanes.py` 67 项全过；1280 约 10ms；
- 页面 canvas 只用 left_pts/right_pts 画折线；共享视频不画车道线。

注意：

- D 检测默认**关闭**（检测开关 lanes=false），要手动开；
- PC 相机现在对 C，所以 lanes=None 正常；
- 实车 D 区未做最终跑车验证；严格阈值 width 0.15~0.70、rows>=30、左右各>=20 点。

### 4.5 严格/宽松

- `/demo` 头部「严格检测」，默认开；`/demo/strict?on=0|1`；
- 严格只影响显示和 /demo 数据；`_vision["rings"]/["lanes"]` 和 MissionLink 仍是原始；
- C 严格是逐环（部分可见可显示）；
- D 严格要求双边 + conf/rows/width/点数；单边在严格里不显示；
- 宽松会显示 #? 和更弱的候选。

### 4.6 检测开关

`vision/detect_config.py`：

```python
FEATURES = ("line", "tags", "qr", "blocks", "rings", "lanes")
DEFAULTS = {"qr": True, 其余 False}
enabled(feature) -> bool
set_enabled(feature, on) -> bool
enable_only(*features) -> dict
snapshot() -> dict
detection_state() -> dict
```

- 视觉线程每帧 `snapshot` 一次，关闭项不调用对应检测；
- 默认只开 QR，省 CPU/电；
- WebUI 视频下方六开关 + 全开/全关；页面轮询会同步后端 detect；
- 关闭的卡片显示「未启用」；
- `/demo/data` 顶层有 `detect`；
- `/demo/detect?line=1&tags=0...` 接受 1/0/true/false/on/off/yes/no，坏值忽略。

### 4.7 mission 手动函数（用户明确要求不要自动切）

`mission.py` 已提供：

```python
set_detection(*features)      # 只开这些，其余关
enable_detection(*features)   # 开指定项
disable_detection(*features)  # 关指定项
detection_state() -> dict
```

**start_a/b/c/d/start_all 里没有任何自动调用**。要手动在剧本里加，例如：

```python
set_detection("qr", "rings")   # C 区
set_detection("qr", "lanes")   # D 区
```

用户明确要求保持手动，不要恢复自动切换。

### 4.8 CPU/电池

- 默认只开 QR 后，检测算法 CPU 已降；
- 但手机实测 teleop 仍约 335% CPU，主要来自 1280×720 UVC 解码 + 浏览器 /video MJPEG 编码；
- 下一步如需省电：视频流开关、降帧率/分辨率，而不是继续关检测项；
- 手机电池健康度差，长时间跑要接电源/散热。

### 4.9 Android App

- 目录：`robot/android/hostdemo`；
- 包名 `com.robot.hostdemo`，原生 Java，无 WebView；
- 功能：检查 root/chroot/host/8000，生成私有启动脚本，su 执行 chroot teleop，等 /state 200 后用系统浏览器打开 /demo；
- 无车：`--port sim`，不传 camera；
- 实车：`socket://127.0.0.1:9000` + `uvc`；
- 启动脚本已加 `mountpoint -q ... || mount --bind /dev /proc /sys`；
- 已知：启动按钮在服务已运行时不重启；必须先在 App 停止 host 再切实车；
- AUSBC 必须先强行停止；root 首次需允许；
- APK：`robot/android/hostdemo/build/hostdemo.apk`，build 目录 gitignore；源码已提交。
- 手机目前没电/离线；不要假设 adb 在线。

---

## 5. HTTP / 数据接口

| 接口 | 说明 |
|---|---|
| `GET /` | 主遥控页 |
| `GET /demo` | 中期考核页 |
| `GET /demo/data` | 五项数据 + strict + detect + lanes_ready 等 |
| `GET /demo/strict?on=0/1` | 严格/宽松 |
| `GET /demo/detect?feature=0/1...` | 六项开关 |
| `GET /calib` | 标定页（含颜色标定） |
| `GET /calib/color?name=green|darkblue|lightblue` | 中央 ROI 采样，写 color_calib.json |
| `GET /calib/color/reset` | 恢复默认颜色范围 |
| `GET /video` | MJPEG 标注流（无循迹竖线/无白中线） |
| `GET /state` | 主状态 |
| `GET /lf` | 循迹轻量快照 |

`/demo/data` 顶层：

```
online, mode, lf_state, estop, error
vision: line, conf, curve, rows, age, w, h, err, qr, qr_task,
        lanes, lanes_ready,
        blocks[{color,cx,cy,width,height,offset,bottom}],
        rings[{number,cx,cy,radius,circles,score,offset,dist}]
serial: ...
lift, imu, mission
strict, detect
```

---

## 6. 测试命令（交接前全绿）

```bash
cd host
python -B tools/selfcheck.py
python -B tools/test_rings_partial.py     # 59
python -B tools/test_rings.py             # 15
python -B tools/test_lanes.py             # 67（旧 37 也保留）
python -B tools/test_demo_filters.py      # 84
python -B tools/test_qr_blocks.py         # 9
python -B tools/test_detect_toggles.py    # 57
python -B tools/test_align.py
```

已知结果：全部通过；C 环 59、D 67、过滤 84、开关 57、QR/物料 9。
C 环耗时：1280 有数字约 12.7ms，无数字回退约 40ms 上限；D 约 10ms。

---

## 7. 已知问题 / 下一步优先级

### P0：C 区稳定圆环/半径

- 某些姿态下 `ring_candidates` / `digit_rings` 为空，但 `digit_candidates` 有 2/3；
- 已加数字兜底，能出 #2/#3，但 **radius=1.5*h、dist 不可靠**；
- 当前 PC 画面只剩 #2（1/3 被物料挡），C 1/3 正常；
- 如果用户要求准确 radius/dist，必须让环带验证恢复或做真实圆拟合；不能拿数字兜底的 radius 当真实值；
- **不要用折叠车截图改检测器**；用户已说明折叠是异常。正常展开三环要能 #1/#2/#3；
- 若要继续改，优先加“环带验证失败但数字明确”的 pose 回归，且保持 pc_far/mid/near 和负样本。

### P0：D 实车验证

- `line.py` 已在真实 961×570 D 截图和合成 S 上通过，但未在实车 D 区跑；
- 需要把相机对 D、开 lanes，验证左右边界/严格通过；
- 当前 PC 相机对 C，lanes=None 正常。

### P1：B 颜色

- S 分类已修，但光照苛刻时单蓝仍可能错；
- 颜色标定只改 mask，不参与 S/V 分界；
- 若要彻底稳定，把标定 median 纳入分类，或现场采色/补光；
- 注意 deploy 会丢 `host/color_calib.json`。

### P1：QR

- 手机屏幕 QR 曾扫不到，增强版已在 PC 截图/实拍解出 123+123；手机端需要实际再验；
- QR 拿到后不再重扫是设计，不是 bug。

### P1：CPU/电池

- 检测开关默认只开 QR；但 /video MJPEG 1280 + UVC 解码仍高；
- 可加视频流开关/降帧率/降分辨率。

### P1：手机/部署

- 手机现在没电；充电后 adb 可能 IP 变；`adb devices` 先看。
- AUSBC 停止；chroot mount；app 启动脚本已修。
- deploy.ps1 曾超时把 host 删到只剩 stage；如再现，stage 在 `/data/local/tmp/hostnew`，chroot host 在 `/data/linux/ubuntu/opt/robot/host`。
- 不要在 120s 超时里跑整包 deploy，必要时手动 push。

### P2：页面/进程

- Windows 进程列表的 teleop 有两行（启动器+子进程），是同一个服务；
- 但确实出现过同时起两个服务抢 camera3 的情况；启动前先停所有 teleop；
- 页面检测开关每次 host 重启会回到默认（只 QR），页面会同步；用户需手动再开。
- `mission.py` 未提交，含用户 WIP；不要整文件覆盖。

---

## 8. 修改禁区/注意事项

1. **不要恢复 mission 自动切换**。用户明确要求只提供函数。
2. **不要用折叠车帧当正常回归**；折叠状态的遮挡不是比赛姿态。
3. 严格过滤只改显示/demo；不要改 `_vision["rings"]/["lanes"]` 给 mission 的原始数据。
4. C 数字兜底的 radius/dist 不是真实测量；不要用于精确测距/评分。
5. 改 C/D 检测后必须跑 `test_rings_partial`、`test_lanes`、`test_demo_filters`、`selfcheck`。
6. 不要给共享 /video 加回循迹竖线/白中线；用户明确要求删除。
7. 不要同时开两个 teleop；会抢 camera3。
8. `color_calib.json` 是现场标定，deploy 前备份。
9. 手机端 AUSBC 会占 USB；必须先强行停止 AUSBC。
10. 提交前看 `git status`；`mission.py` 的用户 WIP 不要一起提交。

---

## 9. 用户偏好/沟通

- 中文；直接、可实测的修复，不要只解释“识别困难”。
- 希望必要时用子代理并行；但并发代理改同一文件会打架，注意文件边界。
- 当前考核重点：QR、B 三色、C 数字/圆心、D 双边、串口。
- 严格模式是为了少误判，但也要能显示部分可见的编号环（1/3）。
- 用户会自己移动纸板/物料测试；遇到“稳定不识别”优先要原始 raw 帧，不要只看 WebUI 截图。
- 用户已确认：车头折叠那张不是正常姿态；不要按它调检测器。

---

## 10. 交接时的具体建议

1. 保持当前 PC 服务 `--camera 3`，先让用户看 `/demo`；当前 C #2、B 2/3。
2. 若要继续改 C：
   - 先抓正常展开、三环可见的 raw；
   - 若三环全出，不改；
   - 若环带失败，先看 `last_debug` 的 `digit_candidates`/`ring_candidates`/`digit_rings`；
   - 不要用折叠帧。
3. 若要验证 D：
   - 把 camera3 对 D 区；
   - 页面开 D 双边；
   - 看 `left/right/width/conf` 和 canvas；严格过则保留。
4. 若要手机端：
   - 先充电/连 adb；
   - `adb devices`；
   - 停 AUSBC；
   - App 停止 host → 启动实车；
   - 确认 chroot mount。
5. 提交前：
   - `git diff` 检查 mission；
   - 只提交本次相关文件；
   - 跑全部测试。

---

## 11. 关键文件/数据路径速查

```
host/teleop.py                       WebUI/worker/开关/严格/hold
host/vision/detect_config.py         六项开关
host/vision/rings.py                 C 环/数字/兜底
host/vision/line.py                  D 双边
host/vision/blocks.py                B 颜色/去重
host/vision/qr.py                    QR 多预处理
host/mission.py                      start_* + 手动检测函数（未提交）
host/tools/test_*.py                 回归
host/logs/ring_lab/                  实拍/截图/回归素材
host/color_calib.json                现场颜色标定（未跟踪）
robot/android/hostdemo/             考核助手 App
robot/deploy/android/               手机部署/chroot
```

---

## 12. 当前交接快照

- PC 服务：`--port sim --camera 3 --http-port 8000`，页面 200；
- 页面：strict=true，detect=qr/blocks/rings/lanes 开，line/tags 关；
- C：1/3（#2 cx≈450/cy≈190/r≈60，1/3 被物料挡）；
- B：2/3（green/lightblue，深蓝不在画面）；
- D：未检测（相机对 C）；
- QR：等待；
- 测试：全绿；
- Git：最新 `87aa6ce`；`mission.py` 未提交；`host/tools/_dbg_* / _diag_* ` 是调试临时文件，未跟踪。

交接完成。后续改动请保持“主机层检测、WebUI 只显示”的边界。

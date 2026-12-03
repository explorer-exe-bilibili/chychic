# 用 chroot 跑上位机（不用 Termux）

## 一键部署（日常改完代码就这一条）

```powershell
cd robot\deploy\android
.\deploy.ps1                  # 推代码 + 自检，用上次记住的 IP
.\deploy.ps1 -Start           # 推完顺便重启网页遥控
.\deploy.ps1 -Stop            # 只停遥控
.\deploy.ps1 -Rollback        # 自检挂了或者跑飞了，回滚上一版
.\deploy.ps1 -Ip 10.x.x.x     # 第一次用，指定手机 IP
```

它做的事和下面手动敲的完全一样，只是把顺序固定了：

1. 连设备（无线连接掉线会自动重试 3 次）
2. 推到 `/data/local/tmp/hostnew`，顺手清掉 `__pycache__`
3. 旧的改名 `host.old` 当回滚点，新的换到 `/opt/robot/host`
4. 在 chroot 里跑 `tools/selfcheck.py`，**失败自动回滚**
5. `-Start` 时启动 teleop，等端口真的起来才报成功，起不来会打日志末尾

自检会打印每个模块的导入情况、协议常量、以及 cv2/numpy/pyserial 的版本，
一眼能看出是"代码没推上去"还是"依赖丢了"。

手机 IP 会记在 `.last_ip`（已 gitignore），下次不用再写。

### 常用参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `-Port` | `socket://127.0.0.1:9000` | 蓝牙桥。走 USB CH340 时改成 `android` |
| `-Camera` | `uvc` | USB 摄像头走 libuvc。填 `""` 关视觉，填 `0` 用本机 V4L2，也可填 MJPEG URL |
| `-LiftCpm` | 空 | 升降标定值，给了才传 `--lift-cpm` |
| `-LiftMax` | 70 | 升降行程上限 mm |
| `-LfSpeed` | 120 | 循迹模块前进速度 mm/s |
| `-HttpPort` | 8000 | 网页端口 |
| `-NoVerify` | 关 | 跳过自检（不建议） |

## USB 摄像头（`-Camera uvc`）

这台手机的内核没编 `uvcvideo`，Camera2 也没开外接相机，所以走内核和 HAL
都读不到 USB 摄像头。但 UVC 协议本身不依赖内核——我们用 **libuvc** 在用户态
直接和摄像头说话，和 AUSBC 是同一套原理。

```bash
# chroot 里装一次
apt install -y libuvc-dev
```

然后 `.\deploy.ps1 -Start` 就会带上 `--camera uvc`。两点注意：

- **AUSBC 之类的相机 App 要先关掉**，USB 设备同一时刻只能被一个进程占用，
  否则启动时报 `UVC_ERROR_BUSY`
- 摄像头的等时端点 pyusb 做不了（pyusb 只支持 bulk/interrupt），所以这里
  必须用 libuvc，不能照搬 CH340 那套写法

换摄像头改 `host/vision/uvc.py` 里的 `DEFAULT_VID/DEFAULT_PID`，
或者启动时看报错信息里打印的 id。

## 为什么不用 Termux

Termux 本质也是"用户态 Linux"，只是打包成 App。既然已经有 root，直接 chroot
更干净：

- **没有 proot 的 ptrace 开销**，OpenCV 跑得更快
- 完整 Debian/Ubuntu 用户空间，`apt` 装什么都行
- 不受 Timex 生命周期影响，不会被系统回收

设备侧实测（vivo V2072A / Android 13 / MTK 4.19.191）：

```
chroot / /system/bin/echo CHROOT_OK   → CHROOT_OK     toybox 自带 chroot
mount --bind A B && umount B          → BIND_OK       挂载可用
unshare -m true                       → UNSHARE_OK    命名空间可用
df -h /data                           → 100G 可用
```

## 一个前提：必须从 magisk 域启动

`/dev/bus/usb/*` 的标签是 `u:object_r:usb_device:s0`，SELinux 是 **Enforcing**。
实测只有 `u:r:magisk:s0` 能读：

```
adb shell su -c 'cat /dev/bus/usb/001/004'   # rc=0，能读
```

所以**所有入口都必须是 `su -c`**，包括开机自启。用 `adb shell chroot ...`
直接跑会得到一个"能跑但 pyusb 找不到设备"的诡异状态。

## 步骤

### 1. 拿 rootfs（Ubuntu Base arm64，26.4 MB）

```bash
# 清华镜像，国内快；三个源都实测可达
curl -O https://mirrors.tuna.tsinghua.edu.cn/ubuntu-cdimage/ubuntu-base/releases/22.04/release/ubuntu-base-22.04.5-base-arm64.tar.gz
# 备选
# https://mirrors.ustc.edu.cn/ubuntu-cdimage/ubuntu-base/releases/22.04/release/ubuntu-base-22.04.5-base-arm64.tar.gz
# https://cdimage.ubuntu.com/ubuntu-base/releases/22.04/release/ubuntu-base-22.04.5-base-arm64.tar.gz
```

### 2. 推到手机并解开

```bash
ROOT=/data/local/linux
adb push ubuntu-base-22.04.5-base-arm64.tar.gz /data/local/tmp/
adb shell su -c "mkdir -p $ROOT && tar -xzf /data/local/tmp/ubuntu-base-22.04.5-base-arm64.tar.gz -C $ROOT"
adb push robot/deploy/android/run.sh /data/local/tmp/run.sh
adb shell su -c "chmod 755 /data/local/tmp/run.sh"
```

### 3. 首次进去配环境

```bash
adb shell su -c "/data/local/tmp/run.sh /root '/bin/bash'"
```

进去之后（换成国内源，否则 apt 很慢）：

```bash
cat > /etc/apt/sources.list <<'EOF'
deb http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports jammy main restricted universe multiverse
deb http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports jammy-updates main restricted universe multiverse
EOF

apt update
apt install -y python3 python3-numpy python3-opencv python3-usb usbutils
```

> 用 `apt install python3-usb` 装 pyusb，别 pip 装——系统包自带 libusb 依赖。

### 4. 验证能看见 CH340

```bash
lsusb                      # 应该能看到 1a86:7523
python3 -c "import usb.core; print(usb.core.find(idVendor=0x1a86, idProduct=0x7523))"
```

第二行**必须打印出一个 Device 对象**。如果打印 `None`：

| 现象 | 原因 |
|---|---|
| 报 `No backend available` | 没装 `libusb-1.0-0`，或 `/dev` 没 bind 进去 |
| 返回 `None` 但 `lsusb` 有 | 不是从 magisk 域进的 chroot |
| `lsusb` 也看不到 | OTG 没插好 / 线只供电不走数据 |

### 5. 部署代码

```bash
adb push host /data/local/linux/opt/robot/host
adb shell su -c "/data/local/tmp/run.sh /opt/robot/host 'python3 android_ch340.py --selftest'"
```

`--selftest` 需要 TX-RX 短接。看到 `✓ 回环通过` 才算真的通。

### 6. 开局启动（比赛时不能连电脑）

用 Magisk 的开机脚本：

```bash
adb shell su -c "mkdir -p /data/adb/service.d"
adb shell su -c "cat > /data/adb/service.d/robot.sh <<'EOF'
#!/system/bin/sh
sleep 20
/data/local/tmp/run.sh /opt/robot/host 'python3 main.py --port android --camera http://127.0.0.1:8080/video' >> /data/local/tmp/robot.log 2>&1 &
EOF
chmod 755 /data/adb/service.d/robot.sh"
```

`sleep 20` 是等 Android 起完、Wi-Fi 连上（摄像头 App 要网络）。

## 摄像头

chroot 里拿不到 Android 的 Camera2 API，也拿不到 UVC（内核没编驱动）。
所以仍然是：**Android 侧的 App 开 MJPEG → chroot 里读 `127.0.0.1:8080`**。

chroot 和 Android 共享网络命名空间，`127.0.0.1` 是通的，不用担心。

## 和 Termux 的取舍

| | chroot | Termux |
|---|---|---|
| 性能 | 无额外开销 | proot 有 ptrace 开销 |
| 装包 | apt，要自己配源 | pkg，开箱即用 |
| 调试 | 靠 adb | 有终端，方便 |
| 开机自启 | service.d | 也要靠 service.d |
| 隔离 | 共享命名空间 | proot 更隔离 |

**如果只是想快点验证串口能不能通，Termux 更快上手。**
但既然你 root 都在、adb 也通，chroot 是更长期的选择——性能和省心都更好。

## 已知坑

1. **不要在 `/data/local/tmp` 里解压 rootfs**：那是 `shell_data_file` 标签，
   挂载和权限都可能出问题，用 `/data/local/linux` 或 `/data/linux/ubuntu`。
2. **`/dev` `/proc` `/sys` 三个都要 bind**。
   只绑 `/dev` 时 `pyusb` 会返回 `设备数: 0` 且**不报错**——因为 libusb 是靠扫
   `/sys/bus/usb/devices` 枚举设备的，`/dev/bus/usb` 只是打开节点用。
   这个坑极容易误判成 SELinux 权限问题。
3. **`mount --bind` 会叠加**：重复执行会把 `/dev` 挂很多层，脚本里有 `mountpoint -q`
   守卫，别自己手敲。
4. **apt 用 http 源，别用 https**。Ubuntu Base 精简镜像没有 `ca-certificates`，
   https 握手必然失败，报 `Certificate verification failed`。
5. **`apt-get update` 会报 GPG 错误**：base 镜像没有 `gpgv`。先：
   ```bash
   apt-get -o Acquire::AllowInsecureRepositories=true update
   apt-get install -y --allow-unauthenticated gpgv ubuntu-keyring
   ```
   装完再正常 update。
6. **手机重启后 chroot 里的 mount 全没了**，必须靠 `run.sh` / `enter.sh` 重新挂，
   所以别指望手动 mount 一次就完事。
7. **挂载是全局的，不归属某个会话**。MT 管理器里进一次、adb 里再进一次，
   两者看到的是同一份挂载。所以**绝对不要在会话退出时 umount**——
   会把另一边的挂载一起拆掉，对方表现为"设备突然消失"且不报错。
   `enter.sh` 因此故意不卸载；要清理用 `cleanup.sh`。
8. **删 rootfs 之前必须先 `cleanup.sh`**。挂着 `/dev` 的时候 `rm -rf` 会顺着
   bind 挂载删进 `/dev`，那是灾难性操作。

## 实测记录（vivo V2072A / Android 13 / MTK 4.19.191）

| 步骤 | 结果 |
|---|---|
| Ubuntu 22.04 arm64 chroot | ✅ bash / apt 正常 |
| 清华 http 源 | ✅ 50.9 MB / 22 s（2.2 MB/s） |
| `apt install python3 python3-usb usbutils` | ✅ Python 3.10.12 + pyusb 1.2.1 |
| `lsusb`（bind 三个目录后） | ✅ 枚举到 5 个设备 |
| 用户态 CH340 打开 | ✅ 芯片版本 `0x31`，分频 `0xCC03` |
| `0x02`/`0x82` bulk 端点 | ✅ 选对（早期版本误选 `0x81` 中断端点，已修） |
| **TX-RX 短接回环** | ✅ **16 字节发出去，16 字节原样回来** |

**结论：手机当主控这条路成立且已验证。** 用户态驱动能收发数据，
不再只是"能打开设备"。

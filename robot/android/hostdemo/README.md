# 考核助手（robot/android/hostdemo）

给已 root 的旧手机用的**一键启动器**：点一下用 Magisk su 在 chroot 里拉起
`/opt/robot/host/teleop.py`，等 `http://127.0.0.1:8000/state` 返回 200 后，
用系统浏览器打开中期考核页 `http://127.0.0.1:8000/demo`。

- Java + 原生控件，无第三方依赖、无 Gradle、无 WebView、无 Service。
- 包名 `com.robot.hostdemo`，minSdk 26，targetSdk 33。
- 构建产物：`build/hostdemo.apk`。
- 已在 vivo V2072A（Android 13、arm64、Magisk root）上实测：无车 sim 启动、`/demo` 200、日志、停止。


## 目录

| 文件 | 说明 |
|---|---|
| `AndroidManifest.xml` | INTERNET、cleartext、MainActivity（LAUNCHER） |
| `src/com/robot/hostdemo/MainActivity.java` | 界面、启动/停止、日志、设置 |
| `src/com/robot/hostdemo/Shell.java` | `su -c` 执行与超时 |
| `src/com/robot/hostdemo/HttpProbe.java` | 1 秒超时探测 `/state` |
| `build.sh` | aapt2 + d8 + zipalign + apksigner |
| `debug.keystore` | 固定调试签名，避免每次升级都要卸载 |
| `build/hostdemo.apk` | 构建产物（不提交） |

## 构建

依赖：

- Android SDK，默认路径 `%LOCALAPPDATA%\Android\Sdk`，需要 build-tools（实测 35.0.0）
  和 platforms（实测 android-35）。
- JDK 的 `javac` / `keytool` 在 PATH 中（本机是 `D:/src/zulu25/bin`）。
- Python 3（只用于把 `classes.dex` 写进 APK；没有的话改 build.sh 用 zip 也行）。

```bash
cd robot/android/hostdemo
./build.sh
```

输出 `build/hostdemo.apk`。脚本优先用 `javac --release 8`，失败时自动退回
`-source 8 -target 8 -bootclasspath android.jar`。

如果 SDK 不在默认位置：

```bash
ANDROID_SDK=/d/Android/Sdk ./build.sh
```

## 安装与启动

```bash
adb install -r robot/android/hostdemo/build/hostdemo.apk
adb shell am start -n com.robot.hostdemo/.MainActivity
```

如果提示签名冲突（装过别的调试版）：

```bash
adb uninstall com.robot.hostdemo
adb install robot/android/hostdemo/build/hostdemo.apk
```

> vivo/OriginOS 上 `adb install` 可能停在「继续安装」确认页（不是 adb 卡死）。
> 在手机上点一下「继续安装」即可；也可以用 root 静默安装：
>
> ```bash
> adb push robot/android/hostdemo/build/hostdemo.apk /data/local/tmp/hostdemo.apk
> adb shell su -c "pm install -r /data/local/tmp/hostdemo.apk"
> ```

## 首次 root 授权（必须手动）

App 第一次执行 `su -c id` 时，Magisk 会弹出授权窗口：

1. 点「允许」（可以勾选记住）。
2. 回到 App，状态栏会从「需要 root 授权」变成已授权；没变就点「重新检测」。
3. 如果没看到弹窗：打开 Magisk → 超级用户 → 找到「考核助手」→ 允许。

没有 root 授权时 App 不会启动 host，也不会崩溃，只会给中文提示。
本项目不会替你点授权。

## 实车用法

前提：

- 蓝牙桥 App（`robot/android/btbridge`）已启动，手机端在
  `127.0.0.1:9000` 提供 socket；
- USB 摄像头已插好，chroot 里装了 libuvc（`--camera uvc` 需要），
  且 AUSBC 等占用相机的 App 已关闭；
- host 已部署到 `/data/linux/ubuntu/opt/robot/host`。

操作：打开「考核助手」→ 点「启动实车并打开考核页」。

默认参数：

```text
--port 'socket://127.0.0.1:9000' --camera 'uvc' --http-port 8000
```

App 会先 `pkill -f '[t]eleop.py'`，再用 root 执行私有目录里的脚本：

```text
/data/user/0/com.robot.hostdemo/files/start_host.sh
```

脚本内容（每次启动覆盖）：

```sh
#!/system/bin/sh
pkill -f '[t]eleop.py'
chroot /data/linux/ubuntu /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root \
  nohup python3 /opt/robot/host/teleop.py \
  --port 'socket://127.0.0.1:9000' --camera 'uvc' --http-port 8000 \
  > /data/local/tmp/teleop.log 2>&1 &
```

> 为什么先生成脚本再 `su -c sh`？普通 App 对 `/data/local/tmp` 没有写权限；
> 而且把带空引号的整串命令直接塞给 `su -c` 时，`--camera ''` 的空参数可能
> 被 shell 剥掉，teleop 会误走默认串口/相机。写进 App 私有目录的脚本由 root 的
> `sh` 读取，参数原样保留。

启动后 App 最多等 45 秒，每秒 GET 一次 `/state`；200 就打开考核页。
失败时弹窗显示 `/data/local/tmp/teleop.log` 最后 80 行。

## 无车用法（sim）

点「无车演示（sim，不开相机）」。本次固定：

```text
--port 'sim' --http-port 8000
```

**不传 `--camera`**（teleop 的默认值就是无视觉），避免空引号问题。
设置里的 port/camera 不会影响这个按钮。

## 设置

点「设置」修改并保存到 SharedPreferences：

| 项 | 默认 | 说明 |
|---|---|---|
| port | `socket://127.0.0.1:9000` | 蓝牙桥；也可填 `android`、`sim`、`COMx`、`IP:9000` |
| camera | `uvc` | `uvc` / `0` / MJPEG URL；留空表示不开视觉 |
| http-port | `8000` | 网页端口，1-65535 |

设置只影响「启动实车」按钮；「无车演示」是固定预设。

## 检测逻辑

启动时（以及点「重新检测」时）做三件事：

1. `su -c id` 输出里是否有 `uid=0`；
2. `/data/linux/ubuntu/opt/robot/host/teleop.py` 是否存在（通过 su 检查）；
3. `GET http://127.0.0.1:<http-port>/state`（默认 8000）是否 200。

任一项不满足时不会崩，状态大字和详情会给出对应中文提示。

**端口已经在跑**（默认 8000）时点启动按钮不会重复拉起进程，只会提示并允许打开考核页。

## 其它按钮

- **停止 host**：`su -c "pkill -f '[t]eleop.py'"`，状态改为「已停止」。
- **打开考核页**：`http://127.0.0.1:8000/demo`。
- **打开遥控页**：`http://127.0.0.1:8000/`。
- **日志**：最后 80 行 `/data/local/tmp/teleop.log`，弹窗每 2 秒刷新，可滚动；
  读取在后台线程，不卡 UI。
- 屏幕常亮（`FLAG_KEEP_SCREEN_ON`）。
- 显示 Wi-Fi IPv4 和给笔记本用的 `http://<ip>:8000/demo`。

## host 部署

如果 App 提示「host 未部署」，先在电脑上运行：

```powershell
cd robot\deploy\android
.\deploy.ps1
```

它会推送代码、切换 `/opt/robot/host`、在 chroot 里跑 `tools/selfcheck.py`，
失败自动回滚。部署完回到 App 点「重新检测」。

## 常见错误

| 现象 | 处理 |
|---|---|
| `adb install` 停在安装界面 | vivo 会弹「继续安装」，在手机上点一下；或用上面的 `su -c pm install -r` |
| 状态「需要 root 授权」 | 在 Magisk 弹窗点允许；没有弹窗去 Magisk → 超级用户授权；再「重新检测」 |
| 卡在「等待授权超时」 | 多半是 Magisk 窗口没点；手动允许后重新检测 |
| 「host 未部署」 | 先跑 `robot/deploy/android/deploy.ps1` |
| 启动 45 秒超时 | 看 App 弹出的日志；常见是 root 未授权、host 没部署、串口/相机被占用 |
| 日志里 `SerialException` / broken pipe | 看 port 是否写成 `socket://127.0.0.1:9000`；无车请用 sim |
| 相机报 `UVC_ERROR_BUSY` | 关掉 AUSBC 等占用 USB 相机的 App |
| 端口已在运行但打不开页面 | 用「打开考核页」；或电脑 `adb forward tcp:18000 tcp:8000` 后访问 `http://127.0.0.1:18000/demo` |
| 系统浏览器没弹出来 | 确认手机有默认浏览器；日志/状态里 URL 可手动复制 |
| 停止后端口还响 | 再点一次停止；确认没有别的进程占 8000 |

## 已知限制

- 需要 root + chroot 环境；不 root 只能查看状态并打开已经跑着的页面。
- 不随开机自启，也没有前台 Service；按 Home 后 host 继续跑，App 被杀也不影响 host。
- 停止只 pkill `teleop.py`，不会动蓝牙桥、chroot 或其它进程。
- 日志固定写 `/data/local/tmp/teleop.log`；长时间运行文件会变大，需要时手动清理。
- 没有做多语言、横屏专门适配；界面用 ScrollView，窄屏也能滚。

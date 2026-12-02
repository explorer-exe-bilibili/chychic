<#
.SYNOPSIS
    在 Windows 上直接跑网页遥控（不用手机、不用下位机也能开）。

.DESCRIPTION
    笔记本电脑上跑一遍遥控页面，用来：
      · 验证网页界面、升降面板、区域任务的交互
      · 接 USB 摄像头调视觉参数（物块颜色、圆环）
      · 没有下位机时用 --port sim，界面照样能点

    真正的串口通信要 -Port 指定 COM 口，比如 -Port COM3。

.EXAMPLE
    .\start_teleop.ps1                   # 仿真链路 + 本机摄像头 + 自动开浏览器
    .\start_teleop.ps1 -Camera ""        # 不开摄像头（没有相机或不想让相机占用时）
    .\start_teleop.ps1 -Camera 1         # 换一个摄像头序号
    .\start_teleop.ps1 -Port COM3        # 接真实下位机
    .\start_teleop.ps1 -NoBrowser        # 不自动开浏览器
#>
param(
    [string]$Port = "ble",
    [string]$Camera = "Integrated",
    [int]$HttpPort = 8000,
    [double]$LfSpeed = 120.0,
    [string]$LiftCpm = "",
    [int]$LiftMax = 70,
    [switch]$NoBrowser
)

$ErrorActionPreference = "Stop"
$HostDir = $PSScriptRoot

function Say($msg, $color = "Gray") { Write-Host $msg -ForegroundColor $color }

# ---- 找 Python ----
$py = $null
foreach ($name in @("python", "py", "python3")) {
    $cmd = Get-Command $name -ErrorAction SilentlyContinue
    if ($cmd) { $py = $cmd.Source; break }
}
if (-not $py) {
    Say "找不到 Python。装一个 3.9 以上的，安装时勾上 Add to PATH。" "Red"
    exit 1
}
$ver = & $py -c "import sys; print('%d.%d' % sys.version_info[:2])"
Say "Python $ver  ($py)" "DarkGray"

# ---- 依赖检查：只提示，不挡路 ----
& $py -c "import cv2, numpy" 2>$null
if ($LASTEXITCODE -ne 0) {
    Say "缺少 opencv / numpy，视觉用不了。装一下：" "Yellow"
    Say "    $py -m pip install opencv-python numpy" "Yellow"
    if ($Camera) { $Camera = "" }   # 没 cv2 就别开相机了
}

# ---- 相机按名字选，顺便把可用列表打出来 ----
if ($Camera -ne "" -and $Camera -match '^-?\d+$') {
    # 数字就直接用
} elseif ($Camera -ne "") {
    $names = & $py -c "import sys; sys.path.insert(0,'.'); from vision.camera import Camera; print('\n'.join(Camera.list_devices()))" 2>$null
    if ($names) {
        Say "可用摄像头：" "DarkGray"
        $i = 0
        foreach ($n in $names) { Say ("  [$i] $n") "DarkGray"; $i++ }
    }
}

# ---- 拼参数 ----
$teleopArgs = @("teleop.py", "--port", $Port, "--http-port", $HttpPort, "--lf-speed", $LfSpeed)
if ($Camera -ne "") { $teleopArgs += @("--camera", $Camera) }
if ($LiftCpm -ne "") { $teleopArgs += @("--lift-cpm", $LiftCpm, "--lift-max", $LiftMax) }

$url = "http://127.0.0.1:$HttpPort/"

# ---- 本机局域网 IP，方便用手机/平板当手柄 ----
$lan = @()
try {
    $lan = Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
           Where-Object { $_.IPAddress -notmatch '^127\.' -and $_.IPAddress -notmatch '^169\.254\.' } |
           Select-Object -ExpandProperty IPAddress
} catch { }

Say ""
Say "遥控页面：$url" "Green"
foreach ($ip in $lan) { Say ("  同一局域网也能开：http://{0}:{1}/" -f $ip, $HttpPort) "DarkGray" }
Say "  相机：$(if ($Camera) { $Camera } else { '不开' })    链路：$Port" "DarkGray"
Say "  Ctrl-C 退出" "DarkGray"
Say ""

if (-not $NoBrowser) {
    Start-Process $url | Out-Null
}

Push-Location $HostDir
try {
    & $py @teleopArgs
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}

if ($code -ne 0 -and $Port -eq "ble") {
    Say ""
    Say "蓝牙没连上。车是不是没上电？模块有没有在广播？" "Yellow"
    Say "  只测界面不看车：.\start_teleop.ps1 -Port sim" "Yellow"
    Say "  指定地址：      .\start_teleop.ps1 -Port ble:48:87:2D:D0:AC:A1" "Yellow"
}

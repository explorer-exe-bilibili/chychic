<#
.SYNOPSIS
    Start the web teleop on Windows (no phone needed).

.DESCRIPTION
    Runs the teleop page on a laptop so you can:
      - check the web UI, lift panel and zone task buttons
      - tune vision against the real camera
      - talk to the car over BLE (default) or a COM port

.PARAMETER Port
    ble (default) = connect the DX-BT24 BLE module directly
    sim           = fake link, UI only, car does not move
    COM3          = USB serial to the MCU

.PARAMETER Camera
    A name substring such as "Integrated", or an index like 3.
    Use "" to disable vision.

.EXAMPLE
    .\start_teleop.ps1
    .\start_teleop.ps1 -Camera ""
    .\start_teleop.ps1 -Port sim
    .\start_teleop.ps1 -Port COM3 -Camera Integrated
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

# Console is GBK by default; switch to UTF-8 so Chinese from Python shows up.
try { chcp 65001 | Out-Null } catch { }
$env:PYTHONIOENCODING = "utf-8"
$env:PYTHONUTF8 = "1"
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8 } catch { }

function Say($msg, $color = "Gray") { Write-Host $msg -ForegroundColor $color }

# ---- locate python ----
$py = $null
foreach ($name in @("python", "py", "python3")) {
    $cmd = Get-Command $name -ErrorAction SilentlyContinue
    if ($cmd) { $py = $cmd.Source; break }
}
if (-not $py) {
    Say "Python not found. Install Python 3.9+ and tick 'Add to PATH'." "Red"
    exit 1
}
$ver = & $py -c "import sys; print(str(sys.version_info[0]) + '.' + str(sys.version_info[1]))"
Say "Python $ver  ($py)" "DarkGray"

# ---- dependency check: warn only, never block ----
& $py -c "import cv2, numpy" 2>$null
if ($LASTEXITCODE -ne 0) {
    Say "opencv / numpy missing, vision disabled. Install with:" "Yellow"
    Say "    $py -m pip install opencv-python numpy" "Yellow"
    if ($Camera) { $Camera = "" }
}

# ---- list cameras when selecting by name, and fall back if it is gone ----
if ($Camera -ne "" -and -not ($Camera -match '^-?\d+$')) {
    $names = & $py -c "import sys; sys.path.insert(0, '.'); from vision.camera import Camera; print(chr(10).join(Camera.list_devices()))" 2>$null
    $list = @()
    if ($names) { $list = @($names | Where-Object { $_ -ne "" }) }
    if ($list.Count -gt 0) {
        Say "Cameras:" "DarkGray"
        $i = 0
        foreach ($n in $list) { Say ("  [$i] $n") "DarkGray"; $i++ }
        $hit = $false
        foreach ($n in $list) { if ($n -like "*$Camera*") { $hit = $true; break } }
        if (-not $hit) {
            # 名字对不上就停下来说清楚，绝不悄悄退回 [0]——那会打开笔记本
            # 自带的前置摄像头，看到的画面完全不对，排查起来很费劲。
            Say "Camera '$Camera' not found. Fix the name or pass an index:" "Red"
            exit 1
        }
    }
    else {
        Say "pygrabber not installed, cannot list cameras by name." "Yellow"
        Say "  $py -m pip install pygrabber" "Yellow"
        Say "  or pass an index like -Camera 3" "Yellow"
        if ($Camera -notmatch '^-?\d+$') { exit 1 }
    }
}

# ---- build arguments ----
$teleopArgs = @("teleop.py", "--port", $Port, "--http-port", $HttpPort, "--lf-speed", $LfSpeed)
if ($Camera -ne "") { $teleopArgs += @("--camera", $Camera) }
if ($LiftCpm -ne "") { $teleopArgs += @("--lift-cpm", $LiftCpm, "--lift-max", $LiftMax) }

$url = "http://127.0.0.1:$HttpPort/"

$lan = @()
try {
    $lan = Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
           Where-Object { $_.IPAddress -notmatch '^127\.' -and $_.IPAddress -notmatch '^169\.254\.' } |
           Select-Object -ExpandProperty IPAddress
} catch { }

Say ""
Say "Teleop page: $url" "Green"
foreach ($ip in $lan) { Say ("  same LAN: http://{0}:{1}/" -f $ip, $HttpPort) "DarkGray" }
Say ("  camera: {0}    link: {1}" -f $(if ($Camera) { $Camera } else { "off" }), $Port) "DarkGray"
Say "  Ctrl-C to stop" "DarkGray"
Say ""

if (-not $NoBrowser) { Start-Process $url | Out-Null }

Push-Location $HostDir
$code = 0
try {
    & $py @teleopArgs
    $code = $LASTEXITCODE
} finally {
    Pop-Location
}

if ($code -ne 0 -and $Port -eq "ble") {
    Say ""
    Say "BLE connect failed. Is the car powered on and the module advertising?" "Yellow"
    Say "  UI only:        .\start_teleop.ps1 -Port sim" "Yellow"
    Say "  explicit addr:  .\start_teleop.ps1 -Port ble:48:87:2D:D0:AC:A1" "Yellow"
}

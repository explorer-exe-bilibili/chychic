<#
.SYNOPSIS
    把 host/ 推到手机 chroot 里，可选顺便启动/重启网页遥控。

.DESCRIPTION
    做的事和手动敲 adb 一样，只是把顺序、备份、自检都固定下来：
      1. 连接设备（记住上次用的 IP）
      2. 推到临时目录，去掉 __pycache__
      3. 旧的改名为 host.old 当回滚点，新的换上去
      4. 在 chroot 里跑 tools/selfcheck.py，失败就自动回滚
      5. 需要的话启动 teleop，等端口起来再报告地址

.EXAMPLE
    .\deploy.ps1                     # 用上次的 IP 推代码
    .\deploy.ps1 -Ip 10.71.75.207    # 指定 IP
    .\deploy.ps1 -Start              # 推完并重启网页遥控（默认开 USB 摄像头）
    .\deploy.ps1 -Start -Camera ""   # 只遥控，不开视觉
    .\deploy.ps1 -Stop               # 只停遥控，不推代码
    .\deploy.ps1 -Rollback           # 回滚到上次的 host.old
#>
param(
    [string]$Ip = "",
    [string]$Adb = "",
    [switch]$Start,
    [switch]$Stop,
    [switch]$Rollback,
    [switch]$NoVerify,
    [string]$Port = "socket://127.0.0.1:9000",
    [string]$Camera = "uvc",
    [string]$LiftCpm = "",
    [int]$LiftMax = 70,
    [double]$LfSpeed = 120.0,
    [int]$HttpPort = 8000
)

$ErrorActionPreference = "Stop"

# ---- 常量：要改设备布局只改这里 ------------------------------------------
$Chroot = "/data/linux/ubuntu"
$Dest   = "$Chroot/opt/robot/host"
$Old    = "$Chroot/opt/robot/host.old"
$Stage  = "/data/local/tmp/hostnew"
$Log    = "/data/local/tmp/teleop.log"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..\..")).Path
$HostDir = Join-Path $RepoRoot "host"
$LastIpFile = Join-Path $PSScriptRoot ".last_ip"

function Say($msg, $color = "Gray") { Write-Host $msg -ForegroundColor $color }
function Die($msg) { Say "错误：$msg" "Red"; exit 1 }

function Resolve-Adb {
    if ($Adb) { if (Test-Path $Adb) { return $Adb } else { Die "找不到 -Adb 指定的 $Adb" } }
    $cmd = Get-Command adb -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    foreach ($p in @("$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe",
                     "$env:ProgramFiles\Android\Sdk\platform-tools\adb.exe",
                     "C:\platform-tools\adb.exe")) {
        if (Test-Path $p) { return $p }
    }
    Die "找不到 adb.exe，请安装 platform-tools 或用 -Adb 指定路径"
}

function Sh($cmd) {
    # 执行一条设备上的命令，返回输出行；失败返回空
    & $script:AdbExe -s $script:Serial shell $cmd 2>&1
}

function Get-Serial {
    param([string]$WantIp)

    # 先看已经连上的设备：用户已经连好时绝不先 connect 旧 IP（旧 IP 的
    # adb connect 会卡在 TCP 超时，等待时间看起来像“连了半天”）。
    $lines = @(& $script:AdbExe devices |
        ForEach-Object { ($_ -replace "`r", "").Trim() } |
        Where-Object { $_ -match "^\S+\s+device$" } |
        ForEach-Object { ($_ -split "\s+")[0] })
    if ($lines.Count -gt 0) {
        $want = if ($WantIp) { if ($WantIp -match ":") { $WantIp } else { "${WantIp}:5555" } } else { "" }
        $pick = if ($want) { $lines | Where-Object { $_ -eq $want } | Select-Object -First 1 } else { $lines[0] }
        if ($pick) {
            Set-Content -Path $LastIpFile -Value ($pick -replace ":5555$", "") -NoNewline
            Say "设备：$pick" "Green"
            return $pick
        }
    }

    # 没有在线设备才尝试连接；只连一次，小步轮询，不再 disconnect/重试 3 轮
    $ip = $WantIp
    if (-not $ip -and (Test-Path $LastIpFile)) { $ip = (Get-Content $LastIpFile -Raw).Trim() }
    if ($ip) {
        $serial = if ($ip -match ":") { $ip } else { "${ip}:5555" }
        Say "连接 $serial ..." "DarkGray"
        & $script:AdbExe connect $serial 2>&1 | Out-Null
        for ($i = 0; $i -lt 6; $i++) {
            Start-Sleep -Milliseconds 300
            $lines = @(& $script:AdbExe devices |
                ForEach-Object { ($_ -replace "`r", "").Trim() } |
                Where-Object { $_ -match "^\S+\s+device$" } |
                ForEach-Object { ($_ -split "\s+")[0] })
            if ($lines -contains $serial) {
                Set-Content -Path $LastIpFile -Value ($serial -replace ":5555$", "") -NoNewline
                Say "设备：$serial" "Green"
                return $serial
            }
        }
    }

    Say "没有可用设备。" "Red"
    Say "  1) 手机开 USB 调试并插线，或" "Yellow"
    Say "  2) 手机上先 adb tcpip 5555，再：.\deploy.ps1 -Ip <手机IP>" "Yellow"
    exit 1
}

function Stop-Teleop {
    $out = Sh 'su -c ''pkill -f "[t]eleop.py"'''
    if ($LASTEXITCODE -ne 0 -or "$out" -match "not found|inaccessible") {
        # toybox 没有 pkill 时退回到 ps + kill
        $ps = Sh "su -c 'ps -A -o PID,ARGS'"
        $victim = ($ps | Where-Object { $_ -match "teleop\.py" } |
                   ForEach-Object { ($_ -split "\s+")[1] } | Select-Object -First 1)
        if ($victim) { Sh "su -c 'kill $victim'" | Out-Null }
    }
    Start-Sleep -Milliseconds 500
}

function Test-Port {
    param([int]$Port, [string]$Where)
    return (Test-NetConnection -ComputerName $Where -Port $Port -WarningAction SilentlyContinue).TcpTestSucceeded
}

# ==========================================================================
$script:AdbExe = Resolve-Adb
Say "adb  : $script:AdbExe" "DarkGray"

if (-not $Stop -and -not $Rollback) {
    if (-not (Test-Path $HostDir)) { Die "找不到 $HostDir" }
}

$script:Serial = Get-Serial -WantIp $Ip

if ($Stop) {
    Say "停止遥控 ..."
    Stop-Teleop
    Say "已停止" "Green"
    exit 0
}

if ($Rollback) {
    Say "回滚到 host.old ..."
    $r = Sh "su -c 'test -d $Old && mv $Dest $Dest.broken && mv $Old $Dest && echo ROLLED'"
    if ("$r" -match "ROLLED") { Say "已回滚（坏的那份留在 host.broken）" "Green"; exit 0 }
    Die "没有可回滚的 host.old"
}

# ---- 1. 推送 --------------------------------------------------------------
Say "`n[1/4] 打包 host/（排除 logs/缓存/媒体）并推送 ..." "Cyan"
$Tar = Join-Path $env:TEMP "host_deploy.tar"
if (Test-Path $Tar) { Remove-Item -Force $Tar }
& tar -C $HostDir -cf $Tar --exclude=logs --exclude=__pycache__ --exclude=*.pyc --exclude=*.mp4 --exclude=*.jpg --exclude=*.jpeg --exclude=*.png --exclude=_diag* --exclude=_dbg* .
if ($LASTEXITCODE -ne 0) { Die "打包 host 失败" }
Sh "su -c 'rm -rf $Stage; mkdir -p $Stage'" | Out-Null
& $script:AdbExe -s $script:Serial push $Tar "/data/local/tmp/host_deploy.tar" | Out-Null
if ($LASTEXITCODE -ne 0) { Die "推送失败" }
Sh "su -c 'tar -xf /data/local/tmp/host_deploy.tar -C $Stage; rm -f /data/local/tmp/host_deploy.tar'" | Out-Null
# 保留手机现场颜色标定：PC 没有 color_calib.json 时不能把它换丢
Sh "su -c 'if [ -f $Dest/color_calib.json ] && [ ! -f $Stage/color_calib.json ]; then cp $Dest/color_calib.json $Stage/; fi'" | Out-Null
Remove-Item -Force $Tar
Say "  OK" "Green"

# ---- 2. 换上去 ------------------------------------------------------------
Say "[2/4] 备份旧版并换上新版 ..." "Cyan"
$swap = Sh "su -c 'rm -rf $Old; if [ -d $Dest ]; then mv $Dest $Old; fi; mv $Stage $Dest && chmod -R 755 $Dest && echo SWAPPED'"
if ("$swap" -notmatch "SWAPPED") { Die "换版失败：$swap" }
Say "  OK（旧版在 host.old）" "Green"

# ---- 3. 自检 --------------------------------------------------------------
if (-not $NoVerify) {
    Say "[3/4] 在 chroot 里自检 ..." "Cyan"
    $check = Sh "su -c 'chroot $Chroot /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root python3 /opt/robot/host/tools/selfcheck.py'"
    $check | ForEach-Object { Say "  $_" }
    if ("$check" -match "失败 ") {
        Say "自检失败，自动回滚 ..." "Red"
        Sh "su -c 'rm -rf $Dest.broken; mv $Dest $Dest.broken; mv $Old $Dest'" | Out-Null
        Die "已回滚"
    }
    Say "  OK" "Green"
} else {
    Say "[3/4] 跳过自检（-NoVerify）" "Yellow"
}

# ---- 4. 启动 --------------------------------------------------------------
if ($Start) {
    Say "[4/4] 启动网页遥控 ..." "Cyan"
    Stop-Teleop
    $teleopArgs = "--port $Port --http-port $HttpPort"
    if ($Camera) { $teleopArgs += " --camera $Camera" }
    if ($LiftCpm) { $teleopArgs += " --lift-cpm $LiftCpm --lift-max $LiftMax" }
    $teleopArgs += " --lf-speed $LfSpeed"
    $inner = "chroot $Chroot /usr/bin/env -i PATH=/usr/bin:/bin HOME=/root python3 /opt/robot/host/teleop.py $teleopArgs > $Log 2>&1"
    Sh "su -c 'nohup $inner &'" | Out-Null
    Start-Sleep -Seconds 3

    $ipForTest = if ($script:Serial -match "^([\d\.]+):") { $Matches[1] } else { "" }
    if ($ipForTest -and (Test-Port -Port $HttpPort -Where $ipForTest)) {
        Say "  OK  http://${ipForTest}:$HttpPort/" "Green"
    } elseif ($ipForTest) {
        Say "  端口 $HttpPort 没起来，看日志：" "Red"
        Sh "su -c 'tail -30 $Log'" | ForEach-Object { Say "    $_" }
        Say "`n常见原因：" "Yellow"
        Say "  · 蓝牙桥 App 没开 / 蓝牙没连 → 检查 127.0.0.1:9000 是否在监听" "Yellow"
        Say "  · 用 USB CH340 时改 -Port android" "Yellow"
        exit 1
    } else {
        Say "  已启动（USB 连接，IP 未知，请用手机 IP 访问）" "Yellow"
    }
} else {
    Say "[4/4] 未启动（加 -Start 可顺便启动）" "DarkGray"
}

Say "`n完成。" "Green"

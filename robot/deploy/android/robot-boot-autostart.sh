#!/system/bin/sh
# 机器人手机开机自启（Magisk service.d 以 root 执行）
# 1) 挂载 chroot 的 /dev /dev/pts /proc /sys
# 2) 启动 chroot 里的 sshd
# 3) 打开 adb TCP 5555（persist 属性 + 重启 adbd）
ROOT=/data/linux/ubuntu
LOG=/data/local/tmp/robot_autostart.log
exec >>"$LOG" 2>&1
echo "=== $(date '+%Y-%m-%d %H:%M:%S') robot autostart ==="

# ---- 1. chroot 挂载 ------------------------------------------------------
mkdir -p "$ROOT/dev" "$ROOT/proc" "$ROOT/sys" "$ROOT/dev/pts" "$ROOT/run/sshd" 2>/dev/null
# /dev 在 chroot 里可能只是普通目录（/dev/null 不是字符设备），不能只看 mountpoint
if ! mountpoint -q "$ROOT/dev" || [ ! -c "$ROOT/dev/null" ]; then
  mount --bind /dev "$ROOT/dev" && echo "mounted /dev" || echo "mount /dev FAILED"
fi
# /dev/pts 是独立 devpts 挂载，bind /dev 不会带上子挂载，SSH 开 PTY 必须有它
if [ -d /dev/pts ]; then
  if ! mountpoint -q "$ROOT/dev/pts"; then
    mount --bind /dev/pts "$ROOT/dev/pts" && echo "mounted /dev/pts" || echo "mount /dev/pts FAILED"
  fi
fi
if ! mountpoint -q "$ROOT/proc"; then
  mount --bind /proc "$ROOT/proc" && echo "mounted /proc" || echo "mount /proc FAILED"
fi
if ! mountpoint -q "$ROOT/sys"; then
  mount --bind /sys "$ROOT/sys" && echo "mounted /sys" || echo "mount /sys FAILED"
fi

# ---- 2. sshd -------------------------------------------------------------
if [ -x "$ROOT/usr/sbin/sshd" ] && [ -f "$ROOT/etc/ssh/sshd_config" ]; then
  chmod 0755 "$ROOT/run/sshd" 2>/dev/null
  # 带 -E /tmp/sshd-boot.log 时进程名会变成 sshd-boot.log，pidof sshd 找不到
  if ps -A | grep -q '[s]shd'; then
    echo "sshd already running"
  elif chroot "$ROOT" /usr/sbin/sshd -E /tmp/sshd-boot.log; then
    echo "sshd started"
  else
    echo "sshd start FAILED"
  fi
else
  echo "sshd missing (skip)"
fi

# ---- 3. adb TCP 5555 -----------------------------------------------------
if [ "$SKIP_ADB_RESTART" = "1" ]; then
  echo "SKIP_ADB_RESTART=1 (adb untouched)"
  exit 0
fi
setprop persist.adb.tcp.port 5555 && echo "persist.adb.tcp.port=5555" || echo "set persist FAILED"
setprop service.adb.tcp.port 5555 && echo "service.adb.tcp.port=5555" || echo "set service FAILED"
stop adbd
sleep 1
start adbd
sleep 1
echo "adbd restarted: service=$(getprop service.adb.tcp.port) persist=$(getprop persist.adb.tcp.port)"
echo "pids: $(pidof sshd adbd)"
exit 0
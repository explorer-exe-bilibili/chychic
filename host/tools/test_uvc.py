#!/usr/bin/env python3
"""UVC 隔离采帧模块（vision/uvc.py）的离线单元测试。

不依赖真实 USB 摄像头或 libuvc.so.0，在 PC 与手机 chroot 下都能运行：
    python3 tools/test_uvc.py
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# tools/ 下的测试脚本需要能直接 import 上一级 host/ 内的模块
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision import uvc  # noqa: E402


def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def test_mjpeg_validation() -> None:
    """校验 JPEG SOI/EOI 过滤逻辑，拦截截断帧。"""
    good_frame = b"\xff\xd8" + (b"\x11" * 120) + b"\xff\xd9"
    padded_good = b"\xff\xd8" + (b"\x22" * 120) + b"\xff\xd9\x00\x00\x00"
    truncated_frame = b"\xff\xd8" + (b"\x33" * 120)
    bad_header = b"\x00\x00" + (b"\x44" * 120) + b"\xff\xd9"
    too_short = b"\xff\xd8\xff\xd9"

    _assert(uvc._is_valid_mjpeg(good_frame), "正常 MJPEG 应通过校验")
    _assert(uvc._is_valid_mjpeg(padded_good), "末尾带少量填充字节的 MJPEG 应通过校验")
    _assert(not uvc._is_valid_mjpeg(truncated_frame), "缺少 EOI 的截断帧必须被拦截")
    _assert(not uvc._is_valid_mjpeg(bad_header), "缺少 SOI 的坏帧必须被拦截")
    _assert(not uvc._is_valid_mjpeg(too_short), "过短数据必须被拦截")


def test_pipe_protocol() -> None:
    """校验管道二进制分包协议的编解码与 EOF 行为。"""
    r_fd, w_fd = os.pipe()
    try:
        uvc._send_packet(w_fd, uvc._MSG_READY, uvc._READY_PAYLOAD.pack(1280, 720, 30))
        uvc._send_packet(w_fd, uvc._MSG_FRAME, b"\xff\xd8payload\xff\xd9")
        os.close(w_fd)
        w_fd = -1

        pkt1 = uvc._read_packet_fd(r_fd)
        _assert(pkt1 is not None and pkt1[0] == uvc._MSG_READY, f"包 1 异常：{pkt1}")
        _assert(uvc._READY_PAYLOAD.unpack(pkt1[1]) == (1280, 720, 30), "分辨率解包错误")

        pkt2 = uvc._read_packet_fd(r_fd)
        _assert(pkt2 == (uvc._MSG_FRAME, b"\xff\xd8payload\xff\xd9"), f"包 2 异常：{pkt2}")

        pkt3 = uvc._read_packet_fd(r_fd)
        _assert(pkt3 is None, "写端关闭后应返回 None (EOF)")
    finally:
        os.close(r_fd)
        if w_fd >= 0:
            os.close(w_fd)


def test_sysfs_usb_reset() -> None:
    """校验按 VID/PID 定位 sysfs 目录并写 authorized 0→1 的软复位流程。"""
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        dev_match = root / "1-1.4"
        dev_match.mkdir()
        (dev_match / "idVendor").write_text("0bda\n", encoding="ascii")
        (dev_match / "idProduct").write_text("3031\n", encoding="ascii")
        auth_file = dev_match / "authorized"
        auth_file.write_text("1\n", encoding="ascii")

        dev_other = root / "1-1"
        dev_other.mkdir()
        (dev_other / "idVendor").write_text("214b\n", encoding="ascii")
        (dev_other / "idProduct").write_text("7260\n", encoding="ascii")

        found = uvc._find_usb_sysfs_paths(0x0BDA, 0x3031, sysfs_dir=root)
        _assert(found == [dev_match], f"sysfs 匹配错误：{found}")

        orig_sleep = uvc.time.sleep
        uvc.time.sleep = lambda _s: None
        try:
            ok = uvc._reset_usb_device(0x0BDA, 0x3031, sysfs_dir=root)
            _assert(ok, "应成功执行 sysfs authorized 复位")
            _assert(auth_file.read_text(encoding="ascii").strip() == "1", "复位后 authorized 应恢复为 1")
            _assert(not uvc._reset_usb_device(0x1234, 0x5678, sysfs_dir=root), "不存在设备应返回 False")
        finally:
            uvc.time.sleep = orig_sleep


def test_terminate_deadlocked_worker() -> None:
    """模拟 libuvc 0.0.6 卡死并忽略 SIGTERM 的子进程，验证父进程在超时后强制强杀不死锁。"""
    if sys.platform == "win32":
        # Windows 上 terminate() 直接调用 TerminateProcess，无法模拟忽略 SIGTERM
        return
    # 子进程忽略 SIGTERM 后长睡，模拟 uvc_stop_streaming 永久卡死在 pthread_cond_wait
    proc = subprocess.Popen(
        [
            sys.executable,
            "-c",
            "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); print('OK', flush=True); time.sleep(30)",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
    )
    try:
        line = proc.stdout.readline()
        _assert(line.strip() == b"OK", "测试子进程未就绪")
        cam = uvc.UvcCamera.__new__(uvc.UvcCamera)
        cam._forced_kills = 0
        t0 = time.monotonic()
        cam._terminate_process(proc, None)
        dt = time.monotonic() - t0
        _assert(proc.poll() is not None, "卡死子进程应已被 SIGKILL 回收")
        _assert(cam._forced_kills == 1, f"forced_kills 应为 1，实际 {cam._forced_kills}")
        _assert(dt < 2.0, f"终止耗时过长：{dt:.2f}s")
    finally:
        if proc.stdout:
            proc.stdout.close()
        if proc.poll() is None:
            proc.kill()
            proc.wait()


def test_size_list_codec() -> None:
    """校验候选分辨率列表的命令行序列化与反序列化。"""
    sizes = [(1280, 720, 30), (640, 480, 30)]
    encoded = uvc._format_size_list(sizes)
    _assert(encoded == "1280x720@30,640x480@30", f"格式化异常：{encoded}")
    _assert(uvc._parse_size_list(encoded) == sizes, "反序列化结果不匹配")


def main() -> int:
    tests = [
        test_mjpeg_validation,
        test_pipe_protocol,
        test_sysfs_usb_reset,
        test_terminate_deadlocked_worker,
        test_size_list_codec,
    ]
    for fn in tests:
        fn()
        print(f"  PASS  {fn.__name__}")
    print(f"全部 {len(tests)} 项 UVC 测试通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

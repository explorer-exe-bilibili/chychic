#!/usr/bin/env python3
"""把每个摄像头序号各拍一张，拼成带编号的对照图。

    python3 tools/cam_scan.py               # 扫 0~9
    python3 tools/cam_scan.py --max 5
    python3 tools/cam_scan.py --out shots

为什么需要这个
    pygrabber 列名字的顺序，和 OpenCV 用 CAP_DSHOW 打开时的序号**不一定
    是同一套**。有虚拟摄像头（OBS、手机投屏之类）混在里面时，两边就会
    错位，结果是「我明明选的是 Integrated，打开的是手机后置」。

    所以别按名字猜，按 OpenCV 的序号一个个试，看图认人，然后把序号写进
    -Camera。

输出
    控制台打印每个序号开没开起来、分辨率多少、亮度多少；
    shots/cam_N.png 是每个序号的一帧，shots/contact.png 是拼图。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402


def grab(index: int, backend: int, warmup: float = 0.6):
    """打开 index，读一帧。返回 (帧或 None, 说明)。"""
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened():
        cap.release()
        return None, "打不开"
    frame = None
    import time

    end = time.monotonic() + warmup
    while time.monotonic() < end:
        ok, img = cap.read()
        if ok and img is not None:
            frame = img
    cap.release()
    if frame is None:
        return None, "能打开但读不到帧"
    return frame, f"{frame.shape[1]}x{frame.shape[0]} 亮度 {frame.mean():.0f}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--max", type=int, default=10, help="最多试到序号几")
    ap.add_argument("--out", default="shots", help="输出目录")
    ap.add_argument("--backend", default="dshow", choices=["dshow", "any"])
    ap.add_argument("--list", action="store_true", help="只打印可用的序号，给启动脚本解析")
    args = ap.parse_args()

    backend = cv2.CAP_DSHOW if args.backend == "dshow" else cv2.CAP_ANY

    if args.list:
        # 机器可读：序号|分辨率|亮度。启动脚本据此列菜单。
        for i in range(args.max):
            frame, note = grab(i, backend, warmup=0.35)
            if frame is not None:
                print(f"{i}|{frame.shape[1]}x{frame.shape[0]}|{frame.mean():.0f}")
        return 0

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    tiles, labels = [], []
    for i in range(args.max):
        frame, note = grab(i, backend)
        print(f"[{i:2d}] {note}")
        if frame is None:
            continue
        cv2.imwrite(str(out / f"cam_{i}.png"), frame)
        tile = cv2.resize(frame, (480, 270))
        cv2.rectangle(tile, (0, 0), (120, 30), (0, 0, 0), -1)
        cv2.putText(tile, f"index {i}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        tiles.append(tile)
        labels.append(i)

    if not tiles:
        print("一个都没开起来。检查摄像头是否插好、别的程序是否占着。")
        return 1

    while len(tiles) % 2:
        tiles.append(np.zeros((270, 480, 3), np.uint8))
    rows = [np.hstack(tiles[i : i + 2]) for i in range(0, len(tiles), 2)]
    sheet = np.vstack(rows)
    cv2.imwrite(str(out / "contact.png"), sheet)
    print(f"\n拼图：{out / 'contact.png'}")
    print("看图认准是哪个序号，然后：start_teleop.bat -Camera <序号>")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

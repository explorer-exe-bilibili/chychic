#!/usr/bin/env python3
"""黄/红物块阈值调参工具。

    # 有显示器：滑条实时调，按 p 打印当前阈值，按 q 退出
    python3 tools/color_tune.py --image shot.jpg
    python3 tools/color_tune.py --camera 0

    # 没显示器（SSH 到车上）：直接出对比图，拿回来看
    python3 tools/color_tune.py --image shot.jpg --headless --save tune.png

调完把打印出来的 RED_RANGES / YELLOW_RANGES 抄回 vision/blocks.py。

为什么需要这个工具
    阈值天生是跟着灯走的。同一个物块，白天窗边和场地顶灯下差很多，
    坐在电脑前猜没用，必须拿实拍图当场调。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from vision import blocks as blk  # noqa: E402

WINDOW = "color tune"


def build_ranges(state: dict) -> dict:
    """按滑条状态拼出两组 HSV 区间。"""
    red = (
        ((state["r_hlo"], state["r_slo"], state["r_vlo"]), (state["r_hhi"], 255, 255)),
        ((170, state["r_slo"], state["r_vlo"]), (180, 255, 255)),
    )
    yellow = (((state["y_hlo"], state["y_slo"], state["y_vlo"]), (state["y_hhi"], 255, 255)),)
    return {"red": red, "yellow": yellow}


def side_by_side(frame, masks: dict, detections) -> np.ndarray:
    """原图（带框）+ 红掩膜 + 黄掩膜，横着拼一张。

    一眼能看出阈值调过头没有：掩膜里除了物块还有大片白，就是阈值太宽。
    """
    drawn = blk.draw(frame, detections)
    red = cv2.cvtColor(masks["red"], cv2.COLOR_GRAY2BGR)
    yellow = cv2.cvtColor(masks["yellow"], cv2.COLOR_GRAY2BGR)
    return np.hstack([drawn, red, yellow])


def make_detector(state: dict) -> blk.BlockDetector:
    det = blk.BlockDetector()
    return det


def run_headless(frame, save: Path | None) -> int:
    det = blk.BlockDetector()
    found = det.detect(frame)
    print(f"检测到 {len(found)} 个色块：")
    for b in found:
        print(
            f"  {blk.COLOR_CN[b.color]}  offset={b.offset(frame.shape[1]):+.2f} "
            f"area={b.area} fill={b.fill:.2f} bottom={b.bottom():.0f}"
        )
    if save is not None:
        out = side_by_side(frame, det.masks(frame), found)
        save.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(save), out)
        print(f"对比图已写到 {save}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--image", help="单张图片")
    src.add_argument("--video", help="视频文件")
    src.add_argument("--camera", help="摄像头序号或 MJPEG URL")
    ap.add_argument("--headless", action="store_true", help="不开窗口，只出图")
    ap.add_argument("--save", help="对比图输出路径")
    args = ap.parse_args()

    save = Path(args.save) if args.save else None

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"读不到图片：{args.image}")
            return 1
        if args.headless or save is not None:
            return run_headless(frame, save)
        cap = None
    else:
        target = int(args.camera) if (args.camera or "").isdigit() else args.camera
        cap = cv2.VideoCapture(target)
        if not cap.isOpened():
            print(f"打不开视频源：{args.camera or args.video}")
            return 1
        if args.video:
            cap = cv2.VideoCapture(args.video)
        ok, frame = cap.read()
        if not ok:
            print("读不到帧")
            return 1
        if args.headless or save is not None:
            return run_headless(frame, save)

    # ---- 交互调参 ----------------------------------------------------
    state = {
        "r_hlo": blk.RED_RANGES[0][0][0], "r_hhi": blk.RED_RANGES[0][1][0],
        "r_slo": blk.RED_RANGES[0][0][1], "r_vlo": blk.RED_RANGES[0][0][2],
        "y_hlo": blk.YELLOW_RANGES[0][0][0], "y_hhi": blk.YELLOW_RANGES[0][1][0],
        "y_slo": blk.YELLOW_RANGES[0][0][1], "y_vlo": blk.YELLOW_RANGES[0][0][2],
    }
    limits = {"hlo": 179, "hhi": 179, "slo": 255, "vlo": 255}

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    for key, value in state.items():
        suffix = key.split("_")[1]
        cv2.createTrackbar(key, WINDOW, value, limits[suffix], lambda _v: None)

    print("滑条调好后按 p 打印阈值，q 退出")
    while True:
        for key in state:
            state[key] = cv2.getTrackbarPos(key, WINDOW)

        ranges = build_ranges(state)
        # 临时把区间塞进检测器：调参时不想重启进程
        blk.RED_RANGES = ranges["red"]
        blk.YELLOW_RANGES = ranges["yellow"]
        det = blk.BlockDetector()
        found = det.detect(frame)
        cv2.imshow(WINDOW, side_by_side(frame, det.masks(frame), found))

        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        if key == ord("p"):
            print("\nRED_RANGES = ((%r, (255, 255, 255)), ((170, %d, %d), (180, 255, 255)))"
                  % (ranges["red"][0][0], state["r_slo"], state["r_vlo"]))
            print("YELLOW_RANGES = ((%r, (255, 255, 255)),)" % (ranges["yellow"][0][0],))
            print()

    cv2.destroyAllWindows()
    if cap is not None:
        cap.release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

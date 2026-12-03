#!/usr/bin/env python3
"""物块颜色阈值调参工具。

    # 有显示器：滑条实时调，按 p 打印当前阈值，按 q 退出
    python3 tools/color_tune.py --image shot.jpg --color darkblue
    python3 tools/color_tune.py --camera 0 --color green

    # 没显示器（SSH 到车上）：直接出对比图，拿回来看
    python3 tools/color_tune.py --image shot.jpg --headless --save tune.png

调完把打印出来的那一行抄回 vision/blocks.py 的 COLOR_RANGES。

为什么需要这个工具
    阈值天生是跟着灯走的。同一个物块，白天窗边和场地顶灯下差很多，
    坐在电脑前猜没用，必须拿实拍图当场调。深蓝和浅蓝尤其——它们色相
    几乎一样，差在明度和饱和度，最吃灯光。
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
#: 红色跨 0 度，第二段固定从 170 开始，所以只调第一段的上界。
RED_WRAP = 170


def _ranges(state: dict, color: str) -> tuple:
    """按滑条状态拼出一组 HSV 区间。"""
    lo = (state["hlo"], state["slo"], state["vlo"])
    hi = (state["hhi"], 255, 255)
    if color == "red":
        return ((lo, hi), ((RED_WRAP, state["slo"], state["vlo"]), (180, 255, 255)))
    return ((lo, hi),)


def _detect(frame, color: str, state: dict):
    """临时替换阈值跑一次检测，跑完还原，避免污染全局配置。"""
    saved = blk.COLOR_RANGES[color]
    blk.COLOR_RANGES[color] = _ranges(state, color)
    try:
        det = blk.BlockDetector(colors=(color,))
        found = det.detect(frame)
        masks = det.masks(frame)
    finally:
        blk.COLOR_RANGES[color] = saved
    return found, masks[color]


def side_by_side(frame, mask, detections, color: str) -> np.ndarray:
    """[带框原图 | 掩膜] 横着拼一张。掩膜里除了物块还有大片白，就是阈值太宽。"""
    drawn = blk.draw(frame, detections)
    mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    return np.hstack([drawn, mask_bgr])


def _print_ranges(state: dict, color: str) -> None:
    ranges = _ranges(state, color)
    if color == "red":
        print(
            f'    "red": (({ranges[0][0]}, (255, 255, 255)), '
            f"(({RED_WRAP}, {state['slo']}, {state['vlo']}), (180, 255, 255))),"
        )
    else:
        print(f'    "{color}": (({ranges[0][0]}, (255, 255, 255)),),')


def main() -> int:
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--image", help="单张图片")
    src.add_argument("--video", help="视频文件")
    src.add_argument("--camera", help="摄像头序号或 MJPEG URL")
    ap.add_argument("--color", default="yellow", choices=sorted(blk.COLOR_RANGES), help="要调哪个颜色")
    ap.add_argument("--headless", action="store_true", help="不开窗口，只出图")
    ap.add_argument("--save", help="对比图输出路径")
    args = ap.parse_args()

    color = args.color
    base = blk.COLOR_RANGES[color][0]
    # 上界里 S/V 固定 255，滑条只调 lower 和 H 的上界
    state = {"hlo": base[0][0], "hhi": base[1][0], "slo": base[0][1], "vlo": base[0][2]}

    save = Path(args.save) if args.save else None
    cap = None

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"读不到图片：{args.image}")
            return 1
    else:
        target = args.camera if args.camera else args.video
        if target is not None and str(target).isdigit():
            target = int(target)
        cap = cv2.VideoCapture(target)
        if not cap.isOpened():
            print(f"打不开视频源：{target}")
            return 1
        ok, frame = cap.read()
        if not ok:
            print("读不到帧")
            return 1

    if args.headless or save is not None:
        found, mask = _detect(frame, color, state)
        print(f"颜色 {color}：检测到 {len(found)} 个")
        for b in found:
            print(f"  {b.describe(frame.shape[1])}")
        if save is not None:
            save.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(save), side_by_side(frame, mask, found, color))
            print(f"对比图已写到 {save}")
        if cap is not None:
            cap.release()
        return 0

    # ---- 交互调参 ----------------------------------------------------
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    for key, value, limit in (
        ("hlo", state["hlo"], 179),
        ("hhi", state["hhi"], 179),
        ("slo", state["slo"], 255),
        ("vlo", state["vlo"], 255),
    ):
        cv2.createTrackbar(key, WINDOW, value, limit, lambda _v: None)

    print(f"正在调 {color}。滑条调好后按 p 打印阈值，q 退出")
    while True:
        for key in state:
            state[key] = cv2.getTrackbarPos(key, WINDOW)
        found, mask = _detect(frame, color, state)
        cv2.imshow(WINDOW, side_by_side(frame, mask, found, color))
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            break
        if key == ord("p"):
            _print_ranges(state, color)

    cv2.destroyAllWindows()
    if cap is not None:
        cap.release()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

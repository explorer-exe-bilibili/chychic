"""地面标定：把「物料底边在画面里的行号」标成「地面上的距离」。

为什么要单独标这个
------------------
相机是斜装的（俯角约 40°），宽度公式 ``Z = fx·W/w`` 在这种几何下算出来的
是**光轴方向的斜距**，不是地面上的前进距离。几何仿真给出的偏差：

    物料在正前方 350mm      真值 350 / 宽度公式 300 / 地面反投影 330
    物料偏到画面右侧 350mm  真值 350 / 宽度公式 208 / 地面反投影 330
    物料在正前方 550mm      真值 550 / 宽度公式 453 / 地面反投影 531

两件事：俯角让斜距比地面距离短 15%；物料偏到画面边上时，直线投影沿径向
把它拉伸 1/cos²β，宽度虚胖、读数再低一截。

而物料的**底边落在地面上**，它的行号只由它在地面上的位置决定，和物料
多大、什么颜色、偏左偏右都无关。地面上 (D,0,0) 的点投到相机里满足

    v - cy = fy·(h·cosθ - D·sinθ) / (D·cosθ + h·sinθ)

解出 D 是 v 的一次分式，三个参数，摆三个距离各读一次就行——**不用量相机
高度，也不用量俯角**，装歪了自动吸收进参数里。

用法
----
    python tools/calib_floor.py                    # 默认 300 / 400 / 500 mm
    python tools/calib_floor.py --dists 250,350,450
    python tools/calib_floor.py --index 1          # 相机不是默认那个索引

量尺的起点固定在**车头最前端**，三次都用同一个参考点（参数会把整体偏置
吸收掉，只要前后一致）。操作：按屏幕提示把物料摆过去 → 空格记录 → 下一个；
录完自动拟合、打印残差、写 ``host/floor_calib.json``。ESC 放弃。

B 区「找物料」的距离读数和网页上的「距 xxxmm」都走这套映射
（``vision.distance.block_distance_mm``），标完不用重启服务。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import cv2

HOST_DIR = Path(__file__).resolve().parent.parent
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from vision.blocks import BlockDetector, draw as draw_blocks  # noqa: E402
from vision.distance import FloorMapper, FLOOR_FILE  # noqa: E402

#: 默认三个标定点（毫米，从车头前端量）
DEFAULT_DISTS = (300.0, 400.0, 500.0)
#: 记录时物料至少要这么大（像素宽），太小说明还没看清楚
MIN_WIDTH_PX = 12
LAST_CAM = HOST_DIR / ".last_cam"


def default_index() -> int:
    """沿用启动器上次选中的相机索引。"""
    try:
        return int(LAST_CAM.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        return 0


def open_camera(index: int, width: int, height: int):
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    cap = cv2.VideoCapture(index, backend)
    if not cap.isOpened() and backend != cv2.CAP_ANY:
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit(f"打不开摄像头 index={index}（换个索引试试：--index 0/1）")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def put_lines(frame, lines) -> None:
    """左上角叠几行字。cv2 画不了中文，这里全用 ASCII。"""
    y = 26
    for text in lines:
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 0, 0), 3)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 255), 1)
        y += 25


def main() -> int:
    parser = argparse.ArgumentParser(
        description="地面标定：物料底边行号 → 地面距离（三个距离各记一次）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--index", type=int, default=None, help="相机索引（默认读 .last_cam）")
    parser.add_argument("--dists", default=",".join(str(int(d)) for d in DEFAULT_DISTS),
                        help="三个标定距离，毫米，逗号分隔")
    parser.add_argument("--width", type=int, default=1280, help="采集宽度，要和实车一致")
    parser.add_argument("--height", type=int, default=720, help="采集高度")
    parser.add_argument("--out", default=str(FLOOR_FILE), help="输出 json 路径")
    args = parser.parse_args()

    try:
        dists = [float(x) for x in args.dists.replace("，", ",").split(",") if x.strip()]
    except ValueError:
        raise SystemExit(f"--dists 格式不对：{args.dists}")
    if len(dists) < 3:
        raise SystemExit("至少要 3 个距离")

    index = args.index if args.index is not None else default_index()
    cap = open_camera(index, args.width, args.height)
    detector = BlockDetector()
    samples: list[tuple[float, float]] = []

    # 和实车保持一致：实车跑的时候画面是先去畸变再检测的，这里采集也要去，
    # 否则标出来的「底边行号 → 距离」映射和车上差一截（尤其画面边缘）。
    undist = None
    try:
        from vision.distance import load as load_calib
        from vision.distortion import Undistorter, needed

        cal = load_calib()
        if cal is not None and needed(cal):
            undist = Undistorter(cal, alpha=0.0)
            print(f"  去畸变已开启（fx {cal.fx:.0f} → {und.fx:.0f}），和实车一致")
    except Exception as exc:  # noqa: BLE001
        print(f"  [warn] 去畸变没开成：{exc}")

    print(f"相机 index={index}，标定点 {', '.join(f'{d:.0f}' for d in dists)} mm")
    print("量尺起点固定在车头最前端，三次都一样。空格=记录，ESC=放弃\n")

    # 先算一下画面到底能看到多远处的地面：俯角大、视场窄的时候，想标的
    # 距离可能压根不在画面里（物料底部在画面之外），提前提醒省得白摆。
    try:
        from params import CAM_HEIGHT, CAM_PITCH_DEG
        from vision.distance import load as load_calib, visible_floor_mm

        band = visible_floor_mm(load_calib(), CAM_HEIGHT * 1000.0, CAM_PITCH_DEG, args.height)
        if band:
            near, far = band
            text = f"按当前内参和 CAM_HEIGHT/CAM_PITCH：地面可见 {near:.0f}~"
            text += "地平线" if far is None else f"{far:.0f}mm"
            print(text)
            if far is not None and max(dists) > far * 0.95:
                print(f"  ⚠ 最远的标定点 {max(dists):.0f}mm 已经超出可见范围，"
                      "把 --dists 改小，或者先量准 CAM_HEIGHT / CAM_PITCH_DEG")
            print()
    except Exception:  # noqa: BLE001 - 只是提示，算不出来就算了
        pass

    try:
        while len(samples) < len(dists):
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            h = frame.shape[0]
            if undist is not None:
                frame = undist(frame)
            blocks = detector.detect(frame)
            draw_blocks(frame, blocks)
            target = dists[len(samples)]
            biggest = max(blocks, key=lambda b: b.width) if blocks else None

            lines = [f"#{len(samples)+1} put object at {target:.0f} mm   SPACE=record  ESC=quit"]
            if biggest is None:
                lines.append("no object detected")
            else:
                lines.append(f"bottom={biggest.bottom():.0f}px  width={biggest.width}px  {biggest.color}")
                if biggest.width < MIN_WIDTH_PX:
                    lines.append(f"too small ({MIN_WIDTH_PX}px+) - move closer / check light")
            for i, (vrel, d) in enumerate(samples, 1):
                lines.append(f"  #{i} {d:.0f}mm -> bottom {vrel*100:.1f}%")
            put_lines(frame, lines)
            cv2.imshow("floor calib | SPACE=record  ESC=quit", frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                print("放弃，没写文件。")
                return 1
            if key == ord(" "):
                if biggest is None or biggest.width < MIN_WIDTH_PX:
                    print("  这一帧没认到足够大的物料，先别记。")
                    continue
                vrel = biggest.bottom() / max(1, h)
                samples.append((vrel, target))
                print(f"  记录 #{len(samples)}: {target:.0f}mm → 底边 {vrel*100:.1f}%"
                      f"（{biggest.bottom():.0f}px，宽 {biggest.width}px）")
    finally:
        cap.release()
        cv2.destroyAllWindows()

    if len({round(v, 4) for v, _ in samples}) < 3:
        print("三个点里有重复的行号，拟合没意义：确认三次真的换了距离。")
        return 1

    mapper = FloorMapper.fit(samples)
    out = mapper.save(args.out)

    print("\n" + "=" * 58)
    print(f"拟合 D = ({mapper.a:.1f}·v + {mapper.b:.1f}) / ({mapper.c:.3f}·v + 1)")
    lo, hi = mapper.range_mm()
    print(f"  有效范围 {lo:.0f}~{hi:.0f}mm（B 区触发距离要落在这个区间里，超出会退回宽度公式）")
    print(f"  残差 RMS = {mapper.rms_mm:.1f} mm")
    for vrel, d in samples:
        pred = mapper.depth_mm(vrel * 1000, 1000, check=False)
        print(f"  {d:5.0f}mm → 底边 {vrel*100:5.1f}% → 预测 {pred:5.0f}mm  ({pred - d:+.0f})")
    print(f"  已保存: {out}")
    print("=" * 58)
    if mapper.rms_mm > 40:
        print("残差偏大：物料是不是没摆正、或者曝光变了？建议重标一次。\n")
    else:
        print("可以用：B 区触发距离现在按地面距离算。\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

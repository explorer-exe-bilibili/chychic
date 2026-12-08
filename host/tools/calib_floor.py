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

量哪里（三条，别搞错）
---------------------
1. **量地面水平距离**，不是到相机的直线距离（斜距）。斜距 = √(D²+h²)，
   不是同一种曲线，拟合会有系统残差：250mm 处偏 +9%、450mm 处 +3%。
2. **从车头最前端（叉子前沿）沿地面量到物料**。其实任何固定原点都行——
   三点拟合会把「加一个常数」完全吸收掉（加常数后仍是同一种分式），
   所以从相机正下方、从叉子、从车尾量都可以，**只要三次是同一个起点**。
3. **物料要摆在你比赛时它实际会出现的那条线上**（横向位置也要一样）。
   三次都在同一条线上，拟合才是精确的；如果标定时摆在正前方、运行时
   物料偏在侧面（B 区实测 offset≈-0.7），误差约 Y²/(2D)：横向偏 150mm、
   距离 400mm 时约 +28mm（读数比真实远）。

操作：按屏幕提示把物料摆过去 → 空格记录 → 下一个；录完自动拟合、打印
残差、写 ``host/floor_calib.json``。ESC 放弃。

用什么标
--------
**一颗真实的哑铃物料就够**，三个距离都用它，不需要三颗、也不需要托盘或圆环。
要求只有四条：

1. 立正站在地面上（别横放、别歪倒、别垫高）——映射用的是**底边压地的那一行**；
2. 放在你比赛时它实际会出现的那条线上（横向位置也要对，见上面第 3 条）；
3. 颜色用现场最容易稳定检出的那个（几何映射和颜色无关，但底边必须被
   色块掩膜稳定框到；绿灯下挑绿色最稳）；
4. **画面里只放这一个彩色物体**——工具取的是画面里最宽的那个色块，
   旁边再有别的物料/色块就会挑错。

哑铃比随手拿的方块好：它底边干净（端盖压地），细腰不会让底边糊成一片。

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


def _make_undistorter(frame):
    """按**第一帧的真实分辨率**建去畸变器，和实车 teleop 的行为保持一致。

    相机实际分辨率不一定等于标定分辨率（Windows 上 DirectShow 常常只给
    640x480）：映射表按标定尺寸建、画面却小一圈的话，重映射后内容会缩在
    左上角、其余全黑。所以按 frame 的实际尺寸建，内参由 Undistorter
    自动按比例缩放。
    """
    try:
        from vision.distance import load as load_calib
        from vision.distortion import Undistorter, needed

        cal = load_calib()
        if cal is None:
            print("  没有相机标定文件，采集用原始画面")
            return None
        if not needed(cal):
            print("  标定里畸变系数为 0，不需要去畸变")
            return None
        h, w = frame.shape[:2]
        und = Undistorter(cal, alpha=0.0, size=(w, h))
        print(f"  去畸变已开启：画面 {w}x{h}（标定 {cal.w}x{cal.h}），"
              f"fx {cal.fx:.0f} → {und.fx:.0f}，和实车一致")
        return und
    except Exception as exc:  # noqa: BLE001
        print(f"  [warn] 去畸变没开成：{exc}")
        return None


def _grab_valid(cap, detector, undist, timeout: float = 1.2):
    """按空格后在 ``timeout`` 内找一帧「认到了且够大」的物料。

    为什么要等：人眼看到的是实时画面，程序吃的是另一帧；单帧采样经常
    正好碰上自动曝光切换或者相机抖的那一帧，白白多按一次空格。
    """
    t0 = time.monotonic()
    frame = None
    last_w = 0
    while time.monotonic() - t0 < timeout:
        ok, f = cap.read()
        if not ok or f is None:
            time.sleep(0.01)
            continue
        if undist is not None:
            f = undist(f)
        frame = f
        blocks = detector.detect(f)
        big = max(blocks, key=lambda b: b.width) if blocks else None
        if big is not None and big.width >= MIN_WIDTH_PX:
            return {"bottom": big.bottom(), "h": f.shape[0], "block": big}
        if big is not None:
            last_w = big.width
        time.sleep(0.02)
    why = (f"认到了但太小（{last_w}px < {MIN_WIDTH_PX}px）" if last_w
           else "画面里没认到彩色物料（颜色没认出来，或者物料出画了）")
    return {"none": True, "why": why, "frame": frame}


def _dump_reject(frame, tag: str = "norecord"):
    """把没记上的那一帧存下来（logs 已在 .gitignore 里），方便回看原因。"""
    if frame is None:
        return None
    try:
        out_dir = HOST_DIR / "logs"
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"floor_{tag}_{time.strftime('%Y%m%d_%H%M%S')}.png"
        cv2.imwrite(str(path), frame)
        return path
    except Exception:  # noqa: BLE001
        return None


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
    # 标定是我们自己摆的物料、自己控制的场景，所以不裁画面上沿（roi_top=0）：
    # 材料摆在 350~450mm 时整个物块都在画面上部，裁了就会像实车那样认不到。
    detector = BlockDetector(roi_top=0.0)
    samples: list[tuple[float, float]] = []

    # 和实车保持一致：实车跑的时候画面是先去畸变再检测的，这里采集也要去，
    # 否则标出来的「底边行号 → 距离」映射和车上差一截（尤其画面边缘）。
    # 建表要等第一帧——相机真实分辨率可能不等于标定的分辨率（见下）。
    undist = None
    und_tried = False

    print(f"相机 index={index}，标定点 {', '.join(f'{d:.0f}' for d in dists)} mm")
    print("量法：从车头最前端沿地面水平量到物料（不是到相机的斜距）；")
    print("      三次同一起点、物料摆在你比赛时它会出现的那条线上。")
    print("操作：空格=记录，ESC=放弃\n")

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
                lo = max(150.0, near * 2.0)
                hi = far * 0.85
                mid = (lo + hi) / 2.0
                print(f"  ⚠ 最远的标定点 {max(dists):.0f}mm 已经超出可见范围，"
                      f"建议改成 {lo:.0f},{mid:.0f},{hi:.0f}"
                      "（或者先量准 CAM_HEIGHT / CAM_PITCH_DEG）")
            print()
    except Exception:  # noqa: BLE001 - 只是提示，算不出来就算了
        pass

    try:
        while len(samples) < len(dists):
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            if not und_tried:
                und_tried = True
                undist = _make_undistorter(frame)
            if undist is not None:
                frame = undist(frame)
            h = frame.shape[0]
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
                # 按空格后 1 秒内找一帧能用的：人眼看到的和程序吃到的不是同一帧，
                # 单帧采样经常碰上自动曝光/轻微抖动的那一帧。
                got = _grab_valid(cap, detector, undist)
                if got.get("none"):
                    why = got.get("why", "")
                    print(f"  没记上：{why}")
                    path = _dump_reject(got.get("frame"))
                    if path:
                        print(f"  已存下这一帧：{path}（发我看，能直接判断是颜色没认到还是出画了）")
                    continue
                hh = got["h"]
                block = got["block"]
                vrel = got["bottom"] / max(1, hh)
                samples.append((vrel, target))
                print(f"  记录 #{len(samples)}: {target:.0f}mm → 底边 {vrel*100:.1f}%"
                      f"（{got['bottom']:.0f}px，宽 {block.width}px，{block.color}）")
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

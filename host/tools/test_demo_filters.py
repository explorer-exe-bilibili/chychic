#!/usr/bin/env python3
"""考核页严格过滤 + 物料颜色标定的无硬件测试。

覆盖两块改动：

  1. teleop._strict_rings / _strict_lanes
     - 逐环放行：1/2/3 且 score>=0.55、编号不重复就保留；
       #?、非法编号、重复编号、低分丢弃；缺一个环不影响另外两个显示；
     - 图二那种误报双边线（width=0.751）必须返回 None；
     - 合理双边线（width=0.4、conf=0.8、rows=50、各 50 点）保留；
     - dict 和 dataclass（Ring / DualLane）两种载体都要支持。

  2. teleop._color_range_from_roi + vision.blocks 的保存/读取/恢复
     - 合成绿/深蓝/浅蓝物料块，验证 H 留 ±6、S/V 下限各留 30 的余量；
     - 保存后 COLOR_RANGES 立即更新，BlockDetector 下一帧能检出对应颜色；
     - 文件不存在/坏 JSON 不崩，恢复默认后回到出厂范围。

  3. 如果本机有 logs/ring_lab/test_source.mp4，再抽几帧白布/黑铲子画面跑
     真实检测，确认严格过滤后不报双边、不显示 #?。没有视频就跳过。

    python -B tools/test_demo_filters.py

退出码 0 = 全部通过，1 = 有失败项。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

import numpy as np

# tools/ 下的脚本要能 import 到上一层的模块（vision 包、teleop 在 host/ 下）
HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

import teleop  # noqa: E402
from vision import blocks  # noqa: E402
from vision.line import DualLane  # noqa: E402
from vision.rings import Ring  # noqa: E402

FAILED: list[str] = []
PASSED = 0


def check(name: str, cond: bool, detail: str = "") -> None:
    """记录一条断言结果。

    参数：
        name：这条检查的名字。
        cond：断言是否为真。
        detail：失败时附在后面的额外信息。
    返回：
        无。
    """
    global PASSED
    if cond:
        PASSED += 1
        print(f"  OK    {name}")
    else:
        FAILED.append(name)
        print(f"  FAIL  {name}" + (f"  {detail}" if detail else ""))


def make_ring(number: int, score: float = 0.8, circles: int = 5) -> Ring:
    """造一个测试用 Ring，坐标/半径固定，便于比较。

    参数：
        number：环内编号，0 表示未确认（#?）。
        score：置信度 0~1。
        circles：径向环线条数。
    返回：
        Ring 对象。
    """
    return Ring(number=number, cx=320.0 + number * 80.0, cy=360.0,
                radius=80.0, circles=circles, score=score)


def make_lane(left, right, width, confidence=0.8, rows=50,
              points=50, center=None) -> DualLane:
    """造一个测试用 DualLane。

    参数：
        left / right：参考行归一化 x；None 表示该侧没检测到。
        width：左右间距 / 画面宽度。
        confidence：综合置信度。
        rows：参与拟合的行数。
        points：左右各给多少个内点。
        center：中心 x；不给就按 left/right 自动算。
    返回：
        DualLane 对象。
    """
    if center is None:
        center = ((left + right) / 2.0
                  if left is not None and right is not None else None)
    left_pts = tuple((100.0 + i, 400.0 + i) for i in range(points))
    right_pts = tuple((900.0 - i, 400.0 + i) for i in range(points))
    return DualLane(left=left, right=right, center=center, width=width,
                    confidence=confidence, rows=rows,
                    left_pts=left_pts, right_pts=right_pts)


def test_strict_rings() -> None:
    """严格圆环过滤：逐环放行 1/2/3，缺一个不影响其它圆环显示。"""
    print()
    print("[严格圆环]")
    good_dicts = [
        {"number": 1, "score": 0.90, "circles": 4},
        {"number": 2, "score": 0.80, "circles": 6},
        {"number": 3, "score": 0.70, "circles": 5},
    ]
    kept = teleop._strict_rings(good_dicts)
    check("3 个 1/2/3 且证据合格 -> 保留", len(kept) == 3 and kept == good_dicts)

    good_rings = [make_ring(1, 0.9, 4), make_ring(2, 0.8, 6), make_ring(3, 0.7, 5)]
    check("Ring 对象同样支持", len(teleop._strict_rings(good_rings)) == 3)

    # 实车 C 区纸板：2 号被物料挡住，只剩 1/3 号也必须显示（不能整组丢）
    partial = [make_ring(1, 0.82, 0), make_ring(3, 0.72, 0)]
    kept = teleop._strict_rings(partial)
    check("#1/#3 可见、#2 缺失 -> 保留 2 个",
          len(kept) == 2 and [r.number for r in kept] == [1, 3],
          str([(r.number, r.score) for r in kept]))

    # 有的轻量 dict 把编号写成 count，接口也要兼容（任务里的 count/number）
    count_dicts = [{"count": n, "score": 0.8, "circles": 5} for n in (1, 2, 3)]
    check("count 字段兼容", len(teleop._strict_rings(count_dicts)) == 3)

    # 白布上真实出现过：两个 number=0、score 很高、circles=4 的假环
    two_unknown = [make_ring(0, 1.0, 4), make_ring(0, 0.97, 5)]
    check("2 个 #? -> 全丢", teleop._strict_rings(two_unknown) == [])

    # 真 #? 混在真环里：只丢 #?，不能把真环一起丢掉
    mixed_unknown = [make_ring(0, 0.99, 5), make_ring(1, 0.8, 3),
                     make_ring(3, 0.7, 0)]
    kept = teleop._strict_rings(mixed_unknown)
    check("#? 混在真环里只丢 #?", len(kept) == 2
          and [r.number for r in kept] == [1, 3])

    low_score = [make_ring(1, 0.9), make_ring(2, 0.9), make_ring(3, 0.40)]
    check("score<0.55 的 #3 单独丢、1/2 保留",
          [r.number for r in teleop._strict_rings(low_score)] == [1, 2])

    few_circles = [make_ring(1, 0.9, 2), make_ring(2, 0.9, 2), make_ring(3, 0.9, 2)]
    check("circles 不再当门槛 -> 3 个都保留",
          len(teleop._strict_rings(few_circles)) == 3)

    # 实车 C 区：1/2 号融合后 circles=0，只有 3 号看到 6 道；不能整组丢掉
    real_c = [make_ring(1, 0.82, 0), make_ring(2, 0.75, 0), make_ring(3, 0.72, 6)]
    check("真实 C 区 circles 0/0/6 -> 保留", len(teleop._strict_rings(real_c)) == 3)

    bad_numbers = [make_ring(1), make_ring(2), make_ring(4)]
    kept = teleop._strict_rings(bad_numbers)
    check("编号 4 丢、1/2 保留",
          [r.number for r in kept] == [1, 2], str([r.number for r in kept]))

    dup_numbers = [make_ring(1), make_ring(1), make_ring(3)]
    kept = teleop._strict_rings(dup_numbers)
    check("重复编号只留第一个", len(kept) == 2
          and [r.number for r in kept] == [1, 3])

    check("空列表/None 安全", teleop._strict_rings([]) == []
          and teleop._strict_rings(None) == [])


def test_strict_lanes() -> None:
    """严格双边线过滤：图二误报必须拒，合理车道必须留。"""
    print("\n[严格双边线]")
    # 现场日志：白布/黑铲子被误报成双边（width=0.751）
    fig2 = {"left": -0.738, "right": 0.765, "center": 0.0135, "width": 0.751,
            "confidence": 1.0, "rows": 59,
            "left_pts": [[100, 400]] * 59, "right_pts": [[900, 400]] * 59}
    check("图二 width=0.751 -> 拒绝", teleop._strict_lanes(fig2) is None)

    fig2_obj = make_lane(-0.738, 0.765, 0.751, confidence=1.0, rows=59)
    check("图二 DualLane -> 拒绝", teleop._strict_lanes(fig2_obj) is None)

    good = {"left": -0.4, "right": 0.4, "center": 0.0, "width": 0.4,
            "confidence": 0.8, "rows": 50,
            "left_pts": [[100, 400]] * 50, "right_pts": [[900, 400]] * 50}
    check("合理 dict -> 保留", teleop._strict_lanes(good) is good)

    good_obj = make_lane(-0.4, 0.4, 0.4, confidence=0.8, rows=50)
    check("合理 DualLane -> 保留", teleop._strict_lanes(good_obj) is good_obj)

    check("单边 -> 拒绝",
          teleop._strict_lanes({**good, "right": None}) is None)
    check("置信度 0.54 -> 拒绝",
          teleop._strict_lanes({**good, "confidence": 0.54}) is None)
    check("rows=29 -> 拒绝", teleop._strict_lanes({**good, "rows": 29}) is None)
    check("width=0.149 -> 拒绝",
          teleop._strict_lanes({**good, "width": 0.149}) is None)
    check("width=0.701 -> 拒绝",
          teleop._strict_lanes({**good, "width": 0.701}) is None)
    check("width 边界 0.15 / 0.70 -> 保留",
          teleop._strict_lanes({**good, "width": 0.15}) is not None
          and teleop._strict_lanes({**good, "width": 0.70}) is not None)
    check("内点 19 个 -> 拒绝",
          teleop._strict_lanes({**good, "left_pts": [[0, 0]] * 19}) is None)
    check("参考行 x=1.0 -> 拒绝",
          teleop._strict_lanes({**good, "right": 1.0}) is None)
    check("参考行 x=-0.98 / 0.98 -> 保留",
          teleop._strict_lanes({**good, "left": -0.98, "right": 0.98}) is not None)
    check("width 缺失 -> 拒绝",
          teleop._strict_lanes({k: v for k, v in good.items() if k != "width"})
          is None)
    check("rows 用列表给 -> 按长度算",
          teleop._strict_lanes({**good, "rows": list(range(50))}) is not None)
    check("None 安全", teleop._strict_lanes(None) is None)


def _fill_center(frame: np.ndarray, hsv: tuple) -> np.ndarray:
    """在画面中央 30%~70% 区域填一块指定 HSV 的颜色。

    参数：
        frame：底图（BGR），会被原地修改。
        hsv：目标颜色的 (h, s, v)。
    返回：
        同一张图（方便链式调用）。
    """
    import cv2

    height, width = frame.shape[:2]
    color = cv2.cvtColor(np.uint8([[[hsv[0], hsv[1], hsv[2]]]]),
                         cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.rectangle(frame,
                  (int(round(width * 0.30)), int(round(height * 0.30))),
                  (int(round(width * 0.70)), int(round(height * 0.70))),
                  color, -1)
    return frame


def test_color_ranges() -> None:
    """物料 HSV 现采：余量、保存、检测器生效、恢复默认。"""
    print("\n[物料颜色标定]")
    saved_ranges = {name: tuple(ranges) for name, ranges in blocks.COLOR_RANGES.items()}
    samples = {
        "green": (60, 200, 150),
        "darkblue": (102, 228, 88),
        "lightblue": (96, 189, 150),
    }
    frame_h, frame_w = 360, 640
    roi_area = (int(round(frame_w * 0.40)) * int(round(frame_h * 0.40)))

    with tempfile.TemporaryDirectory() as tmp:
        calib_path = Path(tmp) / "color_calib.json"
        for name, hsv in samples.items():
            frame = np.full((frame_h, frame_w, 3), 245, np.uint8)
            _fill_center(frame, hsv)
            result = teleop._color_range_from_roi(frame)
            check(f"{name} 采样 ok", bool(result.get("ok")), str(result))
            if not result.get("ok"):
                continue
            lower, upper = result["lower"], result["upper"]
            median = result["median"]
            check(f"{name} 像素数≈中央框面积",
                  abs(int(result["pixels"]) - roi_area) <= 8,
                  f'{result["pixels"]} vs {roi_area}')
            check(f"{name} H 留 ±6",
                  lower[0] == max(0, hsv[0] - 6)
                  and upper[0] == min(179, hsv[0] + 6),
                  f"{lower[0]}~{upper[0]} vs {hsv[0]}±6")
            check(f"{name} S/V 上限 255",
                  upper[1] == 255 and upper[2] == 255, str(upper))
            check(f"{name} S 下限留 30",
                  30 <= lower[1] <= median[1]
                  and abs((median[1] - lower[1]) - 30) <= 3,
                  f"median={median[1]} lower={lower[1]}")
            check(f"{name} V 下限留 30",
                  20 <= lower[2] <= median[2]
                  and abs((median[2] - lower[2]) - 30) <= 3,
                  f"median={median[2]} lower={lower[2]}")
            check(f"{name} 中位数≈目标色",
                  abs(median[0] - hsv[0]) <= 1
                  and abs(median[1] - hsv[1]) <= 2
                  and abs(median[2] - hsv[2]) <= 2,
                  f"{median} vs {list(hsv)}")

            ok, msg = blocks.save_color_range(name, lower, upper, calib_path)
            check(f"{name} 保存成功", ok, msg)
            check(f"{name} 内存 COLOR_RANGES 已更新",
                  blocks.COLOR_RANGES[name] == ((tuple(lower), tuple(upper)),),
                  str(blocks.COLOR_RANGES[name]))

            detector = blocks.BlockDetector()
            found = detector.detect(frame)
            check(f"{name} BlockDetector 能检出",
                  any(block.color == name for block in found),
                  str([(b.color, b.width, b.height) for b in found]))

        on_disk = json.loads(calib_path.read_text(encoding="utf-8"))
        check("color_calib.json 结构为 {name: [[lo],[hi]]}",
              all(isinstance(on_disk.get(name), list)
                  and len(on_disk[name]) == 2 for name in samples),
              str(on_disk))

        # 重新加载：把文件改成已知值，确认启动流程能覆盖 COLOR_RANGES
        calib_path.write_text(
            json.dumps({"green": [[50, 60, 70], [70, 200, 210]]}),
            encoding="utf-8")
        loaded = blocks.load_color_ranges(calib_path)
        check("load_color_ranges 覆盖成功", loaded == 1)
        check("load 后的范围正确",
              blocks.COLOR_RANGES["green"] == (((50, 60, 70), (70, 200, 210)),),
              str(blocks.COLOR_RANGES["green"]))

        # 坏 JSON / 缺文件：不能抛异常，保留原范围
        calib_path.write_text("{not json", encoding="utf-8")
        before = blocks.COLOR_RANGES["green"]
        check("坏 JSON 不崩、不改范围",
              blocks.load_color_ranges(calib_path) == 0
              and blocks.COLOR_RANGES["green"] == before)
        check("缺文件返回 0",
              blocks.load_color_ranges(Path(tmp) / "nope.json") == 0)

        ok, msg = blocks.reset_color_ranges(calib_path)
        check("恢复默认成功", ok, msg)
        check("恢复默认后文件被删", not calib_path.exists())
        check("恢复默认后范围=出厂值",
              blocks.COLOR_RANGES == blocks.DEFAULT_COLOR_RANGES)

    # 恢复测试开始时进程内的范围（可能来自用户真实标定文件）
    blocks.COLOR_RANGES.clear()
    blocks.COLOR_RANGES.update(saved_ranges)

    # 空 ROI / 白布：像素太少，应返回可读错误而不是抛异常
    white = np.full((360, 640, 3), 255, np.uint8)
    empty = teleop._color_range_from_roi(white)
    check("白布像素太少 -> ok=False",
          not empty.get("ok") and "像素太少" in str(empty.get("msg")),
          str(empty))
    check("没有相机 -> ok=False",
          not teleop._color_range_from_roi(None).get("ok"))


def test_demo_strict_field() -> None:
    """ /demo/data 和兜底结构都要带 strict 字段，页面才能初始化开关。"""
    print("\n[/demo strict 字段]")
    old = teleop._strict_display
    try:
        for value in (True, False):
            teleop._strict_display = value
            empty = teleop._demo_empty("test")
            payload = teleop._demo_payload(None)
            check(f"strict={value} 出现在 _demo_empty/_demo_payload",
                  empty.get("strict") is value and payload.get("strict") is value,
                  f'{empty.get("strict")} / {payload.get("strict")}')
    finally:
        teleop._strict_display = old


def test_video_frames() -> None:
    """白布/黑铲子实拍帧：严格过滤后不出 #?、不报双边。"""
    print("\n[实拍白布帧]")
    video = HOST / "logs" / "ring_lab" / "test_source.mp4"
    if not video.is_file():
        print(f"  SKIP  没有 {video}（不影响其它测试）")
        return
    try:
        import cv2

        from vision.line import detect_dual_lanes
        from vision.rings import RingDetector
    except Exception as exc:  # noqa: BLE001 - 缺 cv2 就跳过
        print(f"  SKIP  视觉依赖不可用：{exc}")
        return

    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        print(f"  SKIP  打不开 {video}")
        return
    detector = RingDetector()
    indices = [0, 1747, 3495, 5242, 6990, 8737, 10484]
    try:
        for index in indices:
            cap.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = cap.read()
            if not ok:
                continue
            lane = detect_dual_lanes(frame)
            rings = detector.detect(frame)
            check(f"第 {index} 帧严格模式无双边",
                  teleop._strict_lanes(lane) is None,
                  f"raw={lane}")
            check(f"第 {index} 帧严格模式无 #?",
                  all(int(r.number) in (1, 2, 3) and float(r.score) >= 0.55
                      for r in teleop._strict_rings(rings)),
                  str([(r.number, round(r.score, 2), r.circles) for r in rings]))
    finally:
        cap.release()


def main() -> int:
    """按顺序跑完全部测试并汇总。

    返回：
        进程退出码，0 表示全部通过，1 表示有失败项。
    """
    test_strict_rings()
    test_strict_lanes()
    test_color_ranges()
    test_demo_strict_field()
    test_video_frames()

    print()
    if FAILED:
        print(f"失败 {len(FAILED)} 项：" + "、".join(FAILED))
        return 1
    print(f"全部通过（{PASSED} 项检查）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

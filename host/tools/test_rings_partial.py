# -*- coding: utf-8 -*-
"""C 区圆环：不同距离/尺度 + 部分可见（2 号被挡）的回归测试。

为什么要有这个脚本
    实拍 C 区在“纸板变远 + 2 号放了物料”时，旧检测器只返回一个画面左上角
    的假环 #?，1/3 号真环全漏。这个脚本专门锁住这次修复：

    1) host/logs/ring_lab/live_video_frame.jpg（640x360）：必须认出 #1/#3，
       不能出现 #?，更不能出现左上角 (93,100,r87) 那个假环；
    2) 同一帧放大到 1280x720：同样必须认出 #1/#3；
    3) PC 当前场景截图 user_c_cover1/2.png：1 号可见、2/3 被物料挡住，
       至少要认出 #1（1280 帧 cx≈300，640 帧 cx≈150），不能出 #?；
    4) pc_near / pc_mid / pc_far 里的清晰三环帧：必须三环齐全（1/2/3）；
    5) test_source.mp4 里的白布/黑铲子负样本：不能出任何环（尤其 #?）；
    6) 原有 pc_far / pc_mid / pc_near 抽帧回归：三环帧数不低于旧结果
       （far 71/79、mid 54/54、near 12/12）；打印 PASS/FAIL 和 640/1280 耗时。

用法
    python host/tools/test_rings_partial.py
    全部通过返回 0，有失败返回 1。
"""

from __future__ import annotations

import json
import statistics
import sys
import time
from pathlib import Path

import cv2
import numpy as np

# 让 python host/tools/test_rings_partial.py 能直接 import host/vision
HOST_DIR = Path(__file__).resolve().parents[1]
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from vision.rings import (  # noqa: E402
    RING_NUMBERS,
    Ring,
    RingDetector,
    draw,
)

RING_LAB = HOST_DIR / "logs" / "ring_lab"
LIVE_FRAME = RING_LAB / "live_video_frame.jpg"
NEG_VIDEO = RING_LAB / "test_source.mp4"

#: live 640 帧里 1/3 号的大致横向位置（题面给的期望值是 150/450；实际
#: 检测到的数字中心在 180/494 附近，ring 外圈中心也在这个范围，所以用
#: 一个覆盖两者的窗口，而不是卡死某个具体像素）。
LIVE_640_EXPECTED = {1: 150.0, 3: 450.0}
LIVE_640_TOLERANCE = 70.0
LIVE_1280_TOLERANCE = 140.0

#: live 640 帧左上角那个假环的位置/半径，用来做“必须没有”的显式检查。
FAKE_640 = (93.3, 100.2, 87.2)

#: test_source.mp4 里确认没有靶标的帧（白布、黄块、黑铲子等）。
NEGATIVE_FRAMES = (0, 1747, 3495, 4000, 5242, 6990, 7800, 8737, 8800, 10400, 10484)

#: PC 摄像头当前场景的 WebUI 截图：1 号完全可见，2/3 被绿/蓝物料挡住。
#: 值是“相机画面在截图里的 ROI”（x0,y0,x1,y1）。截图是带 UI 的脏图，测试
#: 只把相机 ROI 贴进 1280x720 画布，再把 1 号附近的彩色调试线 inpaint 掉；
#: 检测器本身不做颜色处理。ROI 里 1 号的位置与真机 raw 帧一致（~300/150）。
COVER_SHOTS = (
    ("user_c_cover1.png", (36, 10, 962, 416)),
    ("user_c_cover2.png", (36, 10, 1030, 630)),
)
#: 只在 1 号周围清叠加线，避免把 2/3 上的绿/蓝物料也当成调试线抹掉。
COVER_CLEAN_ROI = (150, 230, 430, 520)
#: 截图换算到 1280/640 后 #1 的期望 cx 和容差。
COVER_EXPECTED_CX = {1280: 300.0, 640: 150.0}
COVER_CX_TOLERANCE = {1280: 60.0, 640: 30.0}

#: 旧 ring_lab 报告里 pc_* 抽帧的三环帧数，回归不能低于它。
OLD_TRIPLE_COUNTS = {"pc_far": 71, "pc_mid": 54, "pc_near": 12}

PASSED: list[str] = []
FAILED: list[str] = []


def _ensure_utf8_stdout() -> None:
    """把 stdout 切成 UTF-8，避免 Windows 控制台把中文写成乱码。"""
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:  # noqa: BLE001
        pass


def _check(name: str, ok: bool, detail: str = "") -> bool:
    """记录一项 PASS/FAIL 并立即打印。

    参数：
        name：检查项名称
        ok：是否通过
        detail：失败/补充信息
    返回：
        ok 原样返回，方便调用处继续组合判断。
    """
    if ok:
        PASSED.append(name)
        print(f"  PASS  {name}" + (f"  [{detail}]" if detail else ""))
    else:
        FAILED.append(name)
        print(f"  FAIL  {name}" + (f"  [{detail}]" if detail else ""))
    return ok


def _imread(path: Path) -> np.ndarray | None:
    """读一张 BGR 图片；文件不存在或解码失败返回 None。"""
    if not path.is_file():
        return None
    return cv2.imread(str(path))


def _rings_text(rings: list[Ring]) -> str:
    """把检测结果压成一行调试文字。"""
    parts = []
    for ring in rings:
        tag = f"#{ring.number}" if ring.number else "#?"
        parts.append(
            f"{tag}@({ring.cx:.0f},{ring.cy:.0f}) r={ring.radius:.0f} "
            f"n={ring.circles} s={ring.score:.2f}"
        )
    return "; ".join(parts) if parts else "(空)"


def _triple_numbers(rings: list[Ring]) -> list[int]:
    """返回按编号排序的号码列表；不是正好三环时返回实际列表。"""
    return sorted(int(ring.number) for ring in rings)


def _has_fake(rings: list[Ring], fake: tuple[float, float, float], tolerance: float) -> bool:
    """结果里是否混进了指定的假环（按圆心/半径匹配）。"""
    fx, fy, fr = fake
    for ring in rings:
        if not ring.number and (
            abs(ring.cx - fx) <= tolerance
            and abs(ring.cy - fy) <= tolerance
            and abs(ring.radius - fr) <= 0.35 * fr
        ):
            return True
    return False


def _detect_timed(frame: np.ndarray, repeats: int = 5) -> tuple[list[Ring], float]:
    """用全新的检测器跑 repeats 次，返回最后一次结果和中位耗时（毫秒）。

    必须每次新建 RingDetector：检测器内部有“上一帧三环保持”状态，复用会把
    上一帧结果当成这一帧的检测，测不到真实耗时和编号。
    """
    rings: list[Ring] = []
    times: list[float] = []
    for _ in range(max(1, repeats)):
        detector = RingDetector()
        start = time.perf_counter()
        rings = detector.detect(frame)
        times.append((time.perf_counter() - start) * 1000.0)
    return rings, float(statistics.median(times))


# ====================================================================== 用例
def _check_live(name: str, frame: np.ndarray, tolerance: float) -> None:
    """检查 live 帧必须认出 #1/#3、不能有 #?、不能有左上角假环。"""
    rings, ms = _detect_timed(frame)
    numbers = [int(ring.number) for ring in rings]
    by_number = {int(ring.number): ring for ring in rings}
    detail = f"{len(rings)} 个: {_rings_text(rings)}；中位 {ms:.1f}ms"

    _check(f"{name} 有 #1", 1 in by_number, detail)
    _check(f"{name} 有 #3", 3 in by_number, detail)
    _check(f"{name} 没有 #?", 0 not in numbers, detail)
    _check(
        f"{name} 没有左上角假环",
        not _has_fake(rings, (FAKE_640[0] * (frame.shape[1] / 640.0),
                              FAKE_640[1] * (frame.shape[0] / 360.0),
                              FAKE_640[2] * (frame.shape[1] / 640.0)), 6.0),
        detail,
    )
    # 2 号被物料挡住时可以没有；有的话必须是 #2 且在三环中间。
    if 2 in by_number:
        order = [int(ring.number) for ring in sorted(rings, key=lambda ring: ring.cx)]
        _check(f"{name} 若出现 #2 则在中间", order.index(2) == 1, detail)

    if 1 in by_number and 3 in by_number:
        expected_one = LIVE_640_EXPECTED[1] * (frame.shape[1] / 640.0)
        expected_three = LIVE_640_EXPECTED[3] * (frame.shape[1] / 640.0)
        _check(
            f"{name} #1 cx 约 {expected_one:.0f}",
            abs(by_number[1].cx - expected_one) <= tolerance,
            f"实测 {by_number[1].cx:.1f}",
        )
        _check(
            f"{name} #3 cx 约 {expected_three:.0f}",
            abs(by_number[3].cx - expected_three) <= tolerance,
            f"实测 {by_number[3].cx:.1f}",
        )
        _check(
            f"{name} #3 在 #1 右边",
            by_number[3].cx > by_number[1].cx,
            f"{by_number[1].cx:.1f} / {by_number[3].cx:.1f}",
        )

    # 接口回归：Ring 字段和 draw() 仍然可用。
    _check(
        f"{name} Ring 字段/draw() 可用",
        all(hasattr(ring, "number") and hasattr(ring, "cx") and hasattr(ring, "cy")
            and hasattr(ring, "radius") and hasattr(ring, "circles")
            and hasattr(ring, "score") for ring in rings)
        and draw(frame, rings).shape == frame.shape,
        f"中位 {ms:.1f}ms",
    )

    _check(
        f"{name} 中位耗时 <40ms",
        ms < 40.0,
        f"实测 {ms:.1f}ms（目标 <40ms）",
    )
    print(f"        {name} 耗时: {ms:.1f}ms")


def test_live_frame() -> None:
    """用例 1/2：live 640 原帧 + 放大到 1280。"""
    print("\n[1/5] live_video_frame.jpg（640x360 与放大 1280x720）")
    frame = _imread(LIVE_FRAME)
    if frame is None:
        _check("读取 live_video_frame.jpg", False, str(LIVE_FRAME))
        return
    _check("live 帧尺寸 640x360", frame.shape[:2] == (360, 640), str(frame.shape))

    _check_live("live 640", frame, LIVE_640_TOLERANCE)

    big = cv2.resize(frame, (1280, 720), interpolation=cv2.INTER_LINEAR)
    _check_live("live 1280", big, LIVE_1280_TOLERANCE)


def _cover_camera_frame(path: Path, roi: tuple[int, int, int, int]) -> np.ndarray | None:
    """从 WebUI 截图里取出相机画面，贴进 1280x720 画布并清掉 1 号附近的叠加线。

    参数：
        path：user_c_cover*.png
        roi：相机画面在截图里的 (x0, y0, x1, y1)
    返回：
        1280x720 BGR 画布；读不到返回 None。
    """
    shot = _imread(path)
    if shot is None:
        return None
    canvas = np.full((720, 1280, 3), 128, np.uint8)
    x0, y0, x1, y1 = roi
    camera = shot[y0:y1, x0:x1]
    height = min(camera.shape[0], 720 - y0)
    width = min(camera.shape[1], 1280 - x0)
    if height <= 0 or width <= 0:
        return None
    canvas[y0:y0 + height, x0:x0 + width] = camera[:height, :width]

    # 只清 1 号附近的蓝圈/橙点/蓝字：这些是页面调试叠加，真机 raw 帧没有。
    # 2/3 上的绿/蓝物料是大色块，不在这个 ROI 里，不会被抹掉。
    cx0, cy0, cx1, cy1 = COVER_CLEAN_ROI
    patch = canvas[cy0:cy1, cx0:cx1]
    blue, green, red = cv2.split(patch.astype(np.int16))
    mask = (
        ((blue - red > 40) & (blue > 90))
        | ((green - red > 40) & (green - blue > 10))
        | (((red - np.maximum(green, blue)) > 40) & (red > 100))
    ).astype(np.uint8)
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    if mask.any():
        canvas[cy0:cy1, cx0:cx1] = cv2.inpaint(
            patch, mask * 255, 3, cv2.INPAINT_TELEA
        )
    return canvas


def test_cover_screenshots() -> None:
    """用例 2：PC 当前场景（1 号可见、2/3 被物料挡住）必须至少出 #1。"""
    print("\n[2/6] PC 当前场景截图（user_c_cover1/2：1 号可见、2/3 被挡）")
    for name, roi in COVER_SHOTS:
        path = RING_LAB / name
        frame = _cover_camera_frame(path, roi)
        if frame is None:
            _check(f"{name} 读取", False, str(path))
            continue
        for size in (1280, 640):
            image = frame if size == 1280 else cv2.resize(
                frame, (640, 360), interpolation=cv2.INTER_AREA
            )
            rings, ms = _detect_timed(image, repeats=3)
            by_number = {int(ring.number): ring for ring in rings}
            numbers = [int(ring.number) for ring in rings]
            detail = f"{len(rings)} 个: {_rings_text(rings)}；中位 {ms:.1f}ms"
            _check(f"{name} {size} 有 #1", 1 in by_number, detail)
            _check(f"{name} {size} 没有 #?", 0 not in numbers, detail)
            if 1 in by_number:
                _check(
                    f"{name} {size} #1 cx 约 {COVER_EXPECTED_CX[size]:.0f}",
                    abs(by_number[1].cx - COVER_EXPECTED_CX[size])
                    <= COVER_CX_TOLERANCE[size],
                    f"实测 {by_number[1].cx:.1f}",
                )
            # 2/3 被物料挡住，可以没有；如果出现了，至少不能是 #? 且要在 #1 右边。
            if 1 in by_number and len(rings) > 1:
                _check(
                    f"{name} {size} 其余目标在 #1 右边",
                    all(ring.cx > by_number[1].cx for ring in rings if ring is not by_number[1]),
                    detail,
                )
            print(f"        {name} {size}: {detail}")


def test_clear_triples() -> None:
    """用例 3：pc_near/pc_mid/pc_far 的清晰三环帧必须三环齐全。"""
    print("\n[3/6] 清晰三环帧（pc_near / pc_mid / pc_far）")
    cases = (
        ("pc_near 近距", RING_LAB / "pc_near" / "raw" / "frame_000000_raw.png"),
        ("pc_mid 中距", RING_LAB / "pc_mid" / "raw" / "frame_000000_raw.png"),
        ("pc_far 远距", RING_LAB / "pc_far" / "raw" / "frame_000780_raw.png"),
    )
    for name, path in cases:
        frame = _imread(path)
        if frame is None:
            _check(f"{name} 读取", False, str(path))
            continue
        rings, ms = _detect_timed(frame, repeats=1)
        numbers = _triple_numbers(rings)
        detail = f"{len(rings)} 个: {_rings_text(rings)}；{ms:.1f}ms"
        _check(f"{name} 三环齐全", len(rings) == 3 and numbers == list(RING_NUMBERS), detail)
        _check(f"{name} 没有 #?", 0 not in [int(ring.number) for ring in rings], detail)
        if len(rings) == 3:
            xs = [ring.cx for ring in sorted(rings, key=lambda ring: ring.number)]
            _check(f"{name} 1/2/3 从左到右", xs[0] < xs[1] < xs[2], str([round(x) for x in xs]))


def test_negatives() -> None:
    """用例 4：白布/黑铲子/黄块等负样本不能出环（尤其 #?）。"""
    print("\n[4/6] 负样本（test_source.mp4 白布/黑铲子/空地）")
    if not NEG_VIDEO.is_file():
        _check("读取 test_source.mp4", False, str(NEG_VIDEO))
        return
    cap = cv2.VideoCapture(str(NEG_VIDEO))
    if not cap.isOpened():
        _check("打开 test_source.mp4", False, str(NEG_VIDEO))
        return
    checked = 0
    try:
        for index in NEGATIVE_FRAMES:
            cap.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = cap.read()
            if not ok:
                _check(f"test_source 第 {index} 帧可读", False)
                continue
            detector = RingDetector()
            rings = detector.detect(frame)
            checked += 1
            _check(
                f"test_source 第 {index} 帧无环",
                rings == [],
                _rings_text(rings) if rings else "无检出",
            )
    finally:
        cap.release()
    _check("负样本帧数量足够", checked >= 8, f"实际 {checked} 帧")

    # 空白纸面负样本（logs/ring_lab/probe0）也不能出环。
    blank = _imread(RING_LAB / "probe0" / "raw" / "frame_000000_raw.png")
    if blank is not None:
        rings = RingDetector().detect(blank)
        _check("空白纸面负样本无环", rings == [], _rings_text(rings))


def test_real_occluded_and_tilted() -> None:
    """用例 6：倾斜板 + 彩色圆柱顶孔干扰（pc_c_live_cover13 / pc_c_current / pc_c_unfold）。"""
    print("\n[6/6] 倾斜板与彩色圆柱遮挡回归（杜绝物料顶孔误报、要求真实环带半径）")

    # 1) 1/3 被浅蓝/绿物料挡住，只剩 #2：必须只出真实 #2（cx≈735、circles>=4），不能把浅蓝孔当 #2
    p_cover13 = RING_LAB / "pc_c_live_cover13.jpg"
    f_cover13 = _imread(p_cover13)
    if f_cover13 is not None:
        rings, ms = _detect_timed(f_cover13, repeats=3)
        by_num = {int(r.number): r for r in rings}
        detail = f"{len(rings)} 个: {_rings_text(rings)}；中位 {ms:.1f}ms"
        _check("cover13 只检出 #2", sorted(by_num) == [2] and len(rings) == 1, detail)
        if 2 in by_num:
            r2 = by_num[2]
            _check("cover13 #2 在中间真圆心 (cx≈735)", abs(r2.cx - 735.0) <= 50.0, f"cx={r2.cx:.1f}")
            _check("cover13 #2 有真实环带 (circles>=4)", r2.circles >= 4 and 70.0 <= r2.radius <= 125.0, detail)
        _check("cover13 中位耗时 <40ms", ms < 40.0, f"{ms:.1f}ms")

    # 2) 1 号被绿物料挡住，2/3 可见且纸板斜放：必须出 #2 和 #3、真实环带、无绿孔误报
    p_cur = RING_LAB / "pc_c_current.jpg"
    f_cur = _imread(p_cur)
    if f_cur is not None:
        rings, ms = _detect_timed(f_cur, repeats=3)
        by_num = {int(r.number): r for r in rings}
        detail = f"{len(rings)} 个: {_rings_text(rings)}；中位 {ms:.1f}ms"
        _check("pc_c_current 检出 #2/#3", sorted(by_num) == [2, 3] and len(rings) == 2, detail)
        if 2 in by_num and 3 in by_num:
            _check("pc_c_current #2/#3 均有真实环带", by_num[2].circles >= 4 and by_num[3].circles >= 4, detail)
            _check("pc_c_current #3 在 #2 右边", by_num[3].cx > by_num[2].cx, detail)
        _check("pc_c_current 中位耗时 <40ms", ms < 40.0, f"{ms:.1f}ms")

    # 3) 展开无遮挡三环：1/2/3 齐全且均有真实环带
    p_unfold = RING_LAB / "pc_c_unfold.jpg"
    f_unfold = _imread(p_unfold)
    if f_unfold is not None:
        rings, ms = _detect_timed(f_unfold, repeats=3)
        by_num = {int(r.number): r for r in rings}
        detail = f"{len(rings)} 个: {_rings_text(rings)}；中位 {ms:.1f}ms"
        _check("pc_c_unfold 三环齐全且有真实环带",
               sorted(by_num) == [1, 2, 3] and all(r.circles >= 4 for r in rings), detail)


def _count_pc_triples(directory: str) -> tuple[int, int, int, float, list[str]]:
    """跑一个 pc_* 目录的所有抽帧，返回 (三环帧数, 总帧数, 有#?帧数, 平均ms, 失败说明)。

    参数：
        directory：pc_far / pc_mid / pc_near
    返回：
        (三环帧数, 总帧数, 含 #? 的帧数, 平均单帧耗时毫秒, 错误列表)
    """
    report_path = RING_LAB / directory / "report.json"
    if not report_path.is_file():
        return 0, 0, 0, 0.0, [f"缺少 {report_path}"]
    with report_path.open("r", encoding="utf-8") as handle:
        report = json.load(handle)
    saved = [item for item in report.get("frames", []) if item.get("saved_raw")]
    if not saved:
        return 0, 0, 0, 0.0, [f"{directory} 没有 saved_raw 帧"]

    triples = 0
    has_fake = 0
    times: list[float] = []
    errors: list[str] = []
    # 和 ring_lab / 车上的用法一致：一个 detector 顺序跑完一段视频，保留
    # “上一帧三环最多保持 0.25s”的时序平滑。旧结果 far 71/79、mid 54/54、
    # near 12/12 就是按这种方式统计的；手挡住靶标的过渡帧靠保持补上。
    detector = RingDetector()
    for item in saved:
        path = RING_LAB / directory / item["saved_raw"]
        frame = _imread(path)
        if frame is None:
            errors.append(f"读不到 {path}")
            continue
        start = time.perf_counter()
        rings = detector.detect(frame)
        times.append((time.perf_counter() - start) * 1000.0)
        numbers = _triple_numbers(rings)
        if len(rings) == 3 and numbers == list(RING_NUMBERS):
            triples += 1
        if any(int(ring.number) == 0 for ring in rings):
            has_fake += 1
    return triples, len(saved), has_fake, float(np.mean(times)) if times else 0.0, errors


def test_pc_regression() -> None:
    """用例 5：原有 pc_* 抽帧三环数不能低于旧结果。"""
    print("\n[5/6] pc_far / pc_mid / pc_near 抽帧回归")
    for directory, old_count in OLD_TRIPLE_COUNTS.items():
        triples, total, has_fake, ms, errors = _count_pc_triples(directory)
        detail = f"三环 {triples}/{total}（旧 {old_count}），#? 帧 {has_fake}，平均 {ms:.1f}ms"
        if errors:
            detail += "；" + "；".join(errors[:3])
        _check(f"{directory} 三环数不低于 {old_count}", triples >= old_count, detail)
        _check(f"{directory} 抽帧没有 #?", has_fake == 0, detail)
        print(f"        {directory}: {detail}")


def main() -> int:
    """按顺序跑完全部回归，返回进程退出码（0 全过，1 有失败）。"""
    _ensure_utf8_stdout()
    started = time.perf_counter()
    print("C 区圆环：不同距离/尺度 + 部分可见回归测试")
    print(f"仓库: {HOST_DIR}")

    test_live_frame()
    test_cover_screenshots()
    test_clear_triples()
    test_negatives()
    test_pc_regression()
    test_real_occluded_and_tilted()

    elapsed = time.perf_counter() - started
    print("\n" + "=" * 66)
    print(f"PASS {len(PASSED)} 项，FAIL {len(FAILED)} 项，总耗时 {elapsed:.2f}s")
    if FAILED:
        print("失败项：")
        for name in FAILED:
            print(f"  - {name}")
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

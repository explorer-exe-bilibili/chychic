"""把现成的棋盘格标定脚本接进上位机 —— 不重写标定算法，只接线。

标定算法在 ``rm_cube_vision/tools/calib_board.py`` 里，那边已经调好了：
实时覆盖引导、亚像素角点、重投影误差、去畸变预览。这里只做四件事：

  1. 找到那个脚本（``--script`` / 环境变量 ``RM_CUBE_VISION`` / 上次用的路径）；
  2. 锁定和实车一致的分辨率（1280x720）与相机索引（默认读 ``.last_cam``）；
  3. 结果统一写到 ``host/calibration_result.npz``；
  4. 跑完立刻用 ``vision/distance.py`` 读一遍，把 fx 打印出来确认接上了。

``vision/distance.py`` 认的字段就是那个脚本 ``--result-file`` 的输出
（``camera_matrix`` / ``image_size`` / ``mean_error``），所以标定完不用改代码、
不用重启：网页标定页刷新就能看到 fx，B 区测距自动切到 fx 那条路。

用法
----
    python tools/calibrate_camera.py                     # 相机插电脑，实时标定
    python tools/calibrate_camera.py --camera-index 1    # 指定相机索引
    python tools/calibrate_camera.py --images D:\\imgs    # 用已有图片标定
    python tools/calibrate_camera.py --verify            # 只看去畸变预览

``--`` 之后的参数原样转给标定脚本，例如换棋盘格规格：

    python tools/calibrate_camera.py -- --cols 8 --rows 5 --square 30
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

HOST_DIR = Path(__file__).resolve().parent.parent
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

#: 标定结果统一放这里，vision/distance.py 按这个名字找
DEFAULT_OUT = HOST_DIR / "calibration_result.npz"
#: 记住上次用的脚本路径，换机器/换目录时不用每次 --script
SCRIPT_CACHE = HOST_DIR / ".calib_script"
#: start_teleop.ps1 选过相机后记下的索引
LAST_CAM = HOST_DIR / ".last_cam"

#: 默认的脚本位置（这台机器上的实际路径）
DEFAULT_SCRIPT = Path(r"D:\src\repo\.DIODE\homework\rm_cube_vision\tools\calib_board.py")


def find_script(explicit: str | None) -> Path:
    """按优先级找标定脚本，找不到就报清楚该给什么参数。"""
    cands: list[Path] = []
    if explicit:
        cands.append(Path(explicit))
    if os.environ.get("RM_CUBE_VISION"):
        cands.append(Path(os.environ["RM_CUBE_VISION"]) / "tools" / "calib_board.py")
    if SCRIPT_CACHE.is_file():
        try:
            cands.append(Path(SCRIPT_CACHE.read_text(encoding="utf-8").strip()))
        except OSError:
            pass
    cands.append(DEFAULT_SCRIPT)
    # 常见布局：和本仓库同级，或者在 .DIODE/homework 下面
    cands.append(HOST_DIR.parent / "rm_cube_vision" / "tools" / "calib_board.py")
    cands.append(HOST_DIR.parent.parent / "homework" / "rm_cube_vision" / "tools" / "calib_board.py")

    for cand in cands:
        if cand.is_file():
            try:
                SCRIPT_CACHE.write_text(str(cand), encoding="utf-8")
            except OSError:
                pass
            return cand

    raise SystemExit(
        "找不到 calib_board.py。用 --script 指一下，例如：\n"
        "  python tools/calibrate_camera.py --script D:\\...\\rm_cube_vision\\tools\\calib_board.py\n"
        "或者设环境变量 RM_CUBE_VISION=D:\\...\\rm_cube_vision"
    )


def default_index() -> int:
    """沿用启动器上次选中的相机索引，省得再猜是 0 还是 1。"""
    try:
        return int(LAST_CAM.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        return 0


def build_argv(script: Path, args, extra: list[str]) -> list[str]:
    """拼出调标定脚本的命令行。分辨率/输出路径一律由这里定，保证和实车一致。"""
    argv = [
        sys.executable,
        str(script),
        "--result-file", str(Path(args.out)),
        "--width", str(args.width),
        "--height", str(args.height),
        "--camera-index", str(args.index),
    ]
    if args.verify:
        argv.append("--undistort")
    if args.images:
        argv += ["--images", args.images]
    if args.no_show:
        argv.append("--no-show")
    for name in ("cols", "rows", "square_size"):
        value = getattr(args, name, None)
        if value is not None:
            argv += [f"--{name.replace('_', '-')}", str(value)]
    argv += extra
    return argv


def main() -> int:
    parser = argparse.ArgumentParser(
        description="调用 rm_cube_vision 的 calib_board.py 标定，结果存到 host/",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--script", help="calib_board.py 的路径（默认自动找）")
    parser.add_argument("--index", "--camera-index", dest="index", type=int, default=None,
                        help="相机索引（默认读 .last_cam，没有就是 0）")
    parser.add_argument("--width", type=int, default=1280, help="采集宽度，要和实车一致")
    parser.add_argument("--height", type=int, default=720, help="采集高度")
    parser.add_argument("--images", help="用图片目录标定，不开相机")
    parser.add_argument("--verify", action="store_true", help="只看去畸变预览（要已有标定）")
    parser.add_argument("--out", default=str(DEFAULT_OUT), help="结果 npz 路径")
    parser.add_argument("--no-show", action="store_true", help="不弹窗（服务器/批处理）")
    parser.add_argument("--cols", type=int, default=None, help="内角点列数（默认脚本自带 11）")
    parser.add_argument("--rows", type=int, default=None, help="内角点行数（默认脚本自带 8）")
    parser.add_argument("--square-size", "--square", dest="square_size", type=float, default=None,
                        help="格子边长 mm（默认脚本自带 25）")
    args, extra = parser.parse_known_args()
    if extra and extra[0] == "--":
        extra = extra[1:]
    if args.index is None:
        args.index = default_index()

    script = find_script(args.script)
    argv = build_argv(script, args, extra)

    print(f"标定脚本: {script}")
    print(f"相机: index={args.index}  {args.width}x{args.height}"
          "（窗口里不是小车画面就换：--index 0/1；看列表 python tools/cam_scan.py --list）")
    print(f"结果写到: {args.out}")
    print("=" * 58)
    try:
        code = subprocess.call(argv)
    except KeyboardInterrupt:
        return 130

    if code != 0:
        print(f"\n标定脚本退出码 {code}，没生成结果。")
        return code

    # 立刻回读一遍：能读出 fx 就说明接线通了，B 区测距会自动用它
    out = Path(args.out)
    if not out.is_file():
        print(f"\n标定脚本跑完了但没找到 {out}，检查一下 --result-file 有没有被覆盖。")
        return 1

    from vision import distance

    distance.clear()
    status = distance.status(out)
    if status.get("ok"):
        print(f"读到了: {status['detail']}  重投影误差 {status['mean_error']} px")
        print(f"测距公式: Z = {status['fx']:.1f} × 实物宽 / 像素宽")
        print("线接好了：B 区「找物料」的距离读数会自动用它，网页标定页刷新可见。\n")
        return 0

    print(f"结果文件读不出来: {status.get('error')}")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

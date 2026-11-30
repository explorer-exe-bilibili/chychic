#!/usr/bin/env python3
"""升降台标定：量一次真实位移，把 counts_per_mm 算出来。

    python3 tools/lift_calib.py --port android
    python3 tools/lift_calib.py --port sim          # 不接硬件先看流程

为什么不需要知道 PPR
    counts_per_mm 把「编码器 PPR × 减速比 ÷ 丝杆导程」三个量合成了一个数。
    我们直接量这个合量：让它走一段，量实际走了多少毫米，除一下就有了。
    知道导程的话，脚本还会顺手把「每转计数」反推出来（= PPR × 减速比）。

流程
    1. 把升降台放到最低位置（断电手推，或上电后让它自己降到底）
    2. 脚本下发一个猜测的 counts_per_mm，设零，再让它走 D 毫米
    3. 用尺子量它实际升高了多少毫米，输进去
    4. 脚本算出真实值，重新标定，再走一次验证
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import link as link_mod  # noqa: E402
import protocol as p  # noqa: E402
from mcu import MCU  # noqa: E402


def ask(prompt: str, default: float) -> float:
    """读一个数，回车用默认值。输入非法时重问。"""
    while True:
        raw = input(f"{prompt} [{default:g}]: ").strip()
        if not raw:
            return default
        try:
            return float(raw)
        except ValueError:
            print("  输入的不是数字")


def pump(mcu: MCU, seconds: float) -> None:
    """在 seconds 秒内持续收帧，让 mcu.lift 保持最新。"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        mcu.poll()
        time.sleep(0.02)


def wait_still(mcu: MCU, timeout: float = 15.0) -> bool:
    """等到升降台不再 MOVING。返回是否在超时前停下。"""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        mcu.poll()
        lift = mcu.lift
        if lift is not None and lift.state != p.LIFT_MOVING:
            return True
        time.sleep(0.02)
    return False


def show(mcu: MCU, tag: str = "") -> None:
    lift = mcu.lift
    text = lift.describe() if lift else "还没收到 0x82 升降帧"
    print(f"  {tag}{text}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="android", help="串口：android / /dev/ttyUSB0 / sim")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--guess", type=float, default=50.0, help="第一次猜的 counts/mm")
    ap.add_argument("--max", type=int, default=70, help="软件行程上限 mm")
    ap.add_argument("--step", type=float, default=15.0, help="标定用的一次位移 mm")
    args = ap.parse_args()

    link = link_mod.open_link(args.port, args.baud)
    mcu = MCU(link)

    print("等待升降帧…")
    for _ in range(150):
        mcu.poll()
        if mcu.lift is not None:
            break
        time.sleep(0.02)
    if mcu.lift is None:
        print("收不到 0x82 升降帧，检查链路和固件版本")
        link.close()
        return 1
    show(mcu, "当前：")

    guess = args.guess
    max_mm = args.max
    step = args.step

    print(f"\n第 1 步：按 {guess:g} counts/mm、行程 {max_mm}mm 标定，并在当前位置设零")
    mcu.lift_config(guess, max_mm)
    pump(mcu, 0.3)
    mcu.lift_set_zero()
    pump(mcu, 0.3)
    show(mcu, "设零后：")
    if not (mcu.lift and mcu.lift.referenced):
        print("设零没成功，检查下位机返回的 result")
        link.close()
        return 1

    print(f"\n第 2 步：让它上升 {step:g}mm（按 {guess:g} counts/mm 算的）")
    mcu.lift_move(int(round(step)))
    if not wait_still(mcu):
        print("  等不到停止，先看下面的状态")
    show(mcu, "走完：")
    lift = mcu.lift
    if lift and lift.fault:
        print(f"  故障「{lift.fault_name}」。可能原因：")
        print("    - 无进展/方向错：PWM 太小、接线反了，或编码器极性宏要改")
        print("    - 过冲/超行程：猜的 counts_per_mm 偏大，把它调小一半再试")
        link.close()
        return 1
    moved_counts = lift.encoder_count if lift else 0

    print("\n第 3 步：用尺子量它实际升高了多少毫米")
    print("  （从刚才设零的位置量到现在的顶部，量不到就用卡尺量丝杆上的螺母）")
    actual = ask("实际升高 mm", step)

    if actual <= 0:
        print("位移必须大于 0")
        link.close()
        return 1

    true_cpm = guess * step / actual
    print(f"\n  编码器走了 {moved_counts} 个计数，实际 {actual:g}mm")
    print(f"  真实 counts_per_mm = {guess:g} × {step:g} / {actual:g} = {true_cpm:.2f}")

    lead = ask("丝杆导程 mm/转（不知道就回车跳过，填 0）", 0.0)
    if lead > 0:
        print(f"  每转计数 = {true_cpm:.2f} × {lead:g} = {true_cpm * lead:.0f}")
        print("  这个数 = 编码器 PPR × 减速比。再除以减速比就是 PPR。")

    print(f"\n第 4 步：按 {true_cpm:.2f} counts/mm 重新标定，再走一次 {step:g}mm 验证")
    mcu.lift_config(true_cpm, max_mm)
    pump(mcu, 0.3)
    mcu.lift_set_zero()
    pump(mcu, 0.3)
    mcu.lift_move(int(round(step)))
    wait_still(mcu)
    show(mcu, "验证：")
    print(f"  position_mm 应该接近 {step:g}。差得多说明编码器丢脉冲或有回程间隙。")

    print("\n把下面两个数填进遥控命令：")
    print(f"  --lift-cpm {true_cpm:.2f} --lift-max {max_mm}")

    link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

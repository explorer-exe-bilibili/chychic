#!/usr/bin/env python3
"""params.py / params.json 热重载回归。运行：python -B tools/test_params_reload.py"""
from __future__ import annotations

import inspect
import json
import re
import sys
import tempfile
import time
from pathlib import Path

HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

import params
import teleop

ORIG_FILE = params.__file__
ORIG_TEXT = Path(ORIG_FILE).read_text(encoding="utf-8")
ORIG_JSON = Path(ORIG_FILE).with_name("params.json").read_text(encoding="utf-8")
PASSED = 0


def check(cond: bool, msg: str) -> None:
    global PASSED
    if not cond:
        raise AssertionError(msg)
    PASSED += 1
    print("  OK  " + msg)


def make_src(*, wb: float = 0.240, corner: float = 77.0, turn: str = "encoder",
             new_const: bool = True) -> str:
    src = ORIG_TEXT
    src, n = re.subn(r"^WHEEL_BASE = .*$", f"WHEEL_BASE = {wb}", src, flags=re.M)
    assert n >= 1, "WHEEL_BASE line not found"
    src, n = re.subn(r"^CORNER_TRACK_SPEED_MM_S = .*$", f"CORNER_TRACK_SPEED_MM_S = {corner}", src, flags=re.M)
    assert n >= 1, "CORNER_TRACK_SPEED_MM_S line not found"
    src, n = re.subn(r'^TURN_SENSOR = .*$', f'TURN_SENSOR = "{turn}"', src, flags=re.M)
    assert n >= 1, "TURN_SENSOR line not found"
    if new_const:
        src += "\nHOT_TEST_NEW = 123\n"
    return src


def write_pair(pfile: Path, jfile: Path, src: str, overrides: dict) -> None:
    time.sleep(0.01)
    pfile.write_text(src, encoding="utf-8")
    jfile.write_text(json.dumps(overrides), encoding="utf-8")
    time.sleep(0.01)


def main() -> int:
    tmp = tempfile.TemporaryDirectory(prefix="params_hot_")
    root = Path(tmp.name)
    pfile = root / "params.py"
    jfile = root / "params.json"
    orig_mission_link = teleop._mission_link
    orig_gen = teleop._params_generation
    had_api = "api" in sys.modules
    try:
        # ---- 1. 模块身份 + 默认值/JSON 覆盖/新常量 ----
        write_pair(pfile, jfile, make_src(wb=0.240, corner=77.0, turn="encoder"),
                   {"WHEEL_BASE": 0.251, "C_PUSH_OFFSET_MM": 33.0})
        params.__file__ = str(pfile)
        ident = id(params)
        result = params.reload()
        check(id(params) == ident, "reload 后仍是同一个 params 模块对象")
        check(params.WHEEL_BASE == 0.251, "params.json 的 WHEEL_BASE 覆盖生效")
        check(params.C_PUSH_OFFSET_MM == 33.0, "params.json 的 C_PUSH_OFFSET_MM 覆盖生效")
        check(params.CORNER_TRACK_SPEED_MM_S == 77.0, "新 params.py 默认值生效")
        check(params.HOT_TEST_NEW == 123, "params.py 新增常量生效")
        check("WHEEL_BASE" in result["changed"], "reload 返回变化的常量名")
        check(params.as_dict()["WHEEL_BASE"] == 0.251, "重载后的 as_dict 读到新 globals")
        jfile.write_text(json.dumps({"C_PUSH_OFFSET_MM": 44.0}), encoding="utf-8")
        params.load_override()
        check(params.C_PUSH_OFFSET_MM == 44.0, "重载后的 load_override 仍能改模块变量")

        # ---- 2. teleop 热加载：MCU/API/升降/陀螺仪开关 ----
        write_pair(pfile, jfile, make_src(wb=0.240, corner=77.0, turn="encoder", new_const=False),
                   {"WHEEL_BASE": 0.260, "C_PUSH_OFFSET_MM": 35.0})
        # 先把基准设为这份临时文件；之后改 JSON 触发自动检查
        teleop._remember_params_stamp()
        teleop._turn_sensor_runtime = None
        teleop._turn_sensor_file = "encoder"
        fake_mcu = type("FakeMcu", (), {"wheel_base": 0.237})()
        fake_link = type("FakeLink", (), {"_lift_cfg": True})()
        teleop._mission_link = fake_link
        teleop._set_gyro_turn(True)
        check(params.TURN_SENSOR == "gyro", "WebUI 开关先切到 gyro")

        write_pair(pfile, jfile, make_src(wb=0.240, corner=88.0, turn="encoder", new_const=False),
                   {"WHEEL_BASE": 0.262, "C_PUSH_OFFSET_MM": 36.0})
        gen_before = teleop._params_generation
        ok, msg = teleop._reload_params(mcu=fake_mcu)
        check(ok, "teleop._reload_params 成功：" + msg)
        check(teleop._params_generation == gen_before + 1, "成功重载后 generation +1")
        check(abs(fake_mcu.wheel_base - 0.262) < 1e-9, "已有 MCU.wheel_base 被同步为新 WHEEL_BASE")
        check(fake_link._lift_cfg is False, "升降标定标记被重置，主循环会重发新参数")
        check(params.TURN_SENSOR == "gyro", "文件没改 TURN_SENSOR 时保留 WebUI 运行时 gyro")
        import api as api_mod
        check(abs(api_mod.CORNER_TRACK_SPEED_MM_S - 88.0) < 1e-9, "api 顶层 CORNER_TRACK_SPEED_MM_S 已按新参数重建")
        check(abs(inspect.signature(api_mod.seek_corner).parameters["speed_mm_s"].default - 88.0) < 1e-9,
              "api.seek_corner 的默认参数也已更新")
        check(api_mod._ctl is fake_link, "重建后的 api 已重新 bind 到控制器")

        # 再改 params.py 里的 TURN_SENSOR 明确值，应该覆盖运行时开关
        write_pair(pfile, jfile, make_src(wb=0.240, corner=88.0, turn="auto", new_const=False),
                   {"WHEEL_BASE": 0.262})
        ok, msg = teleop._reload_params(mcu=fake_mcu)
        check(ok and params.TURN_SENSOR == "auto", "params.py 显式修改 TURN_SENSOR 后以文件为准")
        check(teleop._turn_sensor_runtime is None, "文件显式改 TURN_SENSOR 时清除运行时覆盖")

        # ---- 3. 语法错误 / 坏 JSON 回滚，继续用旧值 ----
        before = (params.WHEEL_BASE, params.CORNER_TRACK_SPEED_MM_S, params.TURN_SENSOR)
        time.sleep(0.01)
        jfile.write_text("{ bad json", encoding="utf-8")
        try:
            params.reload()
            raise AssertionError("坏 JSON 应抛异常")
        except json.JSONDecodeError:
            pass
        check((params.WHEEL_BASE, params.CORNER_TRACK_SPEED_MM_S, params.TURN_SENSOR) == before,
              "坏 params.json 不改旧值")
        check(params.as_dict()["WHEEL_BASE"] == before[0], "坏 JSON 后函数仍可用")

        write_pair(pfile, jfile, make_src(wb=0.240, corner=88.0, turn="auto", new_const=False) + "\nTHIS IS NOT PYTHON !!!\n",
                   {"WHEEL_BASE": 0.262})
        try:
            params.reload()
            raise AssertionError("语法错误应抛异常")
        except SyntaxError:
            pass
        check((params.WHEEL_BASE, params.CORNER_TRACK_SPEED_MM_S, params.TURN_SENSOR) == before,
              "params.py 语法错误回滚旧值")
        ok, msg = teleop._reload_params(mcu=fake_mcu)
        check(not ok and "params 没加载上" in msg, "teleop 热加载失败返回可读错误")
        check(abs(fake_mcu.wheel_base - 0.262) < 1e-9, "失败时不破坏旧 MCU 参数")

        # ---- 4. 删除源文件常量 + 移除 JSON 覆盖项 ----
        write_pair(pfile, jfile, make_src(wb=0.241, corner=66.0, turn="encoder", new_const=False), {})
        ok, msg = teleop._reload_params(mcu=fake_mcu)
        check(ok, "移除 JSON 覆盖项后重载成功")
        check(params.WHEEL_BASE == 0.241, "移除 JSON 覆盖后回到新 params.py 默认 WHEEL_BASE")
        check(params.C_PUSH_OFFSET_MM != 44.0 and params.C_PUSH_OFFSET_MM != 33.0, "旧 JSON 覆盖项不残留")
        check(not hasattr(params, "HOT_TEST_NEW"), "params.py 删掉的常量不残留")
        check(abs(fake_mcu.wheel_base - 0.241) < 1e-9, "MCU 同步到回退后的新默认值")
        api_new = sys.modules["api"]
        check(abs(api_new.CORNER_TRACK_SPEED_MM_S - 66.0) < 1e-9, "API 常量同步到新的 66.0")
        print("\n全部通过：%d 项" % PASSED)
        return 0
    finally:
        teleop._mission_link = orig_mission_link
        teleop._params_generation = orig_gen
        teleop._turn_sensor_runtime = None
        params.__file__ = ORIG_FILE
        try:
            params.reload()
        except Exception as exc:  # noqa: BLE001
            print("恢复原始 params 失败：", repr(exc))
        tmp.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())

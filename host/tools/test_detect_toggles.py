#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检测开关（vision.detect_config / teleop._vision_worker / mission 手动入口）测试。

不启相机、不发车，只测纯逻辑和假检测器：

  1. 默认只开 qr，其余全关；
  2. enabled / set_enabled / snapshot 的正确性，未知项抛 ValueError；
  3. 6 线程并发读写不崩、快照始终是六个 bool；
  4. mission.py 的 set_detection / enable_detection / disable_detection /
     detection_state 四个手动入口；start_* 里不自动切；
  5. teleop._vision_worker：关掉的检测项一帧都不调用，结果清成 None/[]，
     不复用上一帧；QR 关掉后不再扫、已扫到的码保留；
  6. /demo/detect 端点的核心 _apply_detect_query：1/0/true/false/on/off
     生效，坏值和未知参数忽略。

    python -B tools/test_detect_toggles.py

退出码 0 = 全部通过，1 = 有失败项。
"""

from __future__ import annotations

import inspect
import json
import sys
import threading
from pathlib import Path

import numpy as np

HOST = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HOST))

import mission  # noqa: E402
import teleop  # noqa: E402
from vision import detect_config  # noqa: E402
from vision.blocks import Block  # noqa: E402
from vision.rings import Ring  # noqa: E402
from vision.tags import Tag  # noqa: E402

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


# ---------------------------------------------------------------- 假检测器

class _Det:
    """假检测器：记录 detect() 被调了几次，返回固定结果。"""

    def __init__(self, name: str, value, calls: dict, after=None) -> None:
        """参数：
            name：记录用的名字（和 calls 的键一致）。
            value：detect() 的返回值。
            calls：共享的调用计数字典。
            after：每次 detect() 之后调的回调（用来在帧间切开关）。
        """
        self.name = name
        self.value = value
        self.calls = calls
        self.after = after

    def detect(self, frame):
        """返回固定结果并记账；frame 不重要，签名和真检测器一致。"""
        self.calls[self.name] = self.calls.get(self.name, 0) + 1
        if self.after is not None:
            self.after()
        return self.value


class _FakeCam:
    """假相机：给完 frames 帧就把 stop 置位，让 _vision_worker 正常退出。"""

    def __init__(self, stop_evt: threading.Event, frames: int = 2) -> None:
        self.stop = stop_evt
        self.frames = int(frames)
        self.n = 0

    def read(self):
        """返回 (48x64 黑图, 递增帧号)；帧数用完返回 (None, -1)。"""
        if self.n >= self.frames:
            self.stop.set()
            return None, -1
        self.n += 1
        return np.zeros((48, 64, 3), np.uint8), self.n


class _FakeQR:
    """假二维码：返回固定字符串，可指定读完后的回调。"""

    def __init__(self, calls: dict, text: str = "123+123", after_first=None):
        self.calls = calls
        self.text = text
        self.after_first = after_first

    def read(self, frame):
        """记一次扫描并返回固定码；二维码真实内容不重要。"""
        self.calls["qr"] = self.calls.get("qr", 0) + 1
        if self.after_first is not None:
            self.after_first()
        return self.text


class _Line:
    """假 LineDetector 返回值：只用到 teleop 里读的几个字段。"""

    offset = 0.25
    confidence = 0.8
    curve = 0.1
    rows = 12


def _lane() -> dict:
    """一条字段合格的双边线（和 _strict_lanes 的 dict 输入一致）。"""
    return {
        "left": -0.4, "right": 0.4, "center": 0.0, "width": 0.4,
        "confidence": 0.8, "rows": 50,
        "left_pts": [[100, 400]] * 50, "right_pts": [[900, 400]] * 50,
    }


def _block() -> Block:
    """一个字段齐全的物料（画图函数会读它，别用假 dict）。"""
    return Block("green", cx=32.0, cy=30.0, width=10, height=8,
                 area=80, fill=0.8)


def _ring() -> Ring:
    """一个 1 号环（严格过滤现在是逐环放行）。"""
    return Ring(number=1, cx=32.0, cy=30.0, radius=10.0, circles=4, score=0.8)


def _tag() -> Tag:
    """一个假 tag；corners 给四个角点，画图函数要用。"""
    return Tag(tag_id=5, cx=32.0, cy=30.0, size=12.0,
               corners=((26, 24), (38, 24), (38, 36), (26, 36)))


def run_worker(features, frames: int = 2, qr_after=None, tag_after=None) -> dict:
    """按给定开关跑几帧 _vision_worker，返回各检测函数的调用次数。

    参数：
        features：这一轮要打开的检测项，其余全关。
        frames：假相机给多少帧。
        qr_after：假二维码读完一次后调的回调（用来在帧间切开关）。
        tag_after：假 tag 检测每次返回前调的回调（用来在帧间切开关）。
    返回：
        dict：{"line": n, "blocks": n, "rings": n, "tags": n,
               "lanes": n, "qr": n}
    """
    detect_config.enable_only(*features)
    calls = {"line": 0, "blocks": 0, "rings": 0, "tags": 0, "lanes": 0, "qr": 0}
    stop = threading.Event()

    def fake_dual(frame):
        """假双边线检测：只记调用次数，返回一条合格车道。"""
        calls["lanes"] = calls["lanes"] + 1
        return _lane()

    old_every = teleop.QR_EVERY
    old_dual = teleop._dual_detect
    teleop.QR_EVERY = 1          # 每帧都扫，2 帧内就能验证 QR 开关
    teleop._dual_detect = fake_dual
    try:
        teleop._vision_worker(
            _FakeCam(stop, frames),
            _Det("line", _Line(), calls),
            _Det("blocks", [_block()], calls),
            _Det("rings", [_ring()], calls),
            _Det("tags", [_tag()], calls, after=tag_after),
            _FakeQR(calls, after_first=qr_after),
            False, stop, "", 10,
        )
    finally:
        teleop.QR_EVERY = old_every
        teleop._dual_detect = old_dual
    return calls


def _vision_fields(snap: dict) -> str:
    """把五个检测结果摘出来，失败信息里看得清楚。"""
    return str({key: snap[key] for key in
                ("line", "blocks", "rings", "tags", "lanes")})


# ---------------------------------------------------------------- 用例

def test_defaults() -> None:
    print()
    print("[默认开关]")
    state = detect_config.snapshot()
    check("默认只有 qr 打开",
          state == {"line": False, "tags": False, "qr": True,
                    "blocks": False, "rings": False, "lanes": False}, str(state))
    check("enabled('qr') 为 True", detect_config.enabled("qr") is True)
    check("enabled('blocks') 为 False", detect_config.enabled("blocks") is False)
    check("teleop 兜底和 detect_config 默认一致",
          teleop._DETECT_DEFAULT == detect_config.DEFAULTS,
          f"{teleop._DETECT_DEFAULT} vs {detect_config.DEFAULTS}")
    detect_config.enable_only()      # 后面从「全关」开始测


def test_set_enabled() -> None:
    print()
    print("[set_enabled / enable_only]")
    check("set_enabled 返回新状态", detect_config.set_enabled("blocks", True) is True)
    check("单项打开后状态正确",
          detect_config.enabled("blocks") is True
          and detect_config.snapshot()["blocks"] is True)
    check("set_enabled 关闭", detect_config.set_enabled("blocks", False) is False)
    check("关闭后状态正确", detect_config.enabled("blocks") is False)

    state = detect_config.enable_only("qr", "rings")
    check("enable_only 只留给定项",
          state == {"line": False, "tags": False, "qr": True,
                    "blocks": False, "rings": True, "lanes": False}, str(state))
    check("enable_only 返回值 == snapshot()", state == detect_config.snapshot())

    check("enable_only() 全关",
          detect_config.enable_only() == {name: False
                                          for name in detect_config.FEATURES})

    detect_config.enable_only("qr")
    snap = detect_config.snapshot()
    snap["qr"] = False
    check("snapshot 是拷贝，改它不影响全局", detect_config.enabled("qr") is True)


def test_unknown() -> None:
    print()
    print("[未知检测项]")
    detect_config.enable_only("qr")
    before = detect_config.snapshot()

    def raises(call) -> bool:
        """调用一次，只关心有没有抛 ValueError。"""
        try:
            call()
        except ValueError:
            return True
        return False

    check("set_enabled 未知项抛 ValueError",
          raises(lambda: detect_config.set_enabled("bogus", True)))
    check("enabled 未知项抛 ValueError",
          raises(lambda: detect_config.enabled("bogus")))
    check("enable_only 未知项抛 ValueError",
          raises(lambda: detect_config.enable_only("qr", "bogus")))
    check("enable_only 失败时一项都没改", detect_config.snapshot() == before)


def test_mission_helpers() -> None:
    print()
    print("[mission 手动入口]")
    detect_config.enable_only()
    state = mission.set_detection("qr", "blocks")
    check("set_detection 只开给定项",
          state["qr"] and state["blocks"]
          and not any(state[name] for name in ("line", "tags", "rings", "lanes")),
          str(state))

    state = mission.enable_detection("rings")
    check("enable_detection 不动其它项",
          state["qr"] and state["blocks"] and state["rings"], str(state))

    state = mission.disable_detection("qr", "blocks")
    check("disable_detection 只关给定项",
          (not state["qr"]) and (not state["blocks"]) and state["rings"],
          str(state))
    check("detection_state 和底层一致",
          mission.detection_state() == detect_config.snapshot())

    detect_config.enable_only("qr")
    before = detect_config.snapshot()
    raised = False
    try:
        mission.set_detection("qr", "bogus")
    except ValueError:
        raised = True
    check("mission 未知项同样抛 ValueError",
          raised and detect_config.snapshot() == before)

    # 用户要求：进区不要自动切，start_* 里不能出现 detect_config
    names = ("start_all", "start_a", "start_b", "start_c", "start_d")
    bad = [name for name in names
           if "detect_config" in inspect.getsource(getattr(mission, name))]
    check("start_* 不自动切检测项", not bad, "、".join(bad))

    detect_config.enable_only("qr")


def test_worker_off() -> None:
    print()
    print("[视觉线程：只开 qr]")
    calls = run_worker(("qr",))
    snap = teleop._vision_snapshot()
    check("关掉的 line 不调用", calls["line"] == 0, str(calls))
    check("关掉的 blocks 不调用", calls["blocks"] == 0, str(calls))
    check("关掉的 rings 不调用", calls["rings"] == 0, str(calls))
    check("关掉的 lanes 不调用", calls["lanes"] == 0, str(calls))
    check("关掉的 tags 不调用", calls["tags"] == 0, str(calls))
    check("qr 开着会扫一次", calls["qr"] == 1, str(calls))
    check("关掉的项结果是 None/[]",
          snap["line"] is None and snap["blocks"] == [] and snap["rings"] == []
          and snap["tags"] == [] and snap["lanes"] is None
          and snap["lanes_display"] is None, _vision_fields(snap))
    check("_vision 带上 detect 快照",
          snap.get("detect") == detect_config.snapshot(), str(snap.get("detect")))


def test_worker_on() -> None:
    print()
    print("[视觉线程：按开关跑]")
    calls = run_worker(("line", "lanes", "blocks", "rings", "tags"), frames=2)
    snap = teleop._vision_snapshot()
    check("五项各跑满 2 帧",
          all(calls[name] == 2 for name in
              ("line", "lanes", "blocks", "rings", "tags")), str(calls))
    check("qr 关掉不扫", calls["qr"] == 0, str(calls))
    check("结果写进 _vision",
          snap["line"] == 0.25 and len(snap["blocks"]) == 1
          and len(snap["rings"]) == 1 and len(snap["tags"]) == 1
          and snap["lanes"] is not None,
          _vision_fields(snap))
    check("qr 关掉时页面结果是空串", snap["qr"] == "", repr(snap["qr"]))


def test_worker_clears() -> None:
    print()
    print("[视觉线程：下一帧关掉要清空旧结果]")
    # tag 检测第一次返回后把所有开关关掉：第 2 帧应该一项都不跑，
    # _vision 里上一帧的 line/blocks/rings/lanes/tags 必须被清空。
    calls = run_worker(("line", "lanes", "blocks", "rings", "tags"),
                       frames=2, tag_after=lambda: detect_config.enable_only())
    snap = teleop._vision_snapshot()
    check("第 1 帧跑了五项、第 2 帧不再跑",
          all(calls[name] == 1 for name in
              ("line", "lanes", "blocks", "rings", "tags")), str(calls))
    check("关掉后结果清空不复用",
          snap["line"] is None and snap["blocks"] == [] and snap["rings"] == []
          and snap["tags"] == [] and snap["lanes"] is None
          and snap["lanes_display"] is None, _vision_fields(snap))
    check("detect 快照跟着变全关",
          snap.get("detect") == {name: False
                                 for name in detect_config.FEATURES},
          str(snap.get("detect")))


def test_qr_retention() -> None:
    print()
    print("[视觉线程：QR 关掉不扫、已扫到的码保留]")
    calls = run_worker(("qr",), frames=2,
                       qr_after=lambda: detect_config.set_enabled("qr", False))
    snap = teleop._vision_snapshot()
    check("拿到码后不再重复扫", calls["qr"] == 1, str(calls))
    check("已扫到的码保留", snap["qr"] == "123+123", repr(snap["qr"]))


def test_demo_endpoint_query() -> None:
    print()
    print("[/demo/detect 查询解析]")
    for raw, want in (("1", True), ("true", True), ("on", True),
                      ("0", False), ("false", False), ("off", False)):
        check(f"_parse_onoff({raw!r}) -> {want}",
              teleop._parse_onoff(raw) is want)
    check("_parse_onoff 认不出来返回 None",
          teleop._parse_onoff("maybe") is None
          and teleop._parse_onoff("") is None)

    detect_config.enable_only()
    got = teleop._apply_detect_query(
        "line=1&tags=on&qr=0&blocks=false&rings=off&lanes=TRUE")
    check("六项一起传都能生效",
          got == {"line": True, "tags": True, "qr": False,
                  "blocks": False, "rings": False, "lanes": True}, str(got))

    got = teleop._apply_detect_query("line=maybe&tags=")
    check("坏值忽略、状态不变",
          got == {"line": True, "tags": True, "qr": False,
                  "blocks": False, "rings": False, "lanes": True}, str(got))

    got = teleop._apply_detect_query("bogus=1")
    check("未知参数忽略", got == detect_config.snapshot(), str(got))

    payload = teleop._demo_payload(None)
    check("/demo/data 顶层有 detect",
          isinstance(payload.get("detect"), dict)
          and set(payload["detect"]) == set(detect_config.FEATURES),
          str(payload.get("detect")))
    empty = teleop._demo_empty("test")
    check("兜底结构也有 detect",
          isinstance(empty.get("detect"), dict)
          and set(empty["detect"]) == set(detect_config.FEATURES))
    vision = teleop._vision_payload()
    check("/state 的 vision 也带 detect",
          isinstance(vision.get("detect"), dict)
          and set(vision["detect"]) == set(detect_config.FEATURES))
    detect_config.enable_only("qr")


def test_demo_http_endpoint() -> None:
    print()
    print("[/demo/detect HTTP 端点]")
    from http.server import ThreadingHTTPServer
    from urllib.request import urlopen

    detect_config.enable_only("qr")
    server = ThreadingHTTPServer(("127.0.0.1", 0), teleop.Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urlopen(base + "/demo", timeout=5) as res:
            status = res.status
            html = res.read().decode("utf-8")
        check("/demo 200 且带检测开关卡片",
              status == 200 and 'id="detect-bar"' in html
              and "/demo/detect?" in html, str(status))

        with urlopen(base + "/demo/detect?blocks=1&rings=on", timeout=5) as res:
            status = res.status
            body = json.loads(res.read().decode("utf-8"))
        check("HTTP /demo/detect 返回 ok:true",
              status == 200 and body.get("ok") is True, str(body))
        check("HTTP 切换生效",
              body.get("detect", {}).get("blocks") is True
              and body.get("detect", {}).get("rings") is True
              and body.get("detect", {}).get("qr") is True, str(body))

        with urlopen(base + "/demo/data", timeout=5) as res:
            data = json.loads(res.read().decode("utf-8"))
        check("HTTP /demo/data 的 detect 已更新",
              data.get("detect", {}).get("blocks") is True
              and data.get("detect", {}).get("rings") is True,
              str(data.get("detect")))
    finally:
        server.shutdown()
        server.server_close()
        detect_config.enable_only("qr")


def test_threads() -> None:
    print()
    print("[并发读写]")
    errors: list[str] = []
    detect_config.enable_only("qr")

    def worker(index: int) -> None:
        """一个读写线程：每轮随机做一种操作，任何异常都记进 errors。"""
        names = detect_config.FEATURES
        try:
            for i in range(300):
                name = names[(index + i) % len(names)]
                if i % 3 == 0:
                    detect_config.set_enabled(name, i % 2 == 0)
                elif i % 3 == 1:
                    detect_config.enabled(name)
                else:
                    snap = detect_config.snapshot()
                    if set(snap) != set(names) or not all(
                            isinstance(value, bool) for value in snap.values()):
                        errors.append(f"快照结构不对：{snap}")
                        return
        except Exception as exc:  # noqa: BLE001
            errors.append(f"{type(exc).__name__}: {exc}")

    threads = [threading.Thread(target=worker, args=(index,)) for index in range(6)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    check("6 线程并发读写不崩、快照始终六个 bool",
          not errors, "；".join(errors[:3]))
    detect_config.enable_only("qr")


def main() -> int:
    """按顺序跑完全部测试并汇总。

    返回：
        进程退出码，0 表示全部通过，1 表示有失败项。
    """
    print("检测开关测试（无相机、不发车）")
    test_defaults()          # 必须第一个跑：它断言的是 import 时的默认值
    test_set_enabled()
    test_unknown()
    test_mission_helpers()
    test_worker_off()
    test_worker_on()
    test_worker_clears()
    test_qr_retention()
    test_demo_endpoint_query()
    test_demo_http_endpoint()
    test_threads()

    print()
    if FAILED:
        print(f"失败 {len(FAILED)} 项：" + "、".join(FAILED))
        return 1
    print(f"全部通过（{PASSED} 项检查）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

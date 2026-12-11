"""视觉检测项开关（全局、线程安全）。

手机 CPU/电池吃紧：视觉线程以前每帧都把 line / tags / blocks / rings /
lanes / qr 跑一遍，其实当前区域往往只需要其中一两项。这个模块存一份全局
开关，视觉线程每帧读一次快照，只跑开着的项：

    from vision import detect_config

    detect_config.enable_only("qr", "blocks")   # 进 B 区：只开这两项
    detect_config.set_enabled("rings", True)    # 单项打开
    if detect_config.enabled("blocks"): ...     # 单项查询
    cfg = detect_config.snapshot()              # {"line": bool, ...}

约定
----
- FEATURES 是全部合法检测项，顺序和 WebUI 上六个开关一致。
- **默认只开 qr**：二维码只在启动区扫一次，其余全关最省电。
- 未知检测项：enabled / set_enabled / enable_only 一律抛 ValueError
  （名字写错要当场发现，不能悄悄当没开）；enable_only 先整体校验再改，
  遇到未知项一个都不改。
- 本模块只依赖标准库，不 import teleop / cv2 / numpy，mission.py 可以直接
  import。
"""

from __future__ import annotations

import threading

#: 全部检测项，顺序就是 WebUI 上六个开关的顺序。
FEATURES: tuple[str, ...] = ("line", "tags", "qr", "blocks", "rings", "lanes")

#: 默认开关：只开二维码（启动区扫一次就够），其余全关省 CPU/电。
#: 页面初始从 /demo/data 的 detect 字段读这份状态；没有视觉线程时也用它兜底。
DEFAULTS: dict[str, bool] = {feature: feature == "qr" for feature in FEATURES}

#: 保护 _state 的锁。视觉线程每帧只拿一次（snapshot），开销可以忽略。
_lock = threading.Lock()

#: 当前开关状态，键一定和 FEATURES 完全一致。
_state: dict[str, bool] = dict(DEFAULTS)


def _check(feature: str) -> str:
    """校验检测项名字，返回它；名字不认识就抛 ValueError。

    参数：
        feature：检测项名字，必须在 FEATURES 里。
    返回：
        str：原样返回的检测项名字，方便调用方链式使用。
    异常：
        ValueError：名字不在 FEATURES 里（异常信息里附可用项列表）。
    """
    name = str(feature)
    if name not in FEATURES:
        raise ValueError(f"未知检测项 {feature!r}，可用：{', '.join(FEATURES)}")
    return name


def enabled(feature: str) -> bool:
    """查一个检测项现在开没开。

    参数：
        feature：检测项名字，例如 "line"、"qr"。
    返回：
        bool：True 表示视觉线程这一帧会跑它。
    异常：
        ValueError：名字不在 FEATURES 里。
    """
    name = _check(feature)
    with _lock:
        return bool(_state.get(name, False))


def set_enabled(feature: str, on: bool) -> bool:
    """打开/关闭一个检测项，视觉线程下一帧生效。

    参数：
        feature：检测项名字，例如 "blocks"。
        on：True 打开、False 关闭（非 bool 值按 bool() 处理）。
    返回：
        bool：设置后的状态（= bool(on)）。
    异常：
        ValueError：名字不在 FEATURES 里。
    """
    name = _check(feature)
    value = bool(on)
    with _lock:
        _state[name] = value
    return value


def enable_only(*features: str) -> dict[str, bool]:
    """只开给定的检测项，其余全关（进区域时一条语句切完）。

    参数：
        features：要打开的检测项名字；一个都不给就是「全关」。
    返回：
        dict[str, bool]：切换后的完整快照（等价于紧接着调 snapshot()）。
    异常：
        ValueError：有名字不在 FEATURES 里；此时**一项都不改**。
    """
    names = {_check(feature) for feature in features}
    with _lock:
        for name in FEATURES:
            _state[name] = name in names
        return dict(_state)


def snapshot() -> dict[str, bool]:
    """一次拷出全部六个开关（视觉线程每帧开头调一次）。

    返回：
        dict[str, bool]：{检测项: 开没开}，键的顺序和 FEATURES 一致。
        返回的是拷贝，调用方随便改都不会影响全局状态。
    """
    with _lock:
        return {name: bool(_state.get(name, False)) for name in FEATURES}

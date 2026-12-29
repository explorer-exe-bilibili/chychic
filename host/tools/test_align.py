#!/usr/bin/env python3
"""align_three 的无硬件回归测试。

覆盖几类曾经出过问题的姿态：
  1. 横向+航向同时偏，两个误差符号相反、加权和会互相抵消；
  2. 对称居中，应该正常到位；
  3. 近距离铲子挡住，只剩一个环，但已经够近；
  4. B 区只看到一个物料（visible_all=False）。

    python3 tools/test_align.py

退出码 0 = 全部通过。
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

# tools/ 下的脚本要能 import 到上一层的模块
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import api


class FakeCtl:
    """只实现 align_three 用到的控制器接口。"""

    def __init__(self, rings=None, blocks=None) -> None:
        self.rings = rings or []
        self.blocks = blocks or []
        self.calls: list[tuple[float, float]] = []
        self._enc = 0

    def running(self) -> bool:
        return True

    def snapshot(self) -> dict:
        return {
            "w": 1280,
            "h": 720,
            "rings": [dict(r) for r in self.rings],
            "blocks": [dict(b) for b in self.blocks],
            "tags": [],
        }

    def go(self, v: float, w: float) -> None:
        self.calls.append((float(v), float(w)))
        # 让 go_mm 的编码器闭环在假控制器里也能走完
        self._enc += int(abs(float(v)) * 0.10 * 7357.9)

    def halt(self) -> None:
        pass

    def set_note(self, text: str) -> None:
        pass

    def enc(self) -> tuple[int, int]:
        return (self._enc, self._enc)

    def yaw(self) -> tuple[float, float]:
        return (0.0, 1e9)


def ring(number: int, offset: float, radius: float = 130.0, dist=None) -> dict:
    return {
        "number": number,
        "cx": 640.0 + offset * 640.0,
        "cy": 300.0,
        "radius": radius,
        "circles": 7,
        "score": 0.9,
        "offset": offset,
        "dist": dist,
    }


def block(color: str, offset: float, bottom: float = 500.0) -> dict:
    return {
        "color": color,
        "cx": 640.0 + offset * 640.0,
        "cy": 380.0,
        "width": 160.0,
        "height": 120.0,
        "area": 19200.0,
        "fill": 0.8,
        "offset": offset,
        "bottom": bottom,
    }


def main() -> int:
    failures: list[str] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        print(("PASS  " if ok else "FAIL  ") + name + (("  " + detail) if detail else ""))
        if not ok:
            failures.append(name)

    # 1. 图中 pose：-0.61 / -0.01 / +0.43
    ctl = FakeCtl([ring(1, -0.61), ring(2, -0.01), ring(3, 0.43)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.4
    )
    check("横向+航向抵消 pose 不应判到位", not bool(res), f"reason={res.reason}")
    check(
        "够近但没对准不能往前顶",
        all(v <= 1e-9 for v, w in ctl.calls),
    )
    check(
        "横向偏差应先原地反打",
        any(abs(v) < 1e-9 and abs(w) > 1e-6 for v, w in ctl.calls),
        f"calls={ctl.calls[:4]}",
    )
    check(
        "反打后应直着退",
        any(v < 0 and abs(w) < 1e-9 for v, w in ctl.calls),
        f"calls={ctl.calls[:4]}",
    )
    check(
        "退完应转回原航向",
        any(abs(v) < 1e-9 and w < -1e-6 for v, w in ctl.calls),
        f"calls={ctl.calls[-6:]}",
    )

    # 2. 对称居中
    ctl = FakeCtl([ring(1, -0.30), ring(2, 0.0), ring(3, 0.30)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.6
    )
    check("对称居中应到位", bool(res), f"reason={res.reason}")

    # 3. 近距离只剩一个环，但已经够近
    ctl = FakeCtl([ring(2, 0.0)])
    api.bind(ctl)
    res = api.align_three(
        "ring", near=0.10, visible_all=True, center_tol=0.03, timeout=0.6
    )
    check("近距离单环居中应停", bool(res), f"reason={res.reason}")

    # 4. B 区单物料（visible_all=False）
    ctl = FakeCtl(blocks=[block("green", 0.0)])
    api.bind(ctl)
    res = api.align_three(
        "material", near=0.5, visible_all=False, center_tol=0.03, timeout=0.6
    )
    check("B 区单物料应到位", bool(res), f"reason={res.reason}")

    # 5. _three_features 去重 + 前景尺度过滤 + 编号环优先
    dup_snap = {
        "w": 1280,
        "h": 720,
        "blocks": [
            {**block("green", -0.4), "width": 160.0, "height": 120.0},
            {**block("green", -0.3), "width": 140.0, "height": 110.0},
            {**block("darkblue", 0.0), "width": 130.0, "height": 110.0},
            {**block("lightblue", 0.4), "width": 120.0, "height": 100.0},
            {**block("lightblue", 0.8), "width": 30.0, "height": 30.0},
        ],
        "rings": [
            ring(0, -0.8, radius=145.0),
            ring(1, -0.4, radius=120.0),
            ring(2, 0.0, radius=120.0),
            ring(3, 0.4, radius=120.0),
        ],
    }
    mat_feats = api._three_features(
        dup_snap, "material", ["green", "darkblue", "lightblue"], None
    )
    check(
        "物料三特征按颜色去重不漏第三色",
        [f["color"] for f in mat_feats] == ["green", "darkblue", "lightblue"],
        f"colors={[f['color'] for f in mat_feats]}",
    )
    ring_feats = api._three_features(dup_snap, "ring", None, None)
    check(
        "圆环三特征优先 1/2/3 编号环而非 #?",
        [f["number"] for f in ring_feats] == [1, 2, 3],
        f"nums={[f['number'] for f in ring_feats]}",
    )

    # 6. visible_all=True 远距缺左环 #1 应向左找（w > 0），缺右环 #3 应向右找（w < 0）
    ctl_miss1 = FakeCtl([ring(2, -0.3, radius=60.0, dist=400.0), ring(3, 0.2, radius=60.0, dist=400.0)])
    api.bind(ctl_miss1)
    api.align_three("ring", near_mm=250.0, near=0.13, visible_all=True, timeout=0.06)
    check(
        "缺 #1 时原地左转找回左环",
        any(abs(v) < 1e-9 and w > 0.1 for v, w in ctl_miss1.calls),
        f"calls={ctl_miss1.calls[:3]}",
    )
    ctl_miss3 = FakeCtl([ring(1, -0.2, radius=60.0, dist=400.0), ring(2, 0.3, radius=60.0, dist=400.0)])
    api.bind(ctl_miss3)
    api.align_three("ring", near_mm=250.0, near=0.13, visible_all=True, timeout=0.06)
    check(
        "缺 #3 时原地右转找回右环",
        any(abs(v) < 1e-9 and w < -0.1 for v, w in ctl_miss3.calls),
        f"calls={ctl_miss3.calls[:3]}",
    )
    # 实拍视频 f_0000：车大右歪把 #3 顶出画面上边（#1/-0.50, #2/-0.13 贴顶且偏左），应左转而非右转
    ctl_top3 = FakeCtl([
        {**ring(1, -0.50, radius=75.0, dist=300.0), "cy": 252.0},
        {**ring(2, -0.13, radius=65.0, dist=370.0), "cy": 122.0},
    ])
    api.bind(ctl_top3)
    api.align_three("ring", near_mm=200.0, near=0.13, visible_all=True, timeout=0.06)
    check(
        "右歪把 #3 顶出上边时应左转回正",
        any(abs(v) < 1e-9 and w > 0.1 for v, w in ctl_top3.calls),
        f"calls={ctl_top3.calls[:3]}",
    )
    # 实拍图一：中环居中但三环连线明显倾斜（~6°），不应误判到位
    ctl_tilt = FakeCtl([
        {**ring(1, -0.50, radius=130.0, dist=195.0), "cy": 270.0},
        {**ring(2, 0.00, radius=130.0, dist=195.0), "cy": 300.0},
        {**ring(3, 0.50, radius=130.0, dist=195.0), "cy": 330.0},
    ])
    api.bind(ctl_tilt)
    res_tilt = api.align_three(
        "ring", near_mm=200.0, near=0.13, visible_all=True, center_tol=0.03, timeout=0.08
    )
    check(
        "三环倾斜约 6° 时不应判到位",
        not bool(res_tilt),
        f"reason={res_tilt.reason}",
    )

    # 7. 3D 斜装相机闭环运动学收敛回归（含 C 区圆环 + B 区物料 + 缺失恢复）
    class Sim3DCtl:
        def __init__(self, x_mm: float, y_mm: float, phi_deg: float, kind: str = "ring"):
            self.x = float(x_mm)
            self.y = float(y_mm)
            self.phi = math.radians(phi_deg)
            self.kind = kind
            self.enc_l = 0.0
            self.enc_r = 0.0
            self.dt = 0.02
            self.history: list[tuple[float, float, float, float, float]] = []
            self.fx = 1280.0 * 0.5 * api._norm_focal(1280)
            self.fy = self.fx
            self.pitch = math.radians(38.0)
            self.h_cam = 180.0

        def running(self) -> bool:
            return True

        def halt(self) -> None:
            pass

        def set_note(self, text: str) -> None:
            pass

        def enc(self) -> tuple[int, int]:
            return (int(self.enc_l), int(self.enc_r))

        def yaw(self) -> tuple[float, float]:
            return (math.degrees(-self.phi), 0.01)

        def go(self, v: float, w: float) -> None:
            v_mm = float(v) * 1000.0
            self.x += v_mm * math.sin(self.phi) * self.dt
            self.y += v_mm * math.cos(self.phi) * self.dt
            self.phi -= float(w) * self.dt
            ds = v_mm * self.dt
            self.enc_l += ds * 7.3579
            self.enc_r += ds * 7.3579
            self.history.append((self.x, self.y, math.degrees(self.phi), float(v), float(w)))

        def snapshot(self) -> dict:
            cp, sp = math.cos(self.phi), math.sin(self.phi)
            ct, st = math.cos(self.pitch), math.sin(self.pitch)
            w_img, h_img = 1280.0, 720.0
            rings_out, blocks_out = [], []
            colors = ("green", "darkblue", "lightblue")
            for idx, tx in enumerate((-150.0, 0.0, 150.0), start=1):
                dx = tx - self.x
                dy = -self.y
                xr = dx * cp - dy * sp
                yr = dx * sp + dy * cp
                zr = -self.h_cam
                xc = xr
                yc = -yr * st - zr * ct
                zc = yr * ct - zr * st
                if zc < 60.0 or yr < 60.0:
                    continue
                cx = w_img * 0.5 + self.fx * xc / zc
                cy = h_img * 0.5 + self.fy * yc / zc
                u = (cx - w_img * 0.5) / (w_img * 0.5)
                if abs(u) > 0.96 or cy < 10.0 or cy > h_img - 10.0:
                    continue
                if self.kind == "ring":
                    rings_out.append({
                        "number": idx, "cx": cx, "cy": cy,
                        "radius": 47.5 * self.fx / zc, "circles": 6,
                        "score": 0.9, "offset": u, "dist": max(50.0, yr - 47.5),
                    })
                else:
                    w_px = 55.0 * self.fx / zc
                    h_px = 95.0 * self.fy / zc
                    blocks_out.append({
                        "color": colors[idx - 1], "cx": cx, "cy": cy - h_px * 0.5,
                        "width": w_px, "height": h_px, "area": w_px * h_px,
                        "fill": 0.8, "offset": u, "bottom": cy,
                    })
            if self.kind == "material" and blocks_out:
                blocks_out.append({
                    "color": "green", "cx": 1200.0, "cy": 200.0, "width": 40.0,
                    "height": 55.0, "area": 2200.0, "fill": 0.7,
                    "offset": 0.875, "bottom": 227.5,
                })
            return {"w": 1280, "h": 720, "rings": rings_out, "blocks": blocks_out, "tags": []}

    orig_sleep = api.time.sleep
    orig_mono = api.time.monotonic
    sim_clk = [0.0]
    try:
        api.time.sleep = lambda dt: sim_clk.__setitem__(0, sim_clk[0] + dt)
        api.time.monotonic = lambda: sim_clk[0]
        scenarios = [
            ("闭环 C 区左偏 80mm", -80.0, -500.0, 0.0, "ring"),
            ("闭环 C 区右偏 120mm 斜对 #2", 120.0, -450.0, -15.0, "ring"),
            ("闭环 C 区开局缺 #1 找回收敛", -40.0, -420.0, 26.0, "ring"),
            ("闭环 C 区大偏角实拍姿态不死锁", -125.0, -315.0, 37.0, "ring"),
            ("闭环 B 区右偏 90mm 锁中不漂移", 90.0, -450.0, -12.0, "material"),
        ]
        for label, x0, y0, phi0, kind in scenarios:
            sim_clk[0] = 0.0
            sctl = Sim3DCtl(x0, y0, phi0, kind=kind)
            api.bind(sctl)
            if kind == "ring":
                sres = api.align_three(
                    "ring", near_mm=250.0, near=0.13, k_skew=0.7,
                    visible_all=True, timeout=30.0,
                )
            else:
                sres = api.align_three(
                    "material", colors=["green", "darkblue", "lightblue"],
                    near=0.62, speed=0.05, timeout=40.0,
                )
            ws = [h[4] for h in sctl.history if h[3] > 0.01]
            flips = sum(1 for i in range(1, len(ws)) if ws[i] * ws[i - 1] < -1e-4)
            end_x, end_phi = sctl.x, math.degrees(sctl.phi)
            check(
                label,
                bool(sres) and abs(end_x) <= 18.0 and abs(end_phi) <= 3.5 and flips <= 3,
                f"ok={bool(sres)} reason={sres.reason} x={end_x:+.1f}mm phi={end_phi:+.1f}deg flips={flips}",
            )

        # 8. C 区接缝专项回归：
        #    (a) 中环存在接缝固有 skew=+0.013、微倾 tilt=+0.017 但已居中到位，应直接判到位不打摆
        sim_clk[0] = 0.0
        ctl_seam = FakeCtl([
            {**ring(1, -0.50, radius=80.0, dist=225.0), "cy": 256.0},
            {**ring(2, +0.002, radius=80.0, dist=221.0), "cy": 244.0},
            {**ring(3, +0.476, radius=80.0, dist=223.0), "cy": 246.0},
        ])
        api.bind(ctl_seam)
        res_seam = api.align_three(
            "ring", near_mm=250.0, near=0.13, k_skew=0.7, visible_all=True, timeout=1.0
        )
        check(
            "C 区接缝固有小 skew(+0.013) 居中时应直接到位",
            bool(res_seam) and all(abs(w) < 1e-6 for _v, w in ctl_seam.calls),
            f"ok={bool(res_seam)} reason={res_seam.reason} calls={ctl_seam.calls[:4]}",
        )

        #    (b) 225~250mm 临界距离处 #2 被接缝吃掉只剩 #1/#3，绝不误触发 ±0.45 反打掉头
        sim_clk[0] = 0.0
        ctl_drop2 = FakeCtl([
            {**ring(1, -0.49, radius=76.0, dist=240.0), "cy": 250.0},
            {**ring(3, +0.48, radius=76.0, dist=240.0), "cy": 250.0},
        ])
        api.bind(ctl_drop2)
        res_drop2 = api.align_three(
            "ring", near_mm=250.0, near=0.13, k_skew=0.7, visible_all=True, timeout=1.0
        )
        check(
            "C 区临界距离丢 #2 只剩 #1/#3 不误触发反打倒车且到位",
            bool(res_drop2) and all(v >= -1e-6 and abs(w) < 1e-6 for v, w in ctl_drop2.calls),
            f"ok={bool(res_drop2)} reason={res_drop2.reason} calls={ctl_drop2.calls[:4]}",
        )

        #    (c) 满三环进入近距后偶发 1~2 帧只剩单环 #3(+0.47)，应停稳等帧而非立刻三点掉头
        class TransientDropCtl(FakeCtl):
            def __init__(self):
                super().__init__()
                self.n_snaps = 0
                self.full = [
                    {**ring(1, -0.49, radius=80.0, dist=235.0), "cy": 250.0},
                    {**ring(2, +0.00, radius=80.0, dist=235.0), "cy": 250.0},
                    {**ring(3, +0.49, radius=80.0, dist=235.0), "cy": 250.0},
                ]
            def snapshot(self) -> dict:
                self.n_snaps += 1
                # 第 1 次为 _frame_w()，第 2 次为首帧满三环，第 3~4 帧模拟点动模糊只剩 #3(+0.49)，第 5 帧起恢复三环
                rs = [self.full[2]] if self.n_snaps in (3, 4) else self.full
                return {"w": 1280, "h": 720, "rings": [dict(r) for r in rs], "blocks": [], "tags": []}
        sim_clk[0] = 0.0
        ctl_trans = TransientDropCtl()
        api.bind(ctl_trans)
        res_trans = api.align_three(
            "ring", near_mm=250.0, near=0.13, k_skew=0.7, visible_all=True, timeout=1.0
        )
        check(
            "近距满三环后短暂单帧丢成单边环应停稳等待而非反打倒车",
            bool(res_trans) and all(v >= -1e-6 and abs(w) < 1e-6 for v, w in ctl_trans.calls),
            f"ok={bool(res_trans)} reason={res_trans.reason} calls={ctl_trans.calls[:6]}",
        )

        #    (d) 3D 闭环模拟 C 区接缝（#2 固有右偏 +0.012 且 40% 帧丢 #2）仍稳定收敛
        class SeamSim3DCtl(Sim3DCtl):
            def __init__(self, x_mm: float, y_mm: float, phi_deg: float):
                super().__init__(x_mm, y_mm, phi_deg, kind="ring")
                self.step_no = 0
            def snapshot(self) -> dict:
                self.step_no += 1
                snap = super().snapshot()
                out = []
                for r in snap["rings"]:
                    if r["number"] == 2:
                        if self.step_no % 5 in (1, 3):
                            continue  # 模拟 40% 帧 #2 被接缝吞掉
                        r["offset"] += 0.012
                        r["cx"] += 0.012 * 640.0
                    out.append(r)
                snap["rings"] = out
                return snap
        sim_clk[0] = 0.0
        seam_ctl = SeamSim3DCtl(-75.0, -480.0, 8.0)
        api.bind(seam_ctl)
        seam_res = api.align_three(
            "ring", near_mm=250.0, near=0.13, k_skew=0.7, visible_all=True, timeout=30.0
        )
        check(
            "闭环 C 区接缝偏置 + 40% 丢中环仍稳定收敛",
            bool(seam_res) and abs(seam_ctl.x) <= 18.0 and abs(math.degrees(seam_ctl.phi)) <= 3.5,
            f"ok={bool(seam_res)} reason={seam_res.reason} x={seam_ctl.x:+.1f}mm phi={math.degrees(seam_ctl.phi):+.1f}deg retries={seam_res.retries}",
        )

        # 9. go_mm 直行航向保持（模拟右轮比左轮快 20%，直走 205mm 航向漂移应 < 1.5°）
        class AsymCtl:
            def __init__(self):
                self.el = 0.0
                self.er = 0.0
                self.dt = 0.02
            def running(self): return True
            def halt(self): pass
            def set_note(self, s): pass
            def enc(self): return (int(self.el), int(self.er))
            def yaw(self): return (0.0, 1e9)
            def go(self, v, w):
                vl = float(v) - float(w) * 0.237 * 0.5
                vr = float(v) + float(w) * 0.237 * 0.5
                # 右轮偏快 20%
                self.el += vl * self.dt * 7357.9
                self.er += vr * 1.20 * self.dt * 7357.9
        sim_clk[0] = 0.0
        actl = AsymCtl()
        api.bind(actl)
        enc0 = api.enc()
        api.go_mm(205.0, v=0.05)
        drift = abs(api.turned_deg(enc0))
        check("go_mm 右轮偏快 20% 仍保持直行(<1.5°)", drift < 1.5, f"drift={drift:.2f}deg")
    finally:
        api.time.sleep = orig_sleep
        api.time.monotonic = orig_mono

    print()
    if failures:
        print(f"失败 {len(failures)} 项：" + "、".join(failures))
        return 1
    print("全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

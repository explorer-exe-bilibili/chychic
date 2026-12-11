#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""QR 增强与物料去重的回归测试（不依赖相机）。"""
from __future__ import annotations
import sys
from pathlib import Path
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from vision.blocks import Block, BlockDetector, _dedupe_blocks, draw
from vision.qr import QRReader, parse_task

checks = []
def check(name, cond, detail=''):
    checks.append(bool(cond))
    print(('PASS' if cond else 'FAIL'), name, detail)

# 1) QR: 用户截图整页（摄像头画面里含手机二维码）
qr_path = Path('logs/ring_lab/user_qr.jpg')
if qr_path.is_file():
    img = cv2.imread(str(qr_path))
    reader = QRReader()
    text = reader.read(img)
    task = parse_task(text) if text else None
    check('QR 截图能解出 123+123', text == '123+123', f'text={text!r} variant={reader.last_variant}')
    check('QR 解析任务正确', task is not None and task.colors == ['green','darkblue','lightblue'] and task.rings == [3,2,1], str(task))
else:
    print('SKIP QR 截图不存在')

# 2) 合成三个色块：绿/浅蓝/深蓝各一个，应该正好 3 个
canvas = np.full((480, 640, 3), 255, np.uint8)
def hsv_bgr(h, s, v):
    return tuple(int(x) for x in cv2.cvtColor(np.uint8([[[h,s,v]]]), cv2.COLOR_HSV2BGR)[0,0])
for x, color in [(80, hsv_bgr(60,200,150)), (260, hsv_bgr(96,189,150)), (440, hsv_bgr(102,228,88))]:
    cv2.rectangle(canvas, (x,180), (x+60,280), color, -1)
det = BlockDetector(colors=('green','darkblue','lightblue'))
blocks = det.detect(canvas)
check('合成三色块数量=3', len(blocks)==3, f'{[(b.color,b.cx) for b in blocks]}')
colors = sorted(b.color for b in blocks)
check('合成三色块颜色正确', colors == ['darkblue','green','lightblue'], str(colors))

# 3) 重叠候选去重：同一物体的 darkblue/lightblue 两块只留一块
a = Block('darkblue', cx=200, cy=220, width=80, height=100, area=6000, fill=0.75)
b = Block('lightblue', cx=202, cy=222, width=60, height=80, area=3500, fill=0.72)
c = Block('green', cx=500, cy=220, width=80, height=100, area=6000, fill=0.75)
kept = _dedupe_blocks([a,b,c])
check('重叠候选只留一个', len(kept)==2, f'{[(x.color,x.cx) for x in kept]}')
check('重叠候选保留大框', any(x.color=='darkblue' and x.cx==200 for x in kept), str([(x.color,x.cx) for x in kept]))

# 4) 白线：空 blocks 画完不应有纯白中心竖线
blank = np.zeros((120, 160, 3), np.uint8)
out = draw(blank, [])
white = np.all(out == 255, axis=2)
check('draw 不再画白色中心线', int(white.sum()) == 0, f'white_px={int(white.sum())}')

# 5) 同一个蓝色物体：上半亮、下半暗，union 后应该只出一个框
canvas2 = np.full((480, 640, 3), 255, np.uint8)
cv2.rectangle(canvas2, (100, 100), (180, 260), hsv_bgr(102, 228, 88), -1)
cv2.rectangle(canvas2, (100, 100), (180, 170), hsv_bgr(96, 189, 150), -1)
blocks2 = BlockDetector(colors=('green','darkblue','lightblue')).detect(canvas2)
check('同一蓝色物料的亮/暗两半只出一个框', len(blocks2) == 1, f'{[(b.color,b.cx,b.cy) for b in blocks2]}')

# 6) V 故意反过来：深蓝更亮(V150)但 S 更高，浅蓝更暗(V90)但 S 更低；应按 S 分
canvas3 = np.full((480, 640, 3), 255, np.uint8)
cv2.rectangle(canvas3, (80, 160), (150, 300), hsv_bgr(102, 228, 150), -1)
cv2.rectangle(canvas3, (300, 160), (370, 300), hsv_bgr(96, 189, 90), -1)
blocks3 = BlockDetector(colors=('green','darkblue','lightblue')).detect(canvas3)
colors3 = sorted(b.color for b in blocks3)
check('V 反转时仍按 S 分深浅', colors3 == ['darkblue','lightblue'] and len(blocks3)==2, str([(b.color,b.cx) for b in blocks3]))

print()
if all(checks):
    print(f'全部通过（{len(checks)} 项）')
    raise SystemExit(0)
print(f'失败 {checks.count(False)}/{len(checks)} 项')
raise SystemExit(1)
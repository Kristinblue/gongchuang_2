#!/usr/bin/env python3
"""只看左下角夹爪区域的逐帧变化，测夹爪开合时延。

用法：python3 clawdiff.py 帧目录 index.csv 起 止 [左 上 宽 高]
默认 ROI 为 x=0,y=240,w=260,h=120（640x360 预览的左下角）。
"""
import csv
import datetime
import os
import sys

import cv2
import numpy as np

FRAMES, INDEX = sys.argv[1], sys.argv[2]
START = datetime.datetime.strptime('2026-11-30 ' + sys.argv[3], '%Y-%m-%d %H:%M:%S.%f').timestamp()
END = datetime.datetime.strptime('2026-11-30 ' + sys.argv[4], '%Y-%m-%d %H:%M:%S.%f').timestamp()
X, Y, W, H = (int(v) for v in sys.argv[5:9]) if len(sys.argv) > 8 else (0, 240, 260, 120)

rows = [r for r in csv.DictReader(open(INDEX)) if START <= float(r['wall_epoch']) <= END]
prev = None
for row in rows:
    img = cv2.imread(os.path.join(FRAMES, '%06d.jpg' % int(row['seq'])), cv2.IMREAD_GRAYSCALE)
    if img is None:
        continue
    roi = img[Y:Y + H, X:X + W]
    dif = 0.0 if prev is None else float(np.mean(cv2.absdiff(roi, prev)))
    prev = roi
    print(f'{row["wall_iso"]} {row["seq"]} {dif:6.2f}')

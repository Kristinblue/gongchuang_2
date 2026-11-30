#!/usr/bin/env python3
"""逐帧差分，看车什么时候在动。

用法：python3 motion.py 帧目录 index.csv 起 止 [下采样毫秒]
输出：每行 时间,与上一帧的平均绝对差,区间总位移(相对首帧的相位相关)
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
STEP = float(sys.argv[5]) if len(sys.argv) > 5 else 100.0

rows = [r for r in csv.DictReader(open(INDEX)) if START <= float(r['wall_epoch']) <= END]
prev = None
last_print = 0.0
for row in rows:
    img = cv2.imread(os.path.join(FRAMES, '%06d.jpg' % int(row['seq'])), cv2.IMREAD_GRAYSCALE)
    if img is None:
        continue
    roi = img[100:, :]  # 避开左上角的文字叠加
    if prev is not None:
        dif = float(np.mean(cv2.absdiff(roi, prev)))
    else:
        dif = 0.0
    prev = roi
    t = float(row['wall_epoch'])
    if t - last_print >= STEP / 1000.0:
        print(f'{row["wall_iso"]} {dif:6.2f}')
        last_print = t

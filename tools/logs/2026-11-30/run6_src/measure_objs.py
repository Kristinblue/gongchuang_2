#!/usr/bin/env python3
"""在录好的帧上按颜色量物块位置，观察车的位移。

用法：python3 measure_objs.py 帧目录 index.csv 起 止 [输出csv]
时间用 HH:MM:SS.mmm。每帧输出各颜色最大色块的底边 y2、宽度、面积。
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
OUT = sys.argv[5] if len(sys.argv) > 5 else ''

HSV = {
    'green': ((35, 70, 40), (90, 255, 255)),
    'blue': ((90, 60, 40), (135, 255, 255)),
    'orange': ((3, 110, 80), (25, 255, 255)),
}

rows = []
with open(INDEX) as fh:
    for row in csv.DictReader(fh):
        t = float(row['wall_epoch'])
        if START <= t <= END:
            rows.append(row)

out = open(OUT, 'w', newline='') if OUT else None
if out:
    out.write('wall_iso,seq,' + ','.join(f'{c}_y2,{c}_w,{c}_area' for c in HSV) + '\n')

for row in rows:
    img = cv2.imread(os.path.join(FRAMES, '%06d.jpg' % int(row['seq'])))
    if img is None:
        continue
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    vals = []
    for color, (lo, hi) in HSV.items():
        mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = max(contours, key=cv2.contourArea) if contours else None
        if best is not None and cv2.contourArea(best) > 300:
            x, y, w, h = cv2.boundingRect(best)
            vals += [y + h, w, int(cv2.contourArea(best))]
        else:
            vals += [-1, 0, 0]
    line = row['wall_iso'] + ',' + row['seq'] + ',' + ','.join(str(v) for v in vals)
    print(line)
    if out:
        out.write(line + '\n')
if out:
    out.close()

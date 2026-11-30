#!/usr/bin/env python3
"""按时刻抽查帧里的色块位置，判断车是否转动或前进。

用法：python3 snapshot.py 帧目录 index.csv HH:MM:SS.mmm [更多时刻...]
输出：每行 时刻,文件名,颜色,中心x,中心y,底边y,宽
"""
import csv
import datetime
import os
import sys

import cv2
import numpy as np

FRAMES, INDEX = sys.argv[1], sys.argv[2]
TIMES = [datetime.datetime.strptime('2026-11-30 ' + t, '%Y-%m-%d %H:%M:%S.%f').timestamp()
         for t in sys.argv[3:]]

RANGES = {
    'green': ((35, 70, 40), (90, 255, 255)),
    'blue': ((90, 60, 40), (135, 255, 255)),
    'orange': ((3, 110, 80), (25, 255, 255)),
}

rows = list(csv.DictReader(open(INDEX)))


def nearest(target):
    return min(rows, key=lambda r: abs(float(r['wall_epoch']) - target))


for target in TIMES:
    row = nearest(target)
    img = cv2.imread(os.path.join(FRAMES, '%06d.jpg' % int(row['seq'])))
    if img is None:
        print(f'{row["wall_iso"]},{row["seq"]},missing')
        continue
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    for name, (lo, hi) in RANGES.items():
        mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = max(cnts, key=cv2.contourArea) if cnts else None
        if best is None or cv2.contourArea(best) < 150:
            continue
        x, y, w, h = cv2.boundingRect(best)
        print(f'{row["wall_iso"]},{row["seq"]},{name},cx={x + w // 2},cy={y + h // 2},y2={y + h},w={w},area={int(cv2.contourArea(best))}')

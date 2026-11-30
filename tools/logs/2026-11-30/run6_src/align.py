#!/usr/bin/env python3
"""用相位相关估计两帧之间的整体平移，判断车有没有动、动了多少像素。

用法：python3 align.py 帧目录 index.csv 时刻1 时刻2
时刻格式 HH:MM:SS.mmm。
"""
import csv
import datetime
import os
import sys

import cv2
import numpy as np

FRAMES, INDEX = sys.argv[1], sys.argv[2]
TIMES = [datetime.datetime.strptime('2026-11-30 ' + t, '%Y-%m-%d %H:%M:%S.%f').timestamp()
         for t in sys.argv[3:5]]

rows = list(csv.DictReader(open(INDEX)))


def nearest(target):
    return min(rows, key=lambda r: abs(float(r['wall_epoch']) - target))


def load(row):
    img = cv2.imread(os.path.join(FRAMES, '%06d.jpg' % int(row['seq'])), cv2.IMREAD_GRAYSCALE)
    return np.float32(img)


a, b = nearest(TIMES[0]), nearest(TIMES[1])
fa, fb = load(a), load(b)
shift, response = cv2.phaseCorrelate(fa, fb)
print(f'A seq={a["seq"]} t={a["wall_iso"]}')
print(f'B seq={b["seq"]} t={b["wall_iso"]}')
print(f'dx={shift[0]:+.2f} dy={shift[1]:+.2f} response={response:.4f}')

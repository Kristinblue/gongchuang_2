#!/usr/bin/env python3
"""按修改时间筛帧，打印逐帧灰度差，用来看画面有没有动。

用法：python3 frameflow.py 帧目录 HH:MM:SS 秒数 [阈值]
"""
import datetime
import os
import sys

import cv2
import numpy as np

FRAMES = sys.argv[1]
start = datetime.datetime.combine(datetime.date.today(),
                                  datetime.datetime.strptime(sys.argv[2], '%H:%M:%S').time()).timestamp()
span = float(sys.argv[3])
threshold = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0

files = []
for name in os.listdir(FRAMES):
    path = os.path.join(FRAMES, name)
    m = os.path.getmtime(path)
    if start <= m <= start + span:
        files.append((m, path))
files.sort()

prev = None
for m, path in files:
    img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        continue
    img = cv2.resize(img, (160, 90))
    dif = 0.0 if prev is None else float(np.mean(cv2.absdiff(img, prev)))
    prev = img
    stamp = datetime.datetime.fromtimestamp(m).strftime('%H:%M:%S.%f')[:-3]
    print(f'{stamp} {os.path.basename(path)} {dif:5.2f} {"MOVE" if dif > threshold else ""}')

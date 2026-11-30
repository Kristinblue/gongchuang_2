#!/usr/bin/env python3
"""把 HTTP MJPEG 流按帧存成 jpg，并记录每帧的墙钟时间，便于和指令 CSV 对齐。

用法：python3 mjpeg_ts.py http://127.0.0.1:18080/video 输出目录
"""
import datetime
import os
import sys
import time
import urllib.request

URL = sys.argv[1]
OUT = sys.argv[2]
os.makedirs(OUT, exist_ok=True)
index = open(os.path.join(OUT, 'index.csv'), 'w', newline='', encoding='utf-8')
index.write('seq,wall_epoch,wall_iso,bytes\n')
stream = urllib.request.urlopen(URL, timeout=5)
buf = b''
seq = 0
last_flush = time.time()
while True:
    chunk = stream.read(65536)
    if not chunk:
        break
    buf += chunk
    while True:
        start = buf.find(b'\xff\xd8')
        end = buf.find(b'\xff\xd9', start + 2)
        if start < 0 or end < 0:
            buf = buf[-1:] if start < 0 else buf
            break
        frame = buf[start:end + 2]
        buf = buf[end + 2:]
        now = time.time()
        name = f'{seq:06d}.jpg'
        with open(os.path.join(OUT, name), 'wb') as fh:
            fh.write(frame)
        index.write(f'{seq},{now:.3f},{datetime.datetime.fromtimestamp(now).isoformat(timespec="milliseconds")},{len(frame)}\n')
        seq += 1
    if time.time() - last_flush > 1.0:
        index.flush()
        last_flush = time.time()
    if seq >= 30000:
        break
index.close()
print(f'MJPG_DONE {seq} frames')

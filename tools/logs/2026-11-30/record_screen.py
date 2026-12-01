"""全屏录屏（Pillow 抓屏 + OpenCV 编码），用于记录客户端实机测试。

用法::

    python tools/logs/2026-11-30/record_screen.py tools/logs/2026-11-30/run7_client.mp4

参数：输出文件、帧率（默认 10）、缩放（默认 0.5）、最长秒数（默认不限）。
Ctrl+C 结束并打印保存路径。
"""
import argparse
import time

import cv2
import numpy as np
from PIL import ImageGrab


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out')
    parser.add_argument('--fps', type=float, default=10.0)
    parser.add_argument('--scale', type=float, default=0.5)
    parser.add_argument('--seconds', type=float, default=0.0)
    args = parser.parse_args()

    first = ImageGrab.grab()
    width = int(first.width * args.scale) // 2 * 2
    height = int(first.height * args.scale) // 2 * 2
    writer = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (width, height))
    if not writer.isOpened():
        raise SystemExit('打不开输出文件 ' + args.out)
    print(f'[record] {args.out} {width}x{height} {args.fps:g}fps，Ctrl+C 结束', flush=True)

    frames, start, interval = 0, time.perf_counter(), 1.0 / args.fps
    try:
        while not args.seconds or time.perf_counter() - start < args.seconds:
            deadline = start + frames * interval
            now = time.perf_counter()
            if now < deadline:
                time.sleep(min(deadline - now, interval))
                continue
            shot = ImageGrab.grab()
            if shot.width != first.width or shot.height != first.height:
                continue
            img = np.array(shot)[:, :, ::-1]
            writer.write(cv2.resize(img, (width, height), interpolation=cv2.INTER_AREA))
            frames += 1
            if frames % 100 == 0:
                print(f'[record] {frames} 帧 {time.perf_counter() - start:.1f}s', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        writer.release()
        print(f'[record] 已保存 {args.out}，共 {frames} 帧，{time.perf_counter() - start:.1f}s', flush=True)


if __name__ == '__main__':
    main()

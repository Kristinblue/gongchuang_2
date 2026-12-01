"""在无头物理服务上量停车：巡航中发 STOP、以及定距直行结束时的停车。

用法（WSL 里，先跑 scripts/run_native.sh）：
    python3 stop_test.py [输出.json]

D 指令与 stm32_sim.py 一致：D v w，v 上限 0.3。
"""

import json
import math
import select
import socket
import sys
import time

PORT = ('127.0.0.1', 5050)


class Client:
    """和 pose_bridge 的 TCP 客户端：发 D，读位姿快照。"""

    def __init__(self, timeout=180):
        deadline = time.monotonic() + timeout
        while True:
            try:
                self.sock = socket.create_connection(PORT, timeout=2)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(1)
        self.sock.setblocking(False)
        self.buffer = bytearray()
        self.last = None

    def send(self, text):
        self.sock.sendall((text + '\n').encode())

    def pump(self, timeout=0.05):
        """读一帧最新快照。

        Args:
            timeout: 最多等多久，秒。

        Returns:
            (sim_ns, x, y)，没收到新帧时返回上一帧或 None。
        """
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            ready, _, _ = select.select([self.sock], [], [], left)
            if not ready:
                break
            data = self.sock.recv(65536)
            if not data:
                raise ConnectionError('pose_bridge 断开')
            self.buffer.extend(data)
        lines = self.buffer.split(b'\n')
        self.buffer = lines.pop()
        for raw in reversed(lines):
            try:
                snap = json.loads(raw)
            except ValueError:
                continue
            pose = snap.get('poses', {}).get('gc_chassis')
            if pose is None:
                continue
            self.last = (int(snap['sim_ns']), float(pose[0]), float(pose[1]))
            return self.last
        return self.last

    def close(self):
        self.sock.close()


def wait_client():
    client = Client()
    deadline = time.monotonic() + 120
    while client.pump(0.2) is None:
        if time.monotonic() > deadline:
            raise RuntimeError('没收到车体位姿')
    return client


def reset(client, settle=2.0):
    client.send('P')
    end = time.monotonic() + settle
    while time.monotonic() < end:
        client.pump(0.02)


def speed_of(samples, index, span=5):
    """用前后 span 个快照估计第 index 个样本处的速度，m/s。"""
    lo = max(0, index - span)
    hi = min(len(samples) - 1, index + span)
    if hi <= lo:
        return 0.0
    t = (samples[hi][0] - samples[lo][0]) / 1e9
    d = math.hypot(samples[hi][1] - samples[lo][1], samples[hi][2] - samples[lo][2])
    return d / t if t > 0 else 0.0


def record_until_still(client, samples, seconds=2.5, still_speed=0.01):
    """继续收样本，直到速度连续 0.2 s 低于阈值。"""
    end = time.monotonic() + seconds
    still_since = None
    while time.monotonic() < end:
        snap = client.pump(0.02)
        if snap is None:
            continue
        if not samples or snap[0] != samples[-1][0]:
            samples.append(snap)
        if len(samples) >= 10:
            if speed_of(samples, len(samples) - 1) < still_speed:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 0.2:
                    break
            else:
                still_since = None
    return samples


def analyze(name, samples, start):
    """算停车时间、停车距离、停后残余漂移。"""
    end = start
    for i in range(start + 1, len(samples)):
        if math.hypot(samples[i][1] - samples[i - 1][1], samples[i][2] - samples[i - 1][2]) > 0.0002:
            end = i
    distance = math.hypot(samples[end][1] - samples[start][1], samples[end][2] - samples[start][2])
    duration = (samples[end][0] - samples[start][0]) / 1e9
    tail = math.hypot(samples[-1][1] - samples[end][1], samples[-1][2] - samples[end][2])
    entry = {
        'name': name,
        'speed_at_stop_m_s': round(speed_of(samples, start, 8), 3),
        'stop_time_s': round(duration, 3),
        'stop_distance_m': round(distance, 4),
        'tail_drift_m': round(tail, 4),
        'samples_after_stop': len(samples) - start,
    }
    print(f"[StopTest] {name}: v={entry['speed_at_stop_m_s']} m/s  "
          f"停车 {entry['stop_time_s']} s / {entry['stop_distance_m'] * 100:.1f} cm  "
          f"停后漂移 {entry['tail_drift_m'] * 1000:.1f} mm", flush=True)
    return entry


def cruise_stop(client, name, target, hold):
    """加速到目标速度后发 STOP。"""
    reset(client)
    client.send(f'D {target:.3f} 0')
    samples = []
    end = time.monotonic() + hold
    while time.monotonic() < end:
        snap = client.pump(0.02)
        if snap is not None and (not samples or snap[0] != samples[-1][0]):
            samples.append(snap)
    client.send('D 0 0')
    start = len(samples)
    record_until_still(client, samples)
    return analyze(name, samples, start)


def straight_stop(client, distance=0.40, speed_limit=0.300):
    """按 stm32_sim.distance_speed 的 sqrt(.7*remaining) 曲线走一段再停。"""
    reset(client)
    snap = client.pump(0.2)
    x0, y0 = snap[1], snap[2]
    client.send(f'D {speed_limit:.3f} 0')
    samples = []
    end = time.monotonic() + 3.0
    next_send = time.monotonic()
    start = None
    while time.monotonic() < end:
        snap = client.pump(0.02)
        if snap is None:
            continue
        samples.append(snap)
        if start is not None:
            if time.monotonic() - sent > 2.0:
                break
            continue
        remaining = distance - math.hypot(snap[1] - x0, snap[2] - y0)
        if remaining <= 0.005:
            client.send('D 0 0')
            sent = time.monotonic()
            start = len(samples) - 1
            continue
        if time.monotonic() >= next_send:
            client.send(f'D {min(speed_limit, math.sqrt(0.7 * remaining)):.4f} 0')
            next_send += 0.1
    if start is None:
        client.send('D 0 0')
        start = len(samples) - 1
    return analyze(f'定距 {distance * 100:.0f}cm 结束停车', samples, start)


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else 'stop_result.json'
    client = wait_client()
    results = [
        cruise_stop(client, '0.3 m/s 急停', 0.300, 1.6),
        cruise_stop(client, '0.15 m/s 急停', 0.150, 1.4),
        straight_stop(client),
    ]
    client.send('D 0 0')
    client.close()
    with open(out_path, 'w', encoding='utf-8') as stream:
        json.dump({'results': results}, stream, ensure_ascii=False, indent=1)
    print(f'[StopTest] 写入 {out_path}', flush=True)


if __name__ == '__main__':
    main()

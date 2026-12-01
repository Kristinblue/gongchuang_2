# run7 抓取段逐帧分析

日期：2026-11-30 22:20 左右（派离线，只能用本地录像）
素材：`tools/logs/2026-11-30/run7_client.mp4`（10 fps，855 帧，85.5 秒）

## 怎么量的

客户端「原图」面板在录屏里的位置是 x 50..404、y 204..405（354×201），
对应相机 1280×720，缩放系数 0.2766；面板里没有叠加框，只有原始画面。
用绿色 HSV 阈值取最大连通域，逐帧算 `bottom_center`，再按比例换回相机像素。

```bash
python - <<'PY'
import cv2
import numpy as np

X0, X1, Y0, Y1 = 50, 404, 204, 405
SX, SY = (X1 - X0) / 1280, (Y1 - Y0) / 720
cap = cv2.VideoCapture('tools/logs/2026-11-30/run7_client.mp4')
fps = cap.get(cv2.CAP_PROP_FPS) or 10
i = 0
while True:
    ok, frame = cap.read()
    if not ok:
        break
    t = i / fps
    if 2 <= t <= 34 and abs(t * 2 - round(t * 2)) < 1e-6:
        panel = frame[Y0:Y1, X0:X1]
        hsv = cv2.cvtColor(panel, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (35, 80, 50), (90, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        order = sorted(range(1, n), key=lambda k: -stats[k, cv2.CC_STAT_AREA])
        if order and stats[order[0], cv2.CC_STAT_AREA] > 400:
            x, y, w, h, a = stats[order[0]]
            print(f'{t:5.1f} cx={(x+w/2)/SX:6.0f} by={(y+h)/SY:5.0f} w={w/SX:4.0f}')
    i += 1
PY
```

## 量出来的时间线

| 时刻 | 物块底边中心 | 块宽 | 说明 |
| --- | --- | --- | --- |
| 8.5 s | cx≈589, by≈580 | 391 | 已经在物块前，画面里块宽约 390 px |
| 9.0–30.0 s | cx≈579±5, by=580 | 391 | **21 秒完全静止**，只有 ±5 px 噪声 |
| 30.1 s | 画面突变（单帧 diff 30.2） | — | 相机从 55° 一下回到 30° |
| 30.5 s 之后 | 块变小变高（w≈221, by≈416） | 221 | 已回到搜寻视角 |

## 关键推断

1. **8.5–30.1 秒车没有动**，物块位置和大小都不变，不是"动得慢"，是纹丝不动。
2. **30.1 秒那一下是 25 秒抓取超时到期**：`Grabber.timer` 从 `start()` 开始计时，
   `timeout_ms=25000`，超时后 `retry()` 回搜寻，搜寻的 `_next_search()` 会把相机发回
   `search_camera_1=30`。画面正是单帧从 55° 跳到 30°，时间点也对得上（约 5 秒进 grab）。
   → **节点一直在跑，算法没死**。
3. **这 21 秒里 Grabber 处于 approach 阶段，每帧都在发指令**：
   - 实测 `dx = 579-640 = -61 px`，`y = 580 ≥ near_y = 575`；
   - 进近处阶段（`near_camera`）的条件是 `|dx| ≤ align 且 y ≥ goal`，其中
     `align = 2*align_px = 40`，`|dx|=61` 差 21 px 不满足；
   - 于是走 `abs(dx) > align` 分支：`can_advance = y < goal-35 = 540` 为假 →
     `move_straight(0)`，`move_turn(max(30, min(75, 61)) = -61)`。
   - 也就是**每个检测帧都发一次左转 61 像素误差**，车 21 秒没转。
4. 结论和 run8 一致：**指令在发，执行端不动**。这次还能多一条：算法按超时时间正常
   退回了搜寻，说明链路、节点、画面都活着。

## 能改进的地方（都是离线可改，上车再验证）

1. **approach 阶段别为了 21 px 在原地转车**
   `align` 现在固定 `2*align_px=40`，但 `near` 阶段用的是
   `max(40, min(.08*width≈102, 块宽/4≈98))`。本次 `|dx|=61`，如果 approach 也用
   near 的这个口径，会直接压到 67° 进近处阶段，用近处的死区加合爪复核去收，
   而不是在物块前做一次大角度原地转向。
2. **卡住自检**：连续 N 秒 TURN 误差没收敛（或 ANGLE 反馈不动 / 画面无位移）就
   记一条"下位机未执行"，并主动停车。现在只能干等 25 秒超时，而且报的是
   "抓取对准超时"，把真实原因盖掉了。
3. **把 note 发到客户端**：`MatchState` 只有 stage 和 phase，看不到节点"在等什么"。
   本次排查最大的缺口就在这里，加上 note（比如"目标未确认，停车等新帧"）后，
   以后看录屏就知道停在哪一步。
4. **靠近判据别只看固定像素**：现在是 `near_y=575`、`y_min=670`，实测停在 by=580、
   块高 490 px。可以补一条按块高（比如 `h ≥ .6*height` 视为够近）的判据，
   减少不同物块/俯角下固定像素目标的偏差。

注意：第 1 条会让"需要原地转车"的机会变少，但**修不了本次的"发了不执行"**，
那是下位机的事。

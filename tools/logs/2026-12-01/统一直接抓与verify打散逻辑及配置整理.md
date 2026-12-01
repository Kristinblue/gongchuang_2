# 统一直接抓与 verify 打散逻辑，并按阶段整理配置参数

日期：2026-12-01 19:55  
分支：`exp/getobj`

## 解决的问题

1. **搜寻时旁边可抓的橙块被蓝块通道误拦**
   - `trans.corridor_half_m` 原为 `0.06`（6 cm）加蓝块半径 `0.036`（总半宽 `9.6 cm`），导致前景蓝块旁边约 4.7 cm 远的橙块也被判成被挡，反复停车分析后又回 `search`。
   - 改为 `corridor_half_m: 0.025`，`go_to.py` 内 `radii` 收窄为 `{'orange': .025, 'green': .02, 'black': .02, 'blue': .02}`（总半宽 `4.5 cm`），仍拦截正后方被蓝块挡住的块，放过旁侧可抓目标。

2. **去掉 `near` / `near_camera` / `approach` 二次追踪分支，统一抓取流程**
   - 正常流程现在固定为一条主线：
     `search → track → forward → close → retreat → verify → grab_closed`
   - 去掉 `Grabber` 中历史遗留的 `camera / approach / near_camera / near / scatter_check / find_target / _motion_stuck / jaw_blocked / after_scatter / regripped` 等分支。

3. **`verify` 异常（空爪 / 多块 / 错块 / 只抓到一部分）统一走打散后回 `search`**
   - 只要 `verify` 复查不通过（包括空爪超时、多块/错块、边缘残框未对中），统一调用 `start_scatter()` 执行打散（安全区前闭爪侧拨，正常抓取开爪直推后退）。
   - 打散完成后直接返回 `'search'`，利用 `GoTo` 停稳搜寻逻辑在原地重选散开的目标重新抓；`scatter_count` 跨重抓保留，连续打散达到 `scatter_attempts`（3 次）后开爪后退 `retreat_search_cm`（22 cm）回 `search` 并清零计数；成功抓到（`grab_closed`）时同样清零 `scatter_count`。

4. **`robot.yaml` 按阶段顺序整理与命名统一**
   - 删除 `grab` 下 13 个冗余或二次追踪遗留参数（`camera_deg`、`camera_settle_ms`、`near_camera_deg`、`near_y`、`y_min`、`y_max`、`align_px`、`forward_px`、`aim_forward_cm`、`lost_frames`、`settle_ms`、`stuck_ms`、`scatter_drive_timeout_ms`）。
   - 按 `forward → close → retreat → verify → scatter → retreat_search → 通用超时` 顺序整理，并补全原写死在代码中的关键参数：

   | 新参数名 | 默认值 | 说明 / 原参数 |
   | --- | --- | --- |
   | `forward_cm` | `8` | `forward` 开爪直行距离（原 `aim_forward_cm`） |
   | `close_settle_ms` | `500` | `close` 合爪稳住 / `scatter` 开爪等待（原 `settle_ms`） |
   | `retreat_cm` | `7` | `retreat` 合爪拉退距离（原写死 `-7`） |
   | `verify_deg` | `72` | `verify` 低头俯角 |
   | `verify_settle_ms` | `700` | `verify` 低头稳定等待（原 `camera_settle_ms`） |
   | `verify_timeout_ms` | `1700` | `verify` 复查爪口超时（原写死 `1700`） |
   | `confirm_frames` | `3` | `verify` 连续确认帧数 |
   | `scatter_attempts` | `3` | 最大连续打散次数 |
   | `scatter_push_cm` | `17` | 正常打散开爪直推距离 |
   | `scatter_back_cm` | `16` | 打散后退距离 |
   | `scatter_sweep_deg` | `28` | 安全区前闭爪侧拨角度 |
   | `retreat_search_cm` | `22` | 打散用完/放弃回 `search` 的后退距离（原写死 `20/22`） |
   | `drive_timeout_ms` | `3000` | 定距直行到位回包超时（原 `scatter_drive_timeout_ms`） |
   | `timeout_ms` | `25000` | 单次抓取总超时 |

## 修改文件

- `src/robot_launch/config/robot.yaml`
- `src/robot_launch/launch/robot.launch.py`
- `src/action_pkg/action_pkg/grab/go_to.py`
- `src/action_pkg/action_pkg/grab/grabber.py`
- `src/action_pkg/action_pkg/nodes/task_node.py`
- `src/action_pkg/action_pkg/task_controller.py`
- `src/tests_pkg/tests_pkg/nodes/getobj_test_node.py`

## 关键命令记录

### 1. WSL 语法检查与编译

```bash
wsl -d Ubuntu-22.04 -- bash -lc "cd /mnt/d/my_project/gongchuang_ros2 && python3 -m py_compile src/action_pkg/action_pkg/grab/go_to.py src/action_pkg/action_pkg/grab/grabber.py src/action_pkg/action_pkg/nodes/task_node.py src/action_pkg/action_pkg/task_controller.py src/tests_pkg/tests_pkg/nodes/getobj_test_node.py src/robot_launch/launch/robot.launch.py && bash tools/build.sh"
# Summary: 7 packages finished [1min 10s]
```

### 2. 单元测试（搜寻 6 场景 + 统一抓取与通道 5 场景）

```bash
wsl -d Ubuntu-22.04 -- bash -lc "cd /mnt/d/my_project/gongchuang_ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash && python3 /mnt/c/Users/Kristin/.gemini/antigravity/brain/1db59428-019a-4e8a-8d66-93d3eb5fb68c/scratch/test_goto_search.py && python3 /mnt/c/Users/Kristin/.gemini/antigravity/brain/1db59428-019a-4e8a-8d66-93d3eb5fb68c/scratch/test_grabber_unified.py"
# ALL 6 GOTO SEARCH TESTS PASSED
# ALL 5 UNIFIED GRABBER & CORRIDOR TESTS PASSED
```

### 3. 提交推送并局域网同步香橙派

```powershell
git commit -m "统一直接抓和verify之后的逻辑，并修正配置参数" `
  -m "Co-Authored-By: Gemini <200291788+gemini-code-assist@users.noreply.github.com>"
git push origin exp/getobj

$env:GIT_SSH_COMMAND = "C:/Windows/System32/OpenSSH/ssh.exe -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=2"
git push ssh://pio/home/orangepi/my_ws/gongchuang_ros2 exp/getobj:refs/remotes/origin/exp/getobj
```

派上快进、编译与重启预览：

```bash
cd /home/orangepi/my_ws/gongchuang_ros2
git merge --ff-only origin/exp/getobj
bash tools/build.sh
bash tools/preview.sh start preview
```

---

## 补充调整（23:20 ~ 23:57，仅本地改好并验证，未提交推送）

1. **抓取前进与两种后退距离**（`robot.yaml` / `getobj_test_node.py` / `task_node.py`）：
   - `forward_cm`: `8` → `10`
   - `retreat_cm`: `7` → `5`
   - `retreat_search_cm`: `22` → `15`

2. **`verify` 复查极简化**（`grabber.py`、`robot.yaml`）：
   - 新增 `verify_min_y: 200`，`confirm_frames`: `3` → `5`；
   - 删掉贴边裁剪、`abs(x - x0)` 居中限制、相邻帧位移抖动检查和连续不间断限制；
   - `verify()` 只要爪口横向范围内且底边 `y2 >= verify_min_y` 的框**有且只有 1 块且颜色等于目标色**，在 `verify_timeout_ms` 内累计达到 5 帧（漏检不清零）即确认 `grab_closed`；多块/错块累计 5 帧或超时直接进打散。

3. **`track` 改为先算水平偏角转正，再 PID 走直线到位**（`go_to.py`）：
   - 新增 `_target_turn_deg()`：按标定水平焦距 `fx`（未标定回退 `focal_length`）由 `atan2(x - x0, fx)` 算水平偏角，不做单目测距；
   - 刚进 `track` 时若 `abs(deg) > 3`，先按 `x0` 平移锁定框并发送 `move_turn_angle(deg)` 转正，等 `turn_done`（最多 5 秒）后进入直行；若 `abs(deg) <= 3` 直接进入直行；
   - 直行阶段发 `move_straight(-dy)` 走 PID 直线（行进中顺带小幅 `move_turn` 纠偏），到位条件改为只需 `y_aligned`（`abs(dy) < dy_thres`）连续 `confirm_frames` 帧即进入 `grab` 定距直抓，不再因为原地小 `dx` 静摩擦卡死超时。

4. **本地 WSL 编译与自测**：
   - `colcon build --packages-select action_pkg tests_pkg robot_launch` 编译通过；
   - `test_goto_search.py`（8 场景）与 `test_grabber_unified.py`（5 场景）全部通过。

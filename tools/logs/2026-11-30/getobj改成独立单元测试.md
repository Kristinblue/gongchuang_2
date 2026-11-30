# getobj 改成独立的单元测试节点

日期：2026-11-30
分支：`exp/getobj`（未提交）
范围：只动 `src/tests_pkg/tests_pkg/nodes/getobj_test_node.py` 和这份 README，没碰派、没碰正式任务。

## 为什么改

原来的 `getobj_test_node` 是继承 `TaskNode` 的，等于把整套正式任务都带上了：
开局打散、红蓝方、安全区投放、3 分钟比赛计时、vision 超时 watchdog，
连搜寻阶段的 `move_turn_angle(360)` 也要靠下位机上报的角度（陀螺仪）才能往下走。
想单独调「搜寻→追踪→抓取」的顺序时，这些全都碍事。

改成不继承，自己写顺序；动作模块 `GoTo` / `Grabber` 还是复用 `action_pkg` 里那一份，
所以调好之后可以再统一回正式任务的 `Task`，不用重写。

## 现在的结构

```text
GetObjTest(Node)            ← 只负责顺序和话题，不继承 TaskNode
  ├─ GoTo      action_pkg 的搜寻/追踪（参数读 trans.*）
  ├─ Grabber   action_pkg 的抓取     （参数读 grab.*）
  └─ MyCMD     发 robot/command
```

去掉的东西：`distribute.*`、`delivery.*`、`team`、`MATCH_DURATION_MS` 计时、
`use_sim_clock`、安全区订阅（`Grabber._safety_ahead({})` 本来也就返回 False）。

保留的东西：

- 话题照旧：`match/state`（阶段，transient local）、`task/target`（锁定的目标）、
  `robot/state`、`robot/feedback`、`vision/objects`。
  客户端预览不用改，阶段名还是 `search` / `track` / `grab` / `grab_closed` /
  `waiting_start` / `waiting_ready`。
- 服务照旧：`getobj_test/start|stop|reset`。
- 参数名和层级照旧：`point.*`、`trans.*`（含 `trans.score.*`）、`grab.*`、`calibration.*`、
  `vision_timeout_s`。launch 的 `flatten()` 本来就是按这三个分组拼的，不用改 launch。
- 每帧的丢帧规则照旧：过期、来自未来、比上一张还旧的图都不处理。
- 抓取放弃后回搜寻时，仍然把放弃的目标底部中心放进 `go_to.skip_point`，
  跳过 12 秒，避免在同一块物块上反复试。

一个容易漏的点：`GoTo` 和 `Grabber` 的 `CameraModel` 都要 `calibration` 字典，
`Task` 里是把它同时塞进 `trans` 和 `grab` 的，这里也要一样：

```python
trans['calibration'] = grab['calibration'] = calibration
```

## 验证

语法和导入（WSL）：

```bash
python3 -m py_compile src/tests_pkg/tests_pkg/nodes/getobj_test_node.py
colcon build --base-paths src --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select tests_pkg
python3 -c 'from tests_pkg.nodes.getobj_test_node import GetObjTest'
```

然后写了个假数据节点（不接车、不接串口）联调：
它往 `robot/state` 发 `open=True`、`camera_deg` 跟着收到的 `robot/command` 里的
`CAMERA` 命令变，往 `vision/objects` 以 10 Hz 发一个橙色物块（底边正好在 `point.y0`），
再调用 `getobj_test/start`。结果：

```text
[sim] start -> True
[sim] stage=waiting_ready → waiting_start → search frames=0
[sim] t= 1.10s stage=track frames=7
[sim] t= 1.80s stage=grab frames=14
[sim] t= 3.30s stage=search frames=29     ← 假数据满足不了抓取阶段，放弃后回到搜寻
[sim] t= 4.00s stage=track frames=36
...
```

阶段按预期推进，放弃后回到搜寻也没有卡死。抓取阶段本身没有跑完整
（假串口不会回 `straight_done`，物块也不会真的动），那部分还是得靠
`simulate_uart:=true` 或上实车看。

跑起来的方式（WSL 本地，不涉及派）：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run tests_pkg getobj_test_node
```

注意：这次没有上派验证，也没有重编 Windows 客户端（菜单和 HTTP 那侧没改）。

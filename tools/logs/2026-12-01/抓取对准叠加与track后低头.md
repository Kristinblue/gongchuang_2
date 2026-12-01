# 抓取对准叠加 + track 后直接低头，并部署到派

日期：2026-12-01 10:20 ~ 11:05

## 这次做了什么

1. 抓取对准阶段把 `dx` / `dy` / 横向死区 / 纵向目标行写进 `MatchState`，
   客户端预览在画面上画两条竖线、一条横线和一行文字。
2. 按「先只做低头观察」的要求，`Grabber` 在追踪到位后不再走 approach，
   而是进一个新的 `aim` 阶段：停车、把相机压到 `grab.camera_deg`（55°）、
   等 `camera_settle_ms` 之后只算对准量给预览看，不前进、不超时、不放弃。
3. 编译通过后同步到派并重启成 `mode:=getobj`。

## 改了哪些文件

| 文件 | 改动 |
| --- | --- |
| `src/robot_interfaces/msg/MatchState.msg` | 新增 `dx` `dy` `dead_x` `goal_y` `aimed` 五个字段 |
| `src/action_pkg/action_pkg/grab/grabber.py` | `reset()` 清空对准量；新增 `fill_aim_state()`；新增 `aim` 阶段分支 |
| `src/action_pkg/action_pkg/nodes/task_node.py` | `publish_status` 在 `grab` 阶段调用 `fill_aim_state()` |
| `src/tests_pkg/tests_pkg/nodes/getobj_test_node.py` | 同上，测试节点也填对准量 |
| `src/desktop_server_pkg/src/desktop_server_node.cpp` | 缓存对准量，在 `encode_loop` 里画死区线、目标行和 dx/dy 文字 |

字段含义：

- `dx`：目标底边中心相对参考点 `point.x0` 的横向误差，正 = 目标在右。
- `dy`：底边相对当前阶段目标行的纵向误差，正 = 还没走到。
- `dead_x`：当前阶段横向死区像素，和 `Grabber` 判定用的一致。
- `goal_y`：当前阶段纵向目标行，`aim` 和 `near` 用 `grab.near_y`。
- `aimed`：这一帧是否已经进死区；进死区时叠加文字变绿。

`aim` 阶段里 `goal_y` 用 `near_y`（派上是 575），横向死区和 `approach` 一样取
`max(2*align_px, min(.08*width, 框宽/4))`，`aimed` 要求 `|dx| <= dead_x` 且 `dy >= 0`。

## 本地编译

```bash
cd /mnt/d/my_project/gongchuang_ros2
bash tools/build.sh
```

结果 `Summary: 6 packages finished [1min 25s]`，退出码 0。

## 同步到派

派上的工程目录不是 git 仓库，只有 `src` 和 `install`，`robot.yaml` 是独立的一份，
同步时排除。先打包再传：

```bash
cd /mnt/d/my_project/gongchuang_ros2
tar czf /tmp/gc_grab.tgz \
  src/action_pkg/action_pkg/grab/grabber.py \
  src/action_pkg/action_pkg/nodes/task_node.py \
  src/tests_pkg/tests_pkg/nodes/getobj_test_node.py \
  src/robot_interfaces/msg/MatchState.msg \
  src/desktop_server_pkg/src/desktop_server_node.cpp
scp /tmp/gc_grab.tgz pio:/tmp/gc_grab.tgz
```

派上先备份、再解包、再编译：

```bash
ssh pio
D=$HOME/.local/share/gongchuang_ros2_approach.GvA19w
tar czf $HOME/gongchuang-src-backup-20261201-105730.tgz -C $D \
  src/action_pkg/action_pkg/grab/grabber.py \
  src/action_pkg/action_pkg/nodes/task_node.py \
  src/tests_pkg/tests_pkg/nodes/getobj_test_node.py \
  src/robot_interfaces/msg/MatchState.msg \
  src/desktop_server_pkg/src/desktop_server_node.cpp
tar xzf /tmp/gc_grab.tgz -C $D
cd $D && bash tools/build.sh
```

结果 `Summary: 7 packages finished [2min 20s]`，退出码 0。

## 重启成 getobj 实车模式

`preview.sh start` 会先比较正在跑的单元描述，描述不同就自动 stop 再 `systemd-run`：

```bash
cd $D && bash tools/preview.sh start getobj
# Running as unit: gongchuang-preview.service
```

之前直接手敲 `systemd-run` 报过 `Unit gongchuang-preview.service already exists`，
用 `preview.sh` 走一遍就没问题——它先 `systemctl --user stop`，再让 systemd 重新建单元。

## 验证

```bash
systemctl --user is-active gongchuang-preview.service     # active
systemctl --user show gongchuang-preview.service -p Description --value
# Gongchuang getobj real
curl -s http://127.0.0.1:18080/status | head -c 400
# {"camera_source":"usb",...,"task":{"stage":"waiting_start","frames":0,"note":""},
#  "video_available":true,"test_node":"","serial":{"open":true,...}}
source /opt/ros/humble/setup.bash
source $D/install/local_setup.bash
ros2 interface show robot_interfaces/msg/MatchState
```

`ros2 interface show` 里能看到 `dx` `dy` `dead_x` `goal_y` `aimed` 五个新字段。

准星位置确认：派上 `robot.yaml` 里 `task_node.point.y0` 仍是 `640.0`
（第 124 行 `go_to.point.y0` 是追踪用的 `550.0`，两个别搞混）。

## 预期效果

客户端点启动后：搜寻 → 追踪（发误差那一段）→ 追踪到位后进 `grab`，
阶段名先显示 `aim`，车停下、相机压到 55°，画面上出现两条竖线（横向死区）、
一条横线（`near_y = 575`）和 `dx +..  dy +.. px  |  dead ..  goal y ..  |  aimed/approaching`。

`aim` 阶段不会超时，也不会跳去搜寻，可以一直看低头画面。
下一步是否要在 `aim` 里加一小段前进，等看完画面再定。

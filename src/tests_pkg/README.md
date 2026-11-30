# 单项测试

单项测试节点放在 `tests_pkg/nodes/`，目前有摄像头测试和靠近测试，靠近测试，对应原工程 `tests/single_tests/approach_test.py`。参数同样在 [robot.yaml](../robot_launch/config/robot.yaml)，按节点分组。

## 靠近

`approach_test_node` 对应原工程的单项靠近测试，每帧选指定颜色中底边中心离参考点最近的物块，输出左右和前后像素误差。看不见指定颜色的物块时补发一次停车，同一次丢失只发一条，重新看见目标后自动恢复逐帧输出。

在香橙派仓库根目录编译后运行。默认只输出误差，不接串口：

```bash
bash tools/build.sh
bash tools/run.sh approach color:=orange dx_thres:=20 dy_thres:=20 model:="$PWD/assets/models/train5.rknn"
```

`color` 可用 `orange`、`blue`、`green`、`black`。长期默认值可以改 `robot.yaml` 里的 `approach_test_node.ros__parameters.color`。测试已启动时，在加载 ROS 环境和工作区的终端运行 `ros2 param set /approach_test_node color green`，下一帧就会按新颜色选目标。

另开一个派上的终端查看输出：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 topic echo /approach_test/command
ros2 topic echo /approach_test/error
```

靠近预览默认在画面内画出原图像素误差 `(Δx, Δy)`，向零截断为整数显示。Δx 是物块框底边中点相对参考点的水平偏差，向右为正。Δy 是相对参考点的竖直偏差，向下为正。无目标时界面显示「未看到目标」，终端消息的 `target_visible` 为 `false`。`/approach_test/command` 里的前后指令会反转 Δy 的符号，发送值受协议的 `int16` 字段范围约束。

`dx_thres` 和 `dy_thres` 默认各为 20 px。`abs(Δx) < dx_thres` 时转向指令 `02` 的误差发 0。`abs(Δy) < dy_thres` 时前后指令 `01` 的误差发 0。两轴同时满足才显示已对齐，这时仍分别发送 `02, 0` 和 `01, 0`。等于阈值的轴继续发送误差。正式任务与靠近测试共用双轴死区。画面和 `/approach_test/error` 继续显示原始误差。

运行中可用 `ros2 param set /approach_test_node dx_thres 25` 和 `ros2 param set /approach_test_node dy_thres 15` 分别调整。实车模式用 `ROS_DOMAIN_ID=0`，模拟串口用 `ROS_DOMAIN_ID=27`。`ros2 param set` 只改当前运行的节点。调好后把值写到 `robot.yaml` 的 `task_node.ros__parameters.trans`。靠近测试、抓取测试和正式任务下次启动都会读取这两个值。参考点同样共用 `task_node.ros__parameters.point`，标准相机角度共用 `trans.search_camera_1`。可为单次靠近测试传 `dx_thres:=25 dy_thres:=15`。

`command: 2` 是转向误差，`command: 1` 是前后误差，`command: 7` 是按厘米直行，`command: 8` 表示停车。命令位常量定义在 [Command.msg](../robot_interfaces/msg/Command.msg)，节点里用 `Command.TURN`、`Command.STRAIGHT`、`Command.STOP`，不写字面量。候选框可查看 `/approach_test/target`。需要共用正式任务的配置时，用上述 launch 入口启动靠近测试。

需要实车动起来时，先关闭其他动作节点，再给上述启动命令加 `uart:=/dev/ttyS6`。这个模式只启动靠近测试，不启动完整任务。用 `ros2 service call /approach_test/start std_srvs/srv/Trigger '{}'` 开始，`/approach_test/stop` 停止。丢目标及断流时会发停车指令。

串口就绪时会自动发送标准搜寻俯角（默认 30°，相对于水平向下），收到舵机稳定后拍摄的新检测帧才可以启动底盘。需要改启动角度时，编辑 `robot.yaml` 中的 `task_node.ros__parameters.trans.search_camera_1`。模拟串口可查看同一条舵机指令，实车舵机由 `/dev/ttyS6` 控制。

仓库使用 `--symlink-install`。如果只改已有 Python 文件，且安装入口仍链接到源码，保存后重启节点即可。改 Python 里的参数默认值时，检查 `robot.yaml` 是否给同一参数设置了值。若改了消息定义、C++、包依赖或节点入口，在香橙派仓库根目录运行 `bash tools/build.sh` 再重启。只改 YAML 时，可直接传 `config:="$PWD/src/robot_launch/config/robot.yaml"` 并重启。

## 客户端靠近测试的串口模式

点「测试节点 → 运行靠近测试」，打开 `/dev/ttyS6` 并发送启动俯角。等到摄像头出图后，再点同一菜单里的「开始靠近」。点「停车」可停止底盘并继续观察画面。

也可以在客户端终端切换实车模式并启停靠近。

```bash
bash ~/.local/bin/gongchuang-preview start approach
bash ~/.local/bin/gongchuang-preview start-approach
bash ~/.local/bin/gongchuang-preview stop-approach
```

命令行启动模拟串口时，在 `tools/run.sh approach` 的参数末尾加 `simulate_uart:=true`。脚本会启动 STM32 模拟器，把生成的 `/dev/pts/N` 交给 `serial_node`。在香橙派加载工作区后，可以查看运动话题和打包出的帧。

```bash
ROS_DOMAIN_ID=27 ros2 topic echo /robot/command
ROS_DOMAIN_ID=27 ros2 topic echo /robot/serial_frames
```

开启模拟串口的靠近测试使用独立 ROS 域 27，避免测试消息进入正式任务的串口。

## 摄像头

`camera_test_node` 订阅 `/camera/image`，每秒在日志记录分辨率和实际收到的帧率。有图时客户端也会显示画面。使用客户端「测试节点」菜单启动，或在香橙派的仓库根目录运行：

```bash
bash tools/preview.sh start camera_test
journalctl _SYSTEMD_USER_UNIT=gongchuang-preview.service -f
```

## 图像采集

`DataCollector` 订阅 `/camera/image` 并保存原始画面。仓库根目录编译后，如果相机预览已运行，直接启动采集。需要单独启动相机时，在另一个终端加载 ROS 2 工作区并运行 `ros2 run vision_pkg camera_node`。

```bash
bash tools/build.sh
bash tools/run.sh data_collector
```

1. 保存路径预填 `assets/data`。直接按回车使用默认目录，也可在末尾追加 `/11_29_7` 或 `\11_29_7`，保存到 `assets/data/11_29_7`。
2. 输入文件名前缀。按回车使用 `frame`，输入 `rescue` 则生成 `rescue_0000.jpg`、`rescue_0001.jpg`。重用同一目录和前缀时从已有最大编号往后保存。
3. 输入 `start` 开始采集，`pause` 暂停，再输入 `start` 继续。`stop` 显示本次保存数量并返回路径输入。用 `quit` 或 Ctrl+C 退出。

默认每收到 10 张图保存 1 张。需要修改间隔时，在启动命令末尾加 `--ros-args -p interval:=5`。

## 串口动作测试

在客户端点「测试节点 → 运行串口测试」。客户端先停止预览服务，释放 `/dev/ttyS6`。右侧终端出现 `cmd>` 后直接输入命令。

也可以从香橙派的仓库根目录启动：

```bash
bash tools/run.sh serial
```

脚本会同时启动串口桥接和交互测试。出现 `cmd>` 后直接输入命令，可以连续测试：

```text
cmd> move_straight 0
cmd> move_straight 30
cmd> move_straight_dis 20
cmd> move_turn 10
cmd> move_turn_angle 30
cmd> grab 0
cmd> camera 20
cmd> stop
cmd> help
cmd> quit
```

测试命令和 `MyCMD` 方法同名。每条输入发布一次对应命令。`move_turn_angle` 直接发送相对转角，正值向右，负值向左。模拟串口也能查看它的发送帧。

`06` 预留给绝对角度校准，参数待定，串口节点暂不发送该指令。

默认由 `stm32_sim.py` 提供伪串口，`serial_node` 按普通串口读写。接好 STM32 并腾出 UART 后，用 `bash tools/run.sh serial /dev/ttyS6` 启动实车测试。

## 搜索追踪抓取测试（getobj_test_node）

`getobj_test_node` 继承自正式任务的 `TaskNode`，与正式任务共用 `GoTo`（含 `dx_thres` / `dy_thres` 双轴死区判定）和 `Grabber` 逻辑，脱离比赛开局打散与安全区投放流程，单独运行 `search → track → grab` 闭环，合爪复查成功（`grab_closed`）即停车；不要求设置 `team`，且默认 `trans.first=false`（绿/黑/橙物块均可抓取，需限制只抓绿块时传 `first:=true`）。

在香橙派仓库根目录编译并接串口运行：

```bash
bash tools/build.sh
bash tools/run.sh getobj model:="$PWD/assets/models/train5.rknn" uart:=/dev/ttyS6
```

无实车底盘时也可接伪串口测试：

```bash
bash tools/run.sh getobj model:="$PWD/assets/models/train5.onnx" simulate_uart:=true
```

启动与复位服务（也可由客户端「测试节点」菜单或 STM32 按键发 `00, 1` / `00, 2` 触发）：

```bash
ros2 service call /getobj_test/start std_srvs/srv/Trigger '{}'
ros2 service call /getobj_test/stop std_srvs/srv/Trigger '{}'
ros2 service call /getobj_test/reset std_srvs/srv/Trigger '{}'
```

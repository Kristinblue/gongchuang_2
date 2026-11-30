# 单项测试

单项测试节点放在 `tests_pkg/nodes/`，目前有摄像头测试和追踪测试，追踪测试对应原工程 `tests/single_tests/approach_test.py`。参数同样在 [robot.yaml](../robot_launch/config/robot.yaml)，按节点分组。

## 追踪（track_test_node）

`track_test_node` 对应原工程的单项追踪测试，每帧选指定颜色中底边中心离参考点最近的物块，输出左右和前后像素误差以及是否在死区内。

在香橙派仓库根目录编译后运行。默认只输出误差，不接串口：

```bash
bash tools/build.sh
bash tools/run.sh track color:=orange dx_thres:=20 dy_thres:=20 model:="$PWD/assets/models/train5.rknn"
```

`color` 可用 `orange`、`blue`、`green`、`black`。长期默认值可以改 `robot.yaml` 里的 `track_test_node.ros__parameters.color`。测试已启动时，在加载 ROS 环境和工作区的终端运行 `ros2 param set /track_test_node color green`，下一帧就会按新颜色选目标。

另开一个派上的终端查看输出：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 topic echo /track_test/error
```

追踪预览默认在画面内画出原图像素误差 `(Δx, Δy)`，向零截断为整数显示。Δx 是物块框底边中点相对参考点的水平偏差，向右为正。Δy 是相对参考点的竖直偏差，向下为正。无目标时界面显示「未看到目标」，终端消息的 `target_visible` 为 `false`。候选框可查看 `/track_test/target`。

`dx_thres` 和 `dy_thres` 默认各为 20 px。只有 `abs(Δx) < dx_thres` 且 `abs(Δy) < dy_thres` 时，画面才显示在死区内。画面和 `/track_test/error` 继续显示原始误差。 正式任务使用同一个死区判定，在标准相机角度下连续确认到位后进入抓取。

运行中可用 `ros2 param set /track_test_node dx_thres 25` 和 `ros2 param set /track_test_node dy_thres 15` 分别调整。实车模式用 `ROS_DOMAIN_ID=0`，模拟串口用 `ROS_DOMAIN_ID=27`。`ros2 param set` 只改当前运行的节点。调好后把值写到 `robot.yaml` 的 `task_node.ros__parameters.trans`。追踪测试和正式任务下次启动都会读取这两个值。参考点同样共用 `task_node.ros__parameters.point`，标准相机角度共用 `trans.search_camera_1`。可为单次追踪测试传 `dx_thres:=25 dy_thres:=15`。

给启动命令加 `uart:=/dev/ttyS6` 可自动设置标准搜寻俯角（默认 30°，相对于水平向下）。追踪测试收到舵机稳定后拍摄的新检测帧即开始测量。需要改启动角度时，编辑 `robot.yaml` 中的 `task_node.ros__parameters.trans.search_camera_1`。

仓库使用 `--symlink-install`。如果只改已有 Python 文件，且安装入口仍链接到源码，保存后重启节点即可。改 Python 里的参数默认值时，检查 `robot.yaml` 是否给同一参数设置了值。若改了消息定义、C++、包依赖或节点入口，在香橙派仓库根目录运行 `bash tools/build.sh` 再重启。只改 YAML 时，可直接传 `config:="$PWD/src/robot_launch/config/robot.yaml"` 并重启。

## 客户端追踪测试的串口模式

点「测试节点 → 运行追踪测试」，打开 `/dev/ttyS6` 并发送启动俯角。舵机稳定后，预览自动显示测量结果。

也可以在终端启动实车测量。

```bash
bash ~/.local/bin/gongchuang-preview start track
```

命令行启动模拟串口时，在 `tools/run.sh track` 的参数末尾加 `simulate_uart:=true`。脚本会启动 STM32 模拟器，把生成的 `/dev/pts/N` 交给 `serial_node`。在香橙派加载工作区后，可以查看舵机指令和打包出的帧。

```bash
ROS_DOMAIN_ID=27 ros2 topic echo /robot/command
ROS_DOMAIN_ID=27 ros2 topic echo /robot/serial_frames
```

开启模拟串口的追踪测试使用独立 ROS 域 27，避免测试消息进入正式任务的串口。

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

`getobj_test_node` 是独立的单元测试节点，**不继承** `TaskNode`：搜寻、追踪、抓取的先后顺序在这里自己写，动作部分仍直接复用 `action_pkg` 的 `GoTo`（含 `dx_thres` / `dy_thres` 双轴死区判定）和 `Grabber`，参数读 `robot.yaml` 的同名分组。没有开局打散、红蓝方、安全区投放和 3 分钟比赛计时，单独跑 `search → track → grab` 闭环，合爪复查成功（`grab_closed`）即停车；默认 `trans.first=false`（绿/黑/橙物块均可抓取，需限制只抓绿块时传 `first:=true`）。这套顺序调好之后再同步回正式任务的 `Task`。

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

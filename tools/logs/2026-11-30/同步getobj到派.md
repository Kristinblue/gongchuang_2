# 把 getobj 单元测试同步到香橙派

日期：2026-11-30 21:34 起

## 做了什么

- 派上部署目录：`/home/orangepi/.local/share/gongchuang_ros2_approach.GvA19w`
  （普通拷贝，不是 git 仓库，只能用 tar/scp 同步）
- 只连得通 `pio-relay`（`pio`、`pio-wired` 都超时）
- 先备份派上的 `src` 和 `tools`，再覆盖：
  - 本机打包 `src`（排除 `robot_launch/config/robot.yaml` 和 `__pycache__`）
  - 派上解包后用 `rsync` 覆盖，**保留板上的 `robot.yaml`**（板子是 `point.y0: 600`，仓库是 640）
  - 覆盖 `tools/preview.sh`、`tools/run.sh`、`tools/stm32_sim.py`
- 删掉改名的旧文件和旧构建产物，整仓增量重编

## 关键命令

备份（派上执行）：

```bash
D=/home/orangepi/.local/share/gongchuang_ros2_approach.GvA19w
B=~/gongchuang-deploy-backup-$(date +%Y%m%d-%H%M%S).tgz
tar czf $B -C $D src tools
```

本机打包、上传（Git Bash 的 tar 会把 `C:\` 当远程主机，要加 `--force-local`）：

```bash
tar --force-local -czf "$TEMP/gc_src.tgz" -C src \
  --exclude='robot_launch/config/robot.yaml' --exclude='__pycache__' .
scp "$TEMP/gc_src.tgz" pio-relay:/tmp/gc_src.tgz
```

派上先空跑对比，确认只会删两个改名文件：

```bash
rm -rf /tmp/gc_src_new && mkdir -p /tmp/gc_src_new
tar xzf /tmp/gc_src.tgz -C /tmp/gc_src_new
rsync -ain --delete --exclude "robot_launch/config/robot.yaml" \
  --exclude "__pycache__" /tmp/gc_src_new/ $D/src/
```

确认无误再真正同步（`--no-perms` 保留派上的文件权限）：

```bash
rsync -a --no-perms --no-owner --no-group --delete \
  --exclude "robot_launch/config/robot.yaml" --exclude "__pycache__" \
  /tmp/gc_src_new/ $D/src/
```

工具脚本：

```bash
scp tools/preview.sh tools/run.sh tools/stm32_sim.py pio-relay:/tmp/
ssh pio-relay 'cp /tmp/preview.sh /tmp/run.sh $D/tools/ &&
  cp /tmp/stm32_sim.py $D/tools/ && chmod 755 $D/tools/{preview.sh,run.sh,stm32_sim.py}'
```

清理与重编：

```bash
cd $D
bash tools/preview.sh stop
rm -rf build/robot_interfaces build/tests_pkg build/desktop_server_pkg \
       install/robot_interfaces install/tests_pkg install/desktop_server_pkg
bash tools/build.sh   # colcon build --base-paths src --symlink-install \
                      #   --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 为什么删 build/install

仓库用 `--symlink-install`，但消息定义（`ApproachError.msg` → `TrackError.msg`）和节点入口
（`approach_test_node` → `track_test_node`）变了，旧的 `build/`、`install/` 里还留着
旧名字的 .msg/.idl 和入口脚本，不清掉会编译冲突或 `ros2 pkg executables` 还列旧节点。

## 结果

编译：7 个包全部通过，2 分 31 秒。

```text
Finished <<< desktop_server_pkg [1min 37s]
Finished <<< robot_launch [0.27s]
Summary: 7 packages finished [2min 31s]
```

验证（派上执行）：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 pkg executables tests_pkg
ros2 interface show robot_interfaces/msg/TrackError
```

- `ros2 pkg executables tests_pkg` 列出 `track_test_node` 和 `getobj_test_node`，不再有 `approach_test_node`。
- `robot_interfaces/msg/TrackError` 能显示，`ApproachError` 已不存在。
- `bash tools/preview.sh start getobj` 启动后，`/match/state` 为 `waiting_start`
  （串口已打开、能收到新检测帧），说明新的 `getobj_test_node` 正常跑起来了。

## 录屏

这台电脑没有 ffmpeg，用 `record_screen.py`（Pillow 抓屏 + OpenCV 写 mp4）：

```powershell
python tools/logs/2026-11-30/record_screen.py tools/logs/2026-11-30/run7_client.mp4
```

Ctrl+C 结束并保存。默认 10 fps、半分辨率（1280×800），参数 `--fps`、`--scale`、`--seconds`。

## pio 直连失联

现象：客户端和本机 `ssh pio` 都 timeout，`pio-relay` 正常。

原因：派无线网卡 `wlP2p33s0` 的 DHCP 地址从 `192.168.137.207` 变成了
`192.168.137.247`，而 `~/.ssh/config` 里 `Host pio` 还写着旧地址。

排查：

```bash
ssh pio-relay 'ip -4 -o addr show | grep -v " lo "'
ssh -G pio | grep -i hostname
```

修复：把 `Host pio` 的 `HostName` 改成 `192.168.137.247`，再验证：

```bash
ssh pio 'hostname; ip -4 -o addr show wlP2p33s0'
```

以后换热点导致地址变化时，先用 `pio-relay` 查派的实际地址，再改 `Host pio`。



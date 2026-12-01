# 2026-12-01 资源释放修复（fix/resources）

## 背景

测试结束时（quit、Ctrl+C、客户端关 SSH、关闭客户端）会残留进程：
`serial_node` 一直占着 `/dev/ttyS6`，下次测试打不开串口；关闭客户端后香橙派上还留着预览服务和仿真进程。

## 改动

- `tools/run.sh`
  - 统一在脚本开头注册 `cleanup` 的 EXIT/INT/TERM/HUP trap，先清子进程再退出。
  - 串口测试节点改到后台运行（`wait` 被信号打断时才能立刻执行 trap），
    直接执行 `install/tests_pkg/lib/tests_pkg/serial_test_node`，避免 `ros2 run`
    多一层包装进程导致真正的节点变孤儿。
  - 后台命令的 stdin 显式 `<&0`，否则非交互 bash 会把 stdin 接到 `/dev/null`，
    `input()` 立刻 EOF，测试节点会直接退出。
- `src/communication_pkg/src/serial_node.cpp`
  - `main()` 里 `prctl(PR_SET_PDEATHSIG, SIGTERM)`（含 getppid 竞态复查），
    父进程被 HUP 等方式杀掉时本进程收到 SIGTERM 正常析构：发停车、关串口。
- `src/tests_pkg/tests_pkg/nodes/serial_test_node.py`
  - finally 里先 `node.stop()` 再销毁节点。
- `src/tests_pkg/tests_pkg/utils/runner.py`
  - 测试节点有 `close()` 就在收尾时调用。
- `src/tests_pkg/tests_pkg/nodes/getobj_test_node.py`
  - 新增 `close()`：结束测试时发停车。
- `src/action_pkg/action_pkg/nodes/task_node.py`
  - main 的 finally 里调 `node.task.close()`，关服务或 Ctrl+C 时先停车。
- `tools/laptop_server/main.cpp`
  - `closeEvent` 先 `stopRemotePreview()`：用一次短 ssh 执行
    `systemctl --user stop gongchuang-preview.service`，释放派上摄像头、串口和 HTTP 端口；
    下次连接 `/status` 失败会自动 `ensure-preview`。
- `tools/laptop_server/safety_tuning.cpp`
  - 析构时 `sim_task_` 还在跑就 kill；仿真 12 秒内没退出就强制 kill。

## 验证（香橙派 pio-relay）

```bash
colcon build --base-paths src --packages-select communication_pkg
```

| 场景 | 结果 |
| --- | --- |
| `printf 'quit\n' \| bash tools/run.sh serial` | 退出码 0，`serial_test_node`/`stm32_sim.py`/命名空间下的 `serial_node` 全部退出 |
| 输入 `move_stop`、乱命令、`quit` | 终端命令正常往返，提示正确 |
| `kill -HUP <run.sh pid>`（模拟关 SSH） | 退出码 129，上面三类进程全部清理 |
| pty 前台运行后 `kill -INT <run.sh pid>`（模拟 Ctrl+C） | 退出码 130，全部清理 |
| Windows 客户端编译 | 编译通过（dist 里的 exe 因客户端正在运行未能覆盖） |

## 说明

测试脚本里用 `ps -eo pid,args | grep "[s]erial_test_node"` 检查残留。
远程脚本后台运行时 bash 会让后台命令忽略 SIGINT，测 Ctrl+C 需要用 pty 让 run.sh 在前台。

## 客户端 exe 更新（12:56）

关闭运行中的客户端后重新编译并复制到 dist：

```powershell
cd tools/laptop_server
cmake --build build --parallel 2
Copy-Item build/GongchuangClient.exe dist/GongchuangClient.exe -Force
```

MinGW 和 Qt 的 bin 目录要先加到 PATH：
`D:/MySoftware/QT/Tools/mingw1310_64/bin`、`D:/MySoftware/QT/6.12.0/mingw_64/bin`。


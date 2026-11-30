# 新增抓取测试节点 getobj_test_node 并同步追踪死区

2026-11-30 16:08，分支 `exp/getobj`（基于 `origin/main` `902a46f`）。

## 改动说明

1. **同步 `origin/main` 追踪死区逻辑**
   - 保留 `origin/main` 中 `GoTo` 与 `approach_test_node` 共用的 `approach_dead_zone`（`dx_thres` / `dy_thres` 双轴死区与到位判定）。
2. **正式任务与抓取测试共用 `TaskNode` / `Task` 逻辑**
   - `Task.start(initial_state='distribute')` 支持指定初始状态，`Task.reset()` 同步清空跳过记录。
   - `TaskNode.__init__` 新增可选参数 `node_name`、`service_prefix`、`default_first`、`enable_delivery`，供测试节点直接继承复用参数加载、视觉校验、状态发布与看门狗逻辑。
   - `GetObjTest`（`src/tests_pkg/tests_pkg/nodes/getobj_test_node.py`）直接继承 `TaskNode`：脱离红蓝方 `team` 限制、开局打散与投放流程，默认 `trans.first=false`，从 `search` 启动并在 `grab_closed` 后停车。
3. **接入启动脚本与 Windows 客户端**
   - 在 `tests_pkg` 注册 `getobj_test_node` 入口，在 `robot.launch.py`、`tools/run.sh` 和 `tools/preview.sh` 中支持 `getobj` 模式及 `/getobj_test/{start,stop,reset}` 服务。
   - 在 `tools/laptop_server/main.cpp` 的「测试节点」菜单加入「运行抓取测试 · getobj_test_node」及「开始抓取 / 停止抓取 / 复位抓取」，并重新构建 `GongchuangClient.exe`。

## 关键命令

```bash
# 香橙派编译（首次新增节点入口需要）
bash tools/build.sh

# 命令行启动抓取测试（实车 / 模拟串口）
bash tools/run.sh getobj model:="$PWD/assets/models/train5.rknn" uart:=/dev/ttyS6
bash tools/run.sh getobj model:="$PWD/assets/models/train5.onnx" simulate_uart:=true

# 后台服务启停
bash tools/preview.sh start getobj
bash tools/preview.sh start-getobj
bash tools/preview.sh stop-getobj
bash tools/preview.sh reset-getobj
```

# 客户端多行命令和 sudo

2026-11-29 19:16（UTC+8）。

- Windows 客户端的普通 SSH 会话改用带 PTY 的 Bash。多行粘贴和 `Shift+Enter` 保留换行，按 `Enter` 后在同一个会话执行整段。命令运行时的 `Ctrl+C` 发到远端前台命令。
- 识别到 `sudo` 密码提示时显示隐藏输入对话框，输入不经过命令历史和日志。串口测试仍通过 `cmd>` 一行一条地输入。
- 用 `cmake --build tools/laptop_server/build --target GongchuangClient --parallel 2` 构建。Windows 客户端通过本地测试替身连接 WSL PTY，验证多行粘贴、heredoc、`export` 保留、模拟密码输入和取消、`cmd>` 以及帧解析。本次没有连接香橙派，也没有执行关机指令。
- 发布目录只保留 `tools/laptop_server/dist/GongchuangClient.exe`。旧版本移入 `tools/laptop_server/build/retired-client-executables-*`。

19:18。靠近测试和串口测试改为直接菜单项，均使用 `/dev/ttyS6`。电脑仿真仍由原有脚本启动。本地重新构建客户端并验证直接进入 `cmd>`，更新同一个发布文件。

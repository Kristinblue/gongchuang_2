# calibration3 相机内参标定

2026-11-29 09:17（UTC+8）

- 通过 `scp -pr pio-wired:/home/orangepi/my_ws/gongchuang_ros2/assets/data/calibration3 assets/data` 获取 277 张图。棋盘为 8×11 格，实测格长按用户提供的 15 mm，OpenCV 内角点设置为 `(10, 7)`。
- OpenCV 4.13 使用 `findChessboardCornersSB` 和 `cornerSubPix` 检测。217 张有完整角点，分辨率为 1280×720。按棋盘位置和姿态分散选样并剔除高残差视图，最终用 36 张拟合，另留 30 张验证。
- 拟合重投影 RMS 为 0.496 px，验证图误差中位数为 0.453 px，P90 为 0.925 px。标定参数写入 `assets/data/calibration3/camera_calibration.yaml`，已用 OpenCV 读回核对。

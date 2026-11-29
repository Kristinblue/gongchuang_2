---
date created: 2026-11-29 09:47
date modified: 2026-11-29 09:47
---
# 2026-11-29 工作记录：接入 calibration3 标定参数与效果验证

## 一、改动内容

1. **拉取远程最新相机模型提交 `4498ff5`**
   - 执行 `git pull --ff-only origin main`，同步了 `CameraModel` 内外参模型与 `delivery.py` 四点直接解算前长边逻辑。
2. **写入 `calibration3` 实测内参与畸变系数**
   - 根据 [camera_calibration.yaml](../../../assets/data/calibration3/camera_calibration.yaml)，更新 [robot.yaml](../../../src/robot_launch/config/robot.yaml) 中 `camera_node.ros__parameters.calibration` 的内参与畸变系数（保留全部注释及默认外参 `forward_m=0.122`、`right_m=0.0`、`height_m=0.149`、`pitch_offset_deg=0.0`）：
     - `calib_width: 1280`、`calib_height: 720`
     - `fx: 1228.020912`、`fy: 1231.092939`、`cx: 622.209153`、`cy: 394.240094`
     - `dist_coeffs: [0.12477208, 0.49799690, 0.01003487, -0.00566120, -1.28426421]`
   - 按实测内参换算，实车镜头等效视场角为 `HFOV ≈ 55.05°`、`VFOV ≈ 32.60°`（此前默认理想针孔模型假设为 `HFOV = 70.00°`、`f = 914.01 px`）。

## 二、验证命令与结果

### 1. 编译与现有单元测试
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select vision_pkg action_pkg robot_launch --symlink-install
source install/local_setup.bash
./tools/.venv/bin/python3 build/refactor-check/test_all.py
./build/track-zone-check/check
```
- `vision_pkg`、`action_pkg`、`robot_launch` 编译成功。
- `build/refactor-check/test_all.py`：`ALL REFACTOR UNIT TESTS PASSED`。
- `build/track-zone-check/check`：`PASS red/blue clipped floor, detached color excluded, navigation polygon unchanged`。

### 2. `calibration3` 实拍图与下游几何验证
- **配置加载一致性**：`CameraModel` 读入 `robot.yaml` 后 `calibrated=True, has_distortion=True`，内参矩阵与畸变系数和 OpenCV 标定 YAML 最大差分别为 `3.36e-07` 和 `2.54e-09`。
- **10 张 `calibration3` 实拍棋盘格（5 张标定集 + 5 张未参与标定图，`findChessboardCornersSB`）**：
  - 标定集 5 张：`solvePnP` 重投影 RMS 均值 `0.311 px`（最大 `0.384 px`）；棋盘格行共线直线度误差由去畸变前 `0.397 px` 降至 `0.298 px`。
  - 留出集 5 张：`solvePnP` 重投影 RMS 均值 `0.407 px`（最大 `0.660 px`）；行共线直线度误差由 `0.365 px` 降至 `0.224 px`。
- **下游模块精度对比（带真实畸变的合成投影测试）**：
  - `ground_points`（30° 俯角，0.4~1.2 m 地面点）：标定模型最大误差 `0.0000 mm`；旧 70° 理想模型最大误差 `2492.8 mm`（均值 `575.9 mm`）。
  - `project_row`（55°→67° 切换，`[0.22 m, 0.05 m]`）：标定模型预测误差 `0.000 px`；旧 70° 理想模型误差 `70.63 px`。
  - `BackgroundFilter.cutoff`：10° 时标定 `161.2 px` vs 旧模型 `182.8 px`；15° 时标定 `48.4 px` vs 旧模型 `99.1 px`。
  - `GoTo._unobstructed_candidates`：被遮挡目标剔除正确，返回 `[1, 3]`。
  - `delivery.zone_pose`（0.85 m 距离、18° 俯角、后围栏高 25 mm）：标定模型解算距离 `0.8500 m`（误差 `0.00 mm`）；旧 70° 模型因畸变与焦距失配返回 `None`。
- **实车与仿真参数隔离**：`robot.launch.py` 在 `source=usb` 时将 `fx=1228.021` 与畸变系数下发至 `perception_node` 与 `task_node`；在 `source=http` 或 `sim_distribute=true` 时自动回退为 `fx=0.0`、零畸变。

### 3. Gazebo 仿真回归
```powershell
D:\MySoftware\miniconda3\envs\yolov8\python.exe build/search-v1-verify/run_sim_test.py build/search-v1-verify/calib3_check
```
- `sim_distribute=true` 正常启动（1280×720 HTTP 流），共观测运行约 878 s 墙上时间（处理 4848 帧、95 次状态切换，完整经过开局打散及 8 轮 `search → track → grab → verify → scatter`），`stream.log` 无任何 `Traceback/ERROR/Exception`；因到达等待时限前尚未触发 `delivery` 即手动停止仿真进程，验证了新增 `calibration` 配置未破坏仿真链路。

## 三、实车使用提醒
- 当前 `robot.yaml` 仅更新了**相机内参与畸变系数**；车载安装外参（`forward_m`、`right_m`、`height_m`）及舵机零点修正 `pitch_offset_deg` 仍为默认值，实车联调时可用 `tools/calibrate_camera.py` 补测。
- 实车镜头实际垂直视场角约 `32.60°`（比原假设 `70°` 镜头更窄）：在仿真测试中按 `18°` 俯角可完整看全 `0.85 m` 处安全区，而 `25°` 俯角下远端容易超出图像顶部（`y < 0`），实车测试安全区投放时建议留意 `delivery.camera_deg`（当前 `25°`）。

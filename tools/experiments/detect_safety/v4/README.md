## 这个版本干什么的

在 v3 的基础上对接当前实车与仿真正在使用的 v4 主线算法：

1. **去掉二次克隆全图扫描**：实车和仿真中只关注画面里面积最大的主安全区，移除 `safety_detector_node` 中涂黑第一个安全区再克隆全图扫描另一方安全区的冗余步骤，直接把安全区检测单帧耗时降低约一半。
2. **去掉 `approxPolyN` 和平面 PnP，改用标定去畸变 + 原图四点地面解算**：
   - 使用 [`CameraModel.undistort_pixels()`](../../../../src/vision_pkg/modules/my_filter/bg_filter.py) 读取 `robot.yaml` 实车标定内参和畸变系数对多边形顶点去畸变（仿真保持无畸变理想针孔模型）。
   - 使用 [`fit_quad_pixels()`](../../../../src/action_pkg/action_pkg/delivery.py)（兼容香橙派 OpenCV 4.5+）将去畸变后的凸包简化为 4 个原始角点，避免角点出画。
   - 使用 [`zone_pose()`](../../../../src/action_pkg/action_pkg/delivery.py) 将 4 个角点反投到地面，按安全区几何尺寸（660×360 mm）筛选出面向车体的前长边，直接算出前长边中心、距离和目标朝向。

## 离线样图验证

使用 `tools/experiments/detect_safety/assets/` 下全部 72 张实拍和仿真样图运行对比（从仓库根目录执行）：

```powershell
python -m tools.experiments.detect_safety.v4.verify_v4
```

### 实测统计结果

| 指标 | 结果 |
| --- | --- |
| 样图总数 | 72 |
| `detected` | 72 |
| `full` | 12 |
| `ok` | 9 |
| `fit_quad_pixels` 成功（无角点出画） | 12 / 12 (`outside=0`) |
| 单次主轮廓检测平均耗时 | 8.19 ms |
| 含二次全图扫描平均耗时 | 15.30 ms |
| 去掉二次扫描提速 | **46.5%** |

> [!NOTE]
> 这批历史静态样图采集于早期 10 月相机安装高度/俯角配置（并非当前 `robot.yaml` 中的 `height_m=0.149`、`delivery.camera_deg=25`），按现行 660×360 mm 安全区地面尺度反投后边长在 0.15~0.45 m 之间，`zone_pose()` 的物理尺寸保护会将其过滤并返回 `None`（`0/12`）；现行端到端场景表现见下方仿真验证。

## 端到端仿真验证

移除 `safety_detector_node.cpp` 中克隆整帧二次扫描另一方安全区的代码后，在 WSL 编译 `vision_pkg` 并接入 Godot + Gazebo 仿真（`tools/sim/stream.py` + `tools/sim/run_sim.sh --desktop red`）验证：

- `vision_pkg` 编译通过（Release 模式，退出码 `0`）。
- 仿真节点全链路稳定运行 1229 帧（`init_dis` → `search` → `track` → `grab`），无配对超时或节点崩溃。
- 实测话题频率：`/camera/image` **14.50 Hz**，`/vision/detections` 与 `/vision/objects` **7.15 Hz**（100% 同帧配对），`/vision/safety_detection` 与 `/vision/safety_regions_raw` **6.95 Hz**。
- `safety_detector_node` 单核 CPU 占用 **11.7%**（RSS ~84–86 MiB）。

![v4 安全区主轮廓与四点拟合结果](v4_summary.jpg)

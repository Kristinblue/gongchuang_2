#!/usr/bin/env python3
"""相机内外参标定工具：棋盘格内参标定 + 地面棋盘格外参与舵机俯角零点标定。"""

import argparse
import math
import re
from pathlib import Path

import cv2
import numpy as np


class CameraCalibrator:
    """使用棋盘格图像标定相机内参矩阵、畸变系数及车载安装外参。"""

    IMAGE_SUFFIXES = {'.jpg', '.jpeg', '.png', '.bmp'}

    def __init__(self, cols: int, rows: int, square_mm: float):
        """初始化棋盘格内角点规格。

        Args:
            cols: 棋盘格横向内角点数量（列数）。
            rows: 棋盘格纵向内角点数量（行数）。
            square_mm: 单个方格边长（毫米）。
        """
        if cols < 3 or rows < 3 or square_mm <= 0.0:
            raise ValueError('[CameraCalibrator] 棋盘格内角点数须 >= 3 且方格边长须 > 0')
        self.cols = int(cols)
        self.rows = int(rows)
        self.square_m = float(square_mm) / 1000.0
        self.criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)

    def _read_image(self, path: Path) -> np.ndarray | None:
        data = np.fromfile(path, dtype=np.uint8)
        return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None

    def _find_corners(self, gray: np.ndarray) -> np.ndarray | None:
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
        found, corners = cv2.findChessboardCorners(gray, (self.cols, self.rows), flags)
        if not found and hasattr(cv2, 'findChessboardCornersSB'):
            found, corners = cv2.findChessboardCornersSB(gray, (self.cols, self.rows), 0)
            if found:
                return corners.reshape(-1, 2).astype(np.float32)
        if not found:
            return None
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), self.criteria)
        return refined.reshape(-1, 2).astype(np.float32)

    def calibrate_intrinsics(self, image_dir: Path, preview_dir: Path | None = None) -> dict:
        """遍历目录中的棋盘格图片，解算内参矩阵与畸变系数。

        Args:
            image_dir: 存放棋盘格标定图的目录。
            preview_dir: 可选输出角点与去畸变预览图的目录。

        Returns:
            包含 fx/fy/cx/cy/dist_coeffs/rms_px 等字段的字典。
        """
        paths = [
            p for p in sorted(image_dir.iterdir())
            if p.is_file() and p.suffix.lower() in self.IMAGE_SUFFIXES and not p.name.startswith('_')
        ]
        if not paths:
            raise FileNotFoundError(f'[CameraCalibrator] 目录中未找到图片: {image_dir}')

        grid = np.zeros((self.rows * self.cols, 3), dtype=np.float32)
        grid[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square_m

        obj_points, img_points, used_paths = [], [], []
        image_size = None
        if preview_dir is not None:
            preview_dir.mkdir(parents=True, exist_ok=True)

        for path in paths:
            image = self._read_image(path)
            if image is None:
                continue
            h, w = image.shape[:2]
            if image_size is None:
                image_size = (w, h)
            elif image_size != (w, h):
                print(f'[CameraCalibrator] 跳过尺寸不一致图片 {path.name}: {(w, h)} != {image_size}')
                continue
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            corners = self._find_corners(gray)
            if corners is None:
                print(f'[CameraCalibrator] 未检出完整角点，跳过: {path.name}')
                continue
            obj_points.append(grid)
            img_points.append(corners.reshape(-1, 1, 2))
            used_paths.append(path)
            if preview_dir is not None:
                drawn = image.copy()
                cv2.drawChessboardCorners(drawn, (self.cols, self.rows), corners.reshape(-1, 1, 2), True)
                cv2.imencode('.jpg', drawn)[1].tofile(preview_dir / f'corners_{path.stem}.jpg')

        if len(img_points) < 3 or image_size is None:
            raise RuntimeError(f'[CameraCalibrator] 有效棋盘格图片不足（仅 {len(img_points)} 张，建议 >= 10 张）')

        rms, camera_matrix, dist_coeffs, _, _ = cv2.calibrateCamera(
            obj_points, img_points, image_size, None, None
        )
        dist_flat = dist_coeffs.ravel().tolist()
        dist_5 = (dist_flat + [0.0] * 5)[:5]

        if preview_dir is not None and used_paths:
            sample = self._read_image(used_paths[0])
            if sample is not None:
                undistorted = cv2.undistort(sample, camera_matrix, dist_coeffs)
                side_by_side = np.hstack([sample, undistorted])
                cv2.imencode('.jpg', side_by_side)[1].tofile(preview_dir / 'undistort_compare.jpg')

        print(
            f'[CameraCalibrator] 内参标定完成：有效图片 {len(img_points)}/{len(paths)} 张，'
            f'分辨率 {image_size[0]}x{image_size[1]}，重投影 RMS = {rms:.3f} px'
        )
        return {
            'calib_width': image_size[0],
            'calib_height': image_size[1],
            'fx': float(camera_matrix[0, 0]),
            'fy': float(camera_matrix[1, 1]),
            'cx': float(camera_matrix[0, 2]),
            'cy': float(camera_matrix[1, 2]),
            'dist_coeffs': [round(float(v), 6) for v in dist_5],
            'rms_px': float(rms),
        }

    def calibrate_extrinsics_from_ground_board(
        self,
        image_path: Path,
        intrinsics: dict,
        servo_deg: float,
        ground_dist_cm: float,
        ground_right_cm: float = 0.0,
    ) -> dict:
        """用平铺在车前地面的棋盘格照片解算相机安装位置与舵机俯角零点偏差。

        放置约定：棋盘格平贴车前地面（Z=0），cols 方向横向平行于驱动轮轴，
        最近一排内角点距驱动轮轴中心前向距离为 ground_dist_cm，棋盘横向中点右偏 ground_right_cm。

        Args:
            image_path: 车前地面棋盘格照片路径。
            intrinsics: calibrate_intrinsics 返回的内参字典。
            servo_deg: 拍摄该照片时下发的相机俯角指令（度，向下为正）。
            ground_dist_cm: 最近一排内角点到驱动轮轴中点的前向水平距离（厘米）。
            ground_right_cm: 棋盘格横向中心相对车体中线的右向偏移（厘米，居中为 0）。

        Returns:
            包含 forward_m / right_m / height_m / pitch_offset_deg / yaw_deg 的字典。
        """
        image = self._read_image(image_path)
        if image is None:
            raise FileNotFoundError(f'[CameraCalibrator] 无法读取外参标定图: {image_path}')
        h, w = image.shape[:2]
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners = self._find_corners(gray)
        if corners is None:
            raise RuntimeError(f'[CameraCalibrator] 外参标定图未检出完整棋盘格内角点: {image_path}')

        # 统一角点网格方向：第 0 行靠近车体（像素 y 更大），第 0 列在画面左侧（像素 x 更小）。
        grid_px = corners.reshape(self.rows, self.cols, 2)
        if grid_px[0, :, 1].mean() < grid_px[-1, :, 1].mean():
            grid_px = grid_px[::-1, :, :]
        if grid_px[:, 0, 0].mean() > grid_px[:, -1, 0].mean():
            grid_px = grid_px[:, ::-1, :]
        ordered_px = grid_px.reshape(-1, 2).astype(np.float64)

        dist_m = float(ground_dist_cm) / 100.0
        right_0 = float(ground_right_cm) / 100.0
        obj_body = np.zeros((self.rows * self.cols, 3), dtype=np.float64)
        for r in range(self.rows):
            for c in range(self.cols):
                idx = r * self.cols + c
                obj_body[idx, 0] = dist_m + r * self.square_m
                obj_body[idx, 1] = right_0 + (c - 0.5 * (self.cols - 1)) * self.square_m
                obj_body[idx, 2] = 0.0

        sx = w / float(intrinsics['calib_width'])
        sy = h / float(intrinsics['calib_height'])
        k_mat = np.array([
            [intrinsics['fx'] * sx, 0.0, intrinsics['cx'] * sx],
            [0.0, intrinsics['fy'] * sy, intrinsics['cy'] * sy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        dist = np.asarray(intrinsics['dist_coeffs'], dtype=np.float64)

        ok, rvec, tvec = cv2.solvePnP(obj_body, ordered_px, k_mat, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise RuntimeError('[CameraCalibrator] 外参 solvePnP 求解失败')
        rot, _ = cv2.Rodrigues(rvec)
        cam_pos = (-rot.T @ tvec).ravel()
        # (前X, 右Y, 下Z) 构成右手系：地面为 Z=0，相机在地面上方故 Z_down < 0，离地高度为 -cam_pos[2]。
        height_m = -float(cam_pos[2])
        optical_axis = rot[2, :]
        actual_pitch_deg = math.degrees(math.atan2(optical_axis[2], math.hypot(optical_axis[0], optical_axis[1])))
        yaw_deg = math.degrees(math.atan2(optical_axis[1], optical_axis[0]))
        pitch_offset_deg = actual_pitch_deg - float(servo_deg)

        print(
            f'[CameraCalibrator] 外参解算完成：光心 (前={cam_pos[0]:.4f} m, 右={cam_pos[1]:.4f} m, 高={height_m:.4f} m)，'
            f'实测俯角={actual_pitch_deg:.2f}°（指令={servo_deg:.1f}°，零点修正={pitch_offset_deg:+.2f}°），偏航={yaw_deg:+.2f}°'
        )
        return {
            'forward_m': round(float(cam_pos[0]), 4),
            'right_m': round(float(cam_pos[1]), 4),
            'height_m': round(height_m, 4),
            'pitch_offset_deg': round(float(pitch_offset_deg), 3),
            'yaw_deg': round(float(yaw_deg), 3),
        }

    @staticmethod
    def format_yaml_block(calib: dict) -> str:
        """格式化可直接粘贴到 robot.yaml 的 calibration 配置块。"""
        dist_str = ', '.join(f'{v:.6f}' for v in calib['dist_coeffs'])
        return (
            '    calibration:\n'
            f"      calib_width: {int(calib['calib_width'])}\n"
            f"      calib_height: {int(calib['calib_height'])}\n"
            f"      fx: {calib['fx']:.4f}\n"
            f"      fy: {calib['fy']:.4f}\n"
            f"      cx: {calib['cx']:.4f}\n"
            f"      cy: {calib['cy']:.4f}\n"
            f'      dist_coeffs: [{dist_str}]\n'
            f"      forward_m: {calib.get('forward_m', 0.122):.4f}\n"
            f"      right_m: {calib.get('right_m', 0.0):.4f}\n"
            f"      height_m: {calib.get('height_m', 0.149):.4f}\n"
            f"      pitch_offset_deg: {calib.get('pitch_offset_deg', 0.0):.3f}"
        )

    @staticmethod
    def update_robot_yaml(config_path: Path, calib: dict) -> None:
        """只原地替换 robot.yaml 中 calibration 下的数值，完整保留文件内全部原有注释。"""
        text = config_path.read_text(encoding='utf-8')
        dist_str = '[' + ', '.join(f'{v:.6f}' for v in calib['dist_coeffs']) + ']'
        updates = {
            'calib_width': str(int(calib['calib_width'])),
            'calib_height': str(int(calib['calib_height'])),
            'fx': f"{calib['fx']:.4f}",
            'fy': f"{calib['fy']:.4f}",
            'cx': f"{calib['cx']:.4f}",
            'cy': f"{calib['cy']:.4f}",
            'dist_coeffs': dist_str,
        }
        for optional_key, fmt in (
            ('forward_m', '{:.4f}'),
            ('right_m', '{:.4f}'),
            ('height_m', '{:.4f}'),
            ('pitch_offset_deg', '{:.3f}'),
        ):
            if optional_key in calib:
                updates[optional_key] = fmt.format(calib[optional_key])

        for key, val in updates.items():
            pattern = rf'^(\s*{re.escape(key)}:\s*)([^#\n]+?)(\s*(?:#.*)?)$'
            text, count = re.subn(pattern, rf'\g<1>{val}\g<3>', text, count=1, flags=re.MULTILINE)
            if count == 0:
                raise RuntimeError(f'[CameraCalibrator] 在 {config_path} 中未找到字段 {key}')
        config_path.write_text(text, encoding='utf-8')
        print(f'[CameraCalibrator] 已写入标定参数（保留全部注释）: {config_path}')


def parse_pattern(spec: str) -> tuple[int, int]:
    """解析形如 9x6 或 9,6 的棋盘格内角点尺寸字符串。"""
    parts = spec.lower().replace('×', 'x').replace(',', 'x').split('x')
    if len(parts) != 2:
        raise argparse.ArgumentTypeError('棋盘格规格请写为 列x行，例如 9x6')
    return int(parts[0]), int(parts[1])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', type=Path, help='存放棋盘格内参标定图的文件夹路径')
    parser.add_argument('--pattern', type=parse_pattern, required=True, help='棋盘格内角点 列x行，例如 9x6')
    parser.add_argument('--square-mm', type=float, required=True, help='单个棋盘格方格边长（毫米），例如 25')
    parser.add_argument('--preview-dir', type=Path, default=None, help='可选保存角点检测与去畸变对比图的目录')
    parser.add_argument('--extrinsic-image', type=Path, default=None, help='可选平铺在车前地面的棋盘格照片路径')
    parser.add_argument('--servo-deg', type=float, default=30.0, help='拍摄地面外参图时的相机俯角指令（度）')
    parser.add_argument('--ground-dist-cm', type=float, default=None, help='最近一排内角点距驱动轮轴中心的前向距离（厘米）')
    parser.add_argument('--ground-right-cm', type=float, default=0.0, help='棋盘格中心相对车体中线的右向偏移（厘米）')
    parser.add_argument('--write-config', type=Path, default=None, help='可选直接更新的 robot.yaml 路径')
    args = parser.parse_args()

    cols, rows = args.pattern
    calibrator = CameraCalibrator(cols, rows, args.square_mm)
    result = calibrator.calibrate_intrinsics(args.images, preview_dir=args.preview_dir)
    if args.extrinsic_image is not None:
        if args.ground_dist_cm is None:
            raise SystemExit('[CameraCalibrator] 提供 --extrinsic-image 时需同时指定 --ground-dist-cm')
        result.update(
            calibrator.calibrate_extrinsics_from_ground_board(
                args.extrinsic_image,
                result,
                servo_deg=args.servo_deg,
                ground_dist_cm=args.ground_dist_cm,
                ground_right_cm=args.ground_right_cm,
            )
        )
    print('\n# 可填入 src/robot_launch/config/robot.yaml (camera_node.ros__parameters 下):')
    print(calibrator.format_yaml_block(result))
    if args.write_config is not None:
        calibrator.update_robot_yaml(args.write_config, result)


if __name__ == '__main__':
    main()

"""
过滤背景防止误识别

摄像头抬的比较高的时候，会看到背景，可能误判，应当把这些全部去掉

需要知道此时的摄像头角度，这个摄像头是自己通过，串口发送控制的

发送cmd为
"""

import math

import cv2
import numpy as np


def focal_length(width: float, horizontal_fov_deg: float = 70.0) -> float:
    """按水平视场角计算针孔模型等效焦距（像素）。

    Args:
        width: 图像宽度（像素）。
        horizontal_fov_deg: 相机水平视场角（度）。

    Returns:
        等效像素焦距。
    """
    return width / (2.0 * math.tan(math.radians(horizontal_fov_deg) / 2.0))


class CameraModel:
    """相机内外参几何模型，未标定时自动退化为理想针孔模型。"""

    def __init__(
        self,
        fx: float = 0.0,
        fy: float = 0.0,
        cx: float = 0.0,
        cy: float = 0.0,
        dist_coeffs=(),
        calib_width: float = 1280.0,
        calib_height: float = 720.0,
        horizontal_fov_deg: float = 70.0,
        cy_ratio: float = 0.5,
        forward_m: float = 0.122,
        right_m: float = 0.0,
        height_m: float = 0.149,
        pitch_offset_deg: float = 0.0,
    ):
        """初始化相机内参、畸变系数与相对驱动轮轴中心的安装外参。

        Args:
            fx: 标定分辨率下的等效水平焦距（像素），<=0 表示未标定。
            fy: 标定分辨率下的等效垂直焦距（像素），<=0 表示未标定。
            cx: 标定分辨率下的主点横坐标（像素）。
            cy: 标定分辨率下的主点纵坐标（像素）。
            dist_coeffs: OpenCV 畸变系数序列 [k1, k2, p1, p2[, k3]]。
            calib_width: 标定时的图像宽度（像素）。
            calib_height: 标定时的图像高度（像素）。
            horizontal_fov_deg: 未标定时回退使用的水平视场角（度）。
            cy_ratio: 未标定时主点纵坐标占图像高度的比例。
            forward_m: 镜头光心相对驱动轮轴中点的前向偏置（米）。
            right_m: 镜头光心相对驱动轮轴中点的右向偏置（米）。
            height_m: 镜头光心离地高度（米）。
            pitch_offset_deg: 舵机指令角到真实俯角的零点修正（度）。
        """
        if not 0.0 < horizontal_fov_deg < 180.0 or not 0.0 <= cy_ratio <= 1.0:
            raise ValueError('[CameraModel] 视场角或主点比例超出有效范围')
        if calib_width <= 0.0 or calib_height <= 0.0 or height_m <= 0.0:
            raise ValueError('[CameraModel] 标定分辨率与相机离地高度必须大于 0')
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.dist_coeffs = tuple(float(v) for v in (dist_coeffs or ()))
        self.calib_width = float(calib_width)
        self.calib_height = float(calib_height)
        self.horizontal_fov_deg = float(horizontal_fov_deg)
        self.cy_ratio = float(cy_ratio)
        self.forward_m = float(forward_m)
        self.right_m = float(right_m)
        self.height_m = float(height_m)
        self.pitch_offset_deg = float(pitch_offset_deg)

    @classmethod
    def from_config(cls, camera=None) -> 'CameraModel':
        """从配置字典、元组或已有实例构造 CameraModel。

        Args:
            camera: CameraModel 实例、配置字典，或 (前偏, 高度) / (前偏, 右偏, 高度) 元组。

        Returns:
            对应的 CameraModel 实例。
        """
        if isinstance(camera, cls):
            return camera
        if camera is None:
            return cls()
        if isinstance(camera, dict):
            allowed = {
                'fx', 'fy', 'cx', 'cy', 'dist_coeffs', 'calib_width', 'calib_height',
                'horizontal_fov_deg', 'cy_ratio', 'forward_m', 'right_m', 'height_m', 'pitch_offset_deg',
            }
            return cls(**{k: v for k, v in camera.items() if k in allowed and v is not None})
        values = tuple(float(v) for v in camera)
        if len(values) == 2:
            return cls(forward_m=values[0], height_m=values[1])
        if len(values) == 3:
            return cls(forward_m=values[0], right_m=values[1], height_m=values[2])
        raise ValueError('[CameraModel] camera 元组长度须为 2 或 3')

    @property
    def calibrated(self) -> bool:
        """是否已提供有效的标定焦距。"""
        return self.fx > 0.0 and self.fy > 0.0

    @property
    def has_distortion(self) -> bool:
        """是否含非零镜头畸变系数。"""
        return self.calibrated and any(abs(v) > 1e-9 for v in self.dist_coeffs)

    def intrinsics(self, width: float, height: float) -> tuple[float, float, float, float]:
        """返回按当前图像尺寸缩放后的 (fx, fy, cx, cy)。"""
        if self.calibrated:
            sx = float(width) / self.calib_width
            sy = float(height) / self.calib_height
            cx = self.cx * sx if self.cx > 0.0 else float(width) * 0.5
            cy = self.cy * sy if self.cy > 0.0 else float(height) * self.cy_ratio
            return self.fx * sx, self.fy * sy, cx, cy
        f = focal_length(width, self.horizontal_fov_deg)
        return f, f, float(width) * 0.5, float(height) * self.cy_ratio

    def matrix(self, width: float, height: float) -> np.ndarray:
        """返回 3×3 相机内参矩阵 K。"""
        fx, fy, cx, cy = self.intrinsics(width, height)
        return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)

    def normalize_pixels(self, pixels, width: float, height: float, undistorted: bool = False) -> np.ndarray:
        """把像素坐标转为去畸变后的归一化相机射线坐标 (u, v)。"""
        pts = np.asarray(pixels, dtype=float).reshape(-1, 2)
        if len(pts) == 0:
            return np.empty((0, 2), dtype=float)
        fx, fy, cx, cy = self.intrinsics(width, height)
        if self.has_distortion and not undistorted:
            k_mat = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)
            dist = np.asarray(self.dist_coeffs, dtype=float)
            return cv2.undistortPoints(pts.reshape(-1, 1, 2), k_mat, dist).reshape(-1, 2)
        return (pts - [cx, cy]) / [fx, fy]

    def undistort_pixels(self, pixels, width: float, height: float) -> np.ndarray:
        """把原始像素坐标矫正到线性针孔像素平面（无畸变时原样返回）。"""
        pts = np.asarray(pixels, dtype=float).reshape(-1, 2)
        if len(pts) == 0 or not self.has_distortion:
            return pts
        fx, fy, cx, cy = self.intrinsics(width, height)
        uv = self.normalize_pixels(pts, width, height, undistorted=False)
        return uv * [fx, fy] + [cx, cy]

    def ground_points(self, pixels, width: float, height: float, degrees: float, undistorted: bool = False):
        """把像素点逆投影到车前地面平面 Z=0，返回 ((前向米, 右向米), down)。"""
        uv = self.normalize_pixels(pixels, width, height, undistorted=undistorted)
        if len(uv) == 0:
            return np.empty((0, 2), dtype=float), np.empty(0, dtype=float)
        u, v = uv.T
        a = math.radians(float(degrees) + self.pitch_offset_deg)
        down = math.sin(a) + v * math.cos(a)
        scale = self.height_m / np.maximum(down, 0.02)
        forward = self.forward_m + scale * (math.cos(a) - v * math.sin(a))
        right = self.right_m + scale * u
        return np.column_stack((forward, right)), down

    def project_row(
        self,
        y: float,
        height: float,
        width: float,
        delta_pitch_deg: float,
        x: float | None = None,
    ) -> float:
        """估算相机俯角变化后同一特征点在新画面中的纵坐标。"""
        fx, fy, cx, cy = self.intrinsics(width, height)
        if not self.has_distortion:
            return cy + fy * math.tan(math.atan2(y - cy, fy) - math.radians(delta_pitch_deg))
        px = cx if x is None else float(x)
        u, v = self.normalize_pixels([[px, float(y)]], width, height)[0]
        rad = math.radians(delta_pitch_deg)
        cos_d, sin_d = math.cos(rad), math.sin(rad)
        # 俯角向下增大 delta_pitch_deg 时，同一地面点在相机系中向画面上方旋转。
        y_rot = v * cos_d - sin_d
        z_rot = v * sin_d + cos_d
        if z_rot <= 1e-4:
            return 0.0
        k_mat = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=float)
        dist = np.asarray(self.dist_coeffs, dtype=float)
        pt_3d = np.array([[[u, y_rot, z_rot]]], dtype=float)
        proj, _ = cv2.projectPoints(pt_3d, np.zeros(3), np.zeros(3), k_mat, dist)
        return float(proj.reshape(2)[1])


def ground_points(pixels, width: float, height: float, degrees: float, camera=(0.122, 0.149)):
    """把图像坐标投到车前地面，返回前向和右向距离（米）。

    Args:
        pixels: N×2 像素坐标数组 [(x, y), ...]。
        width: 图像宽度（像素）。
        height: 图像高度（像素）。
        degrees: 相机当前俯角（度，向下为正）。
        camera: CameraModel 实例、标定字典，或相对驱动轮轴中点的 (前向偏置, 离地高度) 米数。

    Returns:
        (ground_xy, down) 二元组，其中 ground_xy 为 (前向, 右向) 米坐标。
    """
    return CameraModel.from_config(camera).ground_points(pixels, width, height, degrees)


def project_row(
    y: float,
    height: float,
    width: float,
    delta_pitch_deg: float,
    horizontal_fov_deg: float = 70.0,
    cy_ratio: float = 0.5,
    camera=None,
    x: float | None = None,
) -> float:
    """估算相机俯角变化后同一地面特征在图像中的纵坐标。

    Args:
        y: 原俯角画面中的纵坐标（像素）。
        height: 图像高度（像素）。
        width: 图像宽度（像素）。
        delta_pitch_deg: 新俯角减旧俯角（度，向下压低为正）。
        horizontal_fov_deg: 相机水平视场角（度）。
        cy_ratio: 主点纵坐标占图像高度的比例。
        camera: 可选 CameraModel 或标定配置，提供时使用标定内参和畸变修正。
        x: 可选特征点原横坐标（像素），有径向畸变时用于精确去畸变。

    Returns:
        新俯角画面中对应的预测纵坐标（像素）。
    """
    if camera is not None:
        return CameraModel.from_config(camera).project_row(y, height, width, delta_pitch_deg, x=x)
    center_y = height * cy_ratio
    focus = focal_length(width, horizontal_fov_deg)
    return center_y + focus * math.tan(math.atan2(y - center_y, focus) - math.radians(delta_pitch_deg))


class BackgroundFilter:
    """按镜头俯角过滤地平线上方的检测，不依赖仿真坐标或模型类型。"""

    def __init__(self, enabled=True, horizontal_fov_deg=70., horizon_margin_px=16., pitch_offset_deg=0., cy_ratio=.5,
                 calibration=None):
        """设置相机近似内参，0度水平、90度朝下。

        Args:
            enabled: 是否启用。
            horizontal_fov_deg: 水平视场角，未标定时仅作近似。
            horizon_margin_px: 地平线向上留出的像素余量，避免误删远处目标。
            pitch_offset_deg: 舵机角到镜头实际俯角的修正。
            cy_ratio: 主点纵坐标占图像高度比例。
            calibration: 可选相机标定配置或 CameraModel，已标定时优先使用真实 fy、cy 与零点修正。
        """
        if not 0<horizontal_fov_deg<180 or horizon_margin_px<0 or not 0<=cy_ratio<=1:
            raise ValueError('[BackgroundFilter] 视场角、余量或主点比例不正确')
        self.enabled = bool(enabled)
        self.horizontal_fov_deg = float(horizontal_fov_deg)
        self.margin = float(horizon_margin_px)
        self.pitch_offset = float(pitch_offset_deg)
        self.cy_ratio = float(cy_ratio)
        self.camera = CameraModel.from_config(calibration) if calibration is not None else None
        self.last = {'removed':0,'cutoff_y':None,'pitch_deg':None}

    def cutoff(self, width, height, pitch_deg):
        """返回检测框底边允许的最小行；角度未知时不猜测背景范围。"""
        if not self.enabled or pitch_deg is None or not math.isfinite(float(pitch_deg)):
            return None
        offset = self.camera.pitch_offset_deg if (self.camera is not None and self.camera.pitch_offset_deg != 0.) else self.pitch_offset
        pitch = float(pitch_deg)+offset
        if not -89.<pitch<89.:
            return 0. if pitch>=89. else float(height)
        if self.camera is not None and self.camera.calibrated:
            _, focal, _, center_y = self.camera.intrinsics(width, height)
        else:
            focal = focal_length(width, self.horizontal_fov_deg)
            center_y = height*self.cy_ratio
        return max(0.,min(float(height),center_y-focal*math.tan(math.radians(pitch))-self.margin))

    def filter(self, boxes, classes, scores, image_shape, pitch_deg):
        """保留底边落在地面视域的框，跨越地平线的物体仍保留。

        Args:
            boxes: Nx4像素框，格式xyxy。
            classes: N个类别编号。
            scores: N个置信度。
            image_shape: 输入图像shape。
            pitch_deg: 优先用实际反馈；没有反馈时用最近发送的相机角。

        Returns:
            过滤后的boxes/classes/scores，保持原始顺序及坐标。
        """
        boxes = np.asarray(boxes).reshape(-1,4)
        classes, scores = np.asarray(classes), np.asarray(scores)
        if len(boxes)!=len(classes) or len(boxes)!=len(scores):
            raise ValueError('[BackgroundFilter] 框、类别和分数长度不同')
        row = self.cutoff(image_shape[1],image_shape[0],pitch_deg)
        keep = np.isfinite(boxes).all(axis=1) & (boxes[:,2]>boxes[:,0]) & (boxes[:,3]>boxes[:,1])
        if row is not None:
            keep &= boxes[:,3]>=row
        self.last = {'removed':int(len(boxes)-np.count_nonzero(keep)),'cutoff_y':row,'pitch_deg':float(pitch_deg) if pitch_deg is not None and math.isfinite(float(pitch_deg)) else None}
        return boxes[keep],classes[keep],scores[keep]

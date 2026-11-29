"""安全区 v4 离线验证：单次主轮廓 HSV 检测 + 去畸变四点拟合与前长边地面解算。"""

from __future__ import annotations

import ast
import argparse
import importlib.util
from pathlib import Path
import re
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT / 'src' / 'action_pkg') not in sys.path:
    sys.path.insert(0, str(ROOT / 'src' / 'action_pkg'))
# 源码目录结构为 src/vision_pkg/modules/*，在未 source ROS 工作区时映射为 vision_pkg 包。
if 'vision_pkg' not in sys.modules:
    modules_dir = ROOT / 'src' / 'vision_pkg' / 'modules'
    spec = importlib.util.spec_from_file_location(
        'vision_pkg',
        modules_dir / '__init__.py',
        submodule_search_locations=[str(modules_dir)],
    )
    if spec and spec.loader:
        pkg = importlib.util.module_from_spec(spec)
        sys.modules['vision_pkg'] = pkg
        spec.loader.exec_module(pkg)

from action_pkg.delivery import fit_quad_pixels, zone_pose  # noqa: E402
from vision_pkg.my_filter.bg_filter import CameraModel  # noqa: E402
from ..v2.segment import SafetyDetector  # noqa: E402


OUTPUT_DIR = Path(__file__).resolve().parent
ASSETS_DIR = OUTPUT_DIR.parent / 'assets'
ROBOT_YAML = ROOT / 'src' / 'robot_launch' / 'config' / 'robot.yaml'
TILE_WIDTH = 420
TILE_HEIGHT = 236


def load_robot_config() -> tuple[dict, int]:
    """从 robot.yaml 读取相机标定参数和投放俯角（不依赖第三方 PyYAML）。"""
    text = ROBOT_YAML.read_text(encoding='utf-8')
    try:
        import yaml  # type: ignore

        settings = yaml.safe_load(text) or {}
        camera = settings.get('camera_node', {}).get('ros__parameters', {}).get('calibration') or {}
        delivery = settings.get('task_node', {}).get('ros__parameters', {}).get('delivery') or {}
        return dict(camera), int(delivery.get('camera_deg', 25))
    except ImportError:
        pass

    camera = {}
    for key in ('calib_width', 'calib_height', 'fx', 'fy', 'cx', 'cy',
                'forward_m', 'right_m', 'height_m', 'pitch_offset_deg'):
        match = re.search(rf'^\s+{key}:\s*([^\s#]+)', text, re.MULTILINE)
        if match:
            camera[key] = float(match.group(1))
    dist_match = re.search(r'^\s+dist_coeffs:\s*(\[[^\]]+\])', text, re.MULTILINE)
    if dist_match:
        camera['dist_coeffs'] = ast.literal_eval(dist_match.group(1))

    delivery_block = re.search(r'^\s+delivery:\s*\n((?:\s{6,}.*\n)+)', text, re.MULTILINE)
    camera_deg = 25
    if delivery_block:
        deg_match = re.search(r'^\s+camera_deg:\s*(\d+)', delivery_block.group(1), re.MULTILINE)
        if deg_match:
            camera_deg = int(deg_match.group(1))
    return camera, camera_deg


def sample_images(folders: tuple[str, ...] = ('first', 'extra')) -> list[Path]:
    """收集安全区实验样图，跳过缩略图汇总文件。"""
    paths = []
    for folder in folders:
        directory = ASSETS_DIR / folder
        if not directory.is_dir():
            continue
        for path in sorted(directory.glob('*.jpg')):
            if not path.name.startswith('_'):
                paths.append(path)
    return paths


def draw_tile(
    image: np.ndarray,
    title: str,
    polygon: np.ndarray | None,
    quad: np.ndarray | None,
    front_edge: tuple[np.ndarray, np.ndarray] | None,
    pose_ok: bool,
) -> np.ndarray:
    """绘制单张验证拼块：主轮廓（青）、拟合四角（黄）及地面前长边中点/朝向（绿）。"""
    h, w = image.shape[:2]
    view = cv2.resize(image, (TILE_WIDTH, TILE_HEIGHT), interpolation=cv2.INTER_AREA)
    scale = np.array([TILE_WIDTH / w, TILE_HEIGHT / h])

    if polygon is not None and len(polygon) >= 3:
        pts = np.rint(polygon * scale).astype(np.int32)
        cv2.polylines(view, [pts], True, (255, 210, 40), 2, cv2.LINE_AA)

    if quad is not None and len(quad) == 4:
        qpts = np.rint(quad * scale).astype(np.int32)
        cv2.polylines(view, [qpts], True, (50, 235, 255), 1, cv2.LINE_AA)
        for pt in qpts:
            cv2.circle(view, tuple(pt), 4, (50, 235, 255), -1, cv2.LINE_AA)

    if front_edge is not None and pose_ok:
        p1, p2 = np.rint(front_edge[0] * scale).astype(np.int32), np.rint(front_edge[1] * scale).astype(np.int32)
        cv2.line(view, tuple(p1), tuple(p2), (80, 255, 80), 3, cv2.LINE_AA)
        mid = ((p1 + p2) // 2)
        cv2.circle(view, tuple(mid), 5, (80, 255, 80), -1, cv2.LINE_AA)

    header = np.full((28, TILE_WIDTH, 3), 32, np.uint8)
    cv2.putText(header, title, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)
    return np.vstack([header, view])


def find_front_edge_pixels(
    polygon: np.ndarray,
    width: int,
    height: int,
    degrees: int,
    camera: CameraModel,
) -> tuple[np.ndarray, np.ndarray] | None:
    """用与 delivery.zone_pose 一致的前长边规则，找出对应原图边用于可视化。"""
    linear = camera.undistort_pixels(polygon, width, height)
    quad = fit_quad_pixels(linear)
    if quad is None:
        return None
    corners, down = camera.ground_points(quad, width, height, degrees, undistorted=True)
    if min(down) <= 0.02:
        return None
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    if np.any(lengths < 0.15):
        return None
    center = corners.mean(axis=0)
    best = None
    best_gap = float('inf')
    for i in range(4):
        length = float(lengths[i])
        adj_prev, adj_next = float(lengths[(i - 1) % 4]), float(lengths[(i + 1) % 4])
        adj_max, adj_min = max(adj_prev, adj_next), min(adj_prev, adj_next)
        opp_len = float(lengths[(i + 2) % 4])
        if not (0.48 < length < 0.87 and length > adj_max + 0.02 and adj_min > 0.18 and adj_max < 0.72):
            continue
        if 0.5 * (length + opp_len) - 0.5 * (adj_prev + adj_next) <= 0.08:
            continue
        middle = (corners[i] + corners[(i + 1) % 4]) / 2
        direction = np.array([-edges[i, 1], edges[i, 0]]) / length
        if (center - middle) @ direction < 0:
            direction = -direction
        depth = float(np.max((corners - middle) @ direction))
        gap = float(middle @ direction)
        if gap > 0 and 0.22 < depth < 0.65 and gap < best_gap:
            best_gap = gap
            best = (quad[i], quad[(i + 1) % 4])
    return best


def run_benchmark(camera_deg: int, save_summary: bool = True) -> dict:
    """执行 v4 单次检测与四点地面解算验证，并对比去掉二次扫描的耗时。"""
    calib_cfg, default_deg = load_robot_config()
    if camera_deg is None:
        camera_deg = default_deg
    real_camera = CameraModel.from_config(calib_cfg)
    sim_camera = CameraModel()
    detector = SafetyDetector()
    paths = sample_images()

    total = len(paths)
    detected_count = 0
    full_count = 0
    ok_count = 0
    quad_count = 0
    outside_count = 0
    pose_count = 0
    single_ms_list = []
    double_ms_list = []
    tiles = []

    for path in paths:
        image = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        h, w = image.shape[:2]

        t0 = time.perf_counter()
        safety = detector.detect(image)
        t1 = time.perf_counter()
        single_ms = (t1 - t0) * 1000.0
        single_ms_list.append(single_ms)

        # 模拟移除前的二次扫描开销，仅用于量化提速对比。
        double_ms = single_ms
        if safety.status['detected'] and safety.points is not None and len(safety.points) >= 3:
            t2 = time.perf_counter()
            masked = image.copy()
            cv2.fillConvexPoly(masked, safety.points.astype(np.int32), (0, 0, 0))
            _ = detector.detect(masked)
            t3 = time.perf_counter()
            double_ms += (t3 - t2) * 1000.0
        double_ms_list.append(double_ms)

        if safety.status['detected']:
            detected_count += 1
        if safety.status['full']:
            full_count += 1
        if safety.status['ok']:
            ok_count += 1

        if not safety.status['full'] or safety.points is None:
            continue

        is_sim = path.name.startswith('sim_')
        cam = sim_camera if is_sim else real_camera
        linear = cam.undistort_pixels(safety.points, w, h)
        quad = fit_quad_pixels(linear)
        if quad is not None:
            quad_count += 1
            if np.any((quad < 0) | (quad >= [w, h])):
                outside_count += 1
        pose = zone_pose(safety.points, w, h, camera_deg, camera=cam)
        if pose is not None:
            pose_count += 1
            direction, gap, _ = pose
            status_text = f'gap={gap:.2f}m'
        else:
            status_text = 'pose=None'

        front_edge = find_front_edge_pixels(safety.points, w, h, camera_deg, cam)
        short_name = path.stem.replace('sim_safe5fix_20261023_', 'sim_')
        title = f'{short_name} [{safety.flag}] {status_text}'
        tiles.append(draw_tile(image, title, safety.points, quad, front_edge, pose is not None))
        print(f'{path.name:42s} flag={safety.flag:8s} full={str(safety.status["full"]):5s} '
              f'ok={str(safety.status["ok"]):5s} quad={quad is not None} pose={status_text} '
              f'({single_ms:.1f}ms vs {double_ms:.1f}ms)')

    if save_summary and tiles:
        rows = []
        for idx in range(0, len(tiles), 2):
            left = tiles[idx]
            right = tiles[idx + 1] if idx + 1 < len(tiles) else np.zeros_like(left)
            divider = np.full((left.shape[0], 6, 3), 85, np.uint8)
            rows.append(np.hstack([left, divider, right]))
        cv2.imencode('.jpg', np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tofile(
            OUTPUT_DIR / 'v4_summary.jpg'
        )

    avg_single = sum(single_ms_list) / max(1, len(single_ms_list))
    avg_double = sum(double_ms_list) / max(1, len(double_ms_list))
    summary = {
        'total': total,
        'detected': detected_count,
        'full': full_count,
        'ok': ok_count,
        'quad': quad_count,
        'outside': outside_count,
        'pose': pose_count,
        'avg_single_ms': avg_single,
        'avg_double_ms': avg_double,
        'camera_deg': camera_deg,
    }
    print(
        f'\n[v4] total={total}, detected={detected_count}, full={full_count}, ok={ok_count}, '
        f'quad={quad_count}/{full_count} (outside={outside_count}), zone_pose={pose_count}/{full_count}, '
        f'avg_single={avg_single:.2f}ms, avg_with_rescan={avg_double:.2f}ms '
        f'(speedup={(avg_double - avg_single) / avg_double * 100:.1f}%)'
    )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-deg', type=int, default=None, help='覆盖用于解算的俯角（度），默认读取 robot.yaml')
    parser.add_argument('--no-image', action='store_true', help='不写出 v4_summary.jpg')
    args = parser.parse_args()
    run_benchmark(camera_deg=args.camera_deg, save_summary=not args.no_image)


if __name__ == '__main__':
    main()

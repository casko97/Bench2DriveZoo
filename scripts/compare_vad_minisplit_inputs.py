#!/usr/bin/env python3
"""Compare local minisplit and live VAD preprocessing on the same image data.

The minisplit pickle must be a trusted local dataset. This diagnostic does not
run a model or a simulator and does not modify the agent or benchmark.
"""
import argparse
import json
from pathlib import Path
import pickle
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cv2
import numpy as np
from mmcv.datasets.pipelines.loading import LoadMultiViewImageFromFiles
from mmcv.datasets.pipelines.transforms_3d import NormalizeMultiviewImage, PadMultiViewImage, RandomScaleImageMultiViewImage
from feedback_pipeline.vad_input_comparison import agent_matrix_literals

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mini-info', required=True)
    parser.add_argument('--dataset-root', required=True, help='directory containing the mini/ folder')
    parser.add_argument('--agent', required=True)
    parser.add_argument('--index', type=int, default=20)
    parser.add_argument('--report', required=True, help='new JSON output path')
    args = parser.parse_args()
    destination = Path(args.report)
    if destination.exists():
        raise FileExistsError(destination)
    with open(args.mini_info, 'rb') as handle:
        infos = pickle.load(handle)
    if not isinstance(infos, list) or not 0 <= args.index < len(infos):
        raise ValueError('unexpected mini info or sample index')
    info = infos[args.index]
    if tuple(name for name in info['sensors'] if name.startswith('CAM')) != CAMERAS:
        raise ValueError('minisplit camera ordering differs from the agent')
    paths = [str(Path(args.dataset_root) / info['sensors'][name]['data_path']) for name in CAMERAS]
    if not all(Path(path).is_file() for path in paths):
        raise ValueError('minisplit camera image is missing')
    agent_lidar2img = agent_matrix_literals(args.agent, 'lidar2img')
    agent_lidar2cam = agent_matrix_literals(args.agent, 'lidar2cam')
    lidar2ego = np.asarray(info['sensors']['LIDAR_TOP']['lidar2ego'])
    matrix_errors = {}
    for name in CAMERAS:
        sensor = info['sensors'][name]
        cam2ego = np.asarray(sensor['cam2ego'])
        intrinsic = np.eye(4)
        intrinsic[:3, :3] = sensor['intrinsic']
        lidar2cam = np.linalg.inv(cam2ego) @ lidar2ego
        lidar2img = intrinsic @ lidar2cam
        matrix_errors[name] = {'lidar2cam_max_abs': float(np.max(np.abs(lidar2cam - agent_lidar2cam[name]))),
                               'lidar2img_max_abs': float(np.max(np.abs(lidar2img - agent_lidar2img[name])))}
    route_samples = {}
    for entry in infos:
        route_samples.setdefault(entry['folder'], entry)
    route_errors = {}
    for folder, entry in route_samples.items():
        lidar_to_ego = np.asarray(entry['sensors']['LIDAR_TOP']['lidar2ego'])
        per_camera = {}
        for name in CAMERAS:
            sensor = entry['sensors'][name]
            intrinsic = np.eye(4)
            intrinsic[:3, :3] = sensor['intrinsic']
            lidar_to_camera = np.linalg.inv(sensor['cam2ego']) @ lidar_to_ego
            per_camera[name] = float(np.max(np.abs(intrinsic @ lidar_to_camera - agent_lidar2img[name])))
        route_errors[folder] = max(per_camera.values())
    # Feed the exact same decoded first mini image through the two code paths.
    # The online BGRA is synthesized from its BGR pixels, not a live camera.
    offline = LoadMultiViewImageFromFiles(to_float32=True)({'img_filename': [paths[0]]})
    bgr = offline['img'][0].astype(np.uint8)
    bgra = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA)
    live_rgb = cv2.cvtColor(bgra, cv2.COLOR_BGRA2RGB)
    online = {'img': [live_rgb], 'lidar2img': [agent_lidar2img[CAMERAS[0]].copy()]}
    offline['lidar2img'] = [agent_lidar2img[CAMERAS[0]].copy()]
    norm = NormalizeMultiviewImage(mean=[123.675, 116.28, 103.53], std=[58.395, 57.12, 57.375], to_rgb=True)
    offline = norm(offline)
    online = norm(online)
    norm_error = np.abs(offline['img'][0] - online['img'][0])
    normalization_diff = {'mean_abs': float(norm_error.mean()), 'max_abs': float(norm_error.max())}
    pad = PadMultiViewImage(size_divisor=32)
    scale = RandomScaleImageMultiViewImage(scales=[.8])
    offline = pad(scale(offline))
    online = pad(scale(pad(online)))
    # Dataset get_data_info uses ego_accel[2:4], broadcast to two elements;
    # the online agent computes x/y but the configured model does not use it.
    acceleration = np.asarray(info['ego_accel'], dtype=np.float64)
    offline_lcf = np.zeros(2)
    offline_lcf[:] = acceleration[2:4]
    online_lcf = acceleration[:2]
    report = {'mini_info': str(Path(args.mini_info).resolve()), 'sample_index': args.index,
              'sample_folder': info['folder'], 'sample_frame_idx': int(info['frame_idx']),
              'mini_sample_count': len(infos), 'camera_order': list(CAMERAS),
              'image_path': paths[0], 'image_shape': list(bgr.shape),
              'sample_bgr_pixel': bgr[450, 800].tolist(),
              'offline_normalized_pixel': offline['img'][0][360, 640].tolist(),
              'online_normalized_pixel': online['img'][0][360, 640].tolist(),
              'same_image_pre_resize_normalization_difference': normalization_diff,
              'offline_model_image_shape_hwc': list(offline['img'][0].shape),
              'online_model_image_shape_hwc': list(online['img'][0].shape),
              'camera_matrix_max_absolute_errors': matrix_errors,
              'route_count_checked': len(route_errors),
              'lidar2img_max_abs_by_route': route_errors,
              'ego_acceleration': acceleration.tolist(),
              'offline_ego_lcf_accel_pair': offline_lcf.tolist(),
              'online_ego_lcf_accel_pair': online_lcf.tolist(),
              'limitations': ['same-image preprocessing comparison, not paired simulator runs',
                              'one minisplit sample; no model inference performed',
                              'ego_lcf_feat_idx is None in the tested VAD base configuration']}
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(report, indent=2, allow_nan=False))
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()

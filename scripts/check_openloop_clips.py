#!/usr/bin/env python3
"""Load exported clips through VAD's real training dataset and check the targets."""
import argparse
import json
from pathlib import Path
import pickle
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('clips', type=Path, help='output of export_openloop_pair.py')
    p.add_argument('--maps', required=True, type=Path, help='directory with one <Town>.pkl per town')
    p.add_argument('--vad-config', type=Path, default=Path('adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'))
    p.add_argument('--overlay', type=Path, help='write front-camera images with boxes and the future path here')
    args = p.parse_args()
    from mmcv import Config
    from mmcv.datasets import build_dataset
    cfg = Config.fromfile(str(args.vad_config)).data.train
    cfg.update(data_root=str(args.clips), ann_file=str(args.clips / 'infos_meta.pkl'), map_file=str(args.maps),
               use_separated_map_data=True, use_separated_clip_data=True)
    dataset = build_dataset(cfg)
    report, first = json.loads((args.clips / 'clips.json').read_text()), 0
    for folder, clip in report.items():
        infos = pickle.loads((args.clips / 'infos' / (folder + '.pkl')).read_bytes())
        samples, worst, full, boxes, maps = clip['samples'], 0., 0, 0, 0
        chosen = [s for s in samples if s['planning_target']][::6] + [s for s in samples if s['relative_seconds'] == 0] + samples[-1:]
        for sample in chosen:
            i = sample['index']
            data = dataset.prepare_train_data(first + i)
            if data is None:
                raise ValueError('loader dropped {} frame {}'.format(folder, i))
            future = data['ego_fut_trajs'].data.numpy().reshape(-1, 2).cumsum(0)
            mask = data['ego_fut_masks'].data.numpy().reshape(-1)
            if bool(mask.all()) != sample['planning_target']:
                raise ValueError('future mask differs from clips.json')
            # Independent target from ego position and compass. The loader
            # follows the LiDAR, which sits off the ego centre and so cuts corners.
            def lidar_position(info):
                offset, angle = info['sensors']['LIDAR_TOP']['lidar2ego'][:2, 3], info['ego_yaw']
                c, s = np.cos(angle), np.sin(angle)
                return info['ego_translation'][:2] + np.array([[c, -s], [s, c]]) @ offset
            c, s = np.cos(infos[i]['ego_yaw']), np.sin(infos[i]['ego_yaw'])
            for step in range(int(mask.sum())):
                d = lidar_position(infos[i + 5 * (step + 1)]) - lidar_position(infos[i])
                expected = np.array([s * d[0] - c * d[1], c * d[0] + s * d[1]])
                worst = max(worst, float(np.linalg.norm(expected - future[step])))
            full += bool(mask.all())
            boxes, maps = boxes + len(data['gt_labels_3d'].data), maps + len(data['map_gt_labels_3d'].data)
            shape = tuple(data['img'].data.shape)
            if args.overlay and sample['relative_seconds'] == 0:
                overlay(args.clips, infos[i], future, args.overlay / (folder + '.jpg'))
        print(folder, 'checked', len(chosen), 'full futures', full, 'image tensor', shape, 'boxes in range', boxes,
              'map lines', maps, 'largest path difference {:.3f} m'.format(worst))
        first += len(samples)


def overlay(root, info, future, output):
    import cv2
    camera, lidar = info['sensors']['CAM_FRONT'], info['sensors']['LIDAR_TOP']
    image = cv2.imread(str(root / camera['data_path']))
    to_camera = np.linalg.inv(camera['cam2ego']) @ lidar['lidar2ego']

    def project(points):
        q = to_camera @ np.c_[points, np.ones(len(points))].T
        uv = (camera['intrinsic'] @ q[:3]).T
        return [(int(u / w), int(v / w)) if w > .5 else None for u, v, w in uv]
    for box in info['gt_boxes']:
        x, y, z, w, l, h, yaw = box[:7]
        angle = -yaw - np.pi / 2
        c, s = np.cos(angle), np.sin(angle)
        corners = np.array([[x + c * a * l / 2 - s * b * w / 2, y + s * a * l / 2 + c * b * w / 2, z + e * h / 2]
                            for e in (-1, 1) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
        uv = project(corners)
        if None in uv:
            continue
        for j in range(4):
            for m, n in ((j, (j + 1) % 4), (4 + j, 4 + (j + 1) % 4), (j, j + 4)):
                cv2.line(image, uv[m], uv[n], (0, 255, 0), 2)
    path = [p for p in project(np.c_[np.r_[[[0, 0]], future], np.full(len(future) + 1, -lidar['lidar2ego'][2, 3])]) if p]
    for a, b in zip(path, path[1:]):
        cv2.line(image, a, b, (0, 0, 255), 6)
    output.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output), cv2.resize(image, (800, 450)))


if __name__ == '__main__':
    main()

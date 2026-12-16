#!/usr/bin/env python3
"""Compare camera measurement poses against neighboring sampled ego poses."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix


def transform(location, rotation):
    def unpack(value, keys):
        return value if isinstance(value, dict) else dict(zip(keys, value))
    return carla_transform_matrix(unpack(location, ('x', 'y', 'z')),
                                  unpack(rotation, ('pitch', 'yaw', 'roll')))


def pose_error(observed, expected):
    position = float(np.linalg.norm(observed[:3, 3] - expected[:3, 3]))
    cosine = float(np.clip((np.trace(observed[:3, :3].T @ expected[:3, :3]) - 1.) / 2., -1., 1.))
    return {'position_m': position, 'rotation_deg': math.degrees(math.acos(cosine))}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'probe', 'sensor-manifest', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    pair_raw, probe_raw, sensor_raw = (x.read_bytes() for x in (args.pair, args.probe, args.sensor_manifest))
    pair, probe, sensors = json.loads(pair_raw), json.loads(probe_raw), json.loads(sensor_raw)
    digest = lambda x: hashlib.sha256(x).hexdigest()
    if (pair.get('training_ready') is not False or pair.get('probe_sha256') != digest(probe_raw) or
            pair.get('sensor_manifest_sha256') != digest(sensor_raw) or probe.get('status') != 'completed' or
            sensors.get('status') != 'complete'):
        raise ValueError('incompatible pair and probe provenance')
    specs = {s['id']: s for s in sensors['camera_specs']}
    if set(specs) != set(CAMERAS) or len(specs) != 6:
        raise ValueError('invalid camera rig')
    states = {row['target_frame']: row['target_ego'] for row in probe['background_follow_frames']}
    if len(states) != len(probe['background_follow_frames']):
        raise ValueError('duplicate ego state')
    offsets = (-2, -1, 0, 1, 2)
    rows = []
    for sample in pair['samples']:
        frame = sample['target_frame']
        for name in CAMERAS:
            spec, camera = specs[name], sample['reconstructed']['cameras'][name]['sensor_pose']
            mount = transform([spec[k] for k in ('x', 'y', 'z')], [spec[k] for k in ('pitch', 'yaw', 'roll')])
            observed = transform(camera['location'], camera['rotation'])
            errors = {}
            for offset in offsets:
                ego = states.get(frame + offset)
                if ego is not None:
                    expected = transform(ego['location'], ego['rotation']) @ mount
                    errors[str(offset)] = pose_error(observed, expected)
            if '0' not in errors:
                raise ValueError('same-frame ego observation missing')
            best = min(errors, key=lambda x: (errors[x]['position_m'], errors[x]['rotation_deg']))
            rows.append({'relative_time_seconds': sample['relative_time_seconds'], 'target_frame': frame,
                         'camera': name, 'errors_by_ego_frame_offset': errors, 'closest_position_offset': int(best)})
    summary = {}
    for name in CAMERAS:
        camera_rows = [r for r in rows if r['camera'] == name]
        summary[name] = {'same_frame_max_position_m': max(r['errors_by_ego_frame_offset']['0']['position_m'] for r in camera_rows),
            'same_frame_max_rotation_deg': max(r['errors_by_ego_frame_offset']['0']['rotation_deg'] for r in camera_rows),
            'closest_position_offset_counts': {str(i): sum(r['closest_position_offset'] == i for r in camera_rows) for i in offsets}}
    report = {'scope': 'camera metadata versus sampled ego poses, diagnostic only', 'training_ready': False,
              'pair_sha256': digest(pair_raw), 'probe_sha256': digest(probe_raw), 'samples': rows, 'summary': summary,
              'limitations': ['nearest ego pose does not establish image render or exposure timing',
                  'camera and ego state observations are not an atomic renderer snapshot',
                  'discrete comparisons can be ambiguous when the ego is stationary',
                  'coordinate or attachment differences could also explain mismatches']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(summary))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Compare paired GNSS readings with CARLA's zero-origin map conversion."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.gnss_noise_diagnostic import residual_stddev, zero_origin_geolocation
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'sensor-manifest', 'xodr', 'agent-wrapper', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    pair_raw, sensor_raw, xodr_raw, wrapper_raw = (x.read_bytes() for x in
                                                    (args.pair, args.sensor_manifest, args.xodr, args.agent_wrapper))
    pair, sensors = json.loads(pair_raw), json.loads(sensor_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or pair.get('sensor_manifest_sha256') != sha(sensor_raw) or
            sensors.get('status') != 'complete'):
        raise ValueError('incompatible pair and sensor manifest')
    geo = ET.fromstring(xodr_raw).find('./header/geoReference')
    params = {} if geo is None else dict(token[1:].split('=', 1) for token in geo.text.split()
                                          if token.startswith('+') and '=' in token)
    if params.get('lat_0') != '0' or params.get('lon_0') != '0':
        raise ValueError('diagnostic supports only zero-origin CARLA georeferences')
    spec = sensors['navigation_specs']['GPS']
    if spec['type'] != 'sensor.other.gnss':
        raise ValueError('unexpected GPS specification')
    mount = np.array([spec['x'], spec['y'], spec['z'], 1.])
    rows = []
    for sample in pair['samples']:
        if sample['relative_time_seconds'] > 0:
            continue
        source, target = sample['original'], sample['reconstructed']
        src, dst = source['ego_state'], target['ego_state']
        target_gps = target['navigation']['GPS']
        source_gps = source['policy_context']['sensor_values']['GPS']
        if source_gps['frame'] != sample['original_source_frame'] or target_gps['frame'] != sample['target_frame']:
            raise ValueError('misaligned GNSS frames')
        dst_loc = dict(zip(('x', 'y', 'z'), dst['location']))
        dst_rot = dict(zip(('pitch', 'yaw', 'roll'), dst['rotation']))
        src_mount = carla_transform_matrix(src['location'], src['rotation_degrees']) @ mount
        dst_mount = carla_transform_matrix(dst_loc, dst_rot) @ mount
        mount_error = float(np.linalg.norm(dst_mount[:3] - target_gps['location']))
        if mount_error > .001:
            raise ValueError('target GNSS snapshot does not match rigid mount')
        source_expected = zero_origin_geolocation(src_mount[:3])
        target_expected = zero_origin_geolocation(target_gps['location'])
        rows.append({'source_frame': sample['original_source_frame'], 'relative_time_seconds': sample['relative_time_seconds'],
                     'source_residual_stddev': residual_stddev(source_gps['value'], source_expected),
                     'target_residual_stddev': residual_stddev(target_gps['values'], target_expected),
                     'target_mount_error_m': mount_error,
                     'estimated_source_to_target_sensor_distance_m': float(np.linalg.norm(src_mount[:3]-target_gps['location']))})
    if len(rows) != 11 or [r['source_frame'] for r in rows] != list(range(pair['candidate_source_frame']-20,
                                                                           pair['candidate_source_frame']+1, 2)):
        raise ValueError('incomplete history')
    def summary(key):
        arr = np.asarray([r[key] for r in rows])
        return {'mean_stddev': arr.mean(axis=0).tolist(), 'rms_stddev': np.sqrt((arr ** 2).mean(axis=0)).tolist(),
                'max_abs_stddev': np.abs(arr).max(axis=0).tolist()}
    result = {'scope': 'GNSS residuals against estimated zero-origin geolocation, diagnostic only',
              'training_ready': False, 'pair_sha256': sha(pair_raw), 'sensor_manifest_sha256': sha(sensor_raw),
              'xodr_sha256': sha(xodr_raw), 'agent_wrapper_sha256': sha(wrapper_raw),
              'assumed_stddev': {'latitude_degrees': 0.000005, 'longitude_degrees': 0.000005, 'altitude_m': 0.000005},
              'samples': rows, 'source_summary': summary('source_residual_stddev'),
              'target_summary': summary('target_residual_stddev'),
              'limitations': ['source sensor position is estimated from sampled ego pose and recorded rigid mount',
                  'target snapshot pose is not proven to be the exact pose when GNSS was sampled',
                  'noise settings are inferred from the current benchmark wrapper and probe source, not a runtime attribute log',
                  'small sample size and possible temporal correlation preclude a statistical acceptance decision',
                  'no evidence for full scenario or training-data validity']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'source_summary': result['source_summary'],
                      'target_summary': result['target_summary']}))


if __name__ == '__main__':
    main()

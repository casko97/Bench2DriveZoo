#!/usr/bin/env python3
"""Compare event GNSS residual sequences across sensor start times."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.gnss_noise_diagnostic import residual_stddev, zero_origin_geolocation
from feedback_pipeline.gnss_sequence_alignment import rank_residual_lags
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('pair', 'bundle', 'sensor-manifest', 'xodr', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    raw_pair, raw_bundle, raw_sensor = (path.read_bytes() for path in
                                       (args.pair, args.bundle, args.sensor_manifest))
    pair, bundle, sensors = (json.loads(raw) for raw in (raw_pair, raw_bundle, raw_sensor))
    raw_xodr = args.xodr.read_bytes()
    geo = ET.fromstring(raw_xodr).find('./header/geoReference')
    params = {} if geo is None or not geo.text else dict(token[1:].split('=', 1) for token in geo.text.split()
                                                          if token.startswith('+') and '=' in token)
    if params.get('lat_0') != '0' or params.get('lon_0') != '0':
        raise ValueError('only zero-origin georeferences are supported')
    sha = lambda raw: hashlib.sha256(raw).hexdigest()
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or sensors.get('status') != 'complete' or
            pair.get('sensor_manifest_sha256') != sha(raw_sensor) or
            pair.get('source_trace_sha256') != bundle.get('trace_sha256') or
            pair.get('candidate_source_frame') != bundle.get('candidate_frame') or
            sensors.get('candidate_original_frame') != bundle.get('candidate_frame')):
        raise ValueError('incompatible event pair provenance')
    spec = sensors['navigation_specs']['GPS']
    if spec.get('type') != 'sensor.other.gnss':
        raise ValueError('unexpected sensor')
    mount = np.array([spec['x'], spec['y'], spec['z'], 1.])
    source, target = {}, {}
    for row in bundle['window_records']:
        frame, state = row['frame_number'], row.get('ego_state')
        gps = row.get('policy_context', {}).get('sensor_values', {}).get('GPS', {})
        if not state or gps.get('frame') != frame:
            continue
        if frame in source:
            raise ValueError('duplicate source GNSS frame')
        location = (carla_transform_matrix(state['location'], state['rotation_degrees']) @ mount)[:3]
        source[frame] = residual_stddev(gps['value'], zero_origin_geolocation(location))
    for row in sensors['frames']:
        gps = row.get('navigation', {}).get('GPS')
        if not gps:
            continue
        frame = row['original_source_frame']
        if frame in target or gps['frame'] != row['target_frame']:
            raise ValueError('duplicate or misaligned target GNSS frame')
        target[frame] = residual_stddev(gps['values'], zero_origin_geolocation(gps['location']))
    results = rank_residual_lags(source, target)
    same = next((row for row in results if row['lag_frames'] == 0), None)
    if same is None:
        raise ValueError('same-frame residual overlap is insufficient')
    result = {'scope': 'estimated GNSS residual lag; diagnostic only', 'training_ready': False,
              'pair_sha256': sha(raw_pair), 'bundle_sha256': sha(raw_bundle),
              'sensor_manifest_sha256': sha(raw_sensor), 'xodr_sha256': sha(raw_xodr), 'source_samples': len(source),
              'target_samples': len(target), 'lag_convention': 'compare source frame f with reconstructed frame f + lag',
              'best_lags': results[:5], 'same_frame': same,
              'limitations': ['benchmark noise magnitudes are assumed',
                'source sensor pose is estimated from sampled ego pose and rigid mount',
                'the measured lag is observational and is not a restored RNG state',
                'residual agreement does not establish full sensor or dataset validity']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'best': results[0], 'same_frame': same}))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Compare controlled GNSS, IMU and sampled-speed observations across episodes."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.camera_marker_check import rotation_axes


SCOPE = 'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint'
TOLERANCES = {'GPS': [1e-9, 1e-9, 1e-4], 'IMU': [1e-5]*7, 'speed_mps': [1e-5]}


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_recording(value, cameras):
    if value.get('scope') != SCOPE or not isinstance(value.get('frames'), list) or not value['frames']:
        raise ValueError('unsupported navigation recording')
    rows, camera_rows = value['frames'], cameras.get('frames')
    if not isinstance(camera_rows, list) or len(camera_rows) != len(rows):
        raise ValueError('navigation and camera frame counts differ')
    for i, (row, camera) in enumerate(zip(rows, camera_rows)):
        if (type(row.get('frame')) is not int or row.get('phase') not in ('prefix', 'continuation') or
                row.get('frame') != camera.get('frame') or row.get('phase') != camera.get('phase') or
                not finite_number(row.get('elapsed_seconds')) or row['elapsed_seconds'] != camera.get('elapsed_seconds') or
                (i and row['frame'] != rows[i-1]['frame'] + 1) or
                not finite_number(row.get('speed_mps')) or not finite_number(row.get('snapshot_speed_mps'))):
            raise ValueError('navigation and camera frame association is invalid')
        for name, length in (('GPS', 3), ('IMU', 7)):
            data = row.get(name)
            if (not isinstance(data, dict) or data.get('frame') != row['frame'] or
                    not finite_number(data.get('timestamp')) or not isinstance(data.get('values'), list) or
                    len(data['values']) != length or any(not finite_number(v) for v in data['values'])):
                raise ValueError('invalid navigation sensor measurement')
            for key in ('location', 'rotation'):
                if (not isinstance(data.get(key), list) or len(data[key]) != 3 or
                        any(not finite_number(value) for value in data[key])):
                    raise ValueError('invalid navigation sensor transform')
    return rows


def compare(run_dir):
    def load(name):
        return json.loads((run_dir / name).read_text())
    report = load('report.json')
    source, replay = load('source_navigation.json'), load('replay_navigation.json')
    if (report.get('failure') is not None or report.get('prefix_first_difference', 'missing') is not None or
            report.get('suffix_summary', {}).get('exact') is not True or
            source.get('config') != replay.get('config') or source.get('config') != report.get('navigation_config') or
            source.get('attributes') != replay.get('attributes')):
        raise ValueError('expected completed, state-matched navigation recordings')
    a = validate_recording(source, load('source_cameras/manifest.json'))
    b = validate_recording(replay, load('replay_cameras/manifest.json'))
    if (len(a) != len(b) or report.get('source_navigation_frames') != len(a) or
            report.get('replay_navigation_frames') != len(b)):
        raise ValueError('navigation frame counts differ')
    start_a, start_b = a[0]['elapsed_seconds'], b[0]['elapsed_seconds']
    for x, y in zip(a, b):
        if x['phase'] != y['phase'] or abs((x['elapsed_seconds'] - start_a) - (y['elapsed_seconds'] - start_b)) > 1e-4:
            raise ValueError('navigation phases or relative timestamps differ')
    errors = {}
    for name in ('GPS', 'IMU'):
        errors[name] = [max(abs(x[name]['values'][i] - y[name]['values'][i]) for x, y in zip(a, b))
                        for i in range(len(TOLERANCES[name]))]
    errors['speed_mps'] = [max(abs(x['speed_mps'] - y['speed_mps']) for x, y in zip(a, b))]
    timestamp = {name: {label: max(abs(row[name]['timestamp'] - row['elapsed_seconds']) for row in rows)
                        for label, rows in (('source', a), ('replay', b))} for name in ('GPS', 'IMU')}
    snapshot_speed = {label: max(abs(row['speed_mps'] - row['snapshot_speed_mps']) for row in rows)
                      for label, rows in (('source', a), ('replay', b))}
    sensor_pose = {}
    for name in ('GPS', 'IMU'):
        location_error = max(abs(x[name]['location'][i] - y[name]['location'][i])
                             for x, y in zip(a, b) for i in range(3))
        basis_error = max(abs(xv-yv) for x, y in zip(a, b)
                          for xa, ya in zip(rotation_axes(x[name]['rotation']), rotation_axes(y[name]['rotation']))
                          for xv, yv in zip(xa, ya))
        sensor_pose[name] = {'location_component_m': location_error, 'orientation_basis_component': basis_error}
    tolerances_met = all(actual <= allowed for name in TOLERANCES
                         for actual, allowed in zip(errors[name], TOLERANCES[name]))
    return {'scope': 'controlled navigation observation comparison; not training validation',
            'frames': len(a), 'prefix_frames': sum(row['phase'] == 'prefix' for row in a),
            'continuation_frames': sum(row['phase'] == 'continuation' for row in a),
            'max_absolute_source_replay_error': errors, 'componentwise_prior_probe_tolerances': TOLERANCES,
            'within_prior_probe_tolerances': tolerances_met, 'max_absolute_sensor_timestamp_error_s': timestamp,
            'max_absolute_source_replay_sensor_pose_error': sensor_pose,
            'max_absolute_speed_minus_snapshot_projection_mps': snapshot_speed,
            'units': {'GPS': ['degrees', 'degrees', 'm'],
                      'IMU': ['m/s^2', 'm/s^2', 'm/s^2', 'rad/s', 'rad/s', 'rad/s', 'rad'],
                      'speed_mps': ['m/s']},
            'limitations': ['speed is synchronously sampled, not the leaderboard threaded speedometer',
                'frame and actor API readings do not establish atomic simulator state',
                'this controlled scene does not validate sensor internals, VAD/PDM or training labels']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.run_dir)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

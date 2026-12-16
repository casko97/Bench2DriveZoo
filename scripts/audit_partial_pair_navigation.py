#!/usr/bin/env python3
"""Compare source and reconstructed navigation before and at the handoff."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--all-samples', action='store_true', help='compare the full recorded-control window')
    args = p.parse_args()
    raw = args.pair.read_bytes()
    pair = json.loads(raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or not pair.get('has_navigation_and_actor_observations')):
        raise ValueError('unsupported paired navigation manifest')
    samples = pair['samples'] if args.all_samples else [r for r in pair['samples'] if r['relative_time_seconds'] <= 0.]
    if (args.all_samples and any(r['reconstructed']['policy'] != 'recorded_source_control' for r in samples)):
        raise ValueError('full-window navigation comparison requires recorded ego controls')
    if len(samples) != (41 if args.all_samples else 11) or any(b['original_source_frame'] != a['original_source_frame']+2 for a, b in zip(samples, samples[1:])):
        raise ValueError('expected consecutive 10 Hz samples')
    rows = []
    for sample in samples:
        source = sample['original']['policy_context']['sensor_values']
        target = sample['reconstructed']['navigation']
        if any(source[name]['frame'] != sample['original_source_frame'] or target[name]['frame'] != sample['target_frame']
               for name in ('GPS', 'IMU')):
            raise ValueError('navigation frame mismatch')
        a, b = source['GPS']['value'], target['GPS']['values']
        if len(a) != 3 or len(b) != 3:
            raise ValueError('invalid GNSS coordinates')
        lat = math.radians((a[0]+b[0])/2.)
        north = math.radians(b[0]-a[0]) * 6371000.
        east = math.radians(b[1]-a[1]) * 6371000. * math.cos(lat)
        altitude = b[2]-a[2]
        imu_a, imu_b = source['IMU']['value'], target['IMU']['values']
        if len(imu_a) != 7 or len(imu_b) != 7:
            raise ValueError('invalid IMU values')
        speed = float(source['SPEED']['value']['speed'])
        target_speed = sample['reconstructed']['sampled_forward_speed_mps']
        rows.append({'relative_time_seconds': sample['relative_time_seconds'], 'source_frame': sample['original_source_frame'],
                     'horizontal_gnss_distance_m': math.hypot(north, east), 'altitude_difference_m': altitude,
                     'acceleration_difference_mps2': math.dist(imu_a[:3], imu_b[:3]),
                     'gyroscope_difference_radps': math.dist(imu_a[3:6], imu_b[3:6]),
                     'compass_difference_rad': abs((imu_a[6]-imu_b[6]+math.pi) % (2*math.pi)-math.pi),
                     'source_speed_mps': speed, 'target_sampled_speed_mps': target_speed,
                     'speed_difference_mps': abs(speed-target_speed)})
    keys = ('horizontal_gnss_distance_m', 'acceleration_difference_mps2', 'gyroscope_difference_radps',
            'compass_difference_rad', 'speed_difference_mps')
    report = {'scope': ('sampled source versus reconstructed navigation across recorded-control window; diagnostic only'
                        if args.all_samples else 'sampled source versus reconstructed navigation up to the handoff; diagnostic only'),
              'pair_sha256': hashlib.sha256(raw).hexdigest(), 'samples': rows,
              'maximums': {key: max(r[key] for r in rows) for key in keys}, 'training_ready': False,
              'limitations': ['GNSS horizontal distance is a local spherical approximation',
                  'independent sensor noise can cause differences despite matching ego motion',
                  'target speed is snapshot-derived, not the benchmark threaded speedometer',
                  'matching inputs do not establish full scenario or training-data validity']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'maximums': report['maximums'], 'training_ready': False}))


if __name__ == '__main__':
    main()

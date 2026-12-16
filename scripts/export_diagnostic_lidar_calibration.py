#!/usr/bin/env python3
"""Export modeled LiDAR calibration for a verified diagnostic event pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.openloop_lidar_calibration import mini_lidar_to_ego, predicted_mini_world_to_lidar
from feedback_pipeline.vad_observation_replay import read_window


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-trace', 'target-trace', 'feedback-data', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    pair = json.loads(args.pair.read_text())
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or pair.get('training_ready') is not False or
            pair.get('includes_lidar') is not True or pair['source_trace_sha256'] != digest(args.source_trace) or
            pair['target_trace_sha256'] != digest(args.target_trace)):
        raise ValueError('pair or trace digest mismatch')
    _, source_frames, source_settings = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if (source_settings.get('diagnostic_lidar') is not True or settings.get('diagnostic_lidar') is not True or
            settings.get('control_replay_source_sha256') != pair['source_trace_sha256']):
        raise ValueError('LiDAR trace provenance mismatch')
    window = read_window(args.feedback_data, pair['window_id'])
    specs = [s for s in window['training_round']['configuration']['sensors'] if s.get('id') == 'LIDAR_TOP']
    if len(specs) != 1:
        raise ValueError('source LiDAR configuration missing or ambiguous')
    spec = specs[0]
    stored = {r['frame_number']: r for r in window['frames']}
    source_world = {r['frame']: r for r in source_frames}
    target_world = {r['frame']: r for r in target_frames}
    markers = {r['frame']: r for r in target if r['kind'] == 'diagnostic_pdm_video_frame'}
    samples = []
    for item in pair['frames']:
        sf, tf = item['source_frame'], item['target_frame']
        a, b = source_world[sf], target_world[tf]
        if (markers.get(tf, {}).get('source_frame') != sf or a['end_frame'] != sf or b['end_frame'] != tf or
                a['failures'] or b['failures']):
            raise ValueError('frame mapping or world observation invalid')
        source_ego = stored[sf]['ego_state']
        a_ego = next(x for x in a['actors'] if x['id'] == a['ego_id'])
        if source_ego['id'] != a['ego_id'] or source_ego['type'] != a_ego['type']:
            raise ValueError('source ego identity differs')
        loc = source_ego['location']
        rot = source_ego['rotation_degrees']
        if (math.dist([loc[k] for k in ('x', 'y', 'z')], a_ego['transform']['location']) > .05 or
                max(abs((rot[k]-v+180)%360-180) for k, v in zip(('pitch', 'yaw', 'roll'),
                    a_ego['transform']['rotation'])) > .5):
            raise ValueError('source ego pose differs from trace')
        ego = next(x for x in b['actors'] if x['id'] == b['ego_id'])
        target_loc = dict(zip(('x', 'y', 'z'), ego['transform']['location']))
        target_rot = dict(zip(('pitch', 'yaw', 'roll'), ego['transform']['rotation']))
        samples.append({'source_frame': sf, 'target_frame': tf, 'relative_seconds': item['relative_seconds'],
            'original_world2lidar_predicted': predicted_mini_world_to_lidar(spec, loc, rot).tolist(),
            'diagnostic_world2lidar_predicted': predicted_mini_world_to_lidar(spec, target_loc, target_rot).tolist()})
    report = {'schema': 'feedback-diagnostic-lidar-calibration-v1', 'training_ready': False,
              'pair_sha256': digest(args.pair), 'lidar2ego': mini_lidar_to_ego(spec).tolist(),
              'source_sensor_spec': spec, 'samples': samples,
              'limitations': ['target mount is assumed equal to the recorded source configuration',
                  'world2lidar is predicted from sampled ego pose and rigid mount, not measured at cast time',
                  'raw captured clouds are in CARLA sensor coordinates, not the mini LAZ coordinate representation',
                  'point counts, LiDAR sweep equivalence and dataset acceptance are not established']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'output': str(args.output), 'training_ready': False}))


if __name__ == '__main__':
    main()

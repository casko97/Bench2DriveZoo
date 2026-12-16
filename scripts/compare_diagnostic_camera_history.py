#!/usr/bin/env python3
"""Compare original and diagnostic pre-handoff observations; never accept them."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.replay_candidate_images import CAMERAS

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--capture', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
parser.add_argument('--diagnostic-boundary-source-frame', type=int,
                    help='explicitly inspect a handoff other than the stored candidate')
parser.add_argument('--include-boundary', action='store_true', help='also compare the handoff sensor frame')
args = parser.parse_args()
bundle = json.loads(args.source_bundle.read_text())
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
source, source_world, _ = read_trace(args.source_trace)
if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != digest:
    raise ValueError('source trace changed while reading')
target, target_world, settings = read_trace(args.target_trace)
if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or bundle.get('trace_sha256') != digest or
        settings.get('control_replay_source_sha256') != digest):
    raise ValueError('source bundle or replay trace digest mismatch')
summary = json.loads((args.capture / 'summary.json').read_text())
rows = [json.loads(line) for line in (args.capture / 'frames.jsonl').read_text().splitlines()]
boundary = (bundle['candidate_frame'] if args.diagnostic_boundary_source_frame is None
            else args.diagnostic_boundary_source_frame)
if (summary.get('status') != 'complete' or summary.get('training_ready') is not False or
        summary.get('boundary_source_frame') != boundary or len(rows) != summary['frames']):
    raise ValueError('diagnostic capture is incomplete or has a different boundary')
history = [row for row in rows if row['policy'] == 'recorded_source_control']
if (not history or [row['source_frame'] for row in history] !=
        list(range(history[0]['source_frame'], boundary))):
    raise ValueError('history does not end immediately before the candidate')
selected = list(history)
if args.include_boundary:
    boundary_rows = [r for r in rows if r.get('source_frame') == boundary and r.get('policy') == 'pdm']
    handoffs = [r for r in target if r.get('kind') == 'diagnostic_pdm_start' and
                r.get('source_frame') == boundary and r.get('training_ready') is False]
    if len(boundary_rows) != 1 or len(handoffs) != 1 or boundary_rows[0]['target_frame'] != handoffs[0]['frame']:
        raise ValueError('diagnostic boundary missing or ambiguous')
    selected += boundary_rows
source_frames = {r['frame']: r for r in source_world}
target_frames = {r['frame']: r for r in target_world}
source_obs = {r['frame']: r for r in source if r['kind'] == 'observation'}
target_obs = {r['frame']: r for r in target if r['kind'] == 'observation'}
markers = {r['frame']: r for r in target if r['kind'] == 'replayed_control'}
camera_stats = {name: [] for name in CAMERAS}
actor_stats = {'matched_observations': 0, 'frames_with_id_set_difference': 0, 'type_role_mismatches': 0,
               'max_absolute_errors': {key: 0. for key in ('position_m', 'rotation_degrees', 'velocity_mps',
                                                             'angular_velocity_degps', 'acceleration_mps2')}}
light_differences, weather_differences = 0, 0
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    window = store.get(bundle['window_id'])
    frame_records = {frame.frame_number: frame for frame in (store.get(key) for key in window.frame_ids)}
    for row in selected:
        sf, tf = row['source_frame'], row['target_frame']
        if sf != boundary and markers.get(tf, {}).get('source_frame') != sf:
            raise ValueError('history frame missing recorded-control replay marker')
        a, b = source_frames[sf], target_frames[tf]
        left, right = ({actor['id']: actor for actor in frame['actors']} for frame in (a, b))
        if len(left) != len(a['actors']) or len(right) != len(b['actors']):
            raise ValueError('duplicate actor ids')
        actor_stats['frames_with_id_set_difference'] += int(set(left) != set(right))
        for actor_id in left.keys() & right.keys():
            x, y = left[actor_id], right[actor_id]
            actor_stats['matched_observations'] += 1
            actor_stats['type_role_mismatches'] += int((x['type'], x['role']) != (y['type'], y['role']))
            for name, av, bv in (('position_m', x['transform']['location'], y['transform']['location']),
                    ('rotation_degrees', x['transform']['rotation'], y['transform']['rotation']),
                    ('velocity_mps', x['velocity'], y['velocity']),
                    ('angular_velocity_degps', x['angular_velocity'], y['angular_velocity']),
                    ('acceleration_mps2', x['acceleration'], y['acceleration'])):
                actor_stats['max_absolute_errors'][name] = max(actor_stats['max_absolute_errors'][name],
                                                               max(abs(v-w) for v, w in zip(av, bv)))
        lights_a = {v['id']: (v['state'], v['frozen']) for v in a['traffic_lights']}
        lights_b = {v['id']: (v['state'], v['frozen']) for v in b['traffic_lights']}
        light_differences += int(lights_a != lights_b)
        weather_differences += int(a['weather'] != b['weather'])
        frame_record = frame_records[sf]
        for name in CAMERAS:
            source_data = store.read_artifact(frame_record.artifacts[name])
            item = row['cameras'][name]
            if item['file'] != '{:08d}_{}.png'.format(sf, name):
                raise ValueError('invalid diagnostic image filename')
            target_data = (args.capture / item['file']).read_bytes()
            if hashlib.sha256(target_data).hexdigest() != item['png_sha256']:
                raise ValueError('diagnostic PNG digest mismatch')
            source_image = cv2.imdecode(np.frombuffer(source_data, np.uint8), cv2.IMREAD_UNCHANGED)
            target_image = cv2.imdecode(np.frombuffer(target_data, np.uint8), cv2.IMREAD_UNCHANGED)
            if source_image is None or target_image is None or source_image.shape != target_image.shape:
                raise ValueError('camera image shapes differ')
            source_hash = hashlib.sha256(source_image.tobytes()).hexdigest()
            target_hash = hashlib.sha256(target_image.tobytes()).hexdigest()
            if (source_hash != source_obs[sf]['sensors'][name]['sha256'] or
                    target_hash != target_obs[tf]['sensors'][name]['sha256'] or target_hash != item['raw_sha256']):
                raise ValueError('decoded camera bytes differ from trace')
            difference = np.abs(source_image[:, :, :3].astype(np.int16) - target_image[:, :, :3].astype(np.int16))
            camera_stats[name].append({'source_frame': sf, 'mean_absolute_bgr': float(difference.mean()),
                'fraction_pixels_differing': float(np.any(difference != 0, axis=2).mean()),
                'maximum_channel_difference': int(difference.max()), 'exact_match': source_hash == target_hash})
result = {'scope': 'recorded-control history and optional boundary comparison; no common-start or training acceptance',
          'training_ready': False, 'frames': len(selected), 'first_source_frame': selected[0]['source_frame'],
          'last_source_frame': selected[-1]['source_frame'], 'camera_observations': camera_stats,
          'stored_candidate_frame': bundle['candidate_frame'], 'diagnostic_boundary_source_frame': boundary,
          'includes_boundary': args.include_boundary,
          'same_id_actor_observations': actor_stats, 'frames_with_traffic_light_state_difference': light_differences,
          'frames_with_weather_difference': weather_differences,
          'limitations': ['same-ID/type/role actor pairing does not prove identity',
                          'pixel differences do not establish or refute model-input equivalence',
                          'camera capture-time pose, hidden simulator state and scenario state remain unvalidated']}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(result, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'frames': len(selected),
                  'camera_pairs_verified': len(selected) * len(CAMERAS), 'training_ready': False}))

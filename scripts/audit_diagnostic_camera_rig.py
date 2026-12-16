#!/usr/bin/env python3
"""Compare diagnostic snapshot camera poses with ego pose and configured mounts."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.replay_candidate_images import CAMERAS

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--capture', required=True, type=Path)
parser.add_argument('--trace', required=True, type=Path)
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
bundle = json.loads(args.source_bundle.read_text())
records, frames, settings = read_trace(args.trace)
if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or
        settings.get('control_replay_source_sha256') != bundle.get('trace_sha256')):
    raise ValueError('source bundle and replay digest differ')
summary = json.loads((args.capture / 'summary.json').read_text())
rows = [json.loads(line) for line in (args.capture / 'frames.jsonl').read_text().splitlines()]
if (summary.get('status') != 'complete' or summary.get('training_ready') is not False or
        len(rows) != summary['frames']):
    raise ValueError('diagnostic capture is incomplete')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(bundle['anchor_id'])
    trigger = store.get(anchor.trigger_id)
    run = store.get(trigger.run_id)
    configs = {item['id']: item for item in store.get(run.round_id).configuration['sensors']}
world_frames = {item['frame']: item for item in frames}
stats = {name: {'count': 0, 'unavailable': 0, 'max_translation_error_m': 0.,
                'max_rotation_error_deg': 0., 'actor_ids': set()} for name in CAMERAS}
for row in rows:
    frame = row['target_frame']
    snap = world_frames[frame]
    egos = [actor for actor in snap['actors'] if actor['id'] == snap['ego_id']]
    if len(egos) != 1 or snap.get('end_frame') != frame:
        raise ValueError('ego snapshot is missing or spans frames')
    state = egos[0]['transform']
    ego = carla_transform_matrix(dict(zip(('x', 'y', 'z'), state['location'])),
                                 dict(zip(('pitch', 'yaw', 'roll'), state['rotation'])))
    for name in CAMERAS:
        pose, spec, stat = row['camera_pose_observations'][name], configs[name], stats[name]
        if pose['sensor_frame'] != frame or pose['snapshot_frame'] != frame:
            raise ValueError('camera snapshot frame differs')
        if pose['status'] != 'observed_snapshot':
            stat['unavailable'] += 1
            continue
        mount = carla_transform_matrix({k: spec[k] for k in ('x', 'y', 'z')},
                                       {k: spec[k] for k in ('pitch', 'roll', 'yaw')})
        predicted = ego @ mount
        observed = carla_transform_matrix(pose['location'], pose['rotation_degrees'])
        distance = float(np.linalg.norm(predicted[:3, 3] - observed[:3, 3]))
        cosine = float(np.clip((np.trace(predicted[:3, :3].T @ observed[:3, :3]) - 1.) / 2., -1., 1.))
        angle = math.degrees(math.acos(cosine))
        stat['count'] += 1
        stat['actor_ids'].add(pose['actor_id'])
        stat['max_translation_error_m'] = max(stat['max_translation_error_m'], distance)
        stat['max_rotation_error_deg'] = max(stat['max_rotation_error_deg'], angle)
for stat in stats.values():
    stat['actor_ids'] = sorted(stat['actor_ids'])
report = {'scope': 'snapshot camera actors vs source-configured rigid mounts; not renderer-pose validation',
          'training_ready': False, 'frames': len(rows), 'cameras': stats,
          'limitations': ['source-run sensor configuration is assumed for the diagnostic replay',
                          'snapshot/image frame equality does not prove render-time pose equality',
                          'no scenario, route, collision or training acceptance']}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'frames': len(rows),
                  'unavailable': sum(stat['unavailable'] for stat in stats.values())}))

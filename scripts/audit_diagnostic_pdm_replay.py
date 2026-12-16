#!/usr/bin/env python3
"""Audit a recorded-control prefix and diagnostic PDM handoff; never accept it."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
source, source_world, _ = read_trace(args.source_trace)
if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != digest:
    raise ValueError('source trace changed while reading')
target, target_world, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != digest:
    raise ValueError('replay source mismatch')
source_commands = {r['frame']: r for r in source if r['kind'] == 'submitted_control'}
target_commands = {r['frame']: r for r in target if r['kind'] == 'submitted_control'}
prefix = [r for r in target if r['kind'] == 'replayed_control']
pdm = [r for r in target if r['kind'] == 'diagnostic_pdm_control']
starts = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
if (len(starts) != 1 or not prefix or not pdm or
        starts[0]['frame'] != pdm[0]['frame'] or starts[0]['source_frame'] != pdm[0]['source_frame'] or
        prefix[-1]['source_frame'] + 1 != pdm[0]['source_frame'] or
        any(b['source_frame'] != a['source_frame'] + 1 or b['frame'] != a['frame'] + 1
            for a, b in zip(prefix + pdm, (prefix + pdm)[1:]))):
    raise ValueError('prefix or diagnostic PDM frame sequence is incomplete')
if any(source_commands[r['source_frame']]['submitted_command'] != target_commands[r['frame']]['submitted_command'] for r in prefix):
    raise ValueError('replayed prefix commands differ')
if any(r['training_ready'] is not False or r['control'] != target_commands[r['frame']]['submitted_command'] for r in pdm):
    raise ValueError('PDM controls differ from wrapper-submitted commands')
source_frames = {r['frame']: r for r in source_world}
target_frames = {r['frame']: r for r in target_world}
original = source_frames[pdm[0]['source_frame']]
reconstructed = target_frames[pdm[0]['frame']]
left, right = ({r['id']: r for r in row['actors']} for row in (original, reconstructed))
if len(left) != len(original['actors']) or len(right) != len(reconstructed['actors']):
    raise ValueError('duplicate actor ids')
matched = set(left) & set(right)
types_differ = sum((left[i]['type'], left[i]['role']) != (right[i]['type'], right[i]['role']) for i in matched)
fields = {'position_m': lambda a: a['transform']['location'], 'rotation_degrees': lambda a: a['transform']['rotation'],
          'velocity_mps': lambda a: a['velocity'], 'angular_velocity_degps': lambda a: a['angular_velocity'],
          'acceleration_mps2': lambda a: a['acceleration']}
errors = {name: max((max(abs(x-y) for x, y in zip(getter(left[i]), getter(right[i]))) for i in matched), default=0.)
          for name, getter in fields.items()}
ego = reconstructed['ego_id']
first = right[ego]['transform']['location']
last = next(row for row in target_frames[pdm[-1]['frame']]['actors'] if row['id'] == ego)['transform']['location']
report = {'scope': 'diagnostic replay observations; no acceptance or training validation', 'training_ready': False,
          'source_trace_sha256': digest, 'candidate_source_frame': pdm[0]['source_frame'],
          'candidate_target_frame': pdm[0]['frame'], 'prefix_controls': len(prefix), 'pdm_controls': len(pdm),
          'source_actor_ids': len(left), 'target_actor_ids': len(right), 'actor_id_sets_match': set(left) == set(right),
          'same_id_type_role_mismatches': types_differ, 'same_id_actor_max_absolute_errors': errors,
          'ego_displacement_to_last_control_frame_m': math.dist(first, last),
          'first_pdm_control': pdm[0]['control'], 'pdm_start': starts[0],
          'limitations': ['same-id pairing does not prove actor identity', 'camera inputs differ',
                          'scenario and hidden state are not validated', 'no collision or safety acceptance',
                          'the final applied control has no subsequent state in this report']}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'prefix_controls': len(prefix), 'pdm_controls': len(pdm),
                  'training_ready': False}))

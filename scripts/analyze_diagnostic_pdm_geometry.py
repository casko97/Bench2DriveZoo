#!/usr/bin/env python3
"""Analyze paired source and PDM trace geometry without a safety verdict."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_route_geometry import inspect_route_geometry
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    args = parser.parse_args()
    digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    source, source_frames, _ = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != digest:
        raise ValueError('source trace changed while reading')
    if settings.get('control_replay_source_sha256') != digest:
        raise ValueError('target references a different source trace')
    route = [r['route'] for r in source if r['kind'] == 'dense_route']
    starts = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
    pdm = [r for r in target if r['kind'] == 'diagnostic_pdm_control']
    submitted = {r['frame']: r for r in target if r['kind'] == 'submitted_control'}
    if len(route) != 1 or len(starts) != 1 or not pdm:
        raise ValueError('missing or ambiguous route, handoff, or controls')
    if (starts[0]['frame'] != pdm[0]['frame'] or starts[0]['source_frame'] != pdm[0]['source_frame'] or
            any(b['frame'] != a['frame'] + 1 or b['source_frame'] != a['source_frame'] + 1
                for a, b in zip(pdm, pdm[1:])) or
            any(r['training_ready'] is not False or r['control'] != submitted[r['frame']]['submitted_command']
                for r in pdm)):
        raise ValueError('invalid PDM frame sequence or submitted controls')
    sf = {r['frame']: r for r in source_frames}
    tf = {r['frame']: r for r in target_frames}
    def observe(frame):
        ego = next(a for a in frame['actors'] if a['id'] == frame['ego_id'])
        position = ego['transform']['location']
        yaw = ego['transform']['rotation'][1]
        projected = inspect_route_geometry(route[0], position, yaw)
        vehicles = [a for a in frame['actors'] if a['id'] != ego['id'] and a['type'].startswith('vehicle.')]
        nearest = min(((math.dist(position[:2], a['transform']['location'][:2]), a['id'], a['type'])
                       for a in vehicles), default=None)
        return {'position': position, 'yaw_degrees': yaw, 'speed_mps': math.hypot(*ego['velocity'][:2]),
                'route': projected['closest'], 'route_ambiguous': projected['ambiguous'],
                'nearest_vehicle_center_xy': None if nearest is None else
                    {'distance_m': nearest[0], 'id': nearest[1], 'type': nearest[2]}}
    rows = []
    for r in pdm:
        original, candidate = observe(sf[r['source_frame']]), observe(tf[r['frame']])
        diag = r.get('policy_diagnostic') or {}
        rows.append({'source_frame': r['source_frame'], 'target_frame': r['frame'],
            'source': original, 'pdm': candidate, 'pdm_control': r['control'],
            'policy': {k: diag.get(k) for k in ('aim_wp', 'angle', 'speed', 'target_speed', 'speed_reduced_by_obj_type',
                       'vehicle_hazard', 'vehicle_affecting_id', 'light_hazard', 'walker_hazard', 'brake')},
            'source_pdm_separation_xy_m': math.dist(original['position'][:2], candidate['position'][:2])})
    def summarize(key):
        positions = [r[key] for r in rows]
        return {'max_route_distance_m': max(x['route']['lateral_distance_m'] for x in positions),
            'max_route_heading_error_degrees': max(x['route']['heading_error_degrees'] for x in positions),
            'min_route_progress_m': min(x['route']['progress_m'] for x in positions),
            'max_route_progress_m': max(x['route']['progress_m'] for x in positions),
            'ambiguous_route_frames': sum(x['route_ambiguous'] for x in positions),
            'max_speed_mps': max(x['speed_mps'] for x in positions),
            'min_vehicle_center_distance_m': min((x['nearest_vehicle_center_xy']['distance_m']
                for x in positions if x['nearest_vehicle_center_xy'] is not None), default=None)}
    report = {'scope': 'diagnostic XY route projections and actor-center distances; no safety verdict',
              'training_ready': False, 'source_trace_sha256': digest, 'frames': len(rows),
              'source': summarize('source'), 'pdm': summarize('pdm'),
              'max_source_pdm_separation_xy_m': max(x['source_pdm_separation_xy_m'] for x in rows),
              'full_steer_frames': sum(abs(x['pdm_control']['steer']) >= .999 for x in rows),
              'vehicle_hazard_frames': sum(x['policy']['vehicle_hazard'] is True for x in rows),
              'first': rows[0], 'last': rows[-1], 'per_frame': rows,
              'limitations': ['nearest route segment can be ambiguous or wrong at junctions',
                'vehicle-center distance is not clearance or collision detection',
                'the state after the final control is not recorded',
                'these measurements do not establish reconstruction, policy safety or training acceptance']}
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('per_frame', 'first', 'last')}))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Measure sampled PDM route geometry and dynamic-actor footprints, not safety."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_route_geometry import inspect_route_geometry
from feedback_pipeline.planar_actor_boxes import footprint, separating_axis_gap


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def box(actor):
    b = actor['bounding_box']
    def xyz(values):
        return dict(zip(('x', 'y', 'z'), values))
    return footprint({'transform': {'location': actor['location'], 'rotation': actor['rotation']}},
                     {'location': xyz(b['location']), 'extent': xyz(b['extent']),
                      'rotation_degrees': dict(zip(('pitch', 'yaw', 'roll'), b['rotation']))})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'probe', 'route', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--radius-m', type=float, default=30.)
    args = p.parse_args()
    if not math.isfinite(args.radius_m) or args.radius_m <= 0:
        raise ValueError('invalid radius')
    pair_raw, probe_raw, route_raw = (x.read_bytes() for x in (args.pair, args.probe, args.route))
    pair, probe, route = json.loads(pair_raw), json.loads(probe_raw), json.loads(route_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or pair.get('probe_sha256') != sha(probe_raw) or
            probe.get('status') != 'completed' or probe.get('training_ready') is not False or
            probe['pdm_provenance']['route_sha256'] != sha(route_raw)):
        raise ValueError('incompatible pair, probe or route')
    anchor = pair['candidate_source_frame']
    samples = [s for s in pair['samples'] if s['original_source_frame'] >= anchor]
    if [s['original_source_frame'] for s in samples] != list(range(anchor, anchor+61, 2)):
        raise ValueError('expected complete 10 Hz continuation')
    all_decisions = probe['pdm_decisions']
    decisions = all_decisions[:60]
    first = probe['camera_capture']['source_replay_frame']
    if len(decisions) != 60 or [x['source_frame'] for x in decisions] != list(range(first, first+60)):
        raise ValueError('incomplete 20 Hz PDM control horizon')
    for decision in decisions:
        c = decision['control']
        if any(type(c.get(k)) not in (int, float) or not math.isfinite(c[k]) for k in ('steer', 'throttle', 'brake')):
            raise ValueError('non-finite or absent control')
    target_ego_id = probe['ego_spawn']['target_actor_id']
    rows = []
    for sample in samples:
        data = sample['reconstructed']
        if data['policy'] != 'pdm':
            raise ValueError('unexpected continuation policy')
        source_decision = first + sample['original_source_frame'] - anchor
        index = source_decision - first
        terminal = (index == len(all_decisions) == 60 and data.get('terminal_without_decision') is True and
                    data.get('pdm_decision') is None and all_decisions[-1]['source_frame'] + 1 == source_decision and
                    all_decisions[-1]['target_frame'] + 1 == sample['target_frame'])
        if not terminal and (index >= len(all_decisions) or all_decisions[index]['source_frame'] != source_decision or
                all_decisions[index]['target_frame'] != sample['target_frame'] or
                data.get('pdm_decision') != all_decisions[index]):
            raise ValueError('paired PDM decision is not frame-aligned with probe')
        actors = {a['id']: a for a in data['actor_states']}
        if len(actors) != len(data['actor_states']) or target_ego_id not in actors:
            raise ValueError('missing or duplicate target actor')
        ego = actors[target_ego_id]
        if ego['location'] != data['ego_state']['location']:
            raise ValueError('ego pose differs between observations')
        projection = inspect_route_geometry(route, ego['location'], ego['rotation'][1])
        ego_box = box(ego)
        comparisons, missing = [], []
        for ident, actor in actors.items():
            if ident == target_ego_id or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                continue
            distance = math.dist(ego['location'][:2], actor['location'][:2])
            if distance > args.radius_m:
                continue
            try:
                gap = separating_axis_gap(ego_box, box(actor))
            except (KeyError, TypeError, ValueError, IndexError):
                missing.append({'id': ident, 'type': actor['type']})
                continue
            comparisons.append({'id': ident, 'type': actor['type'], 'center_distance_xy_m': distance,
                                'separating_axis_gap_m': gap})
        rows.append({'relative_time_seconds': sample['relative_time_seconds'], 'source_frame': sample['original_source_frame'],
                     'target_frame': sample['target_frame'], 'route': projection['closest'],
                     'route_ambiguous': projection['ambiguous'], 'speed_mps': math.hypot(*ego['velocity'][:2]),
                     'actors': comparisons, 'missing_boxes': missing})
    all_actors = [a for row in rows for a in row['actors']]
    report = {'scope': 'sampled PDM route and dynamic actor footprints; not a collision or safety verdict',
              'training_ready': False, 'pair_sha256': sha(pair_raw), 'probe_sha256': sha(probe_raw),
              'route_sha256': sha(route_raw), 'radius_m': args.radius_m, 'sampled_states': len(rows),
              'controls_covering_horizon': len(decisions),
              'route_max_distance_m': max(r['route']['lateral_distance_m'] for r in rows),
              'route_progress_m': [rows[0]['route']['progress_m'], rows[-1]['route']['progress_m']],
              'ambiguous_route_samples': sum(r['route_ambiguous'] for r in rows),
              'max_speed_mps': max(r['speed_mps'] for r in rows),
              'saturated_steering_requests': sum(abs(d['control']['steer']) >= .999 for d in decisions),
              'outside_nominal_control_range': [d['source_frame'] for d in decisions if
                  abs(d['control']['steer']) > 1 or not 0 <= d['control']['throttle'] <= 1 or not 0 <= d['control']['brake'] <= 1],
              'dynamic_actor_observations': len(all_actors),
              'overlap_samples': [r['source_frame'] for r in rows if any(a['separating_axis_gap_m'] == 0 for a in r['actors'])],
              'frames_with_missing_boxes': sum(bool(r['missing_boxes']) for r in rows),
              'minimum_separating_axis_gap_m': min((a['separating_axis_gap_m'] for a in all_actors), default=None),
              'samples': rows,
              'limitations': ['10 Hz sampled rectangles omit between-sample interactions, pitch, roll and vertical separation',
                  'static props, map geometry and traffic infractions are not assessed',
                  'rectangle axis gap is not Euclidean clearance or collision detection',
                  'nearest route segment can be ambiguous and is not a lane-compliance check',
                  'vehicle dynamics feasibility and collision sensor completeness are not established',
                  'reconstruction and PDM training acceptance remain unresolved']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: value for key, value in report.items() if key not in ('samples', 'limitations')}))


if __name__ == '__main__':
    main()

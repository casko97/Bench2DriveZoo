#!/usr/bin/env python3
"""Estimate ego/actor planar overlaps using source-window boxes and trace poses."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.planar_actor_boxes import footprint, separating_axis_gap
from feedback_pipeline.vad_observation_replay import read_window


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'source-bundle', 'feedback-data', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--radius', type=float, default=30.)
    args = p.parse_args()
    if not math.isfinite(args.radius) or args.radius <= 0:
        raise ValueError('invalid radius')
    bundle = json.loads(args.source_bundle.read_text())
    digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    if digest != bundle['trace_sha256']:
        raise ValueError('source bundle trace mismatch')
    source, source_frames, _ = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != digest:
        raise ValueError('target trace source mismatch')
    window = read_window(args.feedback_data, bundle['window_id'])
    stored = {r['frame_number']: r for r in window['frames']}
    sf = {r['frame']: r for r in source_frames}
    tf = {r['frame']: r for r in target_frames}
    pdm = [r for r in target if r['kind'] == 'diagnostic_pdm_control']
    starts = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
    if (len(starts) != 1 or not pdm or pdm[0]['source_frame'] != bundle['candidate_frame'] or
            pdm[0]['frame'] != starts[0]['frame'] or
            any(b['source_frame'] != a['source_frame']+1 or b['frame'] != a['frame']+1
                for a, b in zip(pdm, pdm[1:])) or any(r.get('training_ready') is not False for r in pdm)):
        raise ValueError('invalid PDM diagnostic sequence')
    rows = []
    for request in pdm:
        n = request['source_frame']
        source_frame, target_frame, frame = sf[n], tf[request['frame']], stored[n]
        saved = {a['id']: a for a in [frame['ego_state']] + frame['actor_states']}
        if len(saved) != 1 + len(frame['actor_states']):
            raise ValueError('duplicate saved actor id')
        source_actors = {a['id']: a for a in source_frame['actors']}
        def summarize(trace_frame):
            actors = {a['id']: a for a in trace_frame['actors']}
            ego = actors[trace_frame['ego_id']]
            reference = saved.get(ego['id'])
            source_ego = source_actors.get(ego['id'])
            if (reference is None or source_ego is None or reference['type'] != ego['type'] or
                    source_ego['type'] != ego['type'] or source_ego['role'] != ego['role']):
                raise ValueError('missing or incompatible ego box')
            loc = reference['location']
            if math.dist([loc['x'], loc['y'], loc['z']], source_ego['transform']['location']) > .05:
                raise ValueError('saved ego pose does not match source trace')
            ego_box = footprint(ego, reference['bounding_box'])
            missing, evaluated, overlaps, min_gap = [], 0, [], None
            for actor in actors.values():
                if actor['id'] == ego['id'] or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                    continue
                if math.dist(actor['transform']['location'][:2], ego['transform']['location'][:2]) > args.radius:
                    continue
                ref = saved.get(actor['id'])
                src = source_actors.get(actor['id'])
                if ref is None or src is None or ref['type'] != actor['type'] or src['type'] != actor['type'] or src['role'] != actor['role']:
                    missing.append({'id': actor['id'], 'type': actor['type']})
                    continue
                loc = ref['location']
                if math.dist([loc['x'], loc['y'], loc['z']], src['transform']['location']) > .05:
                    raise ValueError('saved actor pose does not match source trace')
                gap = separating_axis_gap(ego_box, footprint(actor, ref['bounding_box']))
                evaluated += 1
                min_gap = gap if min_gap is None else min(min_gap, gap)
                if gap == 0:
                    overlaps.append({'id': actor['id'], 'type': actor['type']})
            return {'evaluated_actors': evaluated, 'missing': missing,
                    'min_separating_axis_gap_m': min_gap, 'planar_overlaps': overlaps}
        rows.append({'source_frame': n, 'target_frame': request['frame'],
                     'source': summarize(source_frame), 'pdm': summarize(target_frame)})
    def summary(kind):
        states = [r[kind] for r in rows]
        return {'frames_with_overlaps': sum(bool(x['planar_overlaps']) for x in states),
                'frames_with_missing_boxes': sum(bool(x['missing']) for x in states),
                'actor_observations_evaluated': sum(x['evaluated_actors'] for x in states),
                'minimum_axis_gap_m': min((x['min_separating_axis_gap_m'] for x in states
                                            if x['min_separating_axis_gap_m'] is not None), default=None)}
    result = {'scope': 'sampled 2D ego/vehicle and pedestrian bounding rectangles, not collision detection',
              'training_ready': False, 'frames': len(rows), 'radius_m': args.radius,
              'source_trace_sha256': digest, 'source': summary('source'), 'pdm': summary('pdm'),
              'per_frame': rows, 'limitations': ['source boxes assigned to replay actors by ID, type and role; identity is not proven',
                'source window box observations are not atomic', 'pitch, roll and vertical separation are ignored',
                'axis gap is not Euclidean clearance', 'static props and geometry are not evaluated',
                'contacts between ticks and after the final control are not observed',
                'missing boxes prevent a complete overlap assessment', 'no safety or reconstruction acceptance']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'per_frame'}))


if __name__ == '__main__':
    main()

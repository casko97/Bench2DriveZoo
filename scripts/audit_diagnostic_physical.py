#!/usr/bin/env python3
"""Summarize live sampled boxes and projected waypoints, without accepting a rollout."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.planar_actor_boxes import footprint, separating_axis_gap


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--radius', type=float, default=30.)
    args = p.parse_args()
    if not math.isfinite(args.radius) or args.radius <= 0:
        raise ValueError('invalid radius')
    records, frames, _ = read_trace(args.trace)
    starts = [r for r in records if r['kind'] == 'diagnostic_pdm_start']
    controls = [r for r in records if r['kind'] == 'diagnostic_pdm_control']
    observations = [r for r in records if r['kind'] == 'diagnostic_physical_observation']
    frames = {r['frame']: r for r in frames}
    if len(starts) != 1 or not controls:
        raise ValueError('missing or ambiguous diagnostic handoff')
    by_frame = {r['frame']: r for r in observations}
    if len(by_frame) != len(observations):
        raise ValueError('duplicate physical observation')
    rows = []
    for control in controls:
        frame_id = control['frame']
        obs, frame = by_frame[frame_id], frames[frame_id]
        if (obs['source_frame'] != control['source_frame'] or obs['schema'] != 'feedback-diagnostic-physical-v1' or
                obs['training_ready'] is not False or not obs['same_frame'] or obs['failures'] or
                obs['ego_id'] != frame['ego_id'] or frame['end_frame'] != frame_id):
            raise ValueError('incomplete or inconsistent physical observation')
        boxes = {a['id']: a for a in obs['actors']}
        actors = {a['id']: a for a in frame['actors']}
        if len(boxes) != len(obs['actors']) or len(actors) != len(frame['actors']):
            raise ValueError('duplicate actor id')
        ego = actors[obs['ego_id']]
        if ego['id'] not in boxes or boxes[ego['id']]['type'] != ego['type']:
            raise ValueError('ego bounding box unavailable')
        ego_box = footprint(ego, boxes[ego['id']]['bounding_box'])
        missing, overlaps, checked, minimum = [], [], 0, None
        for actor in actors.values():
            if actor['id'] == ego['id'] or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                continue
            if math.dist(actor['transform']['location'][:2], ego['transform']['location'][:2]) > args.radius:
                continue
            box = boxes.get(actor['id'])
            if box is None or box['type'] != actor['type'] or box['role'] != actor['role']:
                missing.append({'id': actor['id'], 'type': actor['type']})
                continue
            gap = separating_axis_gap(ego_box, footprint(actor, box['bounding_box']))
            checked += 1
            minimum = gap if minimum is None else min(minimum, gap)
            if gap == 0:
                overlaps.append({'id': actor['id'], 'type': actor['type']})
        waypoint = obs['ego_projected_waypoint']
        if waypoint is None or waypoint['lane_width'] <= 0:
            raise ValueError('projected waypoint unavailable')
        yaw = math.radians(waypoint['rotation_degrees']['yaw'])
        normal = (-math.sin(yaw), math.cos(yaw))
        offset = ((ego_box['center'][0] - waypoint['location']['x']) * normal[0] +
                  (ego_box['center'][1] - waypoint['location']['y']) * normal[1])
        extent = sum(e * abs(a[0]*normal[0] + a[1]*normal[1])
                     for e, a in zip(ego_box['extents'], ego_box['axes']))
        rows.append({'source_frame': control['source_frame'], 'target_frame': frame_id,
            'checked_actors': checked, 'missing_boxes': missing, 'planar_overlaps': overlaps,
            'min_axis_gap_m': minimum, 'projected_waypoint': waypoint,
            'center_lateral_offset_m': offset, 'projected_half_extent_m': extent,
            'projected_footprint_exceeds_lane_width': abs(offset) + extent > waypoint['lane_width'] / 2})
    if any(b['target_frame'] != a['target_frame']+1 or b['source_frame'] != a['source_frame']+1
           for a, b in zip(rows, rows[1:])):
        raise ValueError('physical frames are not consecutive')
    report = {'scope': 'sampled direct 2D footprints and projected waypoint widths, not safety or lane compliance',
        'training_ready': False, 'frames': len(rows), 'first_source_frame': rows[0]['source_frame'],
        'last_source_frame': rows[-1]['source_frame'], 'radius_m': args.radius,
        'actor_observations_checked': sum(r['checked_actors'] for r in rows),
        'frames_with_missing_boxes': sum(bool(r['missing_boxes']) for r in rows),
        'frames_with_planar_overlap': sum(bool(r['planar_overlaps']) for r in rows),
        'minimum_axis_gap_m': min((r['min_axis_gap_m'] for r in rows if r['min_axis_gap_m'] is not None), default=None),
        'frames_projected_footprint_exceeds_lane_width': sum(r['projected_footprint_exceeds_lane_width'] for r in rows),
        'frames_in_junction': sum(r['projected_waypoint']['is_junction'] for r in rows),
        'per_frame': rows,
        'limitations': ['nearest projected driving waypoint is not a drivable-area or lane-boundary test',
          'actor and waypoint reads are not atomic even when frame numbers match',
          'footprints ignore pitch, roll, height, static obstacles and between-frame collisions',
          'separating-axis gap is not Euclidean clearance', 'no simulator reconstruction or safety acceptance']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'per_frame'}))


if __name__ == '__main__':
    main()

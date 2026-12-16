#!/usr/bin/env python3
"""Compare verified source/replay LiDAR sweeps at one diagnostic boundary."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

p = argparse.ArgumentParser(description=__doc__)
for arg in ('source-bundle', 'source-trace', 'target-trace', 'feedback-data', 'capture', 'output'):
    p.add_argument('--' + arg, required=True, type=Path)
args = p.parse_args()
bundle = json.loads(args.source_bundle.read_text())
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
if digest != bundle['trace_sha256']:
    raise ValueError('source trace mismatch')
source, _, source_settings = read_trace(args.source_trace)
target, _, target_settings = read_trace(args.target_trace)
if (target_settings.get('control_replay_source_sha256') != digest or
        source_settings.get('diagnostic_lidar') is not True or target_settings.get('diagnostic_lidar') is not True):
    raise ValueError('source or LiDAR configuration mismatch')
manifest = json.loads((args.capture / 'manifest.json').read_text())
sf, tf = manifest['source_frame'], manifest['target_frame']
if sf != bundle['candidate_frame']:
    raise ValueError('candidate frame mismatch')
markers = [r for r in target if r['kind'] == 'replayed_control' and r['frame'] == tf and r['source_frame'] == sf]
if len(markers) != 1:
    raise ValueError('candidate replay marker absent')
source_obs = [r for r in source if r['kind'] == 'observation' and r['frame'] == sf]
target_obs = [r for r in target if r['kind'] == 'observation' and r['frame'] == tf]
if len(source_obs) != 1 or len(target_obs) != 1:
    raise ValueError('candidate observation absent or ambiguous')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(bundle['anchor_id'])
    frame = store.get(anchor.frame_id)
    if frame.frame_number != sf:
        raise ValueError('source anchor frame mismatch')
    ref = frame.artifacts['LIDAR_TOP']
    left = decode_lidar_points(store.read_artifact(ref))
item = manifest['lidar']
if item['file'] != 'LIDAR_TOP.npy' or item['sensor_frame'] != tf:
    raise ValueError('invalid replay LiDAR artifact')
data = (args.capture / item['file']).read_bytes()
right = decode_lidar_points(data)
if hashlib.sha256(data).hexdigest() != item['npy_sha256']:
    raise ValueError('replay LiDAR artifact digest mismatch')
for points, observation, frame_number in ((left, source_obs[0], sf), (right, target_obs[0], tf)):
    obs = observation['sensors']['LIDAR_TOP']
    if (obs['frame'] != frame_number or obs['sha256'] != hashlib.sha256(points.tobytes()).hexdigest() or
            obs['shape'] != list(points.shape) or obs['dtype'] != str(points.dtype)):
        raise ValueError('decoded LiDAR differs from trace')
if item['raw_sha256'] != hashlib.sha256(right.tobytes()).hexdigest():
    raise ValueError('replay LiDAR raw digest mismatch')
if len(left) == 0 or len(right) == 0:
    raise ValueError('empty LiDAR sweep')
def distances(a, b):
    values = cKDTree(b[:, :3]).query(a[:, :3], k=1)[0]
    return {'mean_m': float(np.mean(values)), 'median_m': float(np.median(values)),
            'p95_m': float(np.quantile(values, .95)), 'p99_m': float(np.quantile(values, .99)),
            'max_m': float(np.max(values)), 'fraction_within_1cm': float(np.mean(values <= .01)),
            'fraction_within_10cm': float(np.mean(values <= .1))}
nearest = cKDTree(right[:, :3]).query(left[:, :3], k=1)[0]
source_range = np.linalg.norm(left[:, :3], axis=1)
target_range = np.linalg.norm(right[:, :3], axis=1)
if (source_range <= 0).any() or (target_range <= 0).any():
    raise ValueError('zero-length LiDAR ray')
source_direction = left[:, :3] / source_range[:, None]
target_direction = right[:, :3] / target_range[:, None]
chord, direction_index = cKDTree(target_direction).query(source_direction, k=1)
angular_distance = np.degrees(2 * np.arcsin(np.minimum(chord / 2, 1)))
unmatched = nearest > .1
direction_close = unmatched & (angular_distance < .01)
range_difference = np.abs(source_range - target_range[direction_index])
azimuth = np.degrees(np.arctan2(left[:, 1], left[:, 0]))
edges = np.linspace(-180., 180., 13)
angular_bins = []
for low, high in zip(edges, edges[1:]):
    selected = (azimuth >= low) & (azimuth < high)
    if selected.any():
        angular_bins.append({'start_degrees': float(low), 'end_degrees': float(high),
            'points': int(selected.sum()), 'fraction_over_10cm': float(np.mean(nearest[selected] > .1))})
report = {'scope': 'one synchronized LiDAR candidate, nearest-neighbor XYZ in sensor coordinates',
    'training_ready': False, 'source_frame': sf, 'target_frame': tf, 'source_points': len(left),
    'target_points': len(right), 'ordered_raw_equal': left.tobytes() == right.tobytes(),
    'source_to_target': distances(left, right), 'target_to_source': distances(right, left),
    'source_azimuth_bins': angular_bins,
    'direction_comparison_for_source_points_over_10cm': {
        'points': int(unmatched.sum()),
        'fraction_with_direction_within_0_01_degree': float(np.mean(angular_distance[unmatched] < .01)) if unmatched.any() else None,
        'median_angle_degrees': float(np.median(angular_distance[unmatched])) if unmatched.any() else None,
        'median_absolute_range_difference_m_for_close_directions': float(np.median(range_difference[direction_close])) if direction_close.any() else None,
        'fraction_target_closer_for_close_directions': float(np.mean(target_range[direction_index[direction_close]] < source_range[direction_close])) if direction_close.any() else None},
    'limitations': ['nearest neighbors are not ray correspondences', 'intensity differences are not measured',
        'no transform registration or renderer-time pose validation', 'one frame does not establish scan equivalence',
        'no common-start, scenario or training acceptance']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps(report))

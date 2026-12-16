#!/usr/bin/env python3
"""Compare a source event candidate with a reconstructed trace boundary."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import compare_common_start
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--target-frame', required=True, type=int)
parser.add_argument('--diagnostic-source-frame', type=int,
                    help='explicitly compare a diagnostic handoff instead of the stored candidate')
parser.add_argument('--actor-mapping', required=True, type=Path)
parser.add_argument('--light-mapping', required=True, type=Path)
parser.add_argument('--camera-pair-manifest', type=Path,
                    help='diagnostic event pair with saved camera pixels')
parser.add_argument('--camera-mean-limit', type=float, help='maximum BGR mean absolute difference, 0-255')
parser.add_argument('--camera-tile-limit', type=float, help='maximum 8x8 tile mean absolute difference, 0-255')
parser.add_argument('--weather-tolerance', type=float, help='override the per-field weather difference limit')
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
source = json.loads(args.source_bundle.read_text())
if source.get('schema') != 'feedback-benchmark-event-source-v1':
    raise ValueError('unsupported event source bundle')
source_frame = source['candidate_frame'] if args.diagnostic_source_frame is None else args.diagnostic_source_frame
selected = [row for row in source['ticks'] if row['frame'] == source_frame]
if len(selected) != 1:
    raise ValueError('source candidate is missing or ambiguous')
source_digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
if source.get('trace_sha256') != source_digest:
    raise ValueError('source trace digest differs from the event bundle')
source_records, source_frames, _ = read_trace(args.source_trace)
source_world = [row for row in source_frames if row.get('frame') == source_frame]
source_observations = [row for row in source_records if row.get('kind') == 'observation' and row.get('frame') == source_frame]
if len(source_world) != 1 or len(source_observations) != 1 or selected[0]['world'] != source_world[0] or selected[0]['observation'] != source_observations[0]:
    raise ValueError('source bundle candidate differs from the original trace')
records, frames, target_settings = read_trace(args.target_trace)
if args.diagnostic_source_frame is not None:
    handoffs = [r for r in records if r.get('kind') == 'diagnostic_pdm_start' and
                r.get('source_frame') == source_frame and r.get('frame') == args.target_frame and
                r.get('training_ready') is False]
    if target_settings.get('control_replay_source_sha256') != source_digest or len(handoffs) != 1:
        raise ValueError('diagnostic handoff or replay source mismatch')
world = [row for row in frames if row.get('frame') == args.target_frame]
observations = [row for row in records if row.get('kind') == 'observation' and row.get('frame') == args.target_frame]
if len(world) != 1 or len(observations) != 1:
    raise ValueError('target frame or observation is missing or ambiguous')
def mapping(path):
    raw = json.loads(path.read_text())
    if not isinstance(raw, dict):
        raise ValueError('mapping must be a JSON object')
    result = {}
    for key, value in raw.items():
        if not isinstance(key, str) or not key.isdecimal() or type(value) is not int:
            raise ValueError('mapping must contain decimal source IDs and integer target IDs')
        number = int(key)
        if number in result:
            raise ValueError('duplicate normalized source ID')
        result[number] = value
    return result
# There is not yet a full benchmark scenario-state verifier; never mark this
# invocation accepted merely on the basis of actor and sensor observations.
camera_images = None
if args.camera_pair_manifest is not None:
    import cv2
    import numpy as np
    from feedback_pipeline.benchmark_common_start import CAMERAS
    pair = json.loads(args.camera_pair_manifest.read_text())
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or
            pair.get('source_trace_sha256') != source_digest or
            pair.get('target_trace_sha256') != hashlib.sha256(args.target_trace.read_bytes()).hexdigest()):
        raise ValueError('camera pair trace binding mismatch')
    paired = [row for row in pair.get('frames', []) if row.get('source_frame') == source_frame and
              row.get('target_frame') == args.target_frame]
    if len(paired) != 1:
        raise ValueError('camera pair frame is missing or ambiguous')
    camera_images = {}
    for name in CAMERAS:
        images = []
        for side in ('original', 'diagnostic'):
            image = paired[0][side]['cameras'][name]['image']
            if image.get('encoding') != 'png':
                raise ValueError('camera image is not PNG')
            data = Path(image['path']).read_bytes()
            if hashlib.sha256(data).hexdigest() != image['sha256']:
                raise ValueError('camera image artifact digest mismatch')
            decoded = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
            if decoded is None:
                raise ValueError('cannot decode camera image')
            images.append(decoded)
        camera_images[name] = images
from feedback_pipeline.benchmark_common_start import DEFAULT_TOLERANCES
limits = dict(DEFAULT_TOLERANCES)
if args.weather_tolerance is not None:
    limits['weather'] = args.weather_tolerance
report = compare_common_start(selected[0]['world'], world[0], selected[0]['observation'], observations[0],
                              mapping(args.actor_mapping), mapping(args.light_mapping), tolerances=limits,
                              camera_images=camera_images, camera_mean_limit=args.camera_mean_limit,
                              camera_tile_limit=args.camera_tile_limit)
report.update(source_candidate_frame=source['candidate_frame'], compared_source_frame=source_frame,
              experimental_boundary_override=source_frame != source['candidate_frame'], target_frame=args.target_frame,
              source_bundle=str(args.source_bundle), target_trace=str(args.target_trace))
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'status': report['status'], 'reasons': report['reasons'], 'output': str(args.output)}))
sys.exit(0 if report['status'] == 'accepted' else 1)

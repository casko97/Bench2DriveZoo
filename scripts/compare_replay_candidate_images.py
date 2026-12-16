#!/usr/bin/env python3
"""Compare source event camera inputs to a saved diagnostic replay candidate."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.replay_candidate_images import CAMERAS
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.preflight_candidate_reports import load_retained_candidate
from feedback_pipeline.benchmark_event_source_bundle import collection_run_link, validate_stored_collection_run

parser = argparse.ArgumentParser(description=__doc__)
source = parser.add_mutually_exclusive_group(required=True)
source.add_argument('--source-bundle', type=Path)
source.add_argument('--source-trace', type=Path, help='closed trace for a diagnostic candidate, including an incomplete window')
parser.add_argument('--anchor', help='feedback anchor ID; required with --source-trace')
parser.add_argument('--candidate-frame', type=int, help='retained candidate frame; requires --source-trace')
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--candidate-images', required=True, type=Path)
parser.add_argument('--output-dir', required=True, type=Path)
args = parser.parse_args()
if args.source_trace:
    if not args.anchor:
        parser.error('--anchor is required with --source-trace')
    trace_sha256 = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    source_records, source_frames, source_settings = read_trace(args.source_trace)
    if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != trace_sha256:
        raise ValueError('source trace changed while reading')
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        anchor = store.get(args.anchor)
        trigger = store.get(anchor.trigger_id)
        if args.candidate_frame is None:
            frame = store.get(anchor.frame_id)
            preflight = json.loads(store.read_artifact(trigger.artifacts['checkpoint_preflight']))
        else:
            frame, _, preflight = load_retained_candidate(store, trigger, args.candidate_frame)
        if (anchor.kind != 'anchor' or trigger.kind != 'trigger' or frame.kind != 'frame' or
                frame.run_id != trigger.run_id or preflight.get('candidate_frame') != frame.frame_number or
                abs(preflight['candidate_time_seconds'] - frame.simulation_time_seconds) > 1e-6):
            raise ValueError('trigger, anchor, frame and verified preflight do not match')
        run_link = collection_run_link(source_records, source_settings, trigger.run_id)
        if run_link['status'] == 'verified':
            validate_stored_collection_run(run_link, source_settings, store.get(trigger.run_id))
        worlds = [row for row in source_frames if row['frame'] == frame.frame_number]
        commands = [row for row in source_records if row.get('kind') == 'submitted_control' and row.get('frame') == frame.frame_number]
        if (len(worlds) != 1 or abs(worlds[0]['elapsed_seconds'] - frame.simulation_time_seconds) > 1e-6 or
                len(commands) != 1 or commands[0].get('submitted_command') != frame.policy_context.get('benchmark_submitted_command') or
                commands[0].get('policy_command') != frame.policy_context.get('policy_command')):
            raise ValueError('candidate frame, time or commands differ from source trace')
        observations = [row for row in source_records if row.get('kind') == 'observation' and row.get('frame') == frame.frame_number]
        if len(observations) != 1:
            raise ValueError('source observation missing or ambiguous')
        bundle = {'schema': 'feedback-benchmark-event-source-v1', 'candidate_frame': frame.frame_number,
                  'anchor_id': anchor.id, 'trace_sha256': trace_sha256, 'run_link': run_link['status'],
                  'ticks': [{'frame': frame.frame_number, 'observation': observations[0]}]}
else:
    if args.anchor or args.candidate_frame is not None:
        parser.error('--anchor and --candidate-frame are only used with --source-trace')
    bundle = json.loads(args.source_bundle.read_text())
manifest = json.loads((args.candidate_images / 'manifest.json').read_text())
if bundle.get('schema') != 'feedback-benchmark-event-source-v1' or manifest.get('schema') != 'feedback-replay-candidate-images-v1':
    raise ValueError('unsupported source or replay image schema')
source_frame, target_frame = bundle['candidate_frame'], manifest['target_frame']
if manifest['source_frame'] != source_frame:
    raise ValueError('candidate source frames differ')
records, _, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != bundle['trace_sha256']:
    raise ValueError('replay source trace digest differs')
markers = [r for r in records if r.get('kind') == 'replayed_control' and r.get('frame') == target_frame]
observations = [r for r in records if r.get('kind') == 'observation' and r.get('frame') == target_frame]
source_ticks = [t for t in bundle['ticks'] if t['frame'] == source_frame]
if len(markers) != 1 or markers[0].get('source_frame') != source_frame or len(observations) != 1 or len(source_ticks) != 1:
    raise ValueError('candidate trace records are missing or ambiguous')
source_sensors, target_sensors = source_ticks[0]['observation']['sensors'], observations[0]['sensors']
args.output_dir.mkdir(parents=True, exist_ok=False)
report = {'source_frame': source_frame, 'target_frame': target_frame, 'cameras': {},
          'scope': 'one actual camera input frame from source and fresh recorded-control replay; not checkpoint validation',
          'source_trace_association': bundle.get('run_link', 'source bundle')}
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(bundle['anchor_id'])
    if args.candidate_frame is not None:
        frame, _, _ = load_retained_candidate(store, store.get(anchor.trigger_id), args.candidate_frame)
    else:
        frame = store.get(anchor.frame_id)
    if frame.frame_number != source_frame:
        raise ValueError('feedback anchor frame differs')
    for name in CAMERAS:
        source_bytes = store.read_artifact(frame.artifacts[name])
        item = manifest['cameras'][name]
        if item['file'] != name + '.png':
            raise ValueError('unexpected image filename')
        target_bytes = (args.candidate_images / item['file']).read_bytes()
        if hashlib.sha256(target_bytes).hexdigest() != item['png_sha256']:
            raise ValueError('target PNG digest mismatch')
        source = cv2.imdecode(np.frombuffer(source_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
        target = cv2.imdecode(np.frombuffer(target_bytes, np.uint8), cv2.IMREAD_UNCHANGED)
        if source is None or target is None or source.shape != target.shape or source.dtype != target.dtype:
            raise ValueError('decoded camera shape or type differs for {}'.format(name))
        source_hash = hashlib.sha256(source.tobytes()).hexdigest()
        target_hash = hashlib.sha256(target.tobytes()).hexdigest()
        if (source_hash != source_sensors[name]['sha256'] or target_hash != target_sensors[name]['sha256'] or
                target_hash != item['raw_sha256']):
            raise ValueError('decoded camera bytes disagree with trace for {}'.format(name))
        delta = np.abs(source.astype(np.int16)-target.astype(np.int16))
        side = np.concatenate((source, target), axis=1)
        ok, png = cv2.imencode('.png', side)
        if not ok:
            raise RuntimeError('side-by-side encoding failed')
        output = name + '_source_replay.png'
        (args.output_dir / output).write_bytes(png.tobytes())
        report['cameras'][name] = {'shape': list(source.shape), 'source_sha256': source_hash,
            'target_sha256': target_hash, 'mean_absolute_channel_difference': float(delta.mean()),
            'mean_absolute_color_difference': float(delta[:, :, :3].mean()),
            'color_channels': 'BGR; excludes alpha when present',
            'max_channel_difference': int(delta.max()),
            'fraction_pixels_with_any_difference': float(np.any(delta != 0, axis=2).mean()), 'side_by_side': output}
with (args.output_dir / 'report.json').open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'source_frame': source_frame, 'target_frame': target_frame, 'cameras': len(report['cameras']),
                  'output_dir': str(args.output_dir)}))

#!/usr/bin/env python3
"""Run exploratory benchmark PDM takeover; never accepts a training sample."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.benchmark_event_source_bundle import load_event_source_bundle
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from scripts.run_event_recorded_replay import replay_environment, sha, validate_route


def takeover_result(trace_path, candidate):
    if not trace_path.is_file():
        return {'completed': False, 'reason': 'missing_trace', 'control_frames': []}
    records, _, _ = read_trace(trace_path)
    starts = [r for r in records if r.get('kind') == 'diagnostic_pdm_start']
    controls = [r.get('source_frame') for r in records if r.get('kind') == 'diagnostic_pdm_control']
    complete = (len(starts) == 1 and starts[0].get('source_frame') == candidate and
                controls == list(range(candidate, candidate + 61)))
    return {'completed': complete, 'reason': None if complete else 'missing_or_incomplete_takeover',
            'control_frames': controls}


def physical_capture_complete(trace_path, candidate):
    if not trace_path.is_file():
        return False
    records, _, _ = read_trace(trace_path)
    frames = [r.get('source_frame') for r in records if r.get('kind') == 'diagnostic_physical_observation']
    return frames == list(range(candidate - 20, candidate + 61))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('bundle', 'trace', 'feedback-data', 'route', 'output-dir', 'pdm-python', 'baseline-audit', 'baseline-trace'):
        p.add_argument('--' + key, type=Path, required=True)
    p.add_argument('--port', type=int, default=30000)
    p.add_argument('--tm-port', type=int, default=50000)
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--capture-observations', action='store_true',
                   help='capture six cameras, LiDAR, navigation and physical observations for diagnostics')
    a = p.parse_args()
    if a.output_dir.exists() or a.port == a.tm_port or not all(1 <= x <= 65535 for x in (a.port, a.tm_port)):
        raise ValueError('invalid output or ports')
    if not a.pdm_python.is_file() or not os.access(a.pdm_python, os.X_OK):
        raise ValueError('PDM interpreter is not executable')
    bundle = json.loads(a.bundle.read_text())
    digest = sha(a.trace)
    records, frames, settings = read_trace(a.trace)
    with ReadOnlyFeedbackStore(a.feedback_data) as store:
        checked = load_event_source_bundle(store, bundle['anchor_id'], records, frames, settings, digest)
    if checked != bundle or sha(a.trace) != digest:
        raise ValueError('source bundle or trace changed')
    audit = json.loads(a.baseline_audit.read_text())
    replay_records, _, replay_settings = read_trace(a.baseline_trace)
    mapped = [r for r in replay_records if r.get('kind') == 'replayed_control' and
              r.get('source_frame') == bundle['candidate_frame']]
    if (audit.get('training_ready') is not False or audit.get('control_stream_complete') is not True or
            audit.get('control_errors') or audit.get('dense_route_matches_source') is not True or
            audit.get('comparison', {}).get('comparable_settings') is not True or
            replay_settings.get('control_replay_source_sha256') != digest or len(mapped) != 1):
        raise ValueError('baseline replay did not pass prerequisite observations')
    validate_route(a.route, settings)
    candidate = bundle['candidate_frame']
    output = a.output_dir.resolve()
    env = replay_environment(os.environ, settings, a.trace.resolve(), output, candidate, a.port, a.tm_port)
    env.update({'FEEDBACK_DIAGNOSTIC_PDM_FRAME': str(candidate),
                'FEEDBACK_DIAGNOSTIC_PDM_PYTHON': str(a.pdm_python.absolute()),
                'FEEDBACK_DIAGNOSTIC_PDM_REANCHOR': '1'})
    if a.capture_observations:
        if settings.get('diagnostic_lidar') is not True:
            raise ValueError('full observation capture requires source LiDAR tracing')
        env.update({'FEEDBACK_DIAGNOSTIC_MULTICAMERA': '1', 'FEEDBACK_DIAGNOSTIC_PHYSICAL': '1'})
    print(json.dumps({'scope': 'unaccepted exploratory full benchmark PDM takeover',
        'candidate_frame': candidate, 'training_ready': False, 'output_dir': str(output)}), flush=True)
    if a.dry_run:
        return 0
    with tempfile.TemporaryDirectory(prefix='feedback-exploratory-pdm-') as namespace:
        (Path(namespace) / 'Bench2DriveZoo').symlink_to(ROOT, target_is_directory=True)
        env['PYTHONPATH'] = namespace + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        status = subprocess.run(['bash', str(ROOT / 'scripts/closed_loop_common.sh'), 'feedback',
                                 '--routes', str(a.route.resolve())], env=env, check=False).returncode
    output.mkdir(parents=True, exist_ok=True)
    result = takeover_result(output / 'determinism_trace.jsonl', candidate)
    capture = None
    if a.capture_observations:
        summary_path = output / 'diagnostic_multicamera' / 'summary.json'
        capture = json.loads(summary_path.read_text()) if summary_path.is_file() else None
        if (not isinstance(capture, dict) or capture.get('status') != 'complete' or
                capture.get('training_ready') is not False or capture.get('includes_lidar') is not True or
                capture.get('boundary_source_frame') != candidate or
                capture.get('first_source_frame') != candidate - 21 or
                capture.get('last_source_frame') != candidate + 60 or capture.get('frames') != 82 or
                not physical_capture_complete(output / 'determinism_trace.jsonl', candidate)):
            result['completed'] = False
            result['reason'] = 'missing_or_incomplete_observation_capture'
    (output / 'exploratory_manifest.json').write_text(json.dumps({
        'source_trace_sha256': digest, 'candidate_frame': candidate, 'process_exit_code': status,
        'takeover': result,
        'observation_capture': capture,
        'training_ready': False, 'accepted': False,
        'limitations': ['no independent boundary restore', 'scenario and PDM input validation incomplete']}, indent=2) + '\n')
    return status if status else (0 if result['completed'] else 1)


if __name__ == '__main__':
    sys.exit(main())

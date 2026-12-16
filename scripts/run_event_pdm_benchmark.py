#!/usr/bin/env python3
"""Run and compare a diagnostic full-benchmark PDM continuation for an event."""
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
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs
from feedback_pipeline.pdm_comparison_workflow import run_pdm_comparisons
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from scripts.run_event_recorded_replay import replay_environment, sha, validate_route


def pdm_environment(base, settings, source, output, candidate, port, tm_port, python, probe):
    decisions = probe.get('pdm_decisions', [])
    if (probe.get('status') != 'completed' or probe.get('training_ready') is not False or
            len(decisions) != 60 or any(b['source_frame'] != a['source_frame'] + 1
                                        for a, b in zip(decisions, decisions[1:]))):
        raise ValueError('partial PDM probe does not contain 60 consecutive decisions')
    init = decisions[0].get('policy_diagnostic', {}).get('planner_alignment', {}).get('initialization', {})
    if init.get('reanchored') is not True:
        raise ValueError('partial PDM planner was not reanchored')
    if not python.is_file() or not os.access(python, os.X_OK):
        raise ValueError('PDM Python is not executable')
    env = replay_environment(base, settings, source, output, candidate, port, tm_port)
    env.update({'FEEDBACK_DIAGNOSTIC_PDM_FRAME': str(candidate),
                'FEEDBACK_DIAGNOSTIC_PDM_PYTHON': str(python), 'FEEDBACK_DIAGNOSTIC_PDM_REANCHOR': '1'})
    return env


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('bundle', 'trace', 'feedback-data', 'route', 'output-dir', 'pdm-python', 'probe', 'replay-trace'):
        p.add_argument('--' + name, required=True, type=Path)
    p.add_argument('--port', type=int, default=30000)
    p.add_argument('--tm-port', type=int, default=50000)
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    if (args.output_dir.exists() or args.port == args.tm_port or
            not (1 <= args.port <= 65535 and 1 <= args.tm_port <= 65535)):
        raise ValueError('output already exists or port is invalid')
    bundle = json.loads(args.bundle.read_text())
    digest = sha(args.trace)
    if bundle.get('trace_sha256') != digest:
        raise ValueError('source trace differs from event bundle')
    records, frames, settings = read_trace(args.trace)
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        checked = load_event_source_bundle(store, bundle['anchor_id'], records, frames, settings, digest)
    if checked != bundle or sha(args.trace) != digest:
        raise ValueError('event bundle or trace changed since export')
    readiness = assess_reconstruction_inputs(bundle)
    if readiness['status'] != 'eligible_for_diagnostic_probe':
        raise ValueError('source is not eligible for diagnostic replay')
    validate_route(args.route, settings)
    probe = json.loads(args.probe.read_text())
    replay_digest = sha(args.replay_trace)
    replay, _, replay_settings = read_trace(args.replay_trace)
    candidate = bundle['candidate_frame']
    mapped = [r for r in replay if r.get('kind') == 'replayed_control' and r.get('source_frame') == candidate]
    if (probe.get('source_trace_sha256') != replay_digest or
            replay_settings.get('control_replay_source_sha256') != digest or len(mapped) != 1 or
            probe.get('camera_capture', {}).get('source_replay_frame') != mapped[0]['frame'] or
            not probe.get('pdm_decisions') or probe['pdm_decisions'][0].get('source_frame') != mapped[0]['frame']):
        raise ValueError('partial probe is not linked to the source event candidate')
    output = args.output_dir.resolve()
    env = pdm_environment(os.environ, settings, args.trace.resolve(), output, candidate,
                          args.port, args.tm_port, args.pdm_python.absolute(), probe)
    print(json.dumps({'scope': 'full benchmark PDM diagnostic, not state restoration', 'training_ready': False,
                      'candidate_frame': candidate, 'source_trace_sha256': digest, 'output_dir': str(output),
                      'planner_reanchored': True}, indent=2), flush=True)
    if args.dry_run:
        return 0
    with tempfile.TemporaryDirectory(prefix='feedback-pdm-import-') as namespace:
        (Path(namespace) / 'Bench2DriveZoo').symlink_to(ROOT, target_is_directory=True)
        env['PYTHONPATH'] = namespace + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        command = ['bash', str(ROOT / 'scripts/closed_loop_common.sh'), 'feedback', '--routes', str(args.route.resolve())]
        status = subprocess.run(command, env=env, check=False).returncode
    if status:
        return status
    target = output / 'determinism_trace.jsonl'
    result = run_pdm_comparisons(root=ROOT, python=sys.executable, output=output,
        source_trace=args.trace.resolve(), replay_trace=args.replay_trace.resolve(), benchmark_trace=target,
        probe=args.probe.resolve())
    assessment = result['observed_assessment']
    with (output / 'comparison_manifest.json').open('x') as out:
        json.dump({'scope': 'diagnostic comparison only; not training acceptance', 'training_ready': False,
                   'source_trace_sha256': digest, 'benchmark_trace_sha256': sha(target), **result}, out, indent=2)
        out.write('\n')
    print(json.dumps({'observed_assessment': assessment['status'], 'reasons': assessment['reasons']}))
    return 0 if assessment['status'] == 'observed_checks_passed' else 1


if __name__ == '__main__':
    sys.exit(main())

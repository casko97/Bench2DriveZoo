#!/usr/bin/env python3
"""Run the supported partial real-event reconstruction on a dedicated server."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.benchmark_control_replay_audit import audit_control_replay
from feedback_pipeline.benchmark_event_source_bundle import load_event_source_bundle
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs
from feedback_pipeline.partial_reconstruction_plan import select_partial_reconstruction
from feedback_pipeline.pdm_comparison_assessment import DEFAULT_TOLERANCES
from feedback_pipeline.pdm_comparison_workflow import run_pdm_comparisons
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.supported_partial_scenario import require_inactive_t_junction
from scripts.run_event_recorded_replay import compare_candidate_inventory, sha


def verify_recorded_replay(audit, candidate_inventory):
    """Reject insufficient observed replay evidence; this is not full state acceptance."""
    if (audit.get('control_stream_complete') is not True or audit.get('control_errors') != [] or
            audit.get('comparison', {}).get('comparable_settings') is not True or
            candidate_inventory.get('compared_fields_match') is not True):
        raise ValueError('recorded-control replay failed its control, settings or candidate scenario checks')
    comparison = audit['comparison']
    actors = audit.get('same_id_actor_observations', {})
    limits = {'position_m': .05, 'rotation_deg': .5, 'velocity_mps': .05,
              'angular_velocity_degps': .5, 'acceleration_mps2': 1.}
    if (comparison.get('shared_frames') != comparison.get('frames_a') or
            comparison.get('shared_frames') != comparison.get('frames_b') or
            type(comparison.get('shared_frames')) is not int or comparison['shared_frames'] < 1 or
            type(actors.get('pairs')) is not int or actors['pairs'] < 1 or
            any(actors.get(name) != 0 for name in ('frames_with_different_id_sets', 'id_type_role_mismatches', 'read_failures'))):
        raise ValueError('recorded-control replay actor coverage is incomplete')
    errors = actors.get('maximum_errors', {})
    if any(type(errors.get(name)) not in (int, float) or not math.isfinite(errors[name]) or
           errors[name] < 0 or errors[name] > limit for name, limit in limits.items()):
        raise ValueError('recorded-control replay actor motion exceeds diagnostic tolerances')


def navigation_history_matches(report):
    return (report.get('training_ready') is False and report.get('samples_through_candidate') == 22 and
            isinstance(report.get('exact_matches_through_candidate'), dict) and
            all(report['exact_matches_through_candidate'].get(name) == 22 for name in ('GPS', 'IMU')))


def common_history_matches(report):
    if (report.get('training_ready') is not False or len(report.get('samples', [])) != 11 or
            report.get('unmatched_frames') != 0 or report.get('actor_type_mismatches') != 0):
        return False
    count = report.get('matched_actor_observations')
    if type(count) is not int or count < 0:
        return False
    for label in ('max_ego_errors', 'max_actor_errors'):
        metrics = report.get(label, {})
        if not isinstance(metrics, dict) or set(metrics) != set(DEFAULT_TOLERANCES):
            return False
        for key, limit in DEFAULT_TOLERANCES.items():
            value = metrics[key]
            if label == 'max_actor_errors' and count == 0 and value is None:
                continue
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0 or value > limit:
                return False
    return True


def verify_benchmark_pdm_trace(records, settings, source_sha, candidate, routes):
    starts = [row for row in records if row.get('kind') == 'diagnostic_pdm_start']
    benchmark_routes = [row['route'] for row in records if row.get('kind') == 'dense_route']
    if (settings.get('control_replay_source_sha256') != source_sha or len(starts) != 1 or
            starts[0].get('source_frame') != candidate or starts[0].get('training_ready') is not False or
            benchmark_routes != routes):
        raise ValueError('full-benchmark PDM trace does not match the event and route')


def build_probe_command(args, output, plan):
    trace = str(args.replay_trace.resolve())
    common = [sys.executable, str(ROOT / 'scripts/probe_benchmark_bootstrap_sequence.py'),
        '--trace', trace, '--batch-call-id', str(plan['batch_call_id']), '--port', str(args.port),
        '--tm-port', str(args.tm_port), '--output', str(output / 'probe.json'), '--include-background',
        '--follow-frames', str(plan['follow_frames']), '--observe-collisions', '--restore-collision-candidate',
        '--set-source-weather', '--tm-hybrid-physics', '--enable-route-lights-behavior',
        '--camera-source-bundle', str(args.bundle.resolve()), '--camera-feedback-data', str(args.feedback_data.resolve()),
        '--camera-output', str(output / 'candidate_cameras'), '--pdm-route', str(args.route.resolve()),
        '--restore-background-candidate', '--restore-triggerer-candidate', '--restore-t-junction-candidate',
        '--restore-lane-candidate', '--route-completion-observation-trace', trace, '--in-route-observation-trace', trace,
        '--event-sensor-output', str(output / 'sensors'), '--lidar-auto-phase', '--match-source-navigation-age',
        '--confirm-dedicated-server']
    if args.policy == 'pdm':
        common.extend(['--pdm-python', str(args.pdm_python.absolute()), '--pdm-worker-log', str(output / 'pdm_worker.log')])
    else:
        common.append('--scenario-recorded-controls')
    return common


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('bundle', 'source-trace', 'replay-trace', 'feedback-data', 'route', 'output-dir'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--policy', choices=('pdm', 'recorded'), required=True)
    parser.add_argument('--pdm-python', type=Path)
    parser.add_argument('--benchmark-pdm-trace', type=Path,
                        help='optional closed full-benchmark PDM trace for a diagnostic comparison')
    parser.add_argument('--vad-config', type=Path, default=ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    if (args.output_dir.exists() or args.port == args.tm_port or
            not (1 <= args.port <= 65535 and 1 <= args.tm_port <= 65535)):
        raise ValueError('output already exists or port is invalid')
    if args.policy == 'pdm' and (not args.pdm_python or not args.pdm_python.is_file() or
                                 not os.access(args.pdm_python, os.X_OK)):
        raise ValueError('PDM policy requires an executable worker Python')
    if args.policy == 'recorded' and args.pdm_python:
        raise ValueError('recorded policy does not use a PDM Python')
    if args.policy != 'pdm' and args.benchmark_pdm_trace:
        raise ValueError('full-benchmark PDM comparison requires PDM policy')
    if not args.vad_config.is_file():
        raise ValueError('VAD configuration is missing')
    bundle = json.loads(args.bundle.read_text())
    source_sha = sha(args.source_trace)
    if bundle.get('trace_sha256') != source_sha:
        raise ValueError('source trace differs from event bundle')
    source, source_frames, source_settings = read_trace(args.source_trace)
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        checked = load_event_source_bundle(store, bundle['anchor_id'], source, source_frames, source_settings, source_sha)
    if checked != bundle or sha(args.source_trace) != source_sha:
        raise ValueError('event bundle or trace changed since export')
    readiness = assess_reconstruction_inputs(bundle)
    if readiness['status'] != 'eligible_for_diagnostic_probe':
        raise ValueError('source event is not eligible for the diagnostic probe')
    scenario = require_inactive_t_junction(bundle)
    replay_sha = sha(args.replay_trace)
    replay, replay_frames, replay_settings = read_trace(args.replay_trace)
    if replay_settings.get('control_replay_source_sha256') != source_sha or sha(args.replay_trace) != replay_sha:
        raise ValueError('recorded-control replay is not bound to the source trace')
    audit = audit_control_replay(source, source_frames, source_settings, replay, replay_frames, replay_settings, source_sha)
    verify_recorded_replay(audit, compare_candidate_inventory(bundle, replay))
    routes = [row['route'] for row in replay if row.get('kind') == 'dense_route']
    source_routes = [row['route'] for row in source if row.get('kind') == 'dense_route']
    if len(routes) != 1 or routes != source_routes or json.loads(args.route.read_text()) != routes[0]:
        raise ValueError('dense route differs between source, replay and supplied route')
    benchmark_sha = None
    if args.benchmark_pdm_trace:
        benchmark_sha = sha(args.benchmark_pdm_trace)
        benchmark, _, benchmark_settings = read_trace(args.benchmark_pdm_trace)
        verify_benchmark_pdm_trace(benchmark, benchmark_settings, source_sha, bundle['candidate_frame'], routes)
        if sha(args.benchmark_pdm_trace) != benchmark_sha:
            raise ValueError('full-benchmark PDM trace changed during preflight')
    plan = select_partial_reconstruction(replay, replay_frames, bundle)
    output = args.output_dir.absolute()
    command = build_probe_command(args, output, plan)
    print(json.dumps({'scope': 'partial event reconstruction, diagnostic only', 'training_ready': False,
                      'source_trace_sha256': source_sha, 'replay_trace_sha256': replay_sha,
                      'benchmark_pdm_trace_sha256': benchmark_sha, 'policy': args.policy,
                      'selection': plan, 'source_scenario': scenario, 'output_dir': str(output)}, indent=2), flush=True)
    if args.dry_run:
        return 0
    output.mkdir(parents=True, exist_ok=False)
    stages = [
        ('source_export', [sys.executable, str(ROOT / 'scripts/export_event_source_10hz.py'), '--source-bundle',
            str(args.bundle.resolve()), '--feedback-data', str(args.feedback_data.resolve()), '--output', str(output / 'source_10hz.json')]),
        ('reconstruction', command),
        ('navigation_audit', [sys.executable, str(ROOT / 'scripts/audit_navigation_sensor_values.py'), '--bundle',
            str(args.bundle.resolve()), '--sensor-manifest', str(output / 'sensors/manifest.json'), '--probe', str(output / 'probe.json'),
            '--replay-trace', str(args.replay_trace.resolve()), '--output', str(output / 'navigation_comparison.json')]),
        ('pair_export', [sys.executable, str(ROOT / 'scripts/export_partial_reconstruction_pair.py'), '--source-manifest',
            str(output / 'source_10hz.json'), '--source-bundle', str(args.bundle.resolve()), '--source-trace',
            str(args.source_trace.resolve()), '--replay-trace', str(args.replay_trace.resolve()), '--probe', str(output / 'probe.json'),
            '--sensors', str(output / 'sensors'), '--output', str(output / 'pair.json'), '--video', str(output / 'comparison.mp4')]),
        ('lidar_merge', [sys.executable, str(ROOT / 'scripts/export_partial_pair_merged_lidar.py'), '--pair', str(output / 'pair.json'),
            '--source-manifest', str(output / 'source_10hz.json'), '--source-trace', str(args.source_trace.resolve()),
            '--probe', str(output / 'probe.json'), '--sensor-manifest', str(output / 'sensors/manifest.json'),
            '--output-dir', str(output / 'merged_lidar')]),
        ('lidar_attach', [sys.executable, str(ROOT / 'scripts/attach_partial_pair_merged_lidar.py'), '--pair',
            str(output / 'pair.json'), '--merged-dir', str(output / 'merged_lidar'), '--output', str(output / 'pair_merged.json')]),
        ('actor_coverage', [sys.executable, str(ROOT / 'scripts/audit_partial_pair_actor_coverage.py'), '--pair',
            str(output / 'pair_merged.json'), '--source-trace', str(args.source_trace.resolve()), '--output', str(output / 'actor_coverage.json')]),
    ]
    if args.policy == 'pdm':
        stages.extend([
            ('common_history', [sys.executable, str(ROOT / 'scripts/audit_partial_pair_common_history.py'), '--pair',
                str(output / 'pair_merged.json'), '--probe', str(output / 'probe.json'), '--output', str(output / 'common_history.json')]),
            ('pdm_geometry', [sys.executable, str(ROOT / 'scripts/audit_partial_pair_pdm_geometry.py'), '--pair',
                str(output / 'pair_merged.json'), '--probe', str(output / 'probe.json'), '--route', str(args.route.resolve()),
                '--output', str(output / 'pdm_geometry.json')]),
        ])
    stages.extend([
        ('actor_annotations', [sys.executable, str(ROOT / 'scripts/export_partial_pair_actor_annotations.py'), '--pair',
            str(output / 'pair_merged.json'), '--vad-config', str(args.vad_config.resolve()), '--source-coverage',
            str(output / 'actor_coverage.json'), '--output', str(output / 'actor_annotations.json')]),
        ('vad_temporal', [sys.executable, str(ROOT / 'scripts/export_partial_pair_temporal.py'), '--pair',
            str(output / 'pair_merged.json'), '--annotations', str(output / 'actor_annotations.json'), '--vad-config',
            str(args.vad_config.resolve()), '--output', str(output / 'vad_temporal.json')]),
    ])
    results = []
    for name, stage in stages:
        code = subprocess.run(stage, check=False).returncode
        detail = None
        if code == 0 and name == 'navigation_audit':
            try:
                nav = json.loads((output / 'navigation_comparison.json').read_text())
                if not navigation_history_matches(nav):
                    code, detail = 1, 'pre-boundary navigation values do not match'
            except (OSError, KeyError, TypeError, ValueError) as exc:
                code, detail = 1, 'navigation comparison unavailable or invalid: {}'.format(exc)
        if code == 0 and name == 'common_history':
            try:
                if not common_history_matches(json.loads((output / 'common_history.json').read_text())):
                    code, detail = 1, 'observed common history differs or is incomplete'
            except (OSError, TypeError, ValueError) as exc:
                code, detail = 1, 'common history comparison unavailable or invalid: {}'.format(exc)
        results.append({'stage': name, 'exit_code': code, 'detail': detail})
        if code:
            break
    complete = len(results) == len(stages) and all(row['exit_code'] == 0 for row in results)
    benchmark_result = None
    if complete and args.benchmark_pdm_trace:
        if sha(args.benchmark_pdm_trace) != benchmark_sha:
            complete = False
            benchmark_result = {'status': 'failed', 'reason': 'benchmark trace changed during reconstruction'}
        else:
            comparison_dir = output / 'full_benchmark_comparison'
            comparison_dir.mkdir(exist_ok=False)
            comparison = run_pdm_comparisons(root=ROOT, python=sys.executable, output=comparison_dir,
                source_trace=args.source_trace.resolve(), replay_trace=args.replay_trace.resolve(),
                benchmark_trace=args.benchmark_pdm_trace.resolve(), probe=output / 'probe.json')
            benchmark_result = {'status': comparison['observed_assessment']['status'],
                                'benchmark_trace_sha256': benchmark_sha, **comparison}
            complete = benchmark_result['status'] == 'observed_checks_passed'
    with (output / 'run_manifest.json').open('x') as out:
        json.dump({'scope': 'partial diagnostic reconstruction; not an accepted training example',
                   'status': 'complete' if complete else 'failed', 'training_ready': False,
                   'source_trace_sha256': source_sha, 'replay_trace_sha256': replay_sha,
                   'selection': plan, 'source_scenario': scenario, 'stages': results, 'full_benchmark_comparison': benchmark_result,
                   'limitations': ['simulator and full benchmark scenario state remain incomplete',
                       'navigation and pair exports are observations, not acceptance decisions',
                       'PDM results require full-benchmark comparison and data validation']}, out, indent=2)
        out.write('\n')
    return 0 if complete else 1


if __name__ == '__main__':
    sys.exit(main())

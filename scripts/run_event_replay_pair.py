#!/usr/bin/env python3
"""Create and check one VAD/PDM pair from a recorded event, in a single CARLA run.

Replays the source controls from the route start, hands over to PDM-Lite at the
event's candidate frame, checks the common start and the PDM continuation, and
exports the pair. result.json is written even when the pair is rejected.
Exit codes: 0 accepted, 1 rejected because the situation was not the recorded one,
2 failed to produce a checkable pair, 3 valid but PDM's driving needs a better
correction (see "correction" in result.json).

With --simulate-only the script stops after CARLA; --reuse-run then does the checks,
which need no GPU. Images are JPEG like the dataset's, unless --lossless is given.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.benchmark_event_source_bundle import load_event_source_bundle
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.correction_label import label_correction, label_refusal
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs
from feedback_pipeline.pdm_resolution import DEFAULT_LIMIT_SECONDS, assess_resolution
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.stall_guard import STALLED, run_guarded
from feedback_pipeline.replay_pair_acceptance import (assess_extension, assess_pdm, assess_start, assess_unstuck, closest_approach,
                                                      contact_before_takeover, replay_blockers, takeover_refusal,
                                                      violations_before)
from scripts.run_event_recorded_replay import replay_environment, sha, validate_route


def extract_route(routes_file, settings, output):
    """Write the event's single route from a benchmark route file."""
    wanted = settings['scenario'][len('RouteScenario_'):]
    matches = [r for r in ET.parse(routes_file).getroot().findall('route') if r.get('id') == wanted]
    if len(matches) != 1:
        raise ValueError('route {} not found exactly once in {}'.format(wanted, routes_file))
    root = ET.Element('routes')
    root.append(matches[0])
    ET.ElementTree(root).write(output, encoding='utf-8', xml_declaration=True)
    validate_route(output, settings)
    return output


def read_events(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()] if path.is_file() else []


def launch(env, route, watch):
    with tempfile.TemporaryDirectory(prefix='feedback-replay-pair-') as namespace:
        (Path(namespace) / 'Bench2DriveZoo').symlink_to(ROOT, target_is_directory=True)
        env['PYTHONPATH'] = namespace + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        return run_guarded(['bash', str(ROOT / 'scripts/closed_loop_common.sh'), 'feedback', '--routes', str(route)],
                           watch, env=env)


def simulate(run_once, start_matches, output, attempts):
    """Run until the start matches. Return the exit status and the set-aside runs.

    CARLA can lose a tick, or let traffic drift slightly, in one replay and not
    in the next. A failed or uncheckable run is returned as it is.
    """
    set_aside, stalled = [], False
    while True:
        status = run_once()
        if status == STALLED and not stalled:
            stalled, reason = True, 'stalled'
        elif status == 0 and len([r for r in set_aside if r['reason'] == 'start mismatch']) + 1 < attempts and (
                start_matches() is False):
            reason = 'start mismatch'
        else:
            return status, set_aside
        if output.exists():
            kept = output.rename(output.with_name('{}_attempt{}'.format(output.name, len(set_aside) + 1)))
            set_aside.append({'reason': reason, 'directory': str(kept)})
        else:
            set_aside.append({'reason': reason, 'directory': None})


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--source-run', required=True, type=Path, help='event collection output directory')
    p.add_argument('--bundle', type=Path, help='event bundle; required when the run exported several')
    p.add_argument('--routes', required=True, type=Path, help='route XML, e.g. bench2drive220.xml')
    p.add_argument('--output-dir', required=True, type=Path)
    p.add_argument('--pdm-python', required=True, type=Path)
    p.add_argument('--vad-config', type=Path, default=ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py')
    p.add_argument('--port', type=int, default=30000)
    p.add_argument('--tm-port', type=int, default=50000)
    p.add_argument('--start-attempts', type=int, default=3, help='replays to try until the start matches')
    p.add_argument('--pdm-max-seconds', type=int, default=DEFAULT_LIMIT_SECONDS,
                   help='PDM drives until the situation is resolved, at most this long')
    p.add_argument('--pdm-seconds', type=int, help='let PDM drive exactly this long instead, at least 3')
    p.add_argument('--reuse-run', action='store_true', help='check an existing run in --output-dir; do not start CARLA')
    p.add_argument('--simulate-only', action='store_true', help='stop before the checks; finish with --reuse-run')
    p.add_argument('--lossless', action='store_true', help='save PNG instead of JPEG images')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    began, output = time.time(), args.output_dir.resolve()
    if output.exists() != args.reuse_run:
        raise ValueError('output directory must {}exist'.format('' if args.reuse_run else 'not '))
    if args.simulate_only and args.reuse_run:
        raise ValueError('--simulate-only and --reuse-run exclude each other')
    if args.start_attempts < 1:
        raise ValueError('at least one attempt is required')
    limit = args.pdm_max_seconds if args.pdm_seconds is None else args.pdm_seconds
    if limit < (6 if args.pdm_seconds is None else 3):
        raise ValueError('PDM must drive at least three seconds, or six when driving until resolved')
    if args.port == args.tm_port or not all(1 <= x <= 65535 for x in (args.port, args.tm_port)):
        raise ValueError('invalid ports')
    if not os.access(args.pdm_python, os.X_OK):
        raise ValueError('PDM interpreter is not executable')
    run = args.source_run.resolve()
    bundles = [args.bundle.resolve()] if args.bundle else sorted((run / 'event_sources').glob('event_*.json'))
    if len(bundles) != 1:
        raise ValueError('expected one event bundle, found {}; use --bundle'.format(len(bundles)))
    bundle_path, trace, store_path = bundles[0], run / 'determinism_trace.jsonl', run / 'feedback_data'
    bundle, digest = json.loads(bundle_path.read_text()), sha(trace)
    source, source_frames, settings = read_trace(trace)
    with ReadOnlyFeedbackStore(store_path) as store:
        if load_event_source_bundle(store, bundle['anchor_id'], source, source_frames, settings, digest) != bundle:
            raise ValueError('event bundle differs from its trace or stored window')
    blockers = replay_blockers(assess_reconstruction_inputs(bundle))
    if settings.get('diagnostic_lidar') is not True:
        blockers.append('source has no LiDAR')
    if blockers:
        raise ValueError('event cannot be replayed: ' + '; '.join(blockers))
    candidate = bundle['candidate_frame']
    env = replay_environment(os.environ, settings, trace, output, candidate, args.port, args.tm_port)
    env.update({'FEEDBACK_DIAGNOSTIC_PDM_FRAME': str(candidate), 'FEEDBACK_DIAGNOSTIC_PDM_REANCHOR': '1',
                # Keep the venv symlink: resolving it would leave the environment.
                'FEEDBACK_DIAGNOSTIC_PDM_PYTHON': str(args.pdm_python.absolute()),
                'FEEDBACK_LOSSLESS_IMAGES': str(int(args.lossless)),
                'FEEDBACK_DIAGNOSTIC_MULTICAMERA': '1', 'FEEDBACK_DIAGNOSTIC_PHYSICAL': '1',
                'FEEDBACK_DIAGNOSTIC_PDM_EXTENSION_FRAMES': str(20 * (limit - 3)),
                'FEEDBACK_DIAGNOSTIC_PDM_UNTIL_RESOLVED': str(int(args.pdm_seconds is None))})
    print(json.dumps({'candidate_frame': candidate, 'trigger_frame': bundle.get('trigger_frame'),
                      'scenario': settings['scenario'], 'output_dir': str(output)}), flush=True)
    if args.dry_run:
        return 0
    marker = run / 'standin_driver.json'  # Present when the recording is not VAD's driving.
    result = {'schema': 'feedback-replay-pair-v1', 'status': 'failed', 'reasons': [],
              'event_bundle': str(bundle_path), 'event_bundle_sha256': sha(bundle_path), 'source_trace_sha256': digest,
              'candidate_frame': candidate, 'trigger_type': bundle.get('trigger_record', {}).get('trigger_type'),
              'source_driver': json.loads(marker.read_text()) if marker.is_file() else 'policy',
              'steps': {}, 'training_ready': False,
              'note': 'accepted means the start matched and PDM passed these checks; labels are still estimates'}
    simulation = output / 'simulation.json'
    if args.reuse_run:
        if simulation.is_file():  # Older runs have none.
            result.update(json.loads(simulation.read_text()))
    else:
        with tempfile.TemporaryDirectory(prefix='feedback-route-') as folder:
            route, watch = extract_route(args.routes, settings, Path(folder) / 'route.xml'), output / 'determinism_trace.jsonl'

            def start_matches():
                try:
                    target, frames, _ = read_trace(watch)
                    return assess_start(source, source_frames, target, frames, candidate)['passed']
                except (KeyError, TypeError, ValueError, OSError):
                    return None  # Reported by the checks below; repeating would not help.

            status, result['earlier_attempts'] = simulate(lambda: launch(dict(env), route, watch), start_matches,
                                                          output, args.start_attempts)
        output.mkdir(parents=True, exist_ok=True)
        result['simulation_exit_code'] = status
        result['simulation_seconds'] = round(time.time() - began, 1)
        simulation.write_text(json.dumps({k: result[k] for k in (
            'earlier_attempts', 'simulation_exit_code', 'simulation_seconds')}, indent=1) + '\n')
        if args.simulate_only:
            return 0  # A failed simulation is reported by the checks.
    checks = output / 'pair'
    checks.mkdir()  # An earlier assessment is never overwritten.
    target_path, capture = output / 'determinism_trace.jsonl', output / 'diagnostic_multicamera'

    def step(script, *arguments):
        command = [sys.executable, str(ROOT / 'scripts' / (script + '.py'))] + [str(a) for a in arguments]
        started = time.time()
        with (checks / (script + '.log')).open('w') as log:
            code = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=False).returncode
        result['steps'][script] = {'exit_code': code, 'seconds': round(time.time() - started, 1)}
        if code:
            raise ValueError('{} failed; see {}'.format(script, checks / (script + '.log')))

    def together(*calls):
        # The steps are separate read-only processes writing distinct files.
        with ThreadPoolExecutor(len(calls)) as pool:
            for future in [pool.submit(step, *call) for call in calls]:
                future.result()

    traces = ('--source-trace', trace, '--target-trace', target_path)
    data = traces + ('--feedback-data', store_path)

    def check_driving():
        result['start'] = assess_start(source, source_frames, target, target_frames, candidate)
        together(('analyze_diagnostic_pdm_geometry', *traces, '--output', checks / 'geometry.json'),
                 ('audit_diagnostic_physical', '--trace', target_path, '--output', checks / 'physical.json'))
        result['pdm'] = assess_pdm(target, read_events(output / 'live_events.jsonl'),
                                   json.loads((checks / 'geometry.json').read_text()),
                                   json.loads((checks / 'physical.json').read_text()), candidate)
        result['extension'] = assess_extension(target, target_frames, 20 * (limit - 3))
        result['resolution'] = assess_resolution(target, target_frames, result['trigger_type'], 20 * limit + 1)
        result['unstuck'] = assess_unstuck(target, target_frames) if result['trigger_type'] == 'stuck' else None
        # Rejected pairs are exported too, so that they can be inspected.
        together(('audit_diagnostic_multicamera', '--capture', capture, '--trace', target_path,
                  '--output', checks / 'capture.json'),
                 ('compare_diagnostic_camera_history', '--source-bundle', bundle_path, *data, '--capture', capture,
                  '--output', checks / 'camera_history.json', '--include-boundary'),
                 ('export_diagnostic_event_pair', '--source-bundle', bundle_path, *data, '--capture', capture,
                  '--output', checks / 'pair_10hz.json'),
                 ('render_diagnostic_pdm_comparison', '--source-bundle', bundle_path, '--feedback-data', store_path,
                  '--target-trace', target_path, '--target-video', output / 'diagnostic_pdm_front.mp4',
                  '--output', checks / 'comparison.mp4'))
        step('export_diagnostic_merged_lidar', '--pair', checks / 'pair_10hz.json', *data, '--capture', capture,
             '--output-dir', checks / 'merged_lidar')
        step('export_diagnostic_merged_actor_annotations', '--pair', checks / 'pair_10hz.json', '--merge-report',
             checks / 'merged_lidar/report.json', *data, '--vad-config', args.vad_config, '--output', checks / 'annotations.json')
        cameras = json.loads((checks / 'camera_history.json').read_text())['camera_observations']
        result['max_camera_difference_bgr'] = max(row['mean_absolute_bgr'] for rows in cameras.values() for row in rows)
        result['contact_before_takeover'] = contact_before_takeover(target, target_frames)
        result['reasons'] = (result['start']['reasons'] + result['pdm']['situation_reasons'] +
                             (['contact before takeover'] if result['contact_before_takeover'] else []))
        result['closest_approach'] = closest_approach(target, target_frames)
        driving = ([r for r in result['pdm']['reasons'] if r not in result['pdm']['situation_reasons']] +
                   result['extension']['reasons'] + (result['unstuck']['reasons'] if result['unstuck'] else []) +
                   # A fixed drive may be too short to resolve anything, so it is only reported then.
                   (result['resolution']['reasons'] if args.pdm_seconds is None else []))
        takeover = next(r['frame'] for r in target if r['kind'] == 'diagnostic_pdm_start')
        result['correction'] = label_correction(takeover, read_events(output / 'live_events.jsonl'), driving,
                                                result['closest_approach'])
        result['status'] = ('rejected' if result['reasons'] else
                            'accepted' if result['correction']['label'] == 'good' else 'needs_correction')

    def check_refusal(refusal):
        """PDM drove nothing, so only the recorded situation can be checked."""
        result['start'] = assess_start(source, source_frames, target, target_frames, candidate)
        result['contact_before_takeover'] = contact_before_takeover(target, target_frames)
        result['reasons'] = (result['start']['reasons'] +
                             violations_before(read_events(output / 'live_events.jsonl'), refusal['frame']) +
                             (['contact before takeover'] if result['contact_before_takeover'] else []))
        result['correction'] = label_refusal(refusal)
        result['status'] = 'rejected' if result['reasons'] else 'needs_correction'

    try:
        target, target_frames, target_settings = [], [], {}
        if target_path.is_file():
            target, target_frames, target_settings = read_trace(target_path)
        refusal = takeover_refusal(target)
        if result.get('simulation_exit_code') and refusal is None:
            raise ValueError('simulation exited with status {}'.format(result['simulation_exit_code']))
        if target_settings.get('control_replay_source_sha256') != digest:
            raise ValueError('run replayed a different source trace')
        if refusal is None:
            check_driving()
        else:
            check_refusal(refusal)
    except (KeyError, TypeError, ValueError, OSError) as exc:
        result['reasons'].append('{}: {}'.format(type(exc).__name__, exc))
    result['total_seconds'] = round(time.time() - began, 1)
    text = json.dumps(result, indent=2, allow_nan=False) + '\n'  # Before opening: no half-written result.
    with (checks / 'result.json').open('x') as stream:
        stream.write(text)
    print(json.dumps({k: result.get(k) for k in ('status', 'reasons', 'correction', 'resolution', 'start', 'pdm', 'max_camera_difference_bgr',
                                                'simulation_seconds', 'total_seconds')}, indent=2))
    return {'accepted': 0, 'rejected': 1, 'needs_correction': 3}.get(result['status'], 2)


if __name__ == '__main__':
    sys.exit(main())

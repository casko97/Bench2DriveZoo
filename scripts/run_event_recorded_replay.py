#!/usr/bin/env python3
"""Run a guarded full-benchmark recorded-control replay for one event source."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.benchmark_control_replay_audit import audit_control_replay
from feedback_pipeline.benchmark_event_source_bundle import load_event_source_bundle
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


TRACE_OPTIONS = {
    'provider_mutation_trace': 'FEEDBACK_PROVIDER_MUTATION_TRACE',
    'spawn_recipe_trace': 'FEEDBACK_SPAWN_RECIPE_TRACE',
    'batch_rpc_trace': 'FEEDBACK_BATCH_RPC_TRACE',
    'background_destruction_trace': 'FEEDBACK_BACKGROUND_MUTATION_TRACE',
    'background_rpc_trace': 'FEEDBACK_BACKGROUND_RPC_TRACE',
    'background_tm_trace': 'FEEDBACK_BACKGROUND_TM_TRACE',
    'background_speed_trace': 'FEEDBACK_BACKGROUND_SPEED_TRACE',
    'parked_mutation_trace': 'FEEDBACK_PARKED_MUTATION_TRACE',
    'target_velocity_trace': 'FEEDBACK_TARGET_VELOCITY_TRACE',
    'actor_mutation_trace': 'FEEDBACK_ACTOR_MUTATION_TRACE',
    'walker_control_trace': 'FEEDBACK_WALKER_CONTROL_TRACE',
    'sensor_lifecycle_trace': 'FEEDBACK_SENSOR_LIFECYCLE_TRACE',
    'background_vehicle_control_observation': 'FEEDBACK_TRACE_BACKGROUND_CONTROLS',
    'provider_batch_fix': 'FEEDBACK_PROVIDER_BATCH_FIX',
    'diagnostic_lidar': 'FEEDBACK_LIDAR_CAPTURE',
}
REQUIRED_TRACES = ('provider_mutation_trace', 'spawn_recipe_trace', 'batch_rpc_trace',
                   'background_tm_trace', 'background_speed_trace', 'target_velocity_trace',
                   'actor_mutation_trace', 'diagnostic_lidar')


def allows_unsupported_diagnostic(readiness, enabled):
    reasons = readiness.get('reasons', [])
    return bool(readiness.get('status') != 'eligible_for_diagnostic_probe' and enabled and reasons and all(
        reason.startswith(('unhandled actor mutation before boundary:', 'unhandled walker control before boundary'))
        for reason in reasons))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate_route(path, settings):
    root = ET.parse(path).getroot()
    routes = root.findall('route') if root.tag == 'routes' else []
    scenario = settings.get('scenario', '')
    if (len(routes) != 1 or not scenario.startswith('RouteScenario_') or
            routes[0].get('id') != scenario[len('RouteScenario_'):] or
            routes[0].get('town') != str(settings.get('map', '')).split('/')[-1]):
        raise ValueError('route ID or town differs from the event source')


def compare_candidate_inventory(bundle, target_records):
    candidate = bundle['candidate_frame']
    trees = [r for r in target_records if r.get('kind') == 'replay_scenario_tree' and
             r.get('source_frame') == candidate]
    markers = [r for r in target_records if r.get('kind') == 'replayed_control' and
               r.get('source_frame') == candidate]
    if len(trees) != 1 or len(markers) != 1 or trees[0].get('frame') != markers[0].get('frame'):
        raise ValueError('candidate scenario inventory or replay marker is missing or ambiguous')
    return compare_scenario_inventories(bundle['preflight']['scenario_tree_inventory'], trees[0]['inventory'])


def replay_environment(base, settings, source_trace, output, candidate, port, tm_port):
    if settings.get('diagnostic_tm_hybrid_disabled', False) is not False:
        raise ValueError('replay of diagnostic hybrid-disabled sources is not implemented')
    if any(settings.get(key) is not True for key in REQUIRED_TRACES):
        raise ValueError('source lacks tracing required by the diagnostic reconstruction')
    if settings.get('python_hash_seed') != settings.get('process_seed'):
        raise ValueError('source process and Python hash seeds differ')
    env = dict(base)
    for key in list(env):
        if key.startswith(('FEEDBACK_CONTROL_REPLAY_', 'FEEDBACK_REPLAY_', 'FEEDBACK_DIAGNOSTIC_')):
            env.pop(key)
    env.pop('CHECKPOINT_ENDPOINT', None)
    env.pop('RECORD_PATH', None)
    env.update({'SAVE_PATH': str(output), 'SAVE_VIEWS': '', 'SAVE_JPEG_ROUNDTRIP': '0',
        'PORT': str(port), 'TM_PORT': str(tm_port), 'SPLIT': 'all', 'REPETITIONS': '1', 'FEEDBACK_TRIGGERS': '1',
        'FEEDBACK_CAPTURE_WINDOWS': '0', 'FEEDBACK_CAPTURE_SENSOR_HEADERS': '0',
        'FEEDBACK_DETERMINISM_TRACE': '1', 'FEEDBACK_CAPTURE_CHECKPOINTS': '0',
        'FEEDBACK_CHECKPOINT_PREFLIGHT': '0', 'FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT': '0',
        'FEEDBACK_ALIGN_PREFLIGHT_ANCHOR': '0', 'FEEDBACK_SCENARIO_TREE_INVENTORY': '0',
        'FEEDBACK_SCENARIO_NODE_STATE': '0', 'FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES': '0',
        'FEEDBACK_SCENARIO_OBSERVATION_GUARD': '0', 'FEEDBACK_AUTO_EXPORT_EVENT_SOURCES': '0',
        'FEEDBACK_STOP_AFTER_COMPLETE_WINDOW': '0', 'SUSTAINED_COLLISION_FRAMES': '0',
        'FEEDBACK_CONTROL_REPLAY_TRACE': str(source_trace),
        'FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME': str(candidate + 60),
        'FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME': str(candidate),
        'FEEDBACK_CONTROL_REPLAY_TREE_FRAME': str(candidate),
        'FEEDBACK_REPLAY_TREE_THROUGH_FRAME': str(candidate + 60), 'FEEDBACK_REPLAY_TREE_STRIDE': '10'})
    for key, name in TRACE_OPTIONS.items():
        value = settings.get(key, False)
        if type(value) is not bool:
            raise ValueError('source trace setting is not boolean: ' + key)
        env[name] = '1' if value else '0'
    for field, name in (('process_seed', 'FEEDBACK_RANDOM_SEED'),
                        ('sensor_noise_seed', 'CARLA_SENSOR_NOISE_SEED'),
                        ('traffic_manager_seed', 'TRAFFIC_MANAGER_SEED')):
        value = settings.get(field)
        if not isinstance(value, str) or not value.isdecimal():
            raise ValueError('source seed is missing: ' + field)
        env[name] = value
    if not env.get('B2D_EVALUATOR_TIMEOUT_SECONDS'):
        env['B2D_EVALUATOR_TIMEOUT_SECONDS'] = '180'
    return env


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('bundle', 'trace', 'feedback-data', 'route', 'output-dir'):
        p.add_argument('--' + name, required=True, type=Path)
    p.add_argument('--port', type=int, default=30000)
    p.add_argument('--tm-port', type=int, default=50000)
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--diagnose-unsupported-source', action='store_true',
                   help='run an unaccepted diagnostic when only observed actor or walker mutations block the partial probe')
    args = p.parse_args()
    if (args.output_dir.exists() or args.port == args.tm_port or
            not (1 <= args.port <= 65535 and 1 <= args.tm_port <= 65535)):
        raise ValueError('output already exists or port is invalid')
    bundle = json.loads(args.bundle.read_text())
    trace_sha = sha(args.trace)
    if bundle.get('trace_sha256') != trace_sha:
        raise ValueError('source trace differs from event bundle')
    records, frames, settings = read_trace(args.trace)
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        checked = load_event_source_bundle(store, bundle['anchor_id'], records, frames, settings, trace_sha)
    if checked != bundle or sha(args.trace) != trace_sha:
        raise ValueError('event bundle or trace changed since export')
    readiness = assess_reconstruction_inputs(bundle)
    diagnostic_unsupported = allows_unsupported_diagnostic(readiness, args.diagnose_unsupported_source)
    if readiness['status'] != 'eligible_for_diagnostic_probe' and not diagnostic_unsupported:
        raise ValueError('source is not eligible for diagnostic replay: {}'.format('; '.join(readiness['reasons'])))
    validate_route(args.route, settings)
    output = args.output_dir.resolve()
    env = replay_environment(os.environ, settings, args.trace.resolve(), output,
                             bundle['candidate_frame'], args.port, args.tm_port)
    plan = {'scope': 'full benchmark recorded-control replay, not simulator restoration',
            'training_ready': False, 'source_trace_sha256': trace_sha,
            'candidate_frame': bundle['candidate_frame'], 'last_source_frame': bundle['candidate_frame'] + 60,
            'route': str(args.route.resolve()), 'output_dir': str(output), 'input_readiness': readiness,
            'diagnostic_unsupported_source': bool(diagnostic_unsupported)}
    print(json.dumps(plan, indent=2), flush=True)
    if args.dry_run:
        return 0
    with tempfile.TemporaryDirectory(prefix='feedback-replay-import-') as namespace:
        (Path(namespace) / 'Bench2DriveZoo').symlink_to(ROOT, target_is_directory=True)
        env['PYTHONPATH'] = namespace + (os.pathsep + env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        command = ['bash', str(ROOT / 'scripts/closed_loop_common.sh'), 'feedback', '--routes', str(args.route.resolve())]
        status = subprocess.run(command, env=env, check=False).returncode
    if status:
        return status
    target_path = output / 'determinism_trace.jsonl'
    target_records, target_frames, target_settings = read_trace(target_path)
    original_routes = [r['route'] for r in records if r.get('kind') == 'dense_route']
    replay_routes = [r['route'] for r in target_records if r.get('kind') == 'dense_route']
    audit = audit_control_replay(records, frames, settings, target_records, target_frames, target_settings, trace_sha)
    audit['dense_route_matches_source'] = len(original_routes) == len(replay_routes) == 1 and original_routes == replay_routes
    try:
        audit['candidate_scenario_observation'] = compare_candidate_inventory(bundle, target_records)
    except (KeyError, TypeError, ValueError) as exc:
        audit['candidate_scenario_observation'] = {'compared_fields_match': False, 'error': str(exc),
                                                    'scenario_state_validated': False}
    # Pixel differences are reported, not thresholded: modest rendering or
    # weather differences are not evidence of divergent scene evolution.
    candidate_record = next(row for row in bundle['window_records'] if row['frame_number'] == bundle['candidate_frame'])
    if 'bev' in candidate_record.get('artifacts', {}):
        images = output / 'replay_candidate_images'
        comparison = output / 'candidate_camera_comparison'
        command = [sys.executable, str(ROOT / 'scripts/compare_replay_candidate_images.py'),
                   '--source-bundle', str(args.bundle.resolve()), '--feedback-data', str(args.feedback_data.resolve()),
                   '--target-trace', str(target_path), '--candidate-images', str(images), '--output-dir', str(comparison)]
        camera_status = subprocess.run(command, check=False).returncode
        audit['candidate_camera_comparison'] = {'status': 'complete' if camera_status == 0 else 'failed',
                                                'report': str(comparison / 'report.json') if camera_status == 0 else None}
    else:
        audit['candidate_camera_comparison'] = {'status': 'unavailable', 'reason': 'source overhead camera not recorded'}
    audit['training_ready'] = False
    audit['diagnostic_unsupported_source'] = bool(diagnostic_unsupported)
    with (output / 'control_replay_audit.json').open('x') as out:
        json.dump(audit, out, indent=2, allow_nan=False)
        out.write('\n')
    if (diagnostic_unsupported or not audit['control_stream_complete'] or audit['control_errors'] or not audit['dense_route_matches_source'] or
            not audit['comparison']['comparable_settings'] or
            not audit['candidate_scenario_observation']['compared_fields_match'] or
            audit['candidate_camera_comparison']['status'] == 'failed'):
        print('Recorded-control replay failed a control, route, settings, scenario or camera audit.', file=sys.stderr)
        return 1
    print('Recorded-control replay completed; reconstruction validation remains required.', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())

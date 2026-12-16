#!/usr/bin/env python3
"""Probe a partial source-derived ego spawn and failed batch on a dedicated server."""
import argparse
import copy
import hashlib
import inspect
import json
import math
import queue
from pathlib import Path
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.benchmark_failed_spawn_batch import (project_failed_spawn_batch,
    execute_failed_spawn_batch, build_carla_spawn)
from feedback_pipeline.benchmark_background_bootstrap import (project_background_bootstrap,
    execute_background_bootstrap, validate_continuation, validate_observed_prefix_coverage)
from feedback_pipeline.benchmark_environment_compare import compare_environment
from feedback_pipeline.benchmark_trace import WEATHER_FIELDS
from feedback_pipeline.benchmark_trace_compare import read_trace, read_provisional_trace_snapshot
from feedback_pipeline.carla_windows import control_dict
from feedback_pipeline.controlled_ticking_spawn import execute_ego_spawn, project_ego_spawn
from scripts.probe_controlled_ticking_spawn import prepare, transform, synchronous_20hz


def vector(value):
    return [value.x, value.y, value.z]


def ego_errors(source, target):
    return {'position_m': math.dist(source['transform']['location'], target['location']),
            'rotation_deg': max(abs((a-b+180) % 360-180) for a, b in
                                zip(source['transform']['rotation'], target['rotation'])),
            'velocity_mps': math.dist(source['velocity'], target['velocity']),
            'angular_velocity_degps': math.dist(source['angular_velocity'], target['angular_velocity']),
            'acceleration_mps2': math.dist(source['acceleration'], target['acceleration'])}


def observe_environment(world):
    before = world.get_snapshot().frame
    lights = []
    for light in world.get_actors().filter('traffic.traffic_light*'):
        location = light.get_transform().location
        lights.append({'type': light.type_id, 'transform': {'location': vector(location)},
                       'state': str(light.get_state()), 'frozen': light.is_frozen(),
                       'elapsed': light.get_elapsed_time()})
    weather = world.get_weather()
    values = {name: float(getattr(weather, name)) for name in WEATHER_FIELDS}
    return {'traffic_lights': lights, 'weather': values, 'start_frame': before,
            'end_frame': world.get_snapshot().frame}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--provisional-trace-snapshot', action='store_true',
                   help='diagnose an immutable incomplete snapshot; results cannot validate a source trace')
    p.add_argument('--batch-call-id', type=int, required=True)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--include-background', action='store_true',
                   help='also reconstruct observed same-frame background spawns and TM calls')
    p.add_argument('--hypothesis-initial-velocity-source-id', type=int,
                   help='experimentally set this actor velocity from ego speed and recorded spawn heading')
    p.add_argument('--follow-frames', type=int, default=0,
                   help='advance this many recorded-control frames after the first background observation')
    p.add_argument('--observe-collisions', action='store_true',
                   help='attach a diagnostic collision sensor to the reconstructed ego')
    p.add_argument('--restore-collision-candidate', action='store_true',
                   help='attach the original observed fresh collision criterion at the candidate')
    p.add_argument('--observe-environment', action='store_true',
                   help='compare sampled traffic lights and weather')
    p.add_argument('--set-source-weather', action='store_true',
                   help='apply the source batch-frame weather once after world reload')
    p.add_argument('--tm-hybrid-physics', action='store_true',
                   help='enable benchmark-style Traffic Manager hybrid physics for this experiment')
    p.add_argument('--enable-route-lights-behavior', action='store_true',
                   help='run the benchmark route-light behavior in the controlled continuation')
    p.add_argument('--camera-source-bundle', type=Path, help='original event bundle for the candidate camera rig')
    p.add_argument('--allow-incomplete-source-diagnostic', action='store_true',
                   help='inspect an ineligible source without treating it as reconstruction-ready')
    p.add_argument('--camera-feedback-data', type=Path, help='original event feedback store')
    p.add_argument('--camera-output', type=Path, help='directory for the one-frame camera capture')
    p.add_argument('--observe-street-lights', action='store_true',
                   help='observe light-manager state at the mapped camera candidate')
    p.add_argument('--pdm-python', type=Path, help='experimental isolated PDM worker Python')
    p.add_argument('--pdm-route', type=Path, help='dense route exported from the replay source trace')
    p.add_argument('--pdm-worker-log', type=Path, help='new PDM worker log path')
    p.add_argument('--scenario-recorded-controls', action='store_true',
                   help='release reconstructed scenario at candidate while applying recorded ego controls')
    p.add_argument('--observe-scene-every-frame', action='store_true',
                   help='capture dynamic actor states on every released recorded-control frame')
    p.add_argument('--restore-background-candidate', action='store_true',
                   help='experimentally resume observed inactive-junction background behavior after PDM release')
    p.add_argument('--restore-triggerer-candidate', action='store_true',
                   help='experimentally resume the observed scenario triggerer after PDM release')
    p.add_argument('--restore-t-junction-candidate', action='store_true',
                   help='experimentally run the observed inactive T-junction and its blocked-test peer')
    p.add_argument('--restore-lane-candidate', action='store_true',
                   help='also restore the replay-observed lane criterion when it has no prior infraction')
    p.add_argument('--route-completion-observation-trace', type=Path,
                   help='also restore in-progress route completion from a matching benchmark PDM trace')
    p.add_argument('--in-route-observation-trace', type=Path,
                   help='also restore an observed in-route criterion with no prior deviation')
    p.add_argument('--event-sensor-output', type=Path,
                   help='record six cameras at 10 Hz and LiDAR at 20 Hz from -1 to +3 seconds')
    p.add_argument('--event-camera-only', action='store_true',
                   help='isolate camera capture without LiDAR; output remains incomplete')
    p.add_argument('--match-source-navigation-age', action='store_true',
                   help='experimentally align GNSS/IMU startup with recorded source callback history')
    p.add_argument('--lidar-phase-delay-one-tick', action='store_true',
                   help='experimentally spawn the event LiDAR one tick later to test scan-phase alignment')
    p.add_argument('--lidar-auto-phase', action='store_true',
                   help='select between two LiDAR phases using a recorded pre-boundary source sweep')
    p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    if args.hypothesis_initial_velocity_source_id is not None and not args.include_background:
        raise ValueError('initial-velocity hypothesis requires background bootstrap')
    if args.enable_route_lights_behavior and not args.set_source_weather:
        raise ValueError('route-light behavior requires the recorded weather')
    if not 0 <= args.follow_frames <= 200 or (args.follow_frames and not args.include_background):
        raise ValueError('follow-frames requires background and must be between 0 and 200')
    if any((args.camera_source_bundle, args.camera_feedback_data, args.camera_output)) and not all(
            (args.camera_source_bundle, args.camera_feedback_data, args.camera_output, args.include_background)):
        raise ValueError('camera capture requires a bundle, feedback store, output and background continuation')
    if args.observe_street_lights and not args.camera_source_bundle:
        raise ValueError('street-light observation requires a mapped camera candidate')
    if any((args.pdm_python, args.pdm_worker_log)) and not all(
            (args.pdm_python, args.pdm_route, args.pdm_worker_log, args.camera_source_bundle,
             args.camera_feedback_data, args.camera_output, args.include_background)):
        raise ValueError('PDM continuation requires worker paths and a mapped event candidate')
    if args.scenario_recorded_controls and (args.pdm_python or not all((args.pdm_route,
            args.camera_source_bundle, args.camera_feedback_data, args.camera_output,
            args.include_background, args.restore_background_candidate))):
        raise ValueError('recorded-control scenario release requires a route, candidate and background restore, without PDM')
    if args.observe_scene_every_frame and not args.scenario_recorded_controls:
        raise ValueError('per-frame scene observation requires recorded-control release')
    if args.pdm_route and not (args.pdm_python or args.scenario_recorded_controls):
        raise ValueError('scenario route requires PDM or recorded-control release')
    if args.restore_background_candidate and not (args.pdm_python or args.scenario_recorded_controls):
        raise ValueError('background restoration requires scenario release')
    if args.restore_triggerer_candidate and not args.restore_background_candidate:
        raise ValueError('triggerer restoration requires the experimental background restore')
    if args.restore_t_junction_candidate and not args.restore_triggerer_candidate:
        raise ValueError('T-junction restoration requires the experimental triggerer restore')
    if args.restore_lane_candidate and not args.restore_t_junction_candidate:
        raise ValueError('lane restoration requires the experimental T-junction restore')
    if args.route_completion_observation_trace and not args.restore_lane_candidate:
        raise ValueError('route completion restoration requires the experimental lane restore')
    if args.in_route_observation_trace and not args.route_completion_observation_trace:
        raise ValueError('in-route restoration requires the experimental route completion restore')
    if args.restore_collision_candidate and not args.camera_source_bundle:
        raise ValueError('collision criterion restoration requires the original event bundle')
    if args.event_sensor_output and not args.restore_t_junction_candidate:
        raise ValueError('event sensor recording requires the experimental T-junction reconstruction')
    if args.event_camera_only and not args.event_sensor_output:
        raise ValueError('camera-only diagnostic requires event sensor output')
    if args.match_source_navigation_age and not (args.event_sensor_output and args.camera_source_bundle):
        raise ValueError('navigation age matching requires event sensor output and a source bundle')
    if args.lidar_phase_delay_one_tick and (not args.event_sensor_output or args.event_camera_only):
        raise ValueError('LiDAR phase test requires LiDAR event recording')
    if args.lidar_auto_phase and (not args.event_sensor_output or args.event_camera_only or args.lidar_phase_delay_one_tick):
        raise ValueError('automatic LiDAR phase selection requires combined event capture and no fixed delay')
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, frames, settings = (read_provisional_trace_snapshot(args.trace) if args.provisional_trace_snapshot
                                 else read_trace(args.trace))
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise ValueError('trace changed while reading')
    if (str(settings.get('map', '')).split('/')[-1] != 'Town02' or
            settings.get('synchronous_mode') is not True or settings.get('fixed_delta_seconds') != .05):
        raise ValueError('unsupported source settings')
    if args.pdm_route:
        routes = [r['route'] for r in records if r.get('kind') == 'dense_route']
        if len(routes) != 1 or json.loads(args.pdm_route.read_text()) != routes[0]:
            raise ValueError('PDM route differs from the recorded benchmark route')
    ego = project_ego_spawn(records)
    begin = [r for r in records if r.get('kind') == 'batch_rpc_begin' and r.get('call_id') == args.batch_call_id]
    end = [r for r in records if r.get('kind') == 'batch_rpc_end' and r.get('call_id') == args.batch_call_id]
    if len(begin) != 1 or len(end) != 1:
        raise ValueError('batch missing or ambiguous')
    batch = project_failed_spawn_batch(begin[0], end[0])
    delay = batch['source_frame'] - ego['source_end_frame']
    if not 0 <= delay <= 400:
        raise ValueError('unsupported bootstrap frame gap')
    if (args.lidar_phase_delay_one_tick or args.lidar_auto_phase) and delay < 1:
        raise ValueError('LiDAR phase test requires a setup tick before the batch')
    source_world = [r for r in frames if r.get('frame') == batch['source_frame']]
    source_controls = [r for r in records if r.get('kind') == 'submitted_control' and r.get('frame') == batch['source_frame']]
    if args.follow_frames:
        validate_continuation(frames, records, batch_frame=batch['source_frame'], follow_frames=args.follow_frames)
    ego_ends = [r for r in records if r.get('kind') == 'spawn_recipe_end' and
                isinstance(r.get('actor'), dict) and r['actor'].get('id') == ego['source_actor_id']]
    if (len(source_world) != 1 or len(source_controls) != 1 or len(ego_ends) != 1 or
            type(source_controls[0].get('sequence')) is not int or
            not ego_ends[0]['sequence'] < source_controls[0]['sequence'] < begin[0]['sequence']):
        raise ValueError('missing source batch-frame evidence')
    actor_rows = [a for a in source_world[0]['actors'] if a['id'] == ego['source_actor_id']]
    if len(actor_rows) != 1:
        raise ValueError('source ego observation missing')
    source_actor = actor_rows[0]
    camera_specs, camera_source_frame, phase_reference, source_mutation_support, source_readiness = None, None, None, None, None
    source_route_lights = None
    if args.camera_source_bundle:
        from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
        bundle = json.loads(args.camera_source_bundle.read_text())
        if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or
                settings.get('control_replay_source_sha256') != bundle.get('trace_sha256')):
            raise ValueError('camera event bundle is not linked to this replay trace')
        from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs
        source_readiness = assess_reconstruction_inputs(bundle)
        if (source_readiness['status'] != 'eligible_for_diagnostic_probe' and
                not args.allow_incomplete_source_diagnostic):
            raise ValueError('source is not eligible for diagnostic reconstruction: {}'.format(
                '; '.join(source_readiness['reasons'])))
        candidate_ticks = [r for r in bundle.get('ticks', []) if r.get('frame') == bundle.get('candidate_frame')]
        if len(candidate_ticks) != 1:
            raise ValueError('source candidate world observation missing or ambiguous')
        from feedback_pipeline.benchmark_background_bootstrap import audit_actor_mutation_support
        source_mutation_support = audit_actor_mutation_support(bundle.get('trace_events', []),
            stop_frame=bundle['candidate_frame'], stop_sequence=candidate_ticks[0]['world']['sequence'])
        source_mutation_support['tracing_enabled'] = bool(bundle.get('settings', {}).get('actor_mutation_trace'))
        if args.enable_route_lights_behavior:
            from feedback_pipeline.route_lights_restore import select_route_lights_state
            source_route_lights = select_route_lights_state(bundle)
        markers = [r for r in records if r.get('kind') == 'replayed_control' and
                   r.get('source_frame') == bundle.get('candidate_frame')]
        if len(markers) != 1:
            raise ValueError('camera candidate mapping missing or ambiguous')
        camera_source_frame = markers[0]['frame']
        if not batch['source_frame'] + 1 <= camera_source_frame <= batch['source_frame'] + 1 + args.follow_frames:
            raise ValueError('camera candidate is outside requested continuation')
        if args.event_sensor_output:
            mapped = {r['frame']: r['source_frame'] for r in records if r.get('kind') == 'replayed_control'}
            if (camera_source_frame - (22 if args.lidar_auto_phase else 21) < batch['source_frame'] + 2 or
                    camera_source_frame + 60 > batch['source_frame'] + 1 + args.follow_frames or
                    any(mapped.get(camera_source_frame + offset) != bundle['candidate_frame'] + offset
                        for offset in range(-22 if args.lidar_auto_phase else -21, 61))):
                raise ValueError('event sensor recording requires a complete mapped -1 to +3 second interval')
        with ReadOnlyFeedbackStore(args.camera_feedback_data) as store:
            run = store.get(bundle['run_id'])
            round_record = store.get(run.round_id)
            camera_specs = round_record.configuration['sensors']
            if args.lidar_auto_phase:
                import numpy as np
                from feedback_pipeline.lidar_capture import decode_lidar_points
                reference_frame = bundle['candidate_frame'] - 22
                reference = store.get('{}:{}'.format(bundle['run_id'], reference_frame))
                encoded = store.read_artifact(reference.artifacts['LIDAR_TOP'])
                points = decode_lidar_points(encoded)
                reference_ticks = [r for r in bundle['ticks'] if r['frame'] == reference_frame]
                if (len(reference_ticks) != 1 or reference.metadata.get('sensor_frames', {}).get('LIDAR_TOP') != reference_frame or
                        hashlib.sha256(points.tobytes()).hexdigest() !=
                        reference_ticks[0]['observation']['sensors']['LIDAR_TOP']['sha256']):
                    raise ValueError('source LiDAR phase reference is not trace-aligned')
                phase_reference = points.astype(np.float32, copy=False).tobytes()
    background_candidate, triggerer_candidate, blocked_candidate, scenario_context, lane_candidate = None, None, None, None, None
    completion_candidate = None
    in_route_candidate = None
    collision_candidate = None
    if args.restore_collision_candidate:
        from feedback_pipeline.collision_criterion_restore import select_original_collision_candidate
        reference = [r for r in frames if r.get('frame') == camera_source_frame]
        if len(reference) != 1:
            raise ValueError('collision reference frame missing')
        collision_candidate = select_original_collision_candidate(bundle, reference[0])
    if args.restore_background_candidate:
        trees = [r for r in records if r.get('kind') == 'replay_scenario_tree' and
                 r.get('source_frame') == bundle['candidate_frame'] and r.get('frame') == camera_source_frame]
        if len(trees) != 1:
            raise ValueError('candidate scenario observation missing or ambiguous')
        inventory = trees[0]['inventory']
        if (inventory.get('truncated') or inventory.get('errors') or not inventory.get('same_frame') or
                not inventory.get('matches_candidate_frame')):
            raise ValueError('candidate scenario observation failed integrity checks')
        nodes = [n for n in inventory['nodes'] if n.get('type') ==
                 'srunner.scenarios.background_activity.BackgroundBehavior']
        if len(nodes) != 1 or nodes[0].get('state_observation', {}).get('status') != 'partial':
            raise ValueError('partial background candidate observation missing or ambiguous')
        background_candidate = nodes[0]['state_observation']['state']
        if args.restore_triggerer_candidate:
            nodes = [n for n in inventory['nodes'] if n.get('type') ==
                     'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTriggerer']
            if (len(nodes) != 1 or nodes[0].get('status') != 'RUNNING' or
                    nodes[0].get('state_observation', {}).get('status') != 'observed'):
                raise ValueError('running scenario triggerer observation missing or ambiguous')
            triggerer_candidate = nodes[0]['state_observation']['state']
        if args.restore_t_junction_candidate:
            contexts = [r['context'] for r in records if r.get('kind') == 'replay_pdm_scenario_context' and
                        r.get('frame') == camera_source_frame and r.get('source_frame') == bundle['candidate_frame']]
            blocked = [n for n in inventory['nodes'] if n.get('name') == 'AgentBlockedTest']
            by_path = {tuple(n['path']): n for n in inventory['nodes']}
            if (len(contexts) != 1 or len(blocked) != 1 or blocked[0].get('status') != 'RUNNING' or
                    blocked[0].get('state_observation', {}).get('status') != 'partial' or
                    any(by_path.get(path, {}).get('status') != status for path, status in
                        (((2, 0, 2), 'RUNNING'), ((2, 0, 2, 0), 'RUNNING'), ((2, 0, 2, 1), 'INVALID'),
                         ((2, 0, 2, 1, 0, 0), 'INVALID'), ((2, 0, 2, 1, 0, 1), 'INVALID'),
                         ((3, 8), 'RUNNING'), ((3, 8, 0), 'RUNNING'), ((3, 8, 1), 'INVALID'),
                         ((3, 8, 1, 0), 'INVALID')))):
                raise ValueError('candidate T-junction or blocked-test state unsupported')
            scenario_context = contexts[0]
            blocked_candidate = blocked[0]['state_observation']['state']
            if args.restore_lane_candidate:
                lanes = [n for n in inventory['nodes'] if n.get('type') ==
                         'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest']
                if (len(lanes) != 1 or lanes[0].get('status') != 'RUNNING' or
                        lanes[0].get('state_observation', {}).get('status') != 'partial'):
                    raise ValueError('running lane criterion observation missing or ambiguous')
                lane_candidate = lanes[0]['state_observation']['state']
            distance = by_path[(2, 0, 2, 1, 0, 0)]['state_observation']
            timeout = by_path[(2, 0, 2, 1, 0, 1)]['state_observation']
            if (distance.get('status') != 'partial' or distance.get('state') != {
                    'accumulated_distance': 0.0, 'actor_id': ego['source_actor_id'],
                    'previous_location': None, 'target_distance': 200.0} or
                    timeout.get('status') != 'partial' or
                    timeout.get('state', {}).get('duration') != 240.0 or
                    timeout['state'].get('start_time') != 0.0 or
                    timeout['state'].get('scenario_timeout') is not False or
                    timeout['state'].get('terminated') is not False):
                raise ValueError('candidate T-junction contains prior or unsupported behavior state')
    if args.route_completion_observation_trace:
        from feedback_pipeline.route_completion_restore import select_replay_route_completion
        completion_digest = hashlib.sha256(args.route_completion_observation_trace.read_bytes()).hexdigest()
        completion_records, completion_frames, completion_settings = read_trace(args.route_completion_observation_trace)
        if hashlib.sha256(args.route_completion_observation_trace.read_bytes()).hexdigest() != completion_digest:
            raise ValueError('route completion observation trace changed while reading')
        reference = [r for r in frames if r.get('frame') == camera_source_frame]
        if len(reference) != 1:
            raise ValueError('route completion reference frame missing')
        completion_candidate = select_replay_route_completion(completion_records, completion_frames,
            completion_settings, source_sha256=bundle['trace_sha256'], source_frame=bundle['candidate_frame'],
            reference_frame=reference[0])
    if args.in_route_observation_trace:
        from feedback_pipeline.route_completion_restore import select_replay_criterion
        in_route_digest = hashlib.sha256(args.in_route_observation_trace.read_bytes()).hexdigest()
        in_route_records, in_route_frames, in_route_settings = read_trace(args.in_route_observation_trace)
        if hashlib.sha256(args.in_route_observation_trace.read_bytes()).hexdigest() != in_route_digest:
            raise ValueError('in-route observation trace changed while reading')
        reference = [r for r in frames if r.get('frame') == camera_source_frame]
        if len(reference) != 1:
            raise ValueError('in-route reference frame missing')
        in_route_candidate = select_replay_criterion(in_route_records, in_route_frames, in_route_settings,
            source_sha256=bundle['trace_sha256'], source_frame=bundle['candidate_frame'],
            reference_frame=reference[0], criterion='InRouteTest')
    background = None
    next_source = None
    observed_prefix_coverage = None
    if args.include_background:
        background = project_background_bootstrap(records, frame=batch['source_frame'],
            after_sequence=end[0]['sequence'], before_sequence=source_world[0]['sequence'])
        candidates = [r for r in frames if r.get('frame') == batch['source_frame'] + 1]
        if len(candidates) != 1:
            raise ValueError('next source frame is missing or ambiguous')
        next_source = candidates[0]
        stop_frame = camera_source_frame if args.pdm_python or args.scenario_recorded_controls else batch['source_frame'] + 1 + args.follow_frames
        observed_prefix_coverage = validate_observed_prefix_coverage(
            records, frames, batch_begin=begin[0], batch_end=end[0], stop_frame=stop_frame)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    world = client.get_world()
    configured = world.get_settings()
    configured.synchronous_mode, configured.fixed_delta_seconds = True, .05
    world.apply_settings(configured)
    world = client.load_world('Town02', reset_settings=False)
    if args.event_sensor_output:
        client.set_timeout(90)
    if not synchronous_20hz(world.get_settings()):
        raise RuntimeError('fixed synchronous settings not retained')
    if args.set_source_weather:
        weather = world.get_weather()
        for field in WEATHER_FIELDS:
            value = source_world[0]['weather'][field]
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError('invalid source weather')
            setattr(weather, field, value)
        world.set_weather(weather)
    tm = client.get_trafficmanager(args.tm_port)
    tm.set_synchronous_mode(True)
    tm.set_hybrid_physics_mode(args.tm_hybrid_physics)
    tm.set_random_device_seed(0)
    CarlaDataProvider.set_client(client)
    CarlaDataProvider.set_world(world)
    CarlaDataProvider.set_traffic_manager_port(args.tm_port)
    report = {'scope': 'controlled partial bootstrap, not a reconstructed benchmark prefix',
              'training_ready': False, 'source_trace_sha256': digest, 'source_actor': source_actor,
              'source_trace_provisional': args.provisional_trace_snapshot,
              'source_batch_frame': batch['source_frame'], 'ticks_between_spawn_and_batch': delay,
              'set_source_weather': args.set_source_weather, 'tm_hybrid_physics': args.tm_hybrid_physics,
              'limitations': ['scenario, sensors, background actors and worker are not reconstructed',
                              'source tick attribution and other operations are not established',
                              'no RNG or complete provider or TM state reconstruction',
                              'matching failure messages do not prove identical collision geometry']}
    if args.provisional_trace_snapshot:
        report['limitations'].append('incomplete source trace snapshot; final dropped-record count is unknown')
    if observed_prefix_coverage is not None:
        report['observed_prefix_coverage'] = observed_prefix_coverage
    if source_mutation_support is not None:
        report['source_actor_mutation_support'] = source_mutation_support
    if source_readiness is not None:
        report['source_input_readiness'] = source_readiness
    collision_sensor, event_sensors = None, None
    imu_sensor, pdm_worker = None, None
    pdm_initialized = False
    live_background, live_triggerer, trigger_board = None, None, None
    live_scenario, live_criteria, live_blocked, live_lane, live_completion, live_in_route = None, None, None, None, None, None
    live_collision = None
    # The supported probe spans at most 400 setup and 200 follow frames.
    imu_queue = queue.Queue(maxsize=1024)
    cameras = None
    route_lights = None
    collision_events, collision_lock, collision_seen = [], threading.Lock(), threading.Event()
    try:
        def register(actor, point):
            CarlaDataProvider._carla_actor_pool[actor.id] = actor
            CarlaDataProvider.register_actor(actor, transform(point))
        spawn = execute_ego_spawn(ego, frame=lambda: world.get_snapshot().frame,
            prepare_blueprint=lambda expected: prepare(world, expected),
            spawn_raw=lambda blueprint, point: world.try_spawn_actor(blueprint, transform(point)),
            tick=world.tick, register=register)
        actor = world.get_actor(spawn['target_actor_id'])
        def start_imu(sensor_tick):
            nonlocal imu_sensor
            imu_bp = world.get_blueprint_library().find('sensor.other.imu')
            for name, value in {'sensor_tick': sensor_tick, 'noise_seed': '1',
                    'noise_accel_stddev_x': '0.001', 'noise_accel_stddev_y': '0.001',
                    'noise_accel_stddev_z': '0.015', 'noise_gyro_stddev_x': '0.001',
                    'noise_gyro_stddev_y': '0.001', 'noise_gyro_stddev_z': '0.001'}.items():
                imu_bp.set_attribute(name, value)
            imu_sensor = world.spawn_actor(imu_bp, carla.Transform(carla.Location(x=-1.4)), attach_to=actor)
            if event_sensors is not None:
                event_sensors.observe_navigation_spawn('IMU', imu_sensor, world.get_snapshot().frame)
            def on_imu(data):
                if args.pdm_python:
                    imu_queue.put_nowait(data)
                if event_sensors is not None:
                    event_sensors.navigation_callback('IMU', data)
            imu_sensor.listen(on_imu)
        if args.pdm_python:
            from feedback_pipeline.pdm_worker_client import PdmWorkerClient
            pdm_worker = PdmWorkerClient(args.pdm_python, Path(__file__).with_name('pdm_reactive_worker.py'),
                port=args.port, tm_port=args.tm_port, episode_id=world.id, log_path=args.pdm_worker_log)
        if camera_specs is not None:
            from feedback_pipeline.controlled_candidate_cameras import ControlledCandidateCameras
            camera_target_frame = spawn['target_after_frame'] + delay + camera_source_frame - batch['source_frame']
            if args.event_sensor_output:
                from feedback_pipeline.controlled_event_sensors import ControlledEventSensors
                event_sensors = ControlledEventSensors(args.event_sensor_output, camera_target_frame,
                    camera_source_frame, bundle['candidate_frame'], camera_specs,
                    include_lidar=not args.event_camera_only, include_navigation=True,
                    lidar_phase_delay_ticks=1 if args.lidar_phase_delay_one_tick else 0,
                    phase_reference=phase_reference)
                if not args.event_camera_only and not args.lidar_phase_delay_one_tick:
                    event_sensors.start_lidar(world, carla, actor, phase_index=0 if args.lidar_auto_phase else None)
            cameras = ControlledCandidateCameras(world, carla, actor, camera_specs, camera_target_frame,
                on_image=event_sensors.camera_callback if event_sensors else None)
        navigation_plan = None
        if args.match_source_navigation_age:
            from feedback_pipeline.navigation_start_plan import plan_navigation_start
            navigation_plan = plan_navigation_start(bundle, camera_target_frame, spawn['target_after_frame'],
                                                    spawn['target_after_frame'] + delay)
            report['navigation_start_plan'] = navigation_plan
        def start_navigation():
            tick = navigation_plan['runtime_sensor_tick'] if navigation_plan else '0.05'
            start_imu(tick)
            if event_sensors is not None:
                event_sensors.start_navigation(world, carla, actor, camera_specs,
                    runtime_sensor_tick=tick if navigation_plan else None)
            if navigation_plan:
                threading.Event().wait(.2)
        if (args.pdm_python or args.event_sensor_output) and (
                navigation_plan is None or navigation_plan['target_spawn_frame'] == spawn['target_after_frame']):
            start_navigation()
        if args.observe_collisions:
            collision_sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                                  carla.Transform(), attach_to=actor)
            def on_collision(event):
                try:
                    entry = {'frame': event.frame, 'other_actor_id': event.other_actor.id,
                             'other_actor_type': event.other_actor.type_id,
                             'normal_impulse': vector(event.normal_impulse)}
                except Exception as exc:
                    entry = {'error': '{}: {}'.format(type(exc).__name__, exc)}
                with collision_lock:
                    collision_events.append(entry)
                collision_seen.set()
            collision_sensor.listen(on_collision)
        phase_arm_frame = None
        for setup_tick in range(delay):
            setup_frame = world.tick()
            if navigation_plan is not None and setup_frame == navigation_plan['target_spawn_frame']:
                start_navigation()
            if setup_tick == 0 and args.lidar_phase_delay_one_tick:
                event_sensors.start_lidar(world, carla, actor)
            if args.lidar_auto_phase and len(event_sensors.phase_sensors) == 1 and event_sensors.wait_first_lidar(setup_frame):
                if phase_arm_frame is None:
                    phase_arm_frame = setup_frame
                elif setup_frame == phase_arm_frame + 1:
                    event_sensors.start_lidar(world, carla, actor, phase_index=1)
                    report['lidar_phase_start'] = {'first_sensor_sample_frame': event_sensors.phase_first_frame,
                        'synchronized_frame': phase_arm_frame, 'second_sensor_spawn_frame': setup_frame}
                    # Let the subscription connect while the synchronous world is paused.
                    threading.Event().wait(.2)
                else:
                    phase_arm_frame = setup_frame
        if args.lidar_auto_phase and len(event_sensors.phase_sensors) != 2:
            raise RuntimeError('first LiDAR did not start during the setup prefix')
        if navigation_plan is not None and (imu_sensor is None or event_sensors.gnss_sensor is None):
            raise RuntimeError('navigation sensors did not start at the planned frame')
        if args.enable_route_lights_behavior:
            from srunner.scenariomanager.lights_sim import RouteLightsBehavior
            route_lights = (RouteLightsBehavior(actor, radius=source_route_lights['radius'],
                                               radius_increase=source_route_lights['radius_increase'])
                            if source_route_lights is not None else RouteLightsBehavior(actor))
            report['route_lights_behavior'] = {'source_sha256': hashlib.sha256(
                inspect.getsource(RouteLightsBehavior).encode()).hexdigest(),
                'source_candidate_state': source_route_lights,
                'scope': 'directly ticked benchmark behavior; not the restored scenario tree'}
            CarlaDataProvider.on_carla_tick()
        if args.restore_t_junction_candidate or args.restore_collision_candidate:
            from srunner.scenariomanager.timer import GameTime
            GameTime.restart()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
        command = source_controls[0]['submitted_command']
        actor.apply_control(carla.VehicleControl(**command))
        if route_lights is not None:
            route_lights.update()
        actual = []
        def apply(commands, tick):
            responses = client.apply_batch_sync(commands, tick)
            actual.extend({'actor_id': int(item.actor_id), 'error': str(item.error)} for item in responses)
            return actual
        outcome = execute_failed_spawn_batch(batch, frame=lambda: world.get_snapshot().frame,
            make_spawn=lambda command: build_carla_spawn(command, carla=carla,
                blueprint_library=world.get_blueprint_library(), target_tm_port=args.tm_port),
            apply_batch=apply)
        snapshot = world.get_snapshot().find(actor.id)
        pose = snapshot.get_transform()
        sampled = {'location': vector(pose.location), 'rotation': [pose.rotation.pitch, pose.rotation.yaw, pose.rotation.roll],
                   'velocity': vector(snapshot.get_velocity()), 'angular_velocity': vector(snapshot.get_angular_velocity()),
                   'acceleration': vector(snapshot.get_acceleration())}
        report.update(status='completed', ego_spawn=spawn, batch_execution=outcome, target_ego=sampled,
                      ego_errors=ego_errors(source_actor, sampled), actual_responses=actual)
        environment_samples = []
        def capture_environment(source_frame):
            target = observe_environment(world)
            if target['start_frame'] != target['end_frame']:
                raise RuntimeError('world advanced during environment observation')
            environment_samples.append({'source_frame': source_frame['frame'],
                'target_frame': target['start_frame'], 'comparison': compare_environment(source_frame, target)})
        if args.observe_environment:
            capture_environment(source_world[0])
        if background is not None:
            def spawn_background(item):
                description, blueprint = prepare(world, item['blueprint'])
                if description != item['blueprint']:
                    raise ValueError('background blueprint differs')
                point = copy.deepcopy(item['spawn_point'])
                point['location'][2] += .2
                vehicle = world.try_spawn_actor(blueprint, transform(point))
                if vehicle is None or dict(vehicle.attributes) != {a['id']: a['value'] for a in item['blueprint']['attributes']}:
                    raise RuntimeError('background spawn failed or attributes differ; discard world')
                vehicle.set_autopilot(True, args.tm_port)
                register(vehicle, item['spawn_point'])
                return vehicle
            actor_map = execute_background_bootstrap(background, frame=lambda: world.get_snapshot().frame,
                spawn=spawn_background, configure=lambda vehicle, method, value: getattr(tm, method)(vehicle, value),
                set_velocity=lambda vehicle, v: vehicle.set_target_velocity(carla.Vector3D(x=v[0], y=v[1], z=v[2])))
            if args.hypothesis_initial_velocity_source_id is not None:
                ident = args.hypothesis_initial_velocity_source_id
                if ident not in actor_map:
                    raise ValueError('hypothesis actor not present in the bootstrap')
                operation = next(op for op in background['operations'] if op['kind'] == 'spawn' and
                                 op['source_actor_id'] == ident)
                speed = actor.get_velocity().length()
                forward = transform(operation['spawn_point']).get_forward_vector()
                target_velocity = forward * speed
                actor_map[ident].set_target_velocity(target_velocity)
                report['initial_velocity_hypothesis'] = {'source_actor_id': ident, 'ego_speed_mps': speed,
                    'target_velocity': vector(target_velocity), 'observed_source_rpc': False,
                    'note': 'hypothesis inferred from source code; not an observed source command'}
            world.tick()
            if args.restore_t_junction_candidate or args.restore_collision_candidate:
                GameTime.on_carla_tick(world.get_snapshot().timestamp)
            if route_lights is not None:
                CarlaDataProvider.on_carla_tick()
            if args.observe_environment:
                capture_environment(next_source)
            observations = []
            for source_id, target_actor in actor_map.items():
                matches = [a for a in next_source['actors'] if a['id'] == source_id]
                target_snapshot = world.get_snapshot().find(target_actor.id)
                if len(matches) != 1 or target_snapshot is None:
                    raise RuntimeError('next-frame actor is missing')
                pose = target_snapshot.get_transform()
                target = {'location': vector(pose.location), 'rotation': [pose.rotation.pitch, pose.rotation.yaw, pose.rotation.roll],
                          'velocity': vector(target_snapshot.get_velocity()),
                          'angular_velocity': vector(target_snapshot.get_angular_velocity()),
                          'acceleration': vector(target_snapshot.get_acceleration())}
                observations.append({'source_id': source_id, 'target_id': target_actor.id,
                                     'source': matches[0], 'target': target, 'errors': ego_errors(matches[0], target),
                                     'target_observed_control': control_dict(target_actor.get_control()),
                                     'control_note': 'separate RPC after snapshot; not atomic or a TM internal state'})
            report.update(background_scope='same-frame observed spawns and settings; no full TM restoration',
                          background_operations=background['operations'], background_next_frame=observations)
            if args.follow_frames:
                continuation = []
                source_frames = {entry['frame']: entry for entry in frames}
                controls = {entry['frame']: entry for entry in records if entry.get('kind') == 'submitted_control'}
                pdm_decisions = []
                report['background_follow_frames'] = continuation
                if args.pdm_python:
                    report['pdm_decisions'] = pdm_decisions
                if event_sensors is not None:
                    report['event_actor_observations'] = []
                for source_frame in range(batch['source_frame'] + 1, batch['source_frame'] + 1 + args.follow_frames):
                    current, following, control = source_frames.get(source_frame), source_frames.get(source_frame + 1), controls.get(source_frame)
                    if not current or not following or not control:
                        raise ValueError('continuation source frame or control missing')
                    if source_route_lights is not None and source_frame == camera_source_frame:
                        current_lights = {'previous_night_mode': route_lights._prev_night_mode,
                                          'radius': route_lights._radius,
                                          'radius_increase': route_lights._radius_increase}
                        report['route_lights_behavior']['candidate_state'] = current_lights
                        if current_lights != source_route_lights:
                            raise ValueError('route-light behavior differs at candidate')
                    released = bool((args.pdm_python or args.scenario_recorded_controls) and source_frame >= camera_source_frame)
                    if collision_candidate is not None and source_frame == camera_source_frame:
                        if not continuation:
                            raise ValueError('collision candidate lacks a previous boundary observation')
                        errors = continuation[-1]['ego_errors']
                        if any(not math.isfinite(errors[k]) or errors[k] > limit for k, limit in
                               (('position_m', .05), ('rotation_deg', .5), ('velocity_mps', .05),
                                ('angular_velocity_degps', .05))):
                            raise ValueError('reconstructed collision ego differs at candidate')
                        import py_trees
                        from srunner.scenariomanager.scenarioatomics import atomic_criteria
                        from feedback_pipeline.collision_criterion_restore import start_fresh_collision_criterion
                        live_collision = atomic_criteria.CollisionTest(actor,
                            terminate_on_failure=collision_candidate['terminate_on_failure'])
                        report['restored_collision'] = start_fresh_collision_criterion(live_collision,
                            collision_candidate, source_path=atomic_criteria.__file__,
                            actor_mapping={collision_candidate['actor_id']: actor.id}, world=world,
                            running_status=py_trees.common.Status.RUNNING)
                        report['restored_collision']['original_candidate_frame'] = bundle['candidate_frame']
                    if released:
                        snapshot = world.get_snapshot()
                        if args.restore_background_candidate and live_background is None:
                            import numpy as np
                            from agents.navigation.local_planner import RoadOption
                            from srunner.scenarios.background_activity import BackgroundBehavior, Source
                            from feedback_pipeline.background_candidate_restore import restore_background_candidate
                            from feedback_pipeline.controlled_route import deserialize_dense_route
                            _, route = deserialize_dense_route(json.loads(args.pdm_route.read_text()),
                                lambda location, rotation: transform({'location': [location['x'], location['y'], location['z']],
                                    'rotation': [rotation['pitch'], rotation['yaw'], rotation['roll']]}), RoadOption)
                            live_background = BackgroundBehavior(actor, route)
                            live_background._create_junction_dict()
                            report['restored_background'] = restore_background_candidate(
                                live_background, background_candidate, actor_map, Source, np)
                            if args.restore_triggerer_candidate:
                                import py_trees
                                from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer
                                from feedback_pipeline.running_scenario_triggerer import restore_running_triggerer
                                config = triggerer_candidate['triggerer']['configuration']
                                registry = [(entry['name'], carla.Location(*entry['location'])) for entry in config['registry']]
                                trigger_board = py_trees.blackboard.Blackboard()
                                for name, _ in registry:
                                    if trigger_board.set(name, False) is not True:
                                        raise RuntimeError('failed to initialize trigger blackboard')
                                live_triggerer = ScenarioTriggerer(actor, route, registry, config['trigger_distance'])
                                restore_running_triggerer(live_triggerer, trigger_board, triggerer_candidate)
                                report['restored_triggerer'] = {'scope': 'running triggerer and its registered blackboard values only',
                                    'training_ready': False, 'limitations': ['scenario subtree and other blackboard entries are not restored']}
                                if args.restore_t_junction_candidate:
                                    from feedback_pipeline.real_t_junction_candidate import build_inactive_t_junction
                                    live_scenario, live_criteria, live_blocked = build_inactive_t_junction(
                                        actor, registry, scenario_context, blocked_candidate)
                                    report['restored_t_junction'] = {'scope': 'inactive T-junction behavior and criterion plus blocked-test peer',
                                        'training_ready': False, 'clock_note': 'game clock advanced from first observed control frame',
                                        'limitations': ['other route criteria, full tree and concurrent worker are not restored']}
                                    if args.restore_lane_candidate:
                                        from srunner.scenariomanager.scenarioatomics import atomic_criteria
                                        from feedback_pipeline.outside_route_lanes_restore import restore_fresh_event_lane_criterion
                                        live_lane = atomic_criteria.OutsideRouteLanesTest(actor, route)
                                        report['restored_lane'] = restore_fresh_event_lane_criterion(
                                            live_lane, lane_candidate, source_path=atomic_criteria.__file__,
                                            actor_mapping={lane_candidate['actor_id']: actor.id}, board=trigger_board,
                                            location_factory=carla.Location)
                                        live_lane.status = py_trees.common.Status.RUNNING
                                        report['restored_lane']['source_note'] = 'criterion state observed in the full recorded-control replay, not the original source capture'
                                        if completion_candidate is not None:
                                            from feedback_pipeline.route_completion_restore import restore_in_progress_route_completion
                                            live_completion = atomic_criteria.RouteCompletionTest(actor, route)
                                            report['restored_route_completion'] = restore_in_progress_route_completion(
                                                live_completion, completion_candidate, source_path=atomic_criteria.__file__,
                                                actor_mapping={completion_candidate['actor_id']: actor.id})
                                            live_completion.status = py_trees.common.Status.RUNNING
                                            report['restored_route_completion']['source_trace_sha256'] = completion_digest
                                            if in_route_candidate is not None:
                                                from feedback_pipeline.in_route_restore import restore_fresh_in_route_criterion
                                                if (in_route_candidate.get('in_route_blackboard') != {'present': True, 'value': True} or
                                                        in_route_candidate.get('event_count') != 0 or
                                                        trigger_board.__dict__.get('InRoute', True) is not True):
                                                    raise ValueError('in-route blackboard or event history unsupported')
                                                # This benchmark version's constructor has a typo in the
                                                # explicit-minimum branch. Its default computes max / 2.
                                                if in_route_candidate['offroad_min'] != in_route_candidate['offroad_max'] / 2:
                                                    raise ValueError('in-route minimum cannot be constructed by this benchmark version')
                                                live_in_route = atomic_criteria.InRouteTest(actor, route,
                                                    offroad_min=None,
                                                    offroad_max=in_route_candidate['offroad_max'],
                                                    terminate_on_failure=in_route_candidate['terminate_on_failure'])
                                                report['restored_in_route'] = restore_fresh_in_route_criterion(
                                                    live_in_route, in_route_candidate, source_path=atomic_criteria.__file__,
                                                    actor_mapping={in_route_candidate['actor_id']: actor.id}, board=trigger_board)
                                                live_in_route.status = py_trees.common.Status.RUNNING
                                                report['restored_in_route']['source_trace_sha256'] = in_route_digest
                        if args.pdm_python and not pdm_initialized:
                            pdm_worker.initialize(ego_id=actor.id, actor_ids=[actor.id] + [v.id for v in actor_map.values()],
                                route=args.pdm_route, frame=snapshot.frame, align_route=True,
                                diagnostic_benchmark=True, diagnostic_reanchor=True)
                            pdm_initialized = True
                            report['pdm_provenance'] = pdm_worker.provenance
                        if args.pdm_python:
                            while True:
                                imu = imu_queue.get(timeout=10)
                                if imu.frame >= snapshot.frame:
                                    break
                            if imu.frame != snapshot.frame or world.get_snapshot().frame != snapshot.frame:
                                raise RuntimeError('PDM IMU is not synchronized to the current frame')
                            values = vector(imu.accelerometer) + vector(imu.gyroscope) + [imu.compass]
                            action = pdm_worker.step(snapshot.frame, snapshot.timestamp.elapsed_seconds, values)
                            pdm_decisions.append({'source_frame': source_frame, 'target_frame': snapshot.frame,
                                                  'imu': values, 'control': action,
                                                  'policy_diagnostic': pdm_worker.last_diagnostic})
                            command = action
                        else:
                            command = control['submitted_command']
                        step = {'operations': []}
                    else:
                        relevant = [entry for entry in records if entry.get('frame') == source_frame and
                            entry.get('kind') in ('spawn_recipe_begin', 'background_tm_begin', 'target_velocity_begin') and
                            entry['sequence'] < current['sequence']]
                        if any(entry['sequence'] < control['sequence'] for entry in relevant):
                            raise ValueError('observed background operation precedes ego control')
                        step = project_background_bootstrap(records, frame=source_frame,
                            after_sequence=control['sequence'], before_sequence=current['sequence'],
                            initial_actor_ids=actor_map.keys())
                        command = control['submitted_command']
                    if event_sensors is not None and camera_source_frame-21 <= source_frame <= camera_source_frame+60:
                        from feedback_pipeline.controlled_event_actors import observe_event_actors
                        actor_observation = observe_event_actors(world, actor.id)
                        actor_observation['source_replay_frame'] = source_frame
                        actor_observation['original_source_frame'] = bundle['candidate_frame'] + source_frame-camera_source_frame
                        report['event_actor_observations'].append(actor_observation)
                    actor.apply_control(carla.VehicleControl(**command))
                    if live_collision is not None:
                        live_collision.tick_once()
                    if route_lights is not None:
                        route_lights.update()
                    if released and live_background is not None:
                        from feedback_pipeline.background_inventory_observation import observe_background_fields
                        if args.scenario_recorded_controls and (args.observe_scene_every_frame or
                                (source_frame - camera_source_frame) % 10 == 0):
                            from feedback_pipeline.controlled_event_actors import observe_event_actors
                            scene = observe_event_actors(world, actor.id)
                            scene['source_frame'] = source_frame
                            report.setdefault('live_scene_actor_observations', []).append(scene)
                        if (source_frame - camera_source_frame) % 10 == 0:
                            report.setdefault('live_background_observations', []).append({
                                'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                'state': observe_background_fields(live_background)})
                            if live_triggerer is not None:
                                from feedback_pipeline.running_scenario_triggerer import capture_running_triggerer
                                report.setdefault('live_triggerer_observations', []).append({
                                    'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                    'state': capture_running_triggerer(live_triggerer, trigger_board)})
                            if live_scenario is not None:
                                from feedback_pipeline.scenario_tree_inventory import observe_scenario_tree
                                from feedback_pipeline.blocked_timeout_checkpoint import observe_running_blocked_test
                                report.setdefault('live_t_junction_observations', []).append({
                                    'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                    'behavior': observe_scenario_tree(world, live_scenario, include_node_state=True),
                                    'criteria': observe_scenario_tree(world, live_criteria, include_node_state=True),
                                    'blocked': observe_running_blocked_test(live_blocked, trigger_board)})
                            if live_lane is not None:
                                from feedback_pipeline.scenario_tree_state_observation import observe_node_state
                                report.setdefault('live_lane_observations', []).append({
                                    'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                    'status': live_lane.status.name, 'state_observation': observe_node_state(live_lane,
                                        'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest')})
                            if live_completion is not None:
                                from feedback_pipeline.scenario_tree_state_observation import observe_node_state
                                report.setdefault('live_route_completion_observations', []).append({
                                    'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                    'status': live_completion.status.name, 'state_observation': observe_node_state(live_completion,
                                        'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest')})
                            if live_in_route is not None:
                                from feedback_pipeline.scenario_tree_state_observation import observe_node_state
                                report.setdefault('live_in_route_observations', []).append({
                                    'source_frame': source_frame, 'target_frame': world.get_snapshot().frame,
                                    'status': live_in_route.status.name, 'state_observation': observe_node_state(live_in_route,
                                        'srunner.scenariomanager.scenarioatomics.atomic_criteria.InRouteTest')})
                        if live_triggerer is not None:
                            live_triggerer.tick_once()
                        live_background.update()
                        if live_scenario is not None:
                            live_scenario.tick_once()
                            live_blocked.tick_once()
                            live_criteria.tick_once()
                        if live_lane is not None:
                            live_lane.tick_once()
                        if live_completion is not None:
                            live_completion.tick_once()
                        if live_in_route is not None:
                            live_in_route.tick_once()
                    if not released:
                        actor_map = execute_background_bootstrap(step, frame=lambda: world.get_snapshot().frame,
                            spawn=spawn_background, configure=lambda vehicle, method, value: getattr(tm, method)(vehicle, value),
                            set_velocity=lambda vehicle, v: vehicle.set_target_velocity(carla.Vector3D(x=v[0], y=v[1], z=v[2])),
                            initial_actors=actor_map)
                    if event_sensors is not None:
                        event_sensors.wait_capacity()
                        event_sensors.progress('before_world_tick', source_frame, world.get_snapshot().frame)
                    world.tick()
                    if event_sensors is not None:
                        if args.lidar_auto_phase and world.get_snapshot().frame == event_sensors.phase_reference_frame:
                            event_sensors.wait_phase_selection()
                            event_sensors.phase_selection.update(reference_original_frame=bundle['candidate_frame']-22,
                                reference_raw_sha256=hashlib.sha256(phase_reference).hexdigest())
                        event_sensors.progress('after_world_tick', source_frame, world.get_snapshot().frame)
                    if args.restore_t_junction_candidate or args.restore_collision_candidate:
                        GameTime.on_carla_tick(world.get_snapshot().timestamp)
                    if route_lights is not None or live_background is not None or args.restore_collision_candidate:
                        CarlaDataProvider.on_carla_tick()
                    if args.observe_street_lights and following['frame'] == camera_source_frame:
                        from feedback_pipeline.street_light_observation import observe_street_lights
                        report['street_lights_at_candidate'] = observe_street_lights(world, actor)
                    if args.observe_environment:
                        capture_environment(following)
                    source_actors = {entry['id']: entry for entry in following['actors']}
                    compared = []
                    for ident, target_actor in actor_map.items():
                        snap = world.get_snapshot().find(target_actor.id)
                        if ident not in source_actors or snap is None:
                            raise RuntimeError('continuation actor missing')
                        pose = snap.get_transform()
                        state = {'location': vector(pose.location), 'rotation': [pose.rotation.pitch, pose.rotation.yaw, pose.rotation.roll],
                                 'velocity': vector(snap.get_velocity()), 'angular_velocity': vector(snap.get_angular_velocity()),
                                 'acceleration': vector(snap.get_acceleration())}
                        compared.append({'source_id': ident, 'target_id': target_actor.id,
                                         'errors': ego_errors(source_actors[ident], state),
                                         'target_state': state,
                                         'source_observed_control': source_actors[ident].get('observed_control'),
                                         'target_observed_control': control_dict(target_actor.get_control())})
                    ego_snapshot = world.get_snapshot().find(actor.id)
                    if ego['source_actor_id'] not in source_actors or ego_snapshot is None:
                        raise RuntimeError('continuation ego is missing')
                    ego_pose = ego_snapshot.get_transform()
                    ego_state = {'location': vector(ego_pose.location),
                                 'rotation': [ego_pose.rotation.pitch, ego_pose.rotation.yaw, ego_pose.rotation.roll],
                                 'velocity': vector(ego_snapshot.get_velocity()),
                                 'angular_velocity': vector(ego_snapshot.get_angular_velocity()),
                                 'acceleration': vector(ego_snapshot.get_acceleration())}
                    continuation.append({'source_control_frame': source_frame, 'source_observed_frame': source_frame + 1,
                                         'target_frame': world.get_snapshot().frame, 'operations': step['operations'],
                                         'ego_errors': ego_errors(source_actors[ego['source_actor_id']], ego_state), 'target_ego': ego_state,
                                         'actors': compared})
                if event_sensors is not None and continuation:
                    from feedback_pipeline.controlled_event_actors import (observe_event_actors,
                        append_terminal_observation)
                    append_terminal_observation(report['event_actor_observations'], continuation,
                        camera_source_frame, bundle['candidate_frame'], lambda: observe_event_actors(world, actor.id))
                report['background_follow_frames'] = continuation
                if args.pdm_python:
                    report['pdm_decisions'] = pdm_decisions
                    report['pdm_scope'] = ('experimental release at mapped real-event candidate; TM traffic continues, '
                        'but later source operations and the benchmark scenario tree are not reconstructed')
                if args.scenario_recorded_controls:
                    report['scenario_recorded_controls_scope'] = ('experimental release at candidate with recorded ego controls; '
                        'later source operations are not replayed and the full scenario tree is not restored')
        if args.observe_environment:
            report['environment_samples'] = environment_samples
        if collision_sensor is not None:
            collision_seen.wait(1.)
            with collision_lock:
                report['collision_sensor_events'] = [dict(entry,
                    mapped_source_frame=(batch['source_frame'] + entry['frame'] - outcome['target_frame'])
                    if type(entry.get('frame')) is int else None) for entry in collision_events]
            report['collision_sensor_scope'] = ('asynchronous callback observations; missing callbacks, '
                                                'late delivery and collision identity are not ruled out')
        if live_collision is not None:
            from feedback_pipeline.scenario_tree_state_observation import observe_node_state
            report['collision_criterion_final'] = {
                'state_observation': observe_node_state(live_collision,
                    'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest'),
                'events': [{'type': event.get_type().name, 'frame': event.get_frame(),
                            'message': event.get_message()} for event in live_collision.events],
                'limitations': ['callbacks and provider cache updates are asynchronous',
                                'event frame is ScenarioRunner GameTime, not the original frame']}
        if cameras is not None:
            camera_manifest = cameras.save(args.camera_output)
            report['camera_capture'] = {'source_replay_frame': camera_source_frame,
                'original_source_frame': bundle['candidate_frame'], 'target_frame': camera_target_frame,
                'manifest': str(args.camera_output / 'manifest.json'), 'cameras': len(camera_manifest['cameras'])}
        if event_sensors is not None:
            event_manifest = event_sensors.finish()
            if navigation_plan is not None:
                expected_first = navigation_plan['expected_target_first_frame']
                for name, callback_frames in event_manifest['navigation_callback_frames'].items():
                    before_candidate = [frame for frame in callback_frames if frame <= camera_target_frame]
                    expected = list(range(expected_first, camera_target_frame + 1))
                    if before_candidate != expected:
                        raise RuntimeError('{} navigation callback age differs from the planned source'.format(name))
            report['event_sensors'] = {'manifest': str(args.event_sensor_output / 'manifest.json'),
                                       'frames': len(event_manifest['frames']), 'training_ready': False}
    except Exception as exc:
        report.update(status='failed', error='{}: {}'.format(type(exc).__name__, exc))
        raise
    finally:
        if event_sensors is not None:
            report['event_sensor_diagnostics'] = {'seen': len(event_sensors.seen), 'saved': len(event_sensors.saved),
                                                  'errors': list(event_sensors.errors),
                                                  'includes_lidar': event_sensors.include_lidar,
                                                  'phase_candidate_bins': {str(k): v.tolist() for k, v in event_sensors.phase_candidates.items()}}
        if pdm_worker is not None:
            pdm_worker.close()
        if imu_sensor is not None:
            imu_sensor.stop()
            imu_sensor.destroy()
        if live_background is not None:
            import py_trees
            live_background.terminate(py_trees.common.Status.INVALID)
        if live_collision is not None:
            import py_trees
            live_collision.terminate(py_trees.common.Status.INVALID)
        if route_lights is not None:
            import py_trees
            route_lights.terminate(py_trees.common.Status.INVALID)
        if cameras is not None:
            cameras.close()
        if event_sensors is not None:
            event_sensors.close()
        if collision_sensor is not None:
            collision_sensor.stop()
            collision_sensor.destroy()
        CarlaDataProvider.cleanup()
        with args.output.open('x') as out:
            json.dump(report, out, indent=2, allow_nan=False)
            out.write('\n')
    print(json.dumps({'status': report['status'], 'output': str(args.output), 'training_ready': False}))


if __name__ == '__main__':
    main()

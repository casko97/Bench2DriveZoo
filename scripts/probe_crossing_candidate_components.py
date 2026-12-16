#!/usr/bin/env python3
"""Probe crossing component restore in a dedicated CARLA world; not a replay."""
import argparse
import hashlib
import json
import math
import queue
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def observed_background_controls(frame, vehicle_ids, ego_id, walker_id):
    actors = frame.get('actors', [])
    by_actor = {row['id']: row for row in actors}
    if len(by_actor) != len(actors):
        raise ValueError('duplicate actor IDs in background control frame')
    result = {}
    for ident in vehicle_ids:
        if ident in (ego_id, walker_id):
            continue
        row = by_actor.get(ident)
        if not isinstance(row, dict) or not isinstance(row.get('observed_control'), dict):
            raise ValueError('background observed control missing for actor {}'.format(ident))
        control = row['observed_control']
        keys = {'steer', 'throttle', 'brake', 'reverse', 'hand_brake', 'gear', 'manual_gear_shift'}
        if (set(control) != keys or any(type(control[k]) not in (int, float) or not math.isfinite(control[k])
                                        for k in ('steer', 'throttle', 'brake')) or
                any(type(control[k]) is not bool for k in ('reverse', 'hand_brake', 'manual_gear_shift')) or
                type(control['gear']) is not int):
            raise ValueError('invalid background observed control for actor {}'.format(ident))
        result[ident] = control
    return result


def compare_actor_box(source, target):
    """Compare recorded bounding-box fields to a live actor's local box."""
    box = source['bounding_box']
    observed = target.bounding_box
    pairs = [('extent.' + key, box['extent'][key], getattr(observed.extent, key)) for key in ('x', 'y', 'z')]
    pairs += [('location.' + key, box['location'][key], getattr(observed.location, key)) for key in ('x', 'y', 'z')]
    pairs += [('rotation.' + key, box['rotation_degrees'][key], getattr(observed.rotation, key))
              for key in ('pitch', 'yaw', 'roll')]
    if any(type(a) not in (int, float) or not math.isfinite(a) or not math.isfinite(b) for _, a, b in pairs):
        raise ValueError('invalid bounding box')
    return {'source_actor_id': source['id'], 'target_actor_id': target.id,
            'source_type': source['type'], 'target_type': target.type_id,
            'target_attributes': dict(target.attributes),
            'max_absolute_component_difference': max(abs(a - b) for _, a, b in pairs),
            'component_differences': {key: b - a for key, a, b in pairs},
            'scope': 'actor-local reported bounding box, not collision shape or full actor attributes'}


def source_spawn_attributes(records, actor_ids):
    result = {}
    for row in records:
        actor = row.get('actor')
        if row.get('kind') != 'spawn_recipe_end' or row.get('error') is not None or not isinstance(actor, dict):
            continue
        ident = actor.get('id')
        if ident not in actor_ids:
            continue
        if ident in result or not isinstance(actor.get('attributes'), dict) or not isinstance(actor.get('type'), str):
            raise ValueError('invalid or duplicate source actor spawn recipe')
        attrs = actor['attributes']
        if any(not isinstance(k, str) or not isinstance(v, str) for k, v in attrs.items()):
            raise ValueError('invalid source actor attributes')
        result[ident] = {'type': actor['type'], 'attributes': attrs}
    if set(result) != set(actor_ids):
        raise ValueError('source actor spawn recipes are incomplete')
    return result


def source_blueprint(world, recipe):
    blueprint = world.get_blueprint_library().find(recipe['type'])
    for key, value in recipe['attributes'].items():
        if not blueprint.has_attribute(key):
            raise ValueError('source blueprint attribute missing: {}'.format(key))
        if blueprint.get_attribute(key).is_modifiable:
            blueprint.set_attribute(key, value)
    return blueprint


def validate_initial_imu(values, offset):
    if len(values) != 7 or any(not math.isfinite(value) for value in values):
        raise ValueError('invalid PDM IMU values')
    if offset <= 3 and max(abs(value) for value in values[:3]) > 100.0:
        raise ValueError('PDM IMU warm-up acceleration is implausible; sensor history is not restored')


def source_imu_location_history(bundle, candidate):
    samples = []
    for frame in (candidate - 1, candidate):
        rows = [r for r in bundle.get('window_records', []) if r.get('frame_number') == frame]
        if len(rows) != 1:
            raise ValueError('source IMU history frame missing or duplicated')
        header = rows[0].get('policy_context', {}).get('sensor_header_observations', {}).get('IMU', {})
        if header.get('status') != 'observed_header' or header.get('aligned') is not True or header.get('frame') != frame:
            raise ValueError('source IMU history is not aligned')
        location, timestamp = header.get('location'), header.get('timestamp')
        if (not isinstance(location, dict) or set(location) != {'x', 'y', 'z'} or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in location.values()) or
                type(timestamp) not in (int, float) or not math.isfinite(timestamp)):
            raise ValueError('invalid source IMU history')
        samples.append({'frame': frame, 'location': [location[k] for k in ('x', 'y', 'z')],
                        'timestamp': timestamp})
    delta = samples[1]['timestamp'] - samples[0]['timestamp']
    if abs(delta - .05) > 1e-5:
        raise ValueError('source IMU history timestep differs from the simulator')
    return {'samples': samples, 'delta_seconds': delta,
            'scope': 'two observed positions only; noise RNG and sensor queues are not restored'}


def compare_imu_sample(source_window, source_frame, sample, comparable):
    source = source_window.get(source_frame, {}).get('policy_context', {}).get('sensor_values', {}).get('IMU', {})
    values = [sample.accelerometer.x, sample.accelerometer.y, sample.accelerometer.z,
              sample.gyroscope.x, sample.gyroscope.y, sample.gyroscope.z, sample.compass]
    expected = source.get('value')
    if (source.get('frame') != source_frame or not isinstance(expected, list) or len(expected) != 7 or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in expected + values)):
        raise ValueError('source or target IMU comparison sample invalid')
    return {'source_frame': source_frame, 'target_frame': sample.frame,
            'source': expected, 'target': values,
            'acceleration_error_mps2': math.dist(expected[:3], values[:3]),
            'source_comparable': comparable}


def partition_diagnostic_vehicle_sample(sample, observed_vehicles, ego_id, allow_partial):
    """Validate complete coverage; a failed save is not proof of disabled physics."""
    rows, failures = sample.get('vehicles'), sample.get('failures')
    if not isinstance(rows, list) or not isinstance(failures, list):
        raise ValueError('invalid vehicle sample partition')
    saved = {row['actor_id']: row['type_id'] for row in rows}
    failed = {row['actor_id']: row['type_id'] for row in failures}
    if (len(saved) != len(rows) or len(failed) != len(failures) or set(saved) & set(failed) or
            dict(list(saved.items()) + list(failed.items())) != observed_vehicles or
            sample.get('vehicle_count') != len(observed_vehicles) or ego_id not in saved or
            sample.get('complete') is not (not failures)):
        raise ValueError('vehicle sample does not match the observed source vehicles')
    if failures and not allow_partial:
        raise ValueError('vehicle sample is incomplete')
    for row in failures:
        if row.get('actor_state') != {'is_alive': True, 'is_active': True, 'is_dormant': False}:
            raise ValueError('failed vehicle was not observed active and non-dormant')
    return list(saved), list(failed)


def warmup_partial_vehicle_poses(frames, candidate, actor_ids, warmup_ticks):
    """Use only observed pre-boundary poses; this is not TM state restoration."""
    if type(warmup_ticks) is not int or not 2 <= warmup_ticks <= 20 or not actor_ids:
        raise ValueError('invalid hybrid TM warmup')
    source_frame = candidate - warmup_ticks + 1
    rows = [row for row in frames if row.get('frame') == source_frame]
    if len(rows) != 1:
        raise ValueError('hybrid TM warmup source frame missing or duplicated')
    actors = {row['id']: row for row in rows[0]['actors']}
    if any(ident not in actors or not actors[ident]['type'].startswith('vehicle.') for ident in actor_ids):
        raise ValueError('hybrid TM warmup actor missing')
    return source_frame, {ident: actors[ident] for ident in actor_ids}


def compare_dynamic_actor_coverage(source_rows, target_actors, mapping):
    """Report missing mapped and unmapped actors without guessing identities."""
    source = {r['id']: r for r in source_rows
              if r['type'].startswith(('vehicle.', 'walker.'))}
    target = {a.id: a for a in target_actors
              if a.type_id.startswith(('vehicle.', 'walker.'))}
    known_target = {actor.id for actor in mapping.values()}
    missing = []
    for ident, actor in mapping.items():
        target_type = target[actor.id].type_id if actor.id in target else None
        if ident in source and target_type != source[ident]['type']:
            missing.append({'source_actor_id': ident, 'source_type': source[ident]['type'],
                            'target_actor_id': actor.id, 'target_type': target_type})
    def target_row(ident, actor):
        loc, vel = actor.get_location(), actor.get_velocity()
        rot, angular = actor.get_transform().rotation, actor.get_angular_velocity()
        return {'actor_id': ident, 'type': actor.type_id, 'location': [loc.x, loc.y, loc.z],
                'velocity': [vel.x, vel.y, vel.z], 'rotation': [rot.pitch, rot.yaw, rot.roll],
                'angular_velocity': [angular.x, angular.y, angular.z]}
    return {'unmapped_source': [{'actor_id': ident, 'type': row['type'],
                                 'location': row['transform']['location'], 'velocity': row['velocity'],
                                 'rotation': row['transform']['rotation'], 'angular_velocity': row['angular_velocity']}
                                for ident, row in source.items()
                                if ident not in mapping],
            'unmapped_target': [target_row(ident, actor) for ident, actor in target.items()
                                if ident not in known_target],
            'mapped_target_without_source': [{'source_actor_id': ident, 'target_actor_id': actor.id,
                                               'target_type': target[actor.id].type_id}
                                              for ident, actor in mapping.items()
                                              if ident not in source and actor.id in target],
            'missing_or_mismatched_mapped': missing}


def rotation_error_degrees(source, target):
    """Largest wrapped pitch, yaw or roll difference, in degrees."""
    if len(source) != 3 or len(target) != 3 or any(not math.isfinite(x) for x in source + target):
        raise ValueError('invalid rotation')
    return max(abs((b - a + 180.) % 360. - 180.) for a, b in zip(source, target))


def compare_traffic_lights(source_lights, target_lights):
    """Match static lights by location, retaining unmatched/ambiguous cases."""
    targets = []
    for light in target_lights:
        loc = light.get_location()
        targets.append((light, [loc.x, loc.y, loc.z]))
    used = set()
    mismatches, unmatched = [], []
    maximum_elapsed_error = 0.0
    for source in source_lights:
        location = source['transform']['location']
        choices = [(light, position) for light, position in targets if math.dist(location, position) < .05]
        if len(choices) != 1 or choices[0][0].id in used:
            unmatched.append(source['id'])
            continue
        light, _ = choices[0]
        used.add(light.id)
        state = str(light.get_state())
        elapsed = light.get_elapsed_time()
        if not math.isfinite(elapsed) or not math.isfinite(source['elapsed']):
            raise ValueError('invalid traffic-light elapsed time')
        maximum_elapsed_error = max(maximum_elapsed_error, abs(elapsed - source['elapsed']))
        if state != source['state'] or light.is_frozen() != source['frozen']:
            mismatches.append({'source_id': source['id'], 'target_id': light.id,
                               'source_state': source['state'], 'target_state': state,
                               'source_frozen': source['frozen'], 'target_frozen': light.is_frozen(),
                               'source_elapsed': source['elapsed'], 'target_elapsed': elapsed,
                               'location': location})
    return {'source_count': len(source_lights), 'target_count': len(targets),
            'maximum_elapsed_error_seconds': maximum_elapsed_error if used else None,
            'unmatched_source_ids': unmatched, 'unmatched_target_ids': sorted(a.id for a, _ in targets if a.id not in used),
            'state_or_frozen_mismatches': mismatches}


def main():
    import carla
    import numpy as np
    import py_trees
    from agents.navigation.local_planner import RoadOption
    from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
    from srunner.scenariomanager.timer import GameTime
    from srunner.scenarios.background_activity import BackgroundBehavior, Source
    from srunner.scenarios.object_crash_vehicle import DynamicObjectCrossing
    from feedback_pipeline.benchmark_trace_compare import read_trace
    from feedback_pipeline.controlled_route import deserialize_dense_route
    from feedback_pipeline.crossing_candidate_restore import restore_crossing_candidate
    from feedback_pipeline.crossing_sequence_restore import select_crossing_restore_components, bind_crossing_world_observation

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inventory', type=Path, required=True)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--walker-id', type=int, required=True)
    p.add_argument('--port', type=int, default=60100)
    p.add_argument('--tm-port', type=int, default=11801)
    p.add_argument('--follow-frames', type=int, default=0)
    p.add_argument('--walker-observation', type=Path)
    p.add_argument('--native-velocity-rpc', type=Path)
    p.add_argument('--diagnostic-vehicle-build-id')
    p.add_argument('--diagnostic-vehicle-roundtrip', action='store_true')
    p.add_argument('--origin-rpc', type=Path)
    p.add_argument('--source-vehicle-sample', type=Path)
    p.add_argument('--diagnostic-traffic-lights-rpc', type=Path,
                   help='restore the aligned portable traffic-light sample from the source envelope')
    p.add_argument('--target-build-id')
    p.add_argument('--diagnostic-client-overlay-sha256',
                   help='record a diagnostic client binary overlay distinct from the captured build')
    p.add_argument('--replay-ego-controls', action='store_true')
    p.add_argument('--replay-observed-background-controls', action='store_true',
                   help='diagnostically apply the following frame observed controls; timing is not proven')
    p.add_argument('--diagnostic-override-observed-with-tm', action='store_true',
                   help='override fresh-TM commands using future observed source controls; non-causal diagnostic')
    p.add_argument('--diagnostic-background-previous-frame', action='store_true',
                   help='use control observed on the previous source frame for the next tick')
    p.add_argument('--diagnostic-fresh-tm', action='store_true',
                   help='register non-ego vehicles with a fresh seeded TM; source TM state is not restored')
    p.add_argument('--diagnostic-hybrid-partial-vehicles', action='store_true',
                   help='use a fresh hybrid TM and observed poses for failed vehicle saves; not a checkpoint')
    p.add_argument('--diagnostic-tm-warmup-ticks', type=int, default=0,
                   help='prewarm fresh hybrid TM on earlier observed partial-vehicle poses')
    p.add_argument('--diagnostic-tm-warmup-physical-start', action='store_true',
                   help='leave partial vehicles physical for their first setup tick')
    p.add_argument('--diagnostic-tm-warmup-source-vehicles', action='store_true',
                   help='initialize complete-sample vehicles from earlier recorded poses and velocities')
    p.add_argument('--diagnostic-tm-boundary-tick-rpc', type=Path,
                   help='advance one server tick without TM after setting the observed boundary poses')
    p.add_argument('--diagnostic-tm-prime-rpc', type=Path,
                   help='advance the warmed TM once at the synchronized boundary')
    p.add_argument('--diagnostic-restore-after-tm-prime', action='store_true',
                   help='reapply captured native vehicle states after the diagnostic TM prime')
    p.add_argument('--diagnostic-observed-tm-settings', action='store_true',
                   help='apply last observed pre-candidate TM settings to the fresh manager')
    p.add_argument('--diagnostic-trace-background-tm', action='store_true',
                   help='observe TM calls made through the reconstructed background behavior')
    p.add_argument('--diagnostic-source-speed-targets', action='store_true',
                   help='use observed source speed limits as TM targets where no desired speed was observed')
    p.add_argument('--diagnostic-collision-sensor', action='store_true',
                   help='attach a new ego collision sensor for diagnostic continuation only')
    p.add_argument('--source-event-bundle', type=Path,
                   help='compare recorded actor bounding boxes at the candidate frame')
    p.add_argument('--diagnostic-source-spawn-attributes', action='store_true',
                   help='spawn actors with their recorded modifiable blueprint attributes')
    p.add_argument('--diagnostic-pdm-python', type=Path,
                   help='run diagnostic PDM after one recorded-control warm-up frame')
    p.add_argument('--diagnostic-pdm-log', type=Path)
    p.add_argument('--diagnostic-imu-history-rpc', type=Path,
                   help='seed new IMU using two aligned source sensor positions')
    p.add_argument('--diagnostic-sensor-output', type=Path,
                   help='record future six-camera, LiDAR and navigation samples')
    p.add_argument('--diagnostic-feedback-data', type=Path)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    if args.diagnostic_client_overlay_sha256:
        import re
        if re.fullmatch(r'[0-9a-f]{64}', args.diagnostic_client_overlay_sha256) is None:
            raise ValueError('invalid diagnostic client overlay digest')
    if not 0 <= args.follow_frames <= 61:
        raise ValueError('follow frames must be between 0 and 61')
    if args.diagnostic_fresh_tm and args.replay_observed_background_controls and not args.diagnostic_override_observed_with_tm:
        raise ValueError('fresh TM and recorded background controls are mutually exclusive')
    if args.diagnostic_override_observed_with_tm and (not args.diagnostic_fresh_tm or
                                                      not args.replay_observed_background_controls):
        raise ValueError('observed-control override requires fresh TM and observed background controls')
    if args.diagnostic_background_previous_frame and not args.replay_observed_background_controls:
        raise ValueError('previous-frame control comparison requires observed background controls')
    if args.diagnostic_fresh_tm and (not args.source_vehicle_sample or not args.replay_ego_controls):
        raise ValueError('fresh TM comparison requires source vehicle checkpoints and recorded ego controls')
    if args.diagnostic_hybrid_partial_vehicles and not args.diagnostic_fresh_tm:
        raise ValueError('hybrid partial-vehicle diagnostic requires fresh TM mode')
    if args.diagnostic_tm_warmup_ticks and (not args.diagnostic_hybrid_partial_vehicles or
                                            not args.walker_observation or
                                            not 2 <= args.diagnostic_tm_warmup_ticks <= 20):
        raise ValueError('TM warmup requires partial hybrid mode, walker reenactment and 2–20 ticks')
    if args.diagnostic_tm_warmup_physical_start and not args.diagnostic_tm_warmup_ticks:
        raise ValueError('physical-start diagnostic requires TM warmup')
    if args.diagnostic_tm_warmup_source_vehicles and not args.diagnostic_tm_warmup_ticks:
        raise ValueError('source-vehicle warmup requires TM warmup')
    if args.diagnostic_tm_boundary_tick_rpc and not args.diagnostic_tm_warmup_ticks:
        raise ValueError('boundary tick diagnostic requires TM warmup')
    if args.diagnostic_tm_prime_rpc and not args.diagnostic_fresh_tm:
        raise ValueError('TM prime diagnostic requires fresh TM mode')
    if args.diagnostic_restore_after_tm_prime and (not args.diagnostic_tm_prime_rpc or not args.source_vehicle_sample):
        raise ValueError('restore after TM prime requires a prime and a source vehicle sample')
    if args.diagnostic_observed_tm_settings and not args.diagnostic_fresh_tm:
        raise ValueError('observed TM settings require fresh TM mode')
    if args.diagnostic_source_speed_targets and not args.diagnostic_observed_tm_settings:
        raise ValueError('source speed targets require observed TM settings')
    if bool(args.diagnostic_pdm_python) != bool(args.diagnostic_pdm_log):
        raise ValueError('PDM Python and log path must be provided together')
    if args.diagnostic_imu_history_rpc and (not args.replay_ego_controls or not args.source_event_bundle or
                                            not args.source_vehicle_sample or not args.origin_rpc):
        raise ValueError('IMU history seed requires recorded ego controls, source bundle, vehicle sample and origin check')
    if args.diagnostic_pdm_python and (not args.diagnostic_fresh_tm or not args.replay_ego_controls or
                                       args.replay_observed_background_controls or args.follow_frames < 2):
        raise ValueError('PDM diagnostic requires fresh TM and a recorded-control warm-up')
    if bool(args.diagnostic_sensor_output) != bool(args.diagnostic_feedback_data):
        raise ValueError('sensor output and feedback data must be provided together')
    if args.diagnostic_sensor_output and (not args.diagnostic_pdm_python or not args.source_event_bundle or
                                          args.follow_frames != 61):
        raise ValueError('post-only sensors require the event bundle and a 61-frame PDM run')
    if bool(args.walker_observation) != bool(args.native_velocity_rpc):
        raise ValueError('walker observation and native velocity helper must be supplied together')
    if args.diagnostic_vehicle_roundtrip and (not args.diagnostic_vehicle_build_id or not args.origin_rpc):
        raise ValueError('vehicle roundtrip requires a diagnostic build ID and origin RPC')
    if args.source_vehicle_sample and (not args.target_build_id or not args.origin_rpc):
        raise ValueError('source vehicle restore requires a target build ID and origin RPC')
    if args.diagnostic_traffic_lights_rpc and not args.source_vehicle_sample:
        raise ValueError('traffic-light restore requires a source sample envelope')
    trace_digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    inventory = json.loads(args.inventory.read_text())
    selected = select_crossing_restore_components(inventory, args.walker_id, inventory['start_frame'])
    records, frames, trace_settings = read_trace(args.trace)
    control_rows = [item for item in records if item.get('kind') == 'submitted_control']
    source_controls = {item['frame']: item['submitted_command'] for item in control_rows}
    if len(source_controls) != len(control_rows):
        raise ValueError('duplicate recorded ego control frame')
    if args.diagnostic_hybrid_partial_vehicles and trace_settings.get('diagnostic_tm_hybrid_disabled') is not False:
        raise ValueError('hybrid partial-vehicle diagnostic requires a normal-hybrid source')
    if args.diagnostic_observed_tm_settings and trace_settings.get('background_tm_trace') is not True:
        raise ValueError('source did not observe background TM settings')
    if args.diagnostic_source_speed_targets and trace_settings.get('background_vehicle_speed_limit_observation') is not True:
        raise ValueError('source did not observe vehicle speed limits')
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != trace_digest:
        raise ValueError('source trace changed while reading')
    source_box_rows = None
    if args.source_event_bundle:
        bundle = json.loads(args.source_event_bundle.read_text())
        if bundle.get('trace_sha256') != trace_digest or bundle.get('candidate_frame') != selected['source_frame']:
            raise ValueError('source event bundle is not aligned with the trace and candidate')
        windows = [row for row in bundle.get('window_records', []) if row.get('frame_number') == selected['source_frame']]
        if len(windows) != 1:
            raise ValueError('expected one candidate frame in the source event window')
        source_box_rows = {row['id']: row for row in windows[0]['actor_states']}
        source_box_rows[windows[0]['ego_state']['id']] = windows[0]['ego_state']
    imu_history = source_imu_location_history(bundle, selected['source_frame']) if args.diagnostic_imu_history_rpc else None
    matches = [f for f in frames if f['frame'] == selected['source_frame']]
    routes = [r['route'] for r in records if r['kind'] == 'dense_route']
    if len(matches) != 1 or len(routes) != 1:
        raise ValueError('world frame or dense route missing or ambiguous')
    frame = matches[0]
    binding = bind_crossing_world_observation(selected, frame)
    source_actors = {a['id']: a for a in frame['actors']}
    source_vehicle_sample = None
    source_lights_sample = None
    partial_vehicle_ids = []
    if args.source_vehicle_sample:
        envelope = json.loads(args.source_vehicle_sample.read_text())
        source_vehicle_sample = envelope.get('diagnostic_vehicle_checkpoints')
        if args.diagnostic_traffic_lights_rpc:
            source_lights_sample = envelope.get('diagnostic_traffic_lights_checkpoint')
            if not isinstance(source_lights_sample, dict) or source_lights_sample.get('frame') != selected['source_frame']:
                raise ValueError('traffic-light sample does not match the selected source frame')
        recorded_inventory = envelope.get('scenario_tree_inventory')
        comparable_inventory = dict(recorded_inventory) if isinstance(recorded_inventory, dict) else {}
        comparable_inventory.pop('matches_candidate_frame', None)
        supplied_inventory = dict(inventory)
        supplied_inventory.pop('matches_candidate_frame', None)
        if (envelope.get('candidate_frame') != selected['source_frame'] or not isinstance(source_vehicle_sample, dict) or
                source_vehicle_sample.get('frame') != selected['source_frame'] or
                not isinstance(recorded_inventory, dict) or not recorded_inventory.get('matches_candidate_frame') or
                comparable_inventory != supplied_inventory):
            raise ValueError('vehicle sample does not match the selected source frame')
        observed_vehicles = {a['id']: a['type'] for a in frame['actors'] if a['type'].startswith('vehicle.')}
        _, partial_vehicle_ids = partition_diagnostic_vehicle_sample(source_vehicle_sample, observed_vehicles,
                                                                      frame['ego_id'], args.diagnostic_hybrid_partial_vehicles)
    vehicle_ids = list(observed_vehicles) if source_vehicle_sample else []
    warmup_source_frame, warmup_actors = (None, {})
    if args.diagnostic_tm_warmup_source_vehicles:
        if partial_vehicle_ids:
            raise ValueError('source-vehicle warmup requires a complete native vehicle sample')
        warmup_source_frame, warmup_actors = warmup_partial_vehicle_poses(
            frames, selected['source_frame'], vehicle_ids, args.diagnostic_tm_warmup_ticks)
        if any(warmup_actors[i]['type'] != source_actors[i]['type'] for i in vehicle_ids):
            raise ValueError('source-vehicle warmup actor type changed')
        if any(frame not in source_controls for frame in range(warmup_source_frame, selected['source_frame'])):
            raise ValueError('source-vehicle warmup ego controls are incomplete')
    elif args.diagnostic_tm_warmup_ticks and partial_vehicle_ids:
        warmup_source_frame, warmup_actors = warmup_partial_vehicle_poses(
            frames, selected['source_frame'], partial_vehicle_ids, args.diagnostic_tm_warmup_ticks)
        if any(warmup_actors[i]['type'] != source_actors[i]['type'] for i in partial_vehicle_ids):
            raise ValueError('hybrid TM warmup actor type changed')
    observed_tm_settings = []
    diagnostic_speed_targets = {}
    if args.diagnostic_observed_tm_settings:
        from feedback_pipeline.diagnostic_tm_settings import project_settings
        observed_tm_settings = project_settings(records, selected['source_frame'],
                                                set(vehicle_ids) - {frame['ego_id']})
    if args.diagnostic_source_speed_targets:
        explicit = {item['actor_id'] for item in observed_tm_settings if item['method'] == 'set_desired_speed'}
        for ident in set(vehicle_ids) - {frame['ego_id']} - explicit:
            value = source_actors[ident].get('observed_speed_limit_kmh')
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError('source speed limit unavailable for actor {}'.format(ident))
            diagnostic_speed_targets[ident] = value
    ids = list(dict.fromkeys([frame['ego_id'], args.walker_id] + binding['background_actor_ids'] + vehicle_ids))
    if any(ident not in source_actors for ident in ids):
        raise ValueError('source vehicle sample references an absent world actor')
    spawn_recipes = source_spawn_attributes(records, ids) if args.diagnostic_source_spawn_attributes else None
    if spawn_recipes is not None and any(spawn_recipes[i]['type'] != source_actors[i]['type'] for i in ids):
        raise ValueError('source spawn actor type differs from candidate observation')
    if args.replay_observed_background_controls:
        if trace_settings.get('background_vehicle_control_observation') is not True:
            raise ValueError('source does not contain background vehicle control observations')
        by_frame = {item['frame']: item for item in frames}
        for offset in range(1, args.follow_frames + 1):
            following = by_frame.get(selected['source_frame'] + offset - int(args.diagnostic_background_previous_frame))
            if following is None:
                raise ValueError('background control continuation frame missing')
            observed_background_controls(following, ids, frame['ego_id'], args.walker_id)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(120)
    world = client.get_world()
    settings = world.get_settings()
    if (world.get_map().name.split('/')[-1] != 'Town02' or not settings.synchronous_mode or
            abs(settings.fixed_delta_seconds - .05) > 1e-8):
        raise ValueError('dedicated synchronous 20 Hz Town02 world required')
    CarlaDataProvider.set_client(client)
    CarlaDataProvider.set_world(world)
    CarlaDataProvider.set_traffic_manager_port(args.tm_port)
    spawned = {}
    tm = None
    collision_sensor = None
    collision_events = queue.Queue()
    imu_sensor = None
    imu_queue = queue.Queue()
    imu_audit_queue = queue.Queue()
    pdm_worker = None
    pdm_initialized = False
    pdm_decisions = []
    background_tm_calls = []
    event_sensors = None
    cameras = None
    sensor_manifest = None
    warm_walker = None
    native_dir = tempfile.TemporaryDirectory(prefix='crossing-native-motion-') if args.walker_observation else None
    motion_report = None
    try:
        if args.walker_observation:
            data = json.loads(args.walker_observation.read_text())
            if (data.get('schema') != 'feedback-crossing-walker-observation-v1' or
                    data.get('replayable') is not False or data.get('actor_id') != args.walker_id):
                raise ValueError('unsupported walker observation')
            start = data['control_calls'][0]['begin']
            first = start['frame']
            offset = selected['source_frame'] - first
            samples = {row['frame']: row['actor'] for row in data['samples']}
            if offset < 1 or first not in samples or selected['source_frame'] not in samples:
                raise ValueError('invalid walker warmup range')
            pose = samples[first]['transform']
            warm_bp = (source_blueprint(world, spawn_recipes[args.walker_id]) if spawn_recipes else
                       world.get_blueprint_library().find(data['actor_type']))
            warm_walker = world.try_spawn_actor(warm_bp,
                carla.Transform(carla.Location(*pose['location']), carla.Rotation(*pose['rotation'])))
            if warm_walker is None:
                raise RuntimeError('failed to spawn warmup walker')
            value = start['control']
            warm_walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(*value['direction']),
                                                           speed=value['speed'], jump=value['jump']))
            for _ in range(offset):
                world.tick()
            actual_loc, actual_vel = warm_walker.get_location(), warm_walker.get_velocity()
            expected = samples[selected['source_frame']]
            motion_report = {'source': 'isolated walker reenactment', 'warmup_frames': offset,
                'position_error_m': math.dist([actual_loc.x, actual_loc.y, actual_loc.z], expected['transform']['location']),
                'velocity_error_mps': math.dist([actual_vel.x, actual_vel.y, actual_vel.z], expected['velocity'])}
            if motion_report['position_error_m'] > .01 or motion_report['velocity_error_mps'] > .01:
                raise ValueError('walker reenactment does not match the observed boundary')
            native_path = str(Path(native_dir.name) / 'walker.msgpack')
            subprocess.run([str(args.native_velocity_rpc), str(args.port), 'capture', str(warm_walker.id), native_path], check=True)
            if not warm_walker.destroy():
                raise RuntimeError('failed to destroy warmup walker')
            warm_walker = None
        for index, ident in enumerate(ids):
            if native_dir is not None and ident == args.walker_id:
                continue
            row = source_actors[ident]
            placement = warmup_actors.get(ident, row)
            location, rotation = placement['transform']['location'], placement['transform']['rotation']
            transform = carla.Transform(carla.Location(*location), carla.Rotation(*rotation))
            staging = carla.Transform(carla.Location(x=location[0], y=location[1], z=location[2] + 5. + index * 3.),
                                      carla.Rotation(*rotation))
            bp = source_blueprint(world, spawn_recipes[ident]) if spawn_recipes else world.get_blueprint_library().find(row['type'])
            actor = world.try_spawn_actor(bp, staging)
            if actor is None:
                raise RuntimeError('failed to spawn source actor {}'.format(ident))
            spawned[ident] = actor
            if spawn_recipes and dict(actor.attributes) != spawn_recipes[ident]['attributes']:
                raise ValueError('spawned actor attributes differ for {}'.format(ident))
            if ident in partial_vehicle_ids and not args.diagnostic_tm_warmup_physical_start:
                # Settle the streamed snapshot before a fresh TM sees it.
                # A save failure alone does not establish the source's mode.
                actor.set_simulate_physics(False)
            actor.set_transform(transform)
            if args.diagnostic_tm_warmup_source_vehicles:
                actor.set_target_velocity(carla.Vector3D(*placement['velocity']))
            CarlaDataProvider.register_actor(actor)
        state = selected['walker']['state']
        saved = state['control']
        if native_dir is None:
            walker = spawned[args.walker_id]
            walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(*saved['direction']),
                                                      speed=saved['speed'], jump=saved['jump']))
        if args.diagnostic_tm_warmup_source_vehicles:
            spawned[frame['ego_id']].apply_control(carla.VehicleControl(**source_controls[warmup_source_frame]))
        world.tick()
        def start_fresh_tm():
            manager = client.get_trafficmanager(args.tm_port)
            manager.set_synchronous_mode(True)
            manager.set_random_device_seed(0)
            manager.set_hybrid_physics_mode(args.diagnostic_hybrid_partial_vehicles)
            for vehicle_id in vehicle_ids:
                if vehicle_id != frame['ego_id']:
                    spawned[vehicle_id].set_autopilot(True, args.tm_port)
            for setting in observed_tm_settings:
                getattr(manager, setting['method'])(spawned[setting['actor_id']], setting['value'])
            for vehicle_id, value in diagnostic_speed_targets.items():
                manager.set_desired_speed(spawned[vehicle_id], value)
            return manager
        if args.diagnostic_tm_warmup_ticks:
            tm = start_fresh_tm()
            # Normally the walker setup tick is the final warmup tick. The
            # raw-tick experiment instead advances the server without TM.
            count = args.diagnostic_tm_warmup_ticks - (0 if args.diagnostic_tm_boundary_tick_rpc else 1)
            for warmup_index in range(count):
                if args.diagnostic_tm_warmup_source_vehicles:
                    control_frame = min(warmup_source_frame + warmup_index + 1, selected['source_frame'] - 1)
                    spawned[frame['ego_id']].apply_control(carla.VehicleControl(**source_controls[control_frame]))
                world.tick()
        if native_dir is not None:
            source_pose = source_actors[args.walker_id]['transform']
            walker_bp = (source_blueprint(world, spawn_recipes[args.walker_id]) if spawn_recipes else
                         world.get_blueprint_library().find(data['actor_type']))
            walker = world.try_spawn_actor(walker_bp,
                carla.Transform(carla.Location(*source_pose['location']), carla.Rotation(*source_pose['rotation'])))
            if walker is None:
                raise RuntimeError('failed to spawn walker at the restored boundary')
            spawned[args.walker_id] = walker
            if spawn_recipes and dict(walker.attributes) != spawn_recipes[args.walker_id]['attributes']:
                raise ValueError('spawned walker attributes differ from source')
            CarlaDataProvider.register_actor(walker)
            walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(*saved['direction']),
                                                      speed=saved['speed'], jump=saved['jump']))
            # CARLA exposes the applied walker control after a world tick. Do
            # not teleport afterward: that can put the movement component in
            # falling mode and make the narrow native RPC refuse the restore.
            if args.diagnostic_tm_boundary_tick_rpc:
                for ident in partial_vehicle_ids:
                    pose = source_actors[ident]['transform']
                    spawned[ident].set_transform(carla.Transform(carla.Location(*pose['location']),
                                                                 carla.Rotation(*pose['rotation'])))
                before = world.get_snapshot().frame
                target = int(subprocess.check_output([str(args.diagnostic_tm_boundary_tick_rpc), str(args.port)], text=True))
                if target != before + 1:
                    raise RuntimeError('unexpected raw server tick target')
                deadline = time.monotonic() + 30
                while world.get_snapshot().frame < target and time.monotonic() < deadline:
                    time.sleep(.01)
                if world.get_snapshot().frame != target:
                    raise RuntimeError('raw server tick did not produce the expected snapshot')
            else:
                world.tick()
            subprocess.run([str(args.native_velocity_rpc), str(args.port), 'restore', str(walker.id), native_path], check=True)
            verified_path = str(Path(native_dir.name) / 'walker-verified.msgpack')
            subprocess.run([str(args.native_velocity_rpc), str(args.port), 'capture', str(walker.id), verified_path], check=True)
            motion_report['native_payload_matches_after_restore'] = Path(native_path).read_bytes() == Path(verified_path).read_bytes()
            if not motion_report['native_payload_matches_after_restore']:
                raise ValueError('native walker state differs after transfer')
        CarlaDataProvider.on_carla_tick()
        GameTime.restart()
        GameTime.on_carla_tick(world.get_snapshot().timestamp)
        source_vehicle_restore = None
        source_lights_restore = None
        if source_vehicle_sample is not None:
            from feedback_pipeline.diagnostic_vehicle_checkpoint import restore_vehicle_sample
            probe_origin = lambda: json.loads(subprocess.check_output([str(args.origin_rpc), str(args.port)], text=True))
            # Only the successfully captured subset has native state. Failed
            # vehicles are explicitly approximate, never an accepted restore.
            native_sample = dict(source_vehicle_sample, failures=[], complete=True,
                                 vehicle_count=len(source_vehicle_sample['vehicles']))
            source_vehicle_restore = restore_vehicle_sample(world, native_sample, spawned,
                                                             args.target_build_id, origin_probe=probe_origin)
            boundary_target_frame = world.get_snapshot().frame
            partial_boundary_errors = {}
            for ident in partial_vehicle_ids:
                pose = source_actors[ident]['transform']
                location = spawned[ident].get_location()
                error = math.dist([location.x, location.y, location.z], pose['location'])
                partial_boundary_errors[str(ident)] = error
                if error > (2.0 if args.diagnostic_tm_warmup_ticks and not args.diagnostic_tm_boundary_tick_rpc else .01):
                    raise RuntimeError('approximate vehicle pose did not settle at the source boundary')
            if world.get_snapshot().frame != boundary_target_frame:
                raise RuntimeError('world advanced during approximate vehicle check; discard this world')
            source_vehicle_restore['approximate_pose_only_actor_ids'] = partial_vehicle_ids
            source_vehicle_restore['approximate_boundary_position_errors_m'] = partial_boundary_errors
        if source_lights_sample is not None:
            from feedback_pipeline.diagnostic_traffic_lights_checkpoint import restore_traffic_lights_sample
            source_lights_restore = restore_traffic_lights_sample(world, source_lights_sample,
                args.target_build_id, args.port, args.diagnostic_traffic_lights_rpc)
        def transform(location, rotation):
            return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))
        _, route = deserialize_dense_route(routes[0], transform, RoadOption)
        background = BackgroundBehavior(spawned[frame['ego_id']], route)
        background._create_junction_dict()
        if args.diagnostic_trace_background_tm:
            from feedback_pipeline.benchmark_background_tm_trace import BackgroundTrafficManagerTrace
            def tm_trace_context():
                snapshot = world.get_snapshot()
                return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
            trace = SimpleNamespace(emit=lambda kind, **fields: background_tm_calls.append(dict(kind=kind, **fields)))
            background._tm = BackgroundTrafficManagerTrace(trace, tm_trace_context).proxy(background._tm)
        waypoint = world.get_map().get_waypoint(walker.get_location())
        scenario = SimpleNamespace(route_mode=True, _distance=12., other_actors=[walker, None],
            _adversary_transform=walker.get_transform(), _collision_wp=waypoint,
            ego_vehicles=[spawned[frame['ego_id']]], _reaction_time=2.1, _min_trigger_dist=6.,
            _collision_dist=state['target_distance']/2, _adversary_speed=state['target_velocity'],
            _ego_end_distance=40.)
        inner = DynamicObjectCrossing._create_behavior(scenario)
        outer = py_trees.composites.Sequence('CrossingActor')
        outer.add_children([py_trees.composites.Parallel('ScenarioTrigger'), inner,
                            py_trees.composites.Sequence('Sequence')])
        board = py_trees.blackboard.Blackboard()
        for key in ('BA_LeaveSpaceInFront', 'BA_LeaveCrossingSpace'):
            board.set(key, None)
        result = restore_crossing_candidate(selected, board=board, world_map=world.get_map(),
            background=background, actor_mapping=spawned, source_class=Source, numpy=np,
            outer=outer, inner=inner, walker=walker, target_game_time=GameTime.get_time(),
            location_factory=lambda *v: carla.Location(*v),
            control_factory=lambda d, v, j: carla.WalkerControl(direction=carla.Vector3D(*d), speed=v, jump=j),
            source_world=frame)
        geometry = None
        if source_box_rows is not None:
            required_ids = (frame['ego_id'], args.walker_id)
            if any(ident not in source_box_rows or ident not in spawned for ident in required_ids):
                raise ValueError('source event does not contain ego and walker geometry')
            geometry = [compare_actor_box(source_box_rows[ident], spawned[ident]) for ident in required_ids]
        if args.diagnostic_fresh_tm and tm is None:
            tm = start_fresh_tm()
        if args.diagnostic_tm_prime_rpc:
            before = world.get_snapshot().frame
            subprocess.run([str(args.diagnostic_tm_prime_rpc), str(args.tm_port)], check=True, timeout=40)
            if world.get_snapshot().frame != before:
                raise RuntimeError('world advanced during diagnostic TM prime')
            if args.diagnostic_restore_after_tm_prime:
                source_vehicle_restore['after_tm_prime'] = restore_vehicle_sample(
                    world, native_sample, spawned, args.target_build_id, origin_probe=probe_origin)
        if args.diagnostic_collision_sensor:
            blueprint = world.get_blueprint_library().find('sensor.other.collision')
            collision_sensor = world.spawn_actor(blueprint, carla.Transform(), attach_to=spawned[frame['ego_id']])
            collision_sensor.listen(lambda event: collision_events.put({
                'target_frame': event.frame, 'other_actor_id': event.other_actor.id,
                'other_actor_type': event.other_actor.type_id,
                'normal_impulse': [event.normal_impulse.x, event.normal_impulse.y, event.normal_impulse.z]}))
        if args.diagnostic_pdm_python or imu_history is not None:
            bp = world.get_blueprint_library().find('sensor.other.imu')
            for key, value in {'noise_seed': '1', 'noise_accel_stddev_x': '0.001',
                               'noise_accel_stddev_y': '0.001', 'noise_accel_stddev_z': '0.015',
                               'noise_gyro_stddev_x': '0.001', 'noise_gyro_stddev_y': '0.001',
                               'noise_gyro_stddev_z': '0.001'}.items():
                bp.set_attribute(key, value)
            imu_sensor = world.spawn_actor(bp, carla.Transform(carla.Location(x=-1.4)),
                                           attach_to=spawned[frame['ego_id']])
            if imu_history is not None:
                before_seed = world.get_snapshot().frame
                values = [value for sample in imu_history['samples'] for value in sample['location']]
                subprocess.run([str(args.diagnostic_imu_history_rpc), str(args.port), str(imu_sensor.id)] +
                               [str(value) for value in values] + [str(imu_history['delta_seconds'])], check=True)
                if world.get_snapshot().frame != before_seed:
                    raise RuntimeError('world advanced during IMU history seed')
            def on_imu(data):
                imu_queue.put_nowait(data)
                if imu_history is not None:
                    imu_audit_queue.put_nowait(data)
                if event_sensors is not None:
                    event_sensors.navigation_callback('IMU', data)
            imu_sensor.listen(on_imu)
        if args.diagnostic_pdm_python:
            route_path = Path(str(args.output) + '.pdm-route.json')
            with route_path.open('x') as out:
                json.dump(routes[0], out, allow_nan=False)
            from feedback_pipeline.pdm_worker_client import PdmWorkerClient
            pdm_worker = PdmWorkerClient(args.diagnostic_pdm_python,
                Path(__file__).with_name('pdm_reactive_worker.py'), port=args.port,
                tm_port=args.tm_port, episode_id=world.id, log_path=args.diagnostic_pdm_log)
        if args.diagnostic_sensor_output:
            from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
            from feedback_pipeline.controlled_event_sensors import ControlledEventSensors
            from feedback_pipeline.controlled_candidate_cameras import ControlledCandidateCameras
            with ReadOnlyFeedbackStore(args.diagnostic_feedback_data) as store:
                run = store.get(bundle['run_id'])
                camera_specs = store.get(run.round_id).configuration['sensors']
            target_frame = world.get_snapshot().frame
            event_sensors = ControlledEventSensors(args.diagnostic_sensor_output, target_frame,
                selected['source_frame'], selected['source_frame'], camera_specs,
                include_lidar=True, include_navigation=True, post_only=True)
            event_sensors.start_lidar(world, carla, spawned[frame['ego_id']])
            event_sensors.start_navigation(world, carla, spawned[frame['ego_id']], camera_specs,
                                           runtime_sensor_tick=0.0)
            event_sensors.observe_navigation_spawn('IMU', imu_sensor, target_frame)
            cameras = ControlledCandidateCameras(world, carla, spawned[frame['ego_id']], camera_specs,
                                                 target_frame + 2, on_image=event_sensors.camera_callback)
        vehicle_checkpoints = None
        vehicle_roundtrip = None
        if args.diagnostic_vehicle_build_id:
            from feedback_pipeline.diagnostic_vehicle_checkpoint import capture_vehicle_sample, restore_vehicle_sample
            probe_origin = (lambda: json.loads(subprocess.check_output([str(args.origin_rpc), str(args.port)], text=True))
                            if args.origin_rpc else None)
            vehicle_checkpoints = capture_vehicle_sample(world, args.diagnostic_vehicle_build_id,
                                                         origin_probe=probe_origin)
            if args.diagnostic_vehicle_roundtrip:
                targets = {entry['actor_id']: world.get_actor(entry['actor_id'])
                           for entry in vehicle_checkpoints['vehicles']}
                vehicle_roundtrip = restore_vehicle_sample(world, vehicle_checkpoints, targets,
                                                           args.diagnostic_vehicle_build_id, origin_probe=probe_origin)
        initial_location, initial_velocity = walker.get_location(), walker.get_velocity()
        original_walker = source_actors[args.walker_id]
        boundary_errors = {'position_m': math.dist([initial_location.x, initial_location.y, initial_location.z],
                                                  original_walker['transform']['location']),
                           'velocity_mps': math.dist([initial_velocity.x, initial_velocity.y, initial_velocity.z],
                                                    original_walker['velocity'])}
        source_frames = {item['frame']: item for item in frames}
        if args.replay_ego_controls and any(selected['source_frame'] + offset not in source_controls
                                             for offset in range(args.follow_frames)):
            raise ValueError('recorded ego continuation controls are incomplete')
        observations = []
        for offset in range(1, args.follow_frames + 1):
            if event_sensors is not None:
                event_sensors.wait_capacity()
            source_frame = source_frames.get(selected['source_frame'] + offset)
            if source_frame is None:
                raise ValueError('source continuation frame unavailable')
            if args.replay_ego_controls:
                if args.diagnostic_pdm_python and offset > 1:
                    current = world.get_snapshot()
                    while True:
                        imu = imu_queue.get(timeout=10)
                        if imu.frame >= current.frame:
                            break
                    if imu.frame != current.frame or world.get_snapshot().frame != current.frame:
                        raise RuntimeError('PDM IMU is not synchronized to the current frame')
                    if not pdm_initialized:
                        pdm_worker.initialize(ego_id=spawned[frame['ego_id']].id,
                            actor_ids=[a.id for a in spawned.values()], route=route_path, frame=current.frame,
                            align_route=True, diagnostic_benchmark=True, diagnostic_reanchor=True)
                        pdm_initialized = True
                    values = [imu.accelerometer.x, imu.accelerometer.y, imu.accelerometer.z,
                              imu.gyroscope.x, imu.gyroscope.y, imu.gyroscope.z, imu.compass]
                    validate_initial_imu(values, offset)
                    command = pdm_worker.step(current.frame, current.timestamp.elapsed_seconds, values)
                    pdm_decisions.append({'source_frame': selected['source_frame'] + offset - 1,
                                          'target_frame': current.frame, 'imu': values, 'control': command,
                                          'policy_diagnostic': pdm_worker.last_diagnostic})
                else:
                    command = source_controls[selected['source_frame'] + offset - 1]
                spawned[frame['ego_id']].apply_control(carla.VehicleControl(**command))
            list(background.tick())
            list(outer.tick())
            if args.replay_observed_background_controls:
                control_frame = by_frame[source_frame['frame'] - int(args.diagnostic_background_previous_frame)]
                controls_by_actor = observed_background_controls(control_frame, ids, frame['ego_id'], args.walker_id)
                for ident, control in controls_by_actor.items():
                    spawned[ident].apply_control(carla.VehicleControl(**control))
            world.tick()
            snapshot = world.get_snapshot()
            GameTime.on_carla_tick(snapshot.timestamp)
            CarlaDataProvider.on_carla_tick()
            source_walker = next((a for a in source_frame['actors'] if a['id'] == args.walker_id), None)
            walker_observation = {'status': 'missing', 'position_error_m': None, 'velocity_error_mps': None}
            if source_walker is not None and walker.is_alive:
                location, velocity = walker.get_location(), walker.get_velocity()
                walker_observation = {'status': 'observed',
                    'target_location': [location.x, location.y, location.z],
                    'target_velocity': [velocity.x, velocity.y, velocity.z],
                    'position_error_m': math.dist([location.x, location.y, location.z], source_walker['transform']['location']),
                    'velocity_error_mps': math.dist([velocity.x, velocity.y, velocity.z], source_walker['velocity'])}
            source_by_id = {a['id']: a for a in source_frame['actors']}
            vehicle_errors = []
            for ident in [i for i in ids if i != args.walker_id]:
                actor, original = spawned[ident], source_by_id.get(ident)
                if original is None or not actor.is_alive:
                    vehicle_errors.append({'source_actor_id': ident, 'status': 'missing'})
                    continue
                loc, vel = actor.get_location(), actor.get_velocity()
                rotation, angular = actor.get_transform().rotation, actor.get_angular_velocity()
                row = {'source_actor_id': ident, 'status': 'observed',
                    'target_location': [loc.x, loc.y, loc.z],
                    'target_velocity': [vel.x, vel.y, vel.z],
                    'position_error_m': math.dist([loc.x, loc.y, loc.z], original['transform']['location']),
                    'velocity_error_mps': math.dist([vel.x, vel.y, vel.z], original['velocity']),
                    'rotation_error_degrees': rotation_error_degrees(original['transform']['rotation'],
                                                                    [rotation.pitch, rotation.yaw, rotation.roll]),
                    'angular_velocity_error_degrees_per_second': math.dist(
                        [angular.x, angular.y, angular.z], original['angular_velocity'])}
                if args.diagnostic_fresh_tm and ident != frame['ego_id']:
                    control = actor.get_control()
                    row['target_observed_control'] = {key: getattr(control, key) for key in
                        ('steer', 'throttle', 'brake', 'reverse', 'hand_brake', 'gear', 'manual_gear_shift')}
                    row['source_observed_control'] = original.get('observed_control')
                    row['target_speed_limit_kmh'] = actor.get_speed_limit()
                    row['source_speed_limit_kmh'] = original.get('observed_speed_limit_kmh')
                vehicle_errors.append(row)
            target_actors = world.get_actors()
            observations.append({'offset': offset, 'source_frame': source_frame['frame'], 'target_frame': snapshot.frame,
                'walker_position_error_m': walker_observation['position_error_m'],
                'walker_velocity_error_mps': walker_observation['velocity_error_mps'],
                'walker_observation': walker_observation,
                'walker_status': inner.children[4].status.name, 'background_status': background.status.name,
                'vehicle_errors': vehicle_errors,
                'dynamic_actor_coverage': compare_dynamic_actor_coverage(source_frame['actors'],
                                                                        target_actors, spawned),
                'traffic_light_comparison': compare_traffic_lights(source_frame['traffic_lights'],
                                                                  target_actors.filter('traffic.traffic_light*'))})
        if event_sensors is not None:
            # Cameras can arrive a few render frames late. These extra ticks
            # flush callbacks only and are outside the recorded PDM horizon.
            for _ in range(4):
                event_sensors.wait_capacity()
                world.tick()
            sensor_manifest = event_sensors.finish()
        imu_audit = []
        if imu_history is not None:
            source_window = {row['frame_number']: row for row in bundle['window_records']}
            if len(source_window) != len(bundle['window_records']):
                raise ValueError('duplicate frames in source IMU comparison window')
            by_target = {row['target_frame']: row['source_frame'] for row in observations}
            if len(by_target) != len(observations):
                raise ValueError('duplicate target frames in IMU comparison')
            pending = set(by_target)
            while pending:
                sample = imu_audit_queue.get(timeout=10)
                if sample.frame not in pending:
                    continue
                source_frame = by_target[sample.frame]
                imu_audit.append(compare_imu_sample(source_window, source_frame, sample,
                    not args.diagnostic_pdm_python or source_frame == selected['source_frame'] + 1))
                pending.remove(sample.frame)
        collisions = []
        if collision_sensor is not None:
            # Collision sensors have no per-tick no-event acknowledgement; a
            # bounded wait cannot prove that all asynchronous events arrived.
            try:
                collisions.append(collision_events.get(timeout=0.5))
            except queue.Empty:
                pass
            while not collision_events.empty():
                collisions.append(collision_events.get_nowait())
        target_to_source = {item['target_frame']: item['source_frame'] for item in observations}
        source_by_target_actor = {actor.id: ident for ident, actor in spawned.items()}
        for event in collisions:
            event['corresponding_source_frame'] = target_to_source.get(event['target_frame'])
            event['corresponding_source_actor_id'] = source_by_target_actor.get(event['other_actor_id'])
        report = {'training_ready': False, 'source_frame': selected['source_frame'], 'restore': result,
                  'source_trace_sha256': trace_digest,
                  'diagnostic_client_overlay_sha256': args.diagnostic_client_overlay_sha256,
                  'diagnostic_actor_mapping': {str(ident): actor.id for ident, actor in spawned.items()},
                  'follow_observations': observations,
                  'walker_boundary_errors': boundary_errors,
                  'walker_native_motion': motion_report,
                  'source_vehicle_restore': source_vehicle_restore,
                  'diagnostic_traffic_lights_restore': source_lights_restore,
                  'replayed_ego_controls': args.replay_ego_controls,
                  'replayed_observed_background_controls': args.replay_observed_background_controls,
                  'diagnostic_override_observed_with_tm': args.diagnostic_override_observed_with_tm,
                  'diagnostic_background_previous_frame': args.diagnostic_background_previous_frame,
                  'diagnostic_fresh_tm': args.diagnostic_fresh_tm,
                  'diagnostic_hybrid_partial_vehicles': args.diagnostic_hybrid_partial_vehicles,
                  'diagnostic_tm_warmup': {'ticks': args.diagnostic_tm_warmup_ticks,
                                           'partial_actor_source_frame': warmup_source_frame,
                                           'all_vehicles_start_from_source_history': args.diagnostic_tm_warmup_source_vehicles,
                                           'partial_actor_physical_start': args.diagnostic_tm_warmup_physical_start,
                                           'boundary_server_tick_without_tm': bool(args.diagnostic_tm_boundary_tick_rpc),
                                           'boundary_tm_prime': bool(args.diagnostic_tm_prime_rpc),
                                           'restore_native_after_prime': args.diagnostic_restore_after_tm_prime,
                                           'scope': 'approximate pre-boundary initialization; not source TM state'},
                  'diagnostic_observed_tm_settings': observed_tm_settings,
                  'diagnostic_background_tm_calls': background_tm_calls,
                  'diagnostic_source_speed_targets': diagnostic_speed_targets,
                  'diagnostic_collision_sensor': args.diagnostic_collision_sensor,
                  'diagnostic_collision_events': collisions,
                  'diagnostic_actor_geometry': geometry,
                  'diagnostic_source_spawn_attributes': args.diagnostic_source_spawn_attributes,
                  'diagnostic_pdm_decisions': pdm_decisions,
                  'diagnostic_pdm_provenance': pdm_worker.provenance if pdm_worker else None,
                  'diagnostic_imu_history': imu_history,
                  'diagnostic_imu_comparison': imu_audit,
                  'diagnostic_sensor_manifest': sensor_manifest,
                  'diagnostic_vehicle_checkpoints': vehicle_checkpoints,
                  'diagnostic_vehicle_roundtrip': vehicle_roundtrip,
                  'scope': 'component restore and optional manually initialized diagnostic continuation',
                  'limitations': ['actors were manually spawned; source vehicle state is optional and not independently validated',
                                  'failed vehicle saves, if allowed, are restored by observed pose only; physics and TM state are missing',
                                  'walker native motion, if used, comes from reenactment rather than source',
                                  'scenario trigger, criteria, TM state and parent tree are absent',
                                  'following-frame observed background controls are not proven to be submitted commands',
                                  'observed-control override reuses source observations and is not a counterfactual rollout',
                                  'fresh TM mode assumes all non-ego vehicles are registered and does not restore source TM state',
                                  'source speed targets approximate TM behavior and do not restore CARLA speed-limit state',
                                  'same-frame source observations were not atomic',
                                  'new collision sensor callbacks are asynchronous and bounded waiting cannot establish completeness',
                                  'PDM handoff uses one recorded-control warm-up frame and a newly spawned IMU',
                                  'does not establish replay or training validity']}
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        print(json.dumps({'source_frame': selected['source_frame'], 'training_ready': False}))
    finally:
        if pdm_worker is not None:
            pdm_worker.close()
        if cameras is not None:
            cameras.close()
        if event_sensors is not None:
            event_sensors.close()
        if imu_sensor is not None:
            imu_sensor.stop()
            imu_sensor.destroy()
        if collision_sensor is not None:
            collision_sensor.stop()
            collision_sensor.destroy()
        if tm is not None:
            for ident in vehicle_ids:
                if ident != frame['ego_id'] and ident in spawned and spawned[ident].is_alive:
                    spawned[ident].set_autopilot(False, args.tm_port)
            tm.set_synchronous_mode(False)
        if warm_walker is not None and warm_walker.is_alive:
            warm_walker.destroy()
        for actor in spawned.values():
            if actor.is_alive:
                actor.destroy()
        if native_dir is not None:
            native_dir.cleanup()


if __name__ == '__main__':
    main()

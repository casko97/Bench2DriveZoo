#!/usr/bin/env python3
"""Controlled lifecycle and road-speed recording/replay in fresh episodes."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import random
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_prefix_reconstruction as prefix
from probe_checkpoint_tm_lifecycle import build_journal
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.controlled_tm_lifecycle_speed_journal import project_lifecycle_speed
from feedback_pipeline.controlled_lifecycle_road import (ControlledLifecycleRoad, capture_lifecycle_road,
                                                         restore_lifecycle_road)
from feedback_pipeline.controlled_tm_settings_journal import SETTINGS, project_lifecycle_settings_speed
from feedback_pipeline.controlled_tm_batch_prefix import project as project_with_batch
from feedback_pipeline.benchmark_provider_batch_fix_trace import ProviderBatchFixTrace
from feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace
from feedback_pipeline.provider_batch_fix import install as install_batch_fix
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture
from feedback_pipeline.controlled_navigation_capture import ControlledNavigationCapture
from feedback_pipeline.controlled_reactive_boundary import make_boundary, validate_boundary, digest as boundary_digest
from feedback_pipeline.controlled_earlier_replay import prepare_bridge
from feedback_pipeline.earlier_policy_alignment import align_source
from feedback_pipeline.controlled_prefix_extension import extend_prefix
from feedback_pipeline.controlled_boundary_buffer import ControlledBoundaryBuffer
from feedback_pipeline.controlled_candidate_schedule import ControlledCandidateSchedule
from feedback_pipeline.controlled_continuation_journal import validate_extended_journal
from feedback_pipeline.controlled_continuation_replay import ControlledContinuationReplay
from feedback_pipeline.controlled_continuation_candidate import select_continuation_candidate
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.controlled_control_observation import observe_control, summarize_control_observations
from feedback_pipeline.controlled_vad_policy import (input_from_capture, validate_applied_decisions,
    validate_boundary_navigation, journalable_vad_control, validate_vad_prefix_decisions)
from feedback_pipeline.pdm_worker_client import PdmWorkerClient
from feedback_pipeline.vad_camera_marker import load_vad_cameras, load_vad_navigation, validate_spawned_camera_attributes
from feedback_pipeline.reactive_road_compare import summarize
from scripts.probe_provider_batch_reconstruction import make_blueprint, to_transform, sample as sample_batch_actor
from scripts.probe_reactive_tm_road_reconstruction import (TrafficManagerSink, MultiTrafficManagerSink, configure_road, continuation,
                                                            provider_by_label, reset_provider)


class RecordedTrafficManager:
    def __init__(self, recorder, tm, actors):
        self.recorder, self.tm, self.actors = recorder, tm, actors
        self.calls = []

    def set_desired_speed(self, actor, speed):
        labels = [label for label, item in self.actors.items() if label != 'expert' and item.id == actor.id]
        if len(labels) != 1:
            raise RuntimeError('traffic actor is absent or ambiguous')
        result = self.recorder.invoke('set_desired_speed', labels[0], {'actor_id': actor.id, 'speed': speed},
                                      lambda: self.tm.set_desired_speed(actor, speed))
        self.calls.append((actor.id, speed))
        return result


class JournaledMultiTrafficManagerSink(MultiTrafficManagerSink):
    """Record only the two controlled road-speed calls routed through this sink."""
    def __init__(self, tm, traffic, auxiliary, recorder):
        super().__init__(tm, traffic, auxiliary)
        self.recorder = recorder
        self.labels = {traffic.id: 'traffic_new', auxiliary.id: 'batch_aux'}

    def set_desired_speed(self, actor, speed):
        if actor.id not in self.labels:
            raise RuntimeError('unexpected traffic actor')
        return self.recorder.invoke('set_desired_speed', self.labels[actor.id],
            {'actor_id': actor.id, 'speed': speed}, lambda: super(JournaledMultiTrafficManagerSink, self).set_desired_speed(actor, speed))


class LifecycleTrafficManagerSink(TrafficManagerSink):
    def set_desired_speed(self, actor, speed):
        if actor.id != self.traffic.id:
            raise RuntimeError('unexpected traffic actor')
        result = self.tm.set_desired_speed(actor, speed)
        self.calls.append((actor.id, speed))
        return result


def sync_provider_actors(before, actors):
    """Explicit controlled bookkeeping, not a general ScenarioRunner hook."""
    removed = [actor for label, actor in before.items() if label not in actors]
    with CarlaDataProvider._lock:
        for actor in removed:
            CarlaDataProvider._actor_velocity_map.pop(actor, None)
            CarlaDataProvider._actor_location_map.pop(actor, None)
            CarlaDataProvider._actor_transform_map.pop(actor, None)
    for label, actor in actors.items():
        if label not in before:
            CarlaDataProvider.register_actor(actor)


def sample(world, actors, catalog, batch_aux=None, include_batch=False, road=None):
    frame = world.get_snapshot().frame
    result = {'boundary': prefix.boundary(world, actors, lifecycle.active_traffic(actors, catalog)),
              'provider': provider_by_label(actors),
              'vehicle_lights': {label: int(actor.get_light_state()) for label, actor in sorted(actors.items())}}
    if include_batch:
        result['batch_aux'] = None if batch_aux is None else {
            'state': sample_batch_actor(batch_aux), 'provider': provider_by_label({'aux': batch_aux})['aux']}
    if road is not None:
        result['batch_aux_road_member'] = batch_aux is not None and batch_aux in road._road_dict['probe-lane'].actors
        result['batch_aux_expert_center_distance'] = None if batch_aux is None else batch_aux.get_location().distance(actors['expert'].get_location())
    if world.get_snapshot().frame != frame:
        raise RuntimeError('world advanced during prefix sampling')
    return result


def invoke_setting(recorder, tm, label, actor, operation, value):
    arguments = {'actor_id': actor.id, SETTINGS[operation]: value}
    return recorder.invoke(operation, label, arguments, lambda: getattr(tm, operation)(actor, value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--include-settings', action='store_true',
                        help='record a controlled lights, lane-offset and ignore-settings sequence')
    parser.add_argument('--include-batch', action='store_true', help='include one traced partial provider batch')
    parser.add_argument('--batch-road-lifecycle', action='store_true', help='place batch actor on road, update speed, then destroy it')
    parser.add_argument('--batch-road-reactive', action='store_true', help='keep the batch actor on the road for the continuation')
    parser.add_argument('--lifecycle-road-adapter', action='store_true',
                        help='exercise the controlled lifecycle road adapter during the recorded prefix')
    parser.add_argument('--stationary-expert', action='store_true', help='hold the expert stationary during the continuation')
    parser.add_argument('--suffix-frames', type=int, default=80)
    camera_group = parser.add_mutually_exclusive_group()
    camera_group.add_argument('--record-cameras', action='store_true', help='record synchronized front and overhead RGB images')
    camera_group.add_argument('--record-vad-cameras', action='store_true', help='record the six full-resolution VAD RGB cameras')
    parser.add_argument('--record-navigation', action='store_true', help='also record seeded GNSS, IMU and sampled speed')
    parser.add_argument('--vad-checkpoint', type=Path, help='use VAD for the controlled continuation')
    parser.add_argument('--vad-prefix-control', action='store_true',
                        help='let VAD control each prefix tick after the first sensor observation')
    parser.add_argument('--pdm-python', type=Path, help='run PDM-Lite in its isolated Python environment after reconstruction')
    parser.add_argument('--observe-ego-controls', action='store_true',
                        help='record CARLA next-frame ego controls alongside requested continuation commands')
    parser.add_argument('--persist-controlled-boundary', action='store_true',
                        help='save and reload the restricted reactive boundary inputs')
    parser.add_argument('--record-continuation-journal', action='store_true',
                        help='extend the restricted mutation journal across the controlled source continuation')
    parser.add_argument('--replay-continuation-journal', action='store_true',
                        help='reload and apply recorded continuation controls and road-speed calls during reconstruction')
    parser.add_argument('--continuation-candidate-ticks', type=int,
                        help='capture and reconstruct a controlled candidate after this many continuation ticks')
    parser.add_argument('--continuation-candidate-interval', type=int,
                        help='periodically capture continuation candidates for a synthetic trigger')
    trigger_group = parser.add_mutually_exclusive_group()
    trigger_group.add_argument('--synthetic-trigger-after-ticks', type=int,
                        help='inject one synthetic lane callback this many continuation ticks after the candidate')
    trigger_group.add_argument('--synthetic-trigger-prefix-index', type=int,
                        help='inject the synthetic callback at this zero-based extended-prefix index')
    parser.add_argument('--rolling-candidate-interval', type=int,
                        help='capture candidates periodically from settled prefix index 20; requires a prefix trigger')
    parser.add_argument('--trigger-lookback-seconds', type=float, default=1.0,
                        help='minimum pre-trigger lookback for the controlled boundary candidate')
    parser.add_argument('--earlier-candidate-ticks', type=int, default=0,
                        help='also capture one candidate 1–7 prefix ticks before the replayable boundary')
    parser.add_argument('--additional-candidate-ticks', type=int, action='append', default=[],
                        help='capture an additional candidate 1–7 ticks before the final boundary; repeatable')
    parser.add_argument('--prefix-extra-ticks', type=int, default=0,
                        help='extend the controlled prefix by up to 20 event-free ticks')
    args = parser.parse_args()
    if args.lifecycle_road_adapter and (args.include_settings or args.include_batch or args.batch_road_lifecycle or
            args.batch_road_reactive or args.persist_controlled_boundary or args.vad_checkpoint or args.pdm_python or
            args.record_cameras or args.record_vad_cameras or args.record_navigation or args.vad_prefix_control or
            args.record_continuation_journal or args.observe_ego_controls or args.stationary_expert or
            args.synthetic_trigger_after_ticks is not None or args.synthetic_trigger_prefix_index is not None or
            args.earlier_candidate_ticks or args.additional_candidate_ticks or args.continuation_candidate_ticks is not None or
            args.continuation_candidate_interval is not None):
        parser.error('--lifecycle-road-adapter supports only the basic controlled lifecycle experiment')
    if args.include_batch and not args.include_settings:
        parser.error('--include-batch requires --include-settings')
    if args.batch_road_lifecycle and not args.include_batch:
        parser.error('--batch-road-lifecycle requires --include-batch')
    if args.batch_road_reactive and not args.batch_road_lifecycle:
        parser.error('--batch-road-reactive requires --batch-road-lifecycle')
    if args.stationary_expert and not args.batch_road_reactive:
        parser.error('--stationary-expert requires --batch-road-reactive')
    record_cameras = args.record_cameras or args.record_vad_cameras
    if record_cameras and not args.batch_road_reactive:
        parser.error('camera recording requires --batch-road-reactive')
    if args.record_navigation and not args.record_vad_cameras:
        parser.error('--record-navigation requires --record-vad-cameras')
    if args.vad_checkpoint and (not args.record_navigation or not args.batch_road_reactive or args.stationary_expert):
        parser.error('--vad-checkpoint requires reactive traffic, VAD cameras and navigation, and a moving expert')
    if args.pdm_python and not args.vad_checkpoint:
        parser.error('--pdm-python requires a VAD source and its recorded route')
    if args.persist_controlled_boundary and not args.batch_road_reactive:
        parser.error('--persist-controlled-boundary requires --batch-road-reactive')
    if args.record_continuation_journal and not args.batch_road_reactive:
        parser.error('--record-continuation-journal requires --batch-road-reactive')
    if args.synthetic_trigger_after_ticks is not None and (not args.persist_controlled_boundary or
            not 1 <= args.synthetic_trigger_after_ticks <= args.suffix_frames):
        parser.error('--synthetic-trigger-after-ticks requires a persisted boundary and a tick within the continuation')
    trigger_enabled = args.synthetic_trigger_after_ticks is not None or args.synthetic_trigger_prefix_index is not None
    if args.replay_continuation_journal and (not args.record_continuation_journal or
            not args.persist_controlled_boundary or args.pdm_python or trigger_enabled):
        parser.error('continuation journal replay requires recording and a persisted boundary, without PDM or a trigger')
    if args.continuation_candidate_ticks is not None and (not args.record_continuation_journal or
            not args.persist_controlled_boundary or (not args.replay_continuation_journal and not args.pdm_python) or
            trigger_enabled or not args.vad_prefix_control or not args.observe_ego_controls or
            not 1 <= args.continuation_candidate_ticks < args.suffix_frames):
        parser.error('continuation candidate requires recorded journal, persisted boundary, VAD prefix control, observed controls, and journal replay or PDM; no trigger')
    if args.continuation_candidate_interval is not None and (not args.record_continuation_journal or
            not args.persist_controlled_boundary or not args.pdm_python or not args.vad_prefix_control or
            not args.observe_ego_controls or args.synthetic_trigger_after_ticks is None or
            args.continuation_candidate_ticks is not None or args.earlier_candidate_ticks or args.additional_candidate_ticks or
            not 1 <= args.continuation_candidate_interval <= args.suffix_frames):
        parser.error('periodic continuation candidates require VAD, PDM, recorded journal, observed controls and a continuation trigger; no explicit offsets')
    rolling_schedule = None
    if args.synthetic_trigger_prefix_index is not None:
        if (not args.persist_controlled_boundary or not args.vad_prefix_control or
                args.rolling_candidate_interval is None or args.earlier_candidate_ticks or args.additional_candidate_ticks):
            parser.error('prefix trigger requires a persisted VAD-driven prefix and a rolling interval, without explicit offsets')
        try:
            rolling_schedule = ControlledCandidateSchedule(first_index=20, final_index=20 + args.prefix_extra_ticks,
                interval=args.rolling_candidate_interval, trigger_index=args.synthetic_trigger_prefix_index)
        except ValueError as exc:
            parser.error(str(exc))
    elif args.rolling_candidate_interval is not None:
        parser.error('--rolling-candidate-interval requires a prefix trigger')
    if not math.isfinite(args.trigger_lookback_seconds) or args.trigger_lookback_seconds < 0:
        parser.error('--trigger-lookback-seconds must be finite and nonnegative')
    if not 0 <= args.earlier_candidate_ticks <= 7 or (args.earlier_candidate_ticks and args.synthetic_trigger_after_ticks is None):
        parser.error('--earlier-candidate-ticks requires a synthetic trigger and must be between 0 and 7')
    offsets = args.additional_candidate_ticks
    if (any(not 1 <= offset <= 7 for offset in offsets) or len(set(offsets)) != len(offsets) or
            args.earlier_candidate_ticks in offsets or (offsets and args.synthetic_trigger_after_ticks is None)):
        parser.error('additional candidate offsets must be distinct, between 1 and 7, and require a synthetic trigger')
    if not 0 <= args.prefix_extra_ticks <= 20:
        parser.error('--prefix-extra-ticks must be between 0 and 20')
    if args.vad_prefix_control and not args.vad_checkpoint:
        parser.error('--vad-prefix-control requires --vad-checkpoint')
    if not 1 <= args.suffix_frames <= 200:
        parser.error('--suffix-frames must be between 1 and 200')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm, catalog, batch_aux, cameras, navigation, agent, overlay, pdm_worker, coordinator = {}, None, None, None, None, None, None, None, None, None
    earlier_selected, bridge = False, None
    report = {'scope': 'controlled lifecycle plus speed prefix, not a benchmark checkpoint', 'failure': None,
              'continuation_expert_behavior': 'stationary' if args.stationary_expert else 'moving',
              'batch_road_reactive': args.batch_road_reactive,
              'limitations': ['only explicitly routed lifecycle, speed and control operations are recorded',
                  'provider membership is updated manually by this controlled harness',
                  'ScenarioRunner concurrency and external mutations are not intercepted',
                  'no full behavior tree, sensor-state checkpoint, collision validation or policy rollout']}
    try:
        if args.vad_checkpoint:
            import cv2
            import numpy as np
            import torch
            from scripts.probe_vad_checkpoint_source import route_for_ego, control_dict, digest
            from feedback_pipeline.carla_windows import plain
            from feedback_pipeline.controlled_route import serialize_dense_route
            root = Path(__file__).resolve().parents[1]
            checkpoint = args.vad_checkpoint.resolve(strict=True)
            config = root / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
            overlay = tempfile.TemporaryDirectory(prefix='vad-controlled-import-')
            os.symlink(str(root), str(Path(overlay.name) / 'Bench2DriveZoo'))
            sys.path.insert(0, overlay.name)
            os.environ['IS_BENCH2DRIVE'] = '1'
            os.environ['B2D_TELEMETRY'] = '0'
            os.environ.pop('SAVE_PATH', None)
            from team_code.vad_b2d_agent import VadAgent
            random.seed(0)
            np.random.seed(0)
            torch.manual_seed(0)
            torch.cuda.manual_seed_all(0)
            torch.backends.cudnn.benchmark = False
            torch.backends.cudnn.deterministic = True
            print('Loading VAD checkpoint', flush=True)
            agent = VadAgent.__new__(VadAgent)
            agent.setup(str(config) + '+' + str(checkpoint))
            agent.get_metric_info = lambda: {}
            report.update(vad_checkpoint_sha256=digest(checkpoint), vad_config_sha256=digest(config),
                          continuation_expert_behavior='VAD',
                          vad_prefix_control=args.vad_prefix_control,
                          vad_scope=('VAD controls the prefix after the first observation and the continuation'
                                     if args.vad_prefix_control else
                                     'scripted prefix with VAD warmup; VAD controls the continuation'))
            report['limitations'].append('initial settling and the first recorded prefix tick are scripted' if args.vad_prefix_control
                else 'VAD warmup observes a scripted prefix; its PID state follows predicted controls')
            report['limitations'].remove('no full behavior tree, sensor-state checkpoint, collision validation or policy rollout')
            report['limitations'].append('no full behavior tree, sensor-state checkpoint or collision validation')
            vad_decisions = []

            def infer_vad(snapshot, phase):
                inputs = input_from_capture(snapshot, cameras, navigation, cv2, np)
                control = agent.run_step(inputs, snapshot.timestamp.elapsed_seconds)
                if world.get_snapshot().frame != snapshot.frame:
                    raise RuntimeError('world advanced during VAD inference')
                action = control_dict(control)
                vad_decisions.append({'frame': snapshot.frame, 'phase': phase, 'action': action,
                                      'model_output': plain(agent.pid_metadata)})
                if len(vad_decisions) % 10 == 0:
                    print('VAD decisions: {}'.format(len(vad_decisions)), flush=True)
                return action
        vad_configs, vad_agent_hash = (load_vad_cameras(Path(__file__).resolve().parents[1] / 'team_code/vad_b2d_agent.py')
                                       if args.record_vad_cameras else (None, None))
        if args.record_navigation:
            import checkpoint_navigation_experiment as nav_backend
            nav_config = nav_backend.validate_navigation_config(nav_backend.navigation_config())
            nav_specs, nav_agent_hash = load_vad_navigation(Path(__file__).resolve().parents[1] / 'team_code/vad_b2d_agent.py')
            if nav_agent_hash != vad_agent_hash:
                raise RuntimeError('VAD sensor definitions changed during loading')
            for name in ('GPS', 'IMU'):
                if any(nav_specs[name][key] != nav_config['transform'][key] for key in ('x', 'y', 'z', 'pitch', 'yaw', 'roll')):
                    raise RuntimeError('VAD navigation mount differs from the controlled backend')
            if nav_specs['SPEED']['reading_frequency'] != nav_config['speed']['frequency_hz']:
                raise RuntimeError('VAD speedometer frequency differs from the controlled backend')
        def observe_sensors(snapshot, phase):
            if cameras is not None:
                cameras.observe(snapshot, phase)
            if navigation is not None:
                navigation.observe(snapshot, phase)
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 0)
        source_episode, weather = world.id, common.get_weather(world)
        source_props, identity = fixed_props.canonical(guard['records']), common.fingerprint('Town02')
        if record_cameras:
            cameras = ControlledCameraCapture(world, actors['expert'], carla, args.output_dir / 'source_cameras',
                                              capture_metadata=args.record_vad_cameras, camera_configs=vad_configs)
            if args.record_vad_cameras:
                source_camera_attributes = validate_spawned_camera_attributes(cameras.sensors, vad_configs)
            if args.record_navigation:
                navigation = ControlledNavigationCapture(world, actors['expert'], carla, nav_config)
            for _ in range(5):
                world.tick()
        planned = extend_prefix(build_journal(world, specs, close_following=True), args.prefix_extra_ticks)
        if rolling_schedule is not None and len(planned['frames']) != rolling_schedule.final_index + 1:
            raise RuntimeError('controlled lifecycle length differs from the rolling schedule')
        report['prefix_extra_ticks'] = args.prefix_extra_ticks
        catalog, _ = lifecycle.validate_journal(planned)
        source_initial_ids = {name: actors[name].id for name in planned['initial']}
        source_attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        batch_records = []
        if args.include_batch:
            class Sink:
                def emit(self, kind, **fields):
                    batch_records.append({'kind': kind, **fields})
            def context():
                snapshot = world.get_snapshot()
                return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
            provider_trace = ProviderMutationTrace(Sink(), context)
            observer = ProviderBatchFixTrace(Sink(), context, provider_trace.current_call_id)
            report['provider_fix_hashes'] = install_batch_fix(CarlaDataProvider, carla, observer)
            provider_trace.install(CarlaDataProvider)
            CarlaDataProvider.set_client(client)
            CarlaDataProvider.set_world(world)
            CarlaDataProvider.set_traffic_manager_port(args.tm_port)
        def remove_batch_actor(record=None):
            nonlocal batch_aux
            if batch_aux is None:
                return
            if record is None:
                batch_aux.set_autopilot(False, args.tm_port)
                destroyed = batch_aux.destroy()
            else:
                record.invoke('batch_aux_disable', 'batch_aux',
                              {'actor_id': batch_aux.id, 'enabled': False, 'tm_port': args.tm_port},
                              lambda: batch_aux.set_autopilot(False, args.tm_port))
                destroyed = record.invoke('batch_aux_destroy', 'batch_aux', {'actor_id': batch_aux.id}, batch_aux.destroy)
            if not destroyed:
                raise RuntimeError('failed to destroy controlled batch actor')
            with CarlaDataProvider._lock:
                CarlaDataProvider._actor_velocity_map.pop(batch_aux, None)
                CarlaDataProvider._actor_location_map.pop(batch_aux, None)
                CarlaDataProvider._actor_transform_map.pop(batch_aux, None)
                CarlaDataProvider._carla_actor_pool.pop(batch_aux.id, None)
            batch_aux = None

        def batch_call(recipe=None):
            nonlocal batch_aux
            if recipe is None:
                blocked = actors['expert'].get_transform()
                if args.batch_road_lifecycle:
                    waypoint = world.get_map().get_waypoint(actors['expert'].get_location())
                    candidates = waypoint.previous(5.25) if args.batch_road_reactive else waypoint.next(15.)
                    if not candidates:
                        raise RuntimeError('missing forward waypoint for controlled batch actor')
                    free = candidates[0].transform
                    free.location.z = blocked.location.z + .2
                else:
                    free = next(point for point in world.get_map().get_spawn_points()
                                if all(point.location.distance(actor.get_location()) > 60 for actor in actors.values()))
                points = [blocked, free]
                selected = None
            else:
                points = [to_transform(item['transform']) for item in recipe['commands']]
                selected = iter(recipe['commands'])
            original = CarlaDataProvider.create_blueprint
            if selected is not None:
                def from_recipe(model, rolename, attribute_filter=None):
                    return make_blueprint(world, next(selected)['blueprint'], observer)
                CarlaDataProvider.create_blueprint = staticmethod(from_recipe)
            try:
                returned = CarlaDataProvider.request_new_batch_actors('vehicle.audi.tt', 2, points,
                            autopilot=True, random_location=False, rolename='background', tick=False)
            finally:
                CarlaDataProvider.create_blueprint = staticmethod(original)
            if len(returned) != 1:
                raise RuntimeError('controlled batch did not return exactly one actor')
            batch_aux = returned[0]
            return None

        recorder = mutation.MutationRecorder(world)
        projector = project_lifecycle_settings_speed if args.include_settings else project_lifecycle_speed
        source_frames, source_prefix_road_percentages, behavior = [], [], None
        lifecycle_node, lifecycle_observations = None, []
        backend = (ControlledBoundaryBuffer(world, args.trigger_lookback_seconds) if trigger_enabled else None)
        trigger_candidates = []
        if rolling_schedule is not None:
            from scripts.probe_feedback_checkpoint import SyntheticLaneEvent
            emitted = []
            coordinator = CheckpointEvents(world, backend, {}, emitted.append)
            adapter = CarlaTriggerAdapter(str(args.output_dir / 'synthetic_triggers.jsonl'))
            adapter.reset({'synthetic': True, 'scope': 'controlled reactive boundary'})
            adapter.on_trigger = coordinator.trigger
        for index, frame in enumerate(planned['frames']):
            if args.vad_prefix_control and index:
                if vad_decisions[-1]['frame'] != world.get_snapshot().frame:
                    raise RuntimeError('VAD prefix action does not match the current world frame')
                action = journalable_vad_control(vad_action)
            else:
                action = frame['control']
            recorder.begin_tick(action)
            before = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   frame['events'], recorder.invoke)
            sync_provider_actors(before, actors)
            if args.include_batch and index == 6:
                recorder.invoke('provider_batch', 'batch_aux', {'call_id': 0}, batch_call)
            if args.batch_road_lifecycle and not args.batch_road_reactive and index == 17:
                remove_batch_actor(recorder)
            for label, actor in actors.items():
                if label not in source_attributes:
                    source_attributes[label] = dict(actor.attributes)
            if args.include_settings:
                # Controlled values mirror operation types seen in Town02; this
                # is not interception of the benchmark's actual callers.
                setup_labels = (['traffic'] if index == 0 else ['traffic_new'] if index == 5 else [])
                for label in setup_labels:
                    invoke_setting(recorder, tm, label, actors[label], 'update_vehicle_lights', True)
                    invoke_setting(recorder, tm, label, actors[label], 'vehicle_lane_offset', .1)
                if index == 9:
                    for label in lifecycle.active_traffic(actors, catalog):
                        invoke_setting(recorder, tm, label, actors[label], 'ignore_lights_percentage', 100.)
                        invoke_setting(recorder, tm, label, actors[label], 'ignore_signs_percentage', 100.)
            if index:
                if behavior is None:
                    behavior = configure_road(world, actors['expert'], actors['traffic'], tm)
                    behavior._tm = RecordedTrafficManager(recorder, tm, actors)
                active = [actors[label] for label in lifecycle.active_traffic(actors, catalog)]
                if args.batch_road_lifecycle and batch_aux is not None:
                    active.append(batch_aux)
                behavior._tm.actors = {**actors, **({'batch_aux': batch_aux} if batch_aux is not None else {})}
                behavior._road_dict['probe-lane'].actors = active
                for actor in list(behavior._actors_speed_perc):
                    if actor not in active:
                        del behavior._actors_speed_perc[actor]
                for actor in active:
                    behavior._actors_speed_perc.setdefault(actor, 50.)
                    location = CarlaDataProvider.get_location(actor)
                    if location is not None:
                        waypoint = world.get_map().get_waypoint(location)
                        if waypoint is None or waypoint.lane_width < behavior._lane_width_threshold:
                            raise RuntimeError('probe requires the ordinary-width road branch')
                if args.lifecycle_road_adapter:
                    labels = {label: actors[label] for label in lifecycle.active_traffic(actors, catalog)}
                    if lifecycle_node is None:
                        lifecycle_node = ControlledLifecycleRoad()
                        lifecycle_node.attach(behavior, labels)
                    elif list(lifecycle_node.actors.items()) != list(labels.items()):
                        lifecycle_node.replace_actors(labels)
                    lifecycle_node.tick_once()
                    lifecycle_observations.append(lifecycle_node.last)
                else:
                    behavior._update_road_actors()
                    behavior._set_actors_speed()
            recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            source_frames.append(sample(world, actors, catalog, batch_aux, args.include_batch,
                                        behavior if args.batch_road_lifecycle and behavior is not None else None))
            if (behavior is not None and batch_aux is not None and 'traffic_new' in actors and
                    batch_aux in behavior._actors_speed_perc and actors['traffic_new'] in behavior._actors_speed_perc):
                source_prefix_road_percentages.append({'traffic': behavior._actors_speed_perc[actors['traffic_new']],
                                                       'auxiliary': behavior._actors_speed_perc[batch_aux]})
            else:
                source_prefix_road_percentages.append(None)
            if cameras is not None:
                observe_sensors(world.get_snapshot(), 'prefix')
            if agent is not None:
                if index == 0:
                    gps, route = route_for_ego(world, actors['expert'])
                    if actors['expert'].get_location().distance(route[0][0].location) > 5.0:
                        raise RuntimeError('synthetic route does not start near the ego')
                    agent.set_global_plan(gps, route)
                    common.atomic_create(args.output_dir / 'vad_route.json', serialize_dense_route(gps, route))
                vad_action = infer_vad(world.get_snapshot(), 'prefix')
                if not args.vad_prefix_control and index + 1 < len(planned['frames']):
                    # The policy proposed an action, but the next scripted action is applied.
                    agent.prev_control_cache[-1] = carla.VehicleControl(**planned['frames'][index + 1]['control'])
            offset = len(planned['frames']) - 1 - index
            periodic_capture = rolling_schedule is not None and rolling_schedule.capture(index)
            if periodic_capture or (offset and (offset == args.earlier_candidate_ticks or offset in args.additional_candidate_ticks)):
                partial = project_with_batch(recorder.export(), batch_records, planned['actors'], planned['initial'],
                    source_initial_ids, planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
                snapshot = world.get_snapshot()
                live_ids = {name: actor.id for name, actor in actors.items()}
                auxiliary_id = batch_aux.id
                earlier = make_boundary(episode_id=world.id, frame=snapshot.frame,
                    elapsed_seconds=snapshot.timestamp.elapsed_seconds, journal=partial, source_ids=live_ids,
                    auxiliary_id=auxiliary_id,
                    provider_cache=capture_provider_cache(CarlaDataProvider, list(live_ids.values()) + [auxiliary_id]),
                    road_membership=capture_road_membership(behavior),
                    road_inputs=capture_road_speed_inputs(behavior, actors['traffic_new'],
                        CarlaDataProvider.get_location(actors['traffic_new']), 1., CarlaDataProvider.get_velocity(actors['expert'])),
                    source_prefix=source_frames, initial_weather=weather, fixed_props=source_props,
                    identity=identity, actor_attributes=source_attributes)
                if world.get_snapshot().frame != snapshot.frame:
                    raise RuntimeError('world advanced during earlier candidate capture')
                candidate = backend.add(earlier)
                candidate_file = ('controlled_boundary_prefix_{}.json'.format(index) if periodic_capture else
                                  'earlier_controlled_boundary.json' if offset == args.earlier_candidate_ticks else
                                  'controlled_boundary_offset_{}.json'.format(offset))
                common.atomic_create(args.output_dir / candidate_file, earlier)
                trigger_candidates.append({'frame': candidate.frame, 'elapsed_seconds': candidate.elapsed_seconds,
                                           'sha256': candidate.sha256, 'file': candidate_file})
            if rolling_schedule is not None and index >= rolling_schedule.first_index:
                coordinator.observe(action)
                if rolling_schedule.trigger(index):
                    snapshot = world.get_snapshot()
                    adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snapshot.frame,
                                            snapshot.timestamp.elapsed_seconds)
        trace = recorder.export()
        if args.include_batch:
            journal = project_with_batch(trace, batch_records, planned['actors'], planned['initial'], source_initial_ids,
                                         planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
            common.atomic_create(args.output_dir / 'source_batch_observations.json', batch_records)
        else:
            journal = projector(trace, planned['actors'], planned['initial'], source_initial_ids,
                                planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        if [frame['events'] for frame in journal['frames']] != [frame['events'] for frame in planned['frames']]:
            raise RuntimeError('captured lifecycle differs from controlled plan')
        if args.vad_prefix_control:
            validate_vad_prefix_decisions(vad_decisions, journal['frames'], navigation.rows)
        common.atomic_create(args.output_dir / 'source_observations.json', trace)
        common.atomic_create(args.output_dir / 'projected_journal.json', journal)
        source_ids = {name: actor.id for name, actor in actors.items()}
        cache_ids = list(source_ids.values()) + ([batch_aux.id] if args.batch_road_reactive else [])
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, cache_ids), allow_nan=False))
        road = json.loads(json.dumps(capture_road_membership(behavior), allow_nan=False))
        survivor = actors['traffic_new']
        if args.lifecycle_road_adapter:
            lifecycle_snapshot = capture_lifecycle_road(lifecycle_node)
            common.atomic_create(args.output_dir / 'lifecycle_road_observations.json', {
                'source_prefix': lifecycle_observations, 'boundary': lifecycle_snapshot})
            report.update(lifecycle_road_boundary=lifecycle_snapshot,
                          lifecycle_road_prefix_ticks=len(lifecycle_observations),
                          lifecycle_road_active_counts=[len(row['requests']) for row in lifecycle_observations])
        inputs = json.loads(json.dumps(capture_road_speed_inputs(behavior, survivor,
                    CarlaDataProvider.get_location(survivor), 1., CarlaDataProvider.get_velocity(actors['expert'])),
                    allow_nan=False))
        source_batch_actor_id = next((r['responses']['items'][1]['actor_id'] for r in batch_records
                                      if r['kind'] == 'provider_batch_fix_end'), None) if args.include_batch else None
        if args.persist_controlled_boundary:
            boundary_snapshot = world.get_snapshot()
            durable = make_boundary(episode_id=world.id, frame=boundary_snapshot.frame,
                elapsed_seconds=boundary_snapshot.timestamp.elapsed_seconds, journal=journal,
                source_ids=source_ids, auxiliary_id=source_batch_actor_id, provider_cache=cache,
                road_membership=road, road_inputs=inputs, source_prefix=source_frames, initial_weather=weather,
                fixed_props=source_props, identity=identity, actor_attributes=source_attributes)
            if world.get_snapshot().frame != boundary_snapshot.frame:
                raise RuntimeError('world advanced during controlled boundary capture')
            durable_sha256 = boundary_digest(durable)
            common.atomic_create(args.output_dir / 'controlled_boundary.json', durable)
            report.update(controlled_boundary_sha256=durable_sha256,
                          controlled_boundary_scope='restricted controlled inputs, not a simulator snapshot')
            if trigger_enabled:
                from scripts.probe_feedback_checkpoint import SyntheticLaneEvent
                candidate = backend.add(durable)
                trigger_candidates.append({'frame': candidate.frame, 'elapsed_seconds': candidate.elapsed_seconds,
                                           'sha256': candidate.sha256, 'file': 'controlled_boundary.json'})
                if rolling_schedule is None:
                    emitted = []
                    coordinator = CheckpointEvents(world, backend, {}, emitted.append)
                    adapter = CarlaTriggerAdapter(str(args.output_dir / 'synthetic_triggers.jsonl'))
                    adapter.reset({'synthetic': True, 'scope': 'controlled reactive boundary'})
                    adapter.on_trigger = coordinator.trigger
                    coordinator.observe(journal['frames'][-1]['control'])
        behavior._tm = (JournaledMultiTrafficManagerSink(tm, survivor, batch_aux, recorder)
                        if args.record_continuation_journal else
                        MultiTrafficManagerSink(tm, survivor, batch_aux) if args.batch_road_reactive
                        else LifecycleTrafficManagerSink(tm, survivor) if args.lifecycle_road_adapter
                        else TrafficManagerSink(tm, survivor))
        expert_control = {'brake': 1.0} if args.stationary_expert else {'throttle': .4}
        vad_actions = []
        source_control_observations, replay_control_observations = [], []
        source_tick_count = [0]
        continuation_boundary_sha256 = None
        selected_continuation_ticks = args.continuation_candidate_ticks
        original_prefix_ticks = len(journal['frames'])
        def source_after_tick(snapshot):
            nonlocal continuation_boundary_sha256
            nonlocal_vad_action[0] = None
            if cameras is not None:
                observe_sensors(snapshot, 'continuation')
            if agent is not None and len(vad_actions) < args.suffix_frames:
                nonlocal_vad_action[0] = infer_vad(snapshot, 'continuation')
            source_tick_count[0] += 1
            if (args.continuation_candidate_interval is not None or
                    (args.continuation_candidate_ticks is not None and source_tick_count[0] <= args.continuation_candidate_ticks)):
                source_frames.append(sample(world, actors, catalog, batch_aux, True, behavior))
                capture_candidate = (source_tick_count[0] == args.continuation_candidate_ticks or
                    (args.continuation_candidate_interval is not None and
                     source_tick_count[0] % args.continuation_candidate_interval == 0))
                if capture_candidate:
                    partial_trace = recorder.export()
                    partial = project_with_batch(partial_trace, batch_records, planned['actors'], planned['initial'],
                        source_initial_ids, planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
                    candidate = make_boundary(episode_id=world.id, frame=snapshot.frame,
                        elapsed_seconds=snapshot.timestamp.elapsed_seconds, journal=partial, source_ids=source_ids,
                        auxiliary_id=source_batch_actor_id,
                        provider_cache=capture_provider_cache(CarlaDataProvider, list(source_ids.values()) + [source_batch_actor_id]),
                        road_membership=capture_road_membership(behavior),
                        road_inputs=capture_road_speed_inputs(behavior, survivor,
                            CarlaDataProvider.get_location(survivor), 1., CarlaDataProvider.get_velocity(actors['expert'])),
                        source_prefix=source_frames, initial_weather=weather, fixed_props=source_props,
                        identity=identity, actor_attributes=source_attributes)
                    if world.get_snapshot().frame != snapshot.frame:
                        raise RuntimeError('world advanced during continuation candidate capture')
                    if args.continuation_candidate_interval is None:
                        continuation_boundary_sha256 = boundary_digest(candidate)
                        common.atomic_create(args.output_dir / 'continuation_controlled_boundary.json', candidate)
                    else:
                        item = backend.add(candidate)
                        name = 'controlled_boundary_continuation_{}.json'.format(source_tick_count[0])
                        common.atomic_create(args.output_dir / name, candidate)
                        trigger_candidates.append({'frame': item.frame, 'elapsed_seconds': item.elapsed_seconds,
                                                   'sha256': item.sha256, 'file': name})
            if coordinator is not None:
                coordinator.observe(vad_actions[-1] if agent is not None else expert_control)
                if source_tick_count[0] == args.synthetic_trigger_after_ticks:
                    adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snapshot.frame,
                                            snapshot.timestamp.elapsed_seconds)

        # A mutable cell carries the action produced by the previous observation.
        nonlocal_vad_action = [vad_action if agent is not None else None]
        def next_vad_control(index):
            if index != len(vad_actions) or nonlocal_vad_action[0] is None:
                raise RuntimeError('VAD control is missing or out of sequence')
            vad_actions.append(dict(nonlocal_vad_action[0]))
            return vad_actions[-1]

        source_suffix = continuation(client, world, {'expert': actors['expert'], 'traffic': survivor},
                                     behavior, args.suffix_frames, expert_control, batch_aux, args.batch_road_reactive,
                                     source_after_tick if cameras is not None or coordinator is not None else None,
                                     next_vad_control if agent is not None else None,
                                     (lambda before, after, requested, observed: source_control_observations.append(
                                         observe_control(before, after, requested, observed))) if args.observe_ego_controls else None,
                                     recorder if args.record_continuation_journal else None,
                                     journalable_vad_control if agent is not None and args.record_continuation_journal else None,
                                     road_adapter=lifecycle_node if args.lifecycle_road_adapter else None)
        if args.record_continuation_journal:
            extended_trace = recorder.export()
            extended_journal = project_with_batch(extended_trace, batch_records, planned['actors'], planned['initial'],
                source_initial_ids, planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
            expected_controls = ([journalable_vad_control(action) for action in vad_actions] if agent is not None
                                 else [expert_control] * args.suffix_frames)
            validate_extended_journal(journal, extended_journal, source_suffix, expected_controls)
            common.atomic_create(args.output_dir / 'source_extended_observations.json', extended_trace)
            common.atomic_create(args.output_dir / 'projected_extended_journal.json', extended_journal)
            report.update(continuation_journal_ticks=args.suffix_frames,
                          continuation_journal_scope='controlled ego control and two routed road-speed calls only')
        if args.observe_ego_controls:
            common.atomic_create(args.output_dir / 'source_ego_controls.json', {'observations': source_control_observations})
        if agent is not None:
            validate_applied_decisions(vad_decisions, vad_actions, navigation.rows)
            common.atomic_create(args.output_dir / 'vad_decisions.json', {'decisions': vad_decisions, 'applied_continuation': vad_actions})
        if coordinator is not None:
            coordinator.close()
            coordinator = None
            if len(emitted) != 1 or emitted[0].get('_checkpoint', {}).get('status') != 'captured':
                raise RuntimeError('synthetic trigger did not select a controlled boundary: {}'.format(emitted))
            selected = emitted[0]['_checkpoint']
            selected_bytes = selected.pop('recipe_bytes')
            common.atomic_create(args.output_dir / 'synthetic_trigger_selection.json', emitted[0])
            report.update(trigger_scope='synthetic callback with explicitly captured controlled candidates',
                          trigger_frame=emitted[0]['frame'], trigger_selected_frame=selected['frame'],
                          trigger_candidates=trigger_candidates,
                          trigger_phase='prefix' if rolling_schedule is not None else 'continuation',
                          trigger_requested_before_seconds=args.trigger_lookback_seconds,
                          trigger_actual_before_seconds=selected['actual_before_seconds'])
            if args.continuation_candidate_interval is not None:
                selected_continuation_ticks = selected['frame'] - durable['frame']
                if not 1 <= selected_continuation_ticks < args.suffix_frames:
                    raise RuntimeError('trigger did not select a usable continuation candidate')
                entries = [item for item in trigger_candidates if item['frame'] == selected['frame'] and item['sha256'] == selected['sha256']]
                if len(entries) != 1 or not entries[0]['file'].startswith('controlled_boundary_continuation_'):
                    raise RuntimeError('selected continuation candidate file is missing or ambiguous')
                saved_candidate = validate_boundary(json.loads((args.output_dir / entries[0]['file']).read_text()))
                if boundary_digest(saved_candidate) != selected['sha256']:
                    raise RuntimeError('selected continuation candidate differs from the event')
                continuation_boundary_sha256 = selected['sha256']
                common.atomic_create(args.output_dir / 'continuation_controlled_boundary.json', saved_candidate)
                report['selected_boundary_sha256'] = selected['sha256']
            elif selected['sha256'] != durable_sha256 or selected['frame'] != durable['frame']:
                if args.vad_checkpoint and not args.vad_prefix_control:
                    raise RuntimeError('earlier candidate replay requires a VAD-driven prefix')
                if args.pdm_python and not args.observe_ego_controls:
                    raise RuntimeError('earlier PDM takeover requires observed source and expert controls')
                earlier_selected = True
        if cameras is not None:
            source_camera_manifest = cameras.finish()
            cameras = None
        if navigation is not None:
            source_navigation = navigation.finish(args.output_dir / 'source_navigation.json')
            navigation = None
        fixed_props.validate_current(world, guard)
        remove_batch_actor()
        prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog))
        actors, tm = {}, None

        if args.persist_controlled_boundary:
            stored = validate_boundary(json.loads((args.output_dir / 'controlled_boundary.json').read_text()))
            durable = (validate_boundary(json.loads(selected_bytes))
                       if trigger_enabled else stored)
            if boundary_digest(stored) != durable_sha256:
                raise RuntimeError('controlled boundary file changed after capture')
            expected_digest = selected['sha256'] if trigger_enabled else durable_sha256
            if boundary_digest(durable) != expected_digest:
                raise RuntimeError('controlled boundary changed after capture')
            if selected_continuation_ticks is not None:
                durable = validate_boundary(json.loads((args.output_dir / 'continuation_controlled_boundary.json').read_text()))
                if continuation_boundary_sha256 is None or boundary_digest(durable) != continuation_boundary_sha256:
                    raise RuntimeError('continuation candidate changed after capture')
                source_suffix, source_control_observations, expected_controls = select_continuation_candidate(
                    stored, durable, selected_continuation_ticks, source_suffix,
                    source_control_observations, expected_controls)
                if args.pdm_python:
                    common.atomic_create(args.output_dir / 'source_selected_actions.json',
                        {'actions': vad_actions[selected_continuation_ticks:]})
                    common.atomic_create(args.output_dir / 'source_selected_ego_controls.json',
                        {'observations': source_control_observations})
                    report.update(continuation_pdm_takeover=True, source_capture_prefix_ticks=original_prefix_ticks)
                report.update(continuation_candidate_frame=durable['frame'],
                              continuation_candidate_ticks=selected_continuation_ticks,
                              continuation_candidate_sha256=continuation_boundary_sha256,
                              continuation_candidate_scope='controlled journal and sampled inputs, not a simulator snapshot')
            if earlier_selected:
                selected_files = [entry['file'] for entry in trigger_candidates
                                  if entry['frame'] == selected['frame'] and entry['sha256'] == expected_digest]
                if len(selected_files) != 1:
                    raise RuntimeError('selected boundary has no unique candidate file')
                earlier_stored = validate_boundary(json.loads((args.output_dir / selected_files[0]).read_text()))
                if boundary_digest(earlier_stored) != expected_digest:
                    raise RuntimeError('earlier boundary file differs from selected candidate')
                bridge = prepare_bridge(durable, stored)
                report['selected_boundary_sha256'] = expected_digest
                if args.pdm_python:
                    selected_source = align_source(durable, stored, source_suffix, vad_decisions,
                        source_control_observations, trace, source_prefix_road_percentages, args.suffix_frames)
                    if report['trigger_frame'] > durable['frame'] + args.suffix_frames:
                        raise RuntimeError('synthetic trigger lies beyond the selected PDM comparison window')
                    source_suffix = selected_source['source_suffix']
                    source_control_observations = selected_source['control_observations']
                    common.atomic_create(args.output_dir / 'source_selected_actions.json',
                                         {'actions': selected_source['actions']})
                    common.atomic_create(args.output_dir / 'source_selected_ego_controls.json',
                                         {'observations': source_control_observations})
                    report.update(earlier_pdm_takeover=True, source_capture_prefix_ticks=len(stored['journal']['frames']),
                                  source_alignment_gap_ticks=selected_source['gap_ticks'])
            journal, source_ids = durable['journal'], durable['source_actor_ids']
            source_batch_actor_id, cache = durable['auxiliary_actor_id'], durable['provider_cache']
            road, inputs, source_frames = durable['road_membership'], durable['road_inputs'], durable['source_prefix']
            weather, source_props, identity = durable['initial_weather'], durable['fixed_props'], durable['identity']
            source_attributes = durable['actor_attributes']
            planned['actors'], planned['initial'], planned['tm_config'] = journal['actors'], journal['initial'], journal['tm_config']
            report['controlled_boundary_reloaded'] = True

        initial_specs = [spec for spec in planned['actors'] if spec['id'] in planned['initial']]
        initial_config = {label: planned['tm_config'][label] for label in planned['initial'] if label != 'expert'}
        world, guard, _, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 0, initial_specs, weather, initial_config)
        if (world.id == source_episode or fixed_props.canonical(guard['records']) != source_props or
                common.fingerprint('Town02') != identity):
            raise RuntimeError('fresh episode, selected assets or fixed props differ')
        if args.pdm_python:
            if not args.pdm_python.is_file():
                raise ValueError('PDM Python executable does not exist')
            # Subscribe before warmup and prefix ticks: a fresh synchronous CARLA
            # client has no current streamed snapshot until a tick arrives.
            pdm_worker = PdmWorkerClient(args.pdm_python.absolute(),
                Path(__file__).resolve().parent / 'pdm_reactive_worker.py', port=args.port, tm_port=args.tm_port,
                episode_id=world.id, log_path=args.output_dir / 'pdm_worker.log')
        if record_cameras:
            cameras = ControlledCameraCapture(world, actors['expert'], carla, args.output_dir / 'replay_cameras',
                                              capture_metadata=args.record_vad_cameras, camera_configs=vad_configs)
            if args.record_vad_cameras:
                replay_camera_attributes = validate_spawned_camera_attributes(cameras.sensors, vad_configs)
            if args.record_navigation:
                navigation = ControlledNavigationCapture(world, actors['expert'], carla, nav_config)
            for _ in range(5):
                world.tick()
        replay_initial_ids = {name: actors[name].id for name in planned['initial']}
        replay_attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        if args.include_batch:
            CarlaDataProvider.set_client(client)
            CarlaDataProvider.set_world(world)
            CarlaDataProvider.set_traffic_manager_port(args.tm_port)
            batch_records.clear()
            provider_trace.next_id = observer.next_id = 0
        replay_recorder = mutation.MutationRecorder(world)
        replay_frames = []
        for index, frame in enumerate(journal['frames']):
            replay_recorder.begin_tick(frame['control'])
            before = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   frame['events'], replay_recorder.invoke)
            sync_provider_actors(before, actors)
            if 'provider_batch' in frame:
                recorder_recipe = frame['provider_batch']
                replay_recorder.invoke('provider_batch', 'batch_aux', {'call_id': 0},
                                       lambda: batch_call(recorder_recipe))
            if frame.get('batch_aux_destroy'):
                remove_batch_actor(replay_recorder)
            for label, actor in actors.items():
                if label not in replay_attributes:
                    replay_attributes[label] = dict(actor.attributes)
            for setting in frame.get('tm_settings', []):
                invoke_setting(replay_recorder, tm, setting['label'], actors[setting['label']],
                               setting['operation'], setting['value'])
            for update in frame['speed_updates']:
                actor, value = actors[update['label']], update['speed']
                replay_recorder.invoke('set_desired_speed', update['label'], {'actor_id': actor.id, 'speed': value},
                                       lambda: tm.set_desired_speed(actor, value))
            if 'batch_aux_speed' in frame:
                value = frame['batch_aux_speed']
                replay_recorder.invoke('set_desired_speed', 'batch_aux', {'actor_id': batch_aux.id, 'speed': value},
                                       lambda: tm.set_desired_speed(batch_aux, value))
            replay_recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            # The replay uses recorded speed calls rather than rerunning the road
            # worker; reconstruct its limited membership for observation only.
            if args.batch_road_lifecycle:
                if behavior is None:
                    raise RuntimeError('source road behavior unavailable')
                road_active = [actors[label] for label in lifecycle.active_traffic(actors, catalog)]
                if batch_aux is not None:
                    road_active.append(batch_aux)
                behavior._road_dict['probe-lane'].actors = road_active
            replay_frames.append(sample(world, actors, catalog, batch_aux, args.include_batch,
                                        behavior if args.batch_road_lifecycle and index > 0 else None))
            if cameras is not None:
                observe_sensors(world.get_snapshot(), 'continuation' if
                    selected_continuation_ticks is not None and index >= original_prefix_ticks else 'prefix')
        replay_trace = replay_recorder.export()
        common.atomic_create(args.output_dir / 'replay_observations.json', replay_trace)
        if args.include_batch:
            common.atomic_create(args.output_dir / 'replay_batch_observations.json', batch_records)
            replay_projection = project_with_batch(replay_trace, batch_records, planned['actors'], planned['initial'],
                                                   replay_initial_ids, planned['tm_config'], args.tm_port,
                                                   mutation.derive_controlled_journal)
        else:
            replay_projection = projector(replay_trace, planned['actors'], planned['initial'], replay_initial_ids,
                                          planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        if replay_projection != journal or source_attributes != replay_attributes:
            raise RuntimeError('replayed operations or actor attributes differ')
        first_difference = next((i + 1 for i, (a, b) in enumerate(zip(source_frames, replay_frames)) if a != b), None)
        report['prefix_first_difference'] = first_difference
        if first_difference is not None:
            report['first_prefix_source'] = source_frames[first_difference - 1]
            report['first_prefix_reconstructed'] = replay_frames[first_difference - 1]
            raise RuntimeError('recorded prefix observations differ')
        target_ids = {name: actor.id for name, actor in actors.items()}
        mapping = {source_ids[name]: actors[name] for name in source_ids}
        if args.batch_road_reactive:
            mapping[source_batch_actor_id] = batch_aux
        restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
        restored, _, _, _ = build_road_speed_probe(inputs, BackgroundBehavior, carla, actors['expert'])
        restore_road_membership(restored, road, mapping)
        restored._map, restored._lane_width_threshold, restored.debug = world.get_map(), 2.25, False
        if args.lifecycle_road_adapter:
            # The target tree is not run during journal replay. Restore its
            # limited state only after the recorded boundary is reconstructed.
            restored._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
            target_node = ControlledLifecycleRoad()
            target_node.attach(restored, {'traffic_new': actors['traffic_new']})
            restore_lifecycle_road(target_node, lifecycle_snapshot)
            if capture_lifecycle_road(target_node) != lifecycle_snapshot:
                raise RuntimeError('restored lifecycle road state differs')
            report['lifecycle_road_restored_exact'] = True
        restored._tm = (MultiTrafficManagerSink(tm, actors['traffic_new'], batch_aux) if args.batch_road_reactive
                        else LifecycleTrafficManagerSink(tm, actors['traffic_new']) if args.lifecycle_road_adapter
                        else TrafficManagerSink(tm, actors['traffic_new']))
        if bridge is not None and not args.pdm_python:
            bridge_samples = []
            if navigation is not None:
                boundary_snapshot = world.get_snapshot()
                validate_boundary_navigation(source_navigation['frames'][len(journal['frames']) - 1],
                                             navigation.rows[-1], boundary_snapshot.frame)
                report['earlier_boundary_navigation_exact'] = True
            def bridge_after_tick(snapshot):
                bridge_samples.append(sample(world, actors, catalog, batch_aux, True, restored))
                if cameras is not None:
                    observe_sensors(snapshot, 'prefix')
            bridge_rows = continuation(client, world, {'expert': actors['expert'], 'traffic': actors['traffic_new']},
                restored, len(bridge['controls']), expert_control, batch_aux, True, bridge_after_tick,
                lambda index: bridge['controls'][index])
            mismatch = next((i + 1 for i, (a, b) in enumerate(zip(bridge['expected_samples'], bridge_samples)) if a != b), None)
            speed_mismatch = next((i + 1 for i, row in enumerate(bridge_rows) if
                row['desired_speed'] != bridge['traffic_speeds'][i] or
                row['batch_aux']['desired_speed'] != bridge['auxiliary_speeds'][i]), None)
            report.update(earlier_boundary_bridge_ticks=len(bridge_rows),
                          earlier_boundary_bridge_first_difference=mismatch,
                          earlier_boundary_bridge_first_speed_difference=speed_mismatch)
            if mismatch is not None or speed_mismatch is not None:
                raise RuntimeError('earlier-boundary road behavior did not reproduce intervening samples or speeds')
        pdm_decisions = []
        if args.pdm_python:
            snapshot = world.get_snapshot()
            source_boundary_nav, replay_boundary_nav = source_navigation['frames'][len(journal['frames']) - 1], navigation.rows[-1]
            validate_boundary_navigation(source_boundary_nav, replay_boundary_nav, snapshot.frame,
                                         phase='continuation' if selected_continuation_ticks is not None else 'prefix')
            pdm_worker.initialize(ego_id=actors['expert'].id,
                actor_ids=[actor.id for actor in actors.values()] + [batch_aux.id],
                route=args.output_dir.resolve() / 'vad_route.json', frame=snapshot.frame,
                align_route=selected_continuation_ticks is not None)
            if world.get_snapshot().frame != snapshot.frame:
                raise RuntimeError('world advanced during PDM worker startup')
            report.update(replay_policy='PDM-Lite', pdm_provenance=pdm_worker.provenance,
                          comparison_scope='controlled VAD source versus PDM-Lite continuation',
                          pdm_boundary_navigation_exact=True)

        def pdm_control(index):
            snapshot = world.get_snapshot()
            if len(pdm_decisions) != index or navigation.rows[-1]['frame'] != snapshot.frame:
                raise RuntimeError('PDM observation is not the expected world frame')
            imu = navigation.rows[-1]['IMU']
            if imu['frame'] != snapshot.frame:
                raise RuntimeError('PDM IMU is not aligned to the world frame')
            action = pdm_worker.step(snapshot.frame, snapshot.timestamp.elapsed_seconds, imu['values'])
            if world.get_snapshot().frame != snapshot.frame:
                raise RuntimeError('world advanced during PDM inference')
            pdm_decisions.append({'frame': snapshot.frame, 'action': action})
            if len(pdm_decisions) % 10 == 0:
                print('PDM decisions: {}'.format(len(pdm_decisions)), flush=True)
            return action

        journal_replay = None
        if args.replay_continuation_journal:
            path = args.output_dir / 'projected_extended_journal.json'
            saved_bytes = path.read_bytes()
            saved = json.loads(saved_bytes)
            if saved != extended_journal:
                raise RuntimeError('persisted continuation journal differs from recorded projection')
            validate_extended_journal(journal, saved, source_suffix, expected_controls)
            journal_replay = ControlledContinuationReplay(tm, actors['traffic_new'], batch_aux,
                                                         saved['frames'][len(journal['frames']):])
            restored._tm = journal_replay
            report.update(continuation_journal_replayed=True,
                          continuation_journal_file_sha256=hashlib.sha256(saved_bytes).hexdigest(),
                          continuation_journal_replay_scope='recorded controls and road-speed calls; restricted worker checked live')
        comparison_suffix_ticks = args.suffix_frames - (selected_continuation_ticks or 0)
        replay_suffix = continuation(client, world, {'expert': actors['expert'], 'traffic': actors['traffic_new']},
                                     restored, comparison_suffix_ticks, expert_control, batch_aux, args.batch_road_reactive,
                                     (lambda snapshot: observe_sensors(snapshot, 'continuation')) if cameras else None,
                                     journal_replay.control if journal_replay is not None else pdm_control if pdm_worker is not None else
                                     ((lambda index: vad_actions[index]) if agent is not None else None),
                                     (lambda before, after, requested, observed: replay_control_observations.append(
                                         observe_control(before, after, requested, observed))) if args.observe_ego_controls else None,
                                     journal_replay=journal_replay,
                                     road_adapter=target_node if args.lifecycle_road_adapter else None)
        if args.lifecycle_road_adapter:
            source_road = [row['lifecycle_road'] for row in source_suffix]
            replay_road = [row['lifecycle_road'] for row in replay_suffix]
            report['lifecycle_road_continuation_exact'] = source_road == replay_road
            if source_road != replay_road:
                raise RuntimeError('lifecycle road continuation observations differ')
        if journal_replay is not None and journal_replay.index != comparison_suffix_ticks:
            raise RuntimeError('continuation journal replay ended early')
        if args.observe_ego_controls:
            common.atomic_create(args.output_dir / 'replay_ego_controls.json', {'observations': replay_control_observations})
            report['ego_control_observations'] = {
                'source': summarize_control_observations(source_control_observations),
                'replay': summarize_control_observations(replay_control_observations)}
        if pdm_worker is not None:
            common.atomic_create(args.output_dir / 'pdm_decisions.json', {'decisions': pdm_decisions})
            pdm_worker.close()
            pdm_worker = None
        if cameras is not None:
            replay_camera_manifest = cameras.finish()
            cameras = None
        if navigation is not None:
            replay_navigation = navigation.finish(args.output_dir / 'replay_navigation.json')
            navigation = None
        operations = trace['operations']
        report.update(source_initial_actor_ids=source_initial_ids, replay_initial_actor_ids=replay_initial_ids,
                      source_boundary_actor_ids=source_ids, replay_boundary_actor_ids=target_ids,
                      prefix_ticks=len(journal['frames']),
                      lifecycle_operations=sum(r['operation'] not in ('set_desired_speed', 'provider_batch') and r['operation'] not in SETTINGS for r in operations),
                      provider_batch_operations=sum(r['operation'] == 'provider_batch' for r in operations),
                      tm_setting_operations=sum(r['operation'] in SETTINGS for r in operations),
                      speed_operations=sum(r['operation'] == 'set_desired_speed' for r in operations),
                      lifecycle_events=[{'tick': i + 1, **event} for i, frame in enumerate(journal['frames'])
                                        for event in frame['events']],
                      source_prefix=source_frames, replay_prefix=replay_frames,
                      source_suffix=source_suffix, replay_suffix=replay_suffix,
                      suffix_summary=summarize(source_suffix, replay_suffix))
        if args.include_batch:
            replay_batch_actor_id = next(r['responses']['items'][1]['actor_id'] for r in batch_records
                                         if r['kind'] == 'provider_batch_fix_end')
            report.update(source_batch_actor_id=source_batch_actor_id, replay_batch_actor_id=replay_batch_actor_id,
                          batch_prefix_first_difference=next((i + 1 for i, (a, b) in enumerate(zip(source_frames, replay_frames))
                                  if a['batch_aux'] != b['batch_aux']), None),
                          batch_suffix_first_difference=next((i + 1 for i, (a, b) in enumerate(zip(source_suffix, replay_suffix))
                                  if a.get('batch_aux') != b.get('batch_aux')), None))
            if args.batch_road_lifecycle:
                distances = [frame['batch_aux_expert_center_distance'] for frame in source_frames
                             if frame.get('batch_aux_expert_center_distance') is not None]
                report.update(batch_aux_road_frames=sum(frame.get('batch_aux_road_member', False) for frame in source_frames),
                              batch_aux_speed_operations=sum(row['operation'] == 'set_desired_speed' and row['label'] == 'batch_aux'
                                                             for row in operations),
                              batch_aux_destroy_tick=next((i + 1 for i, frame in enumerate(journal['frames'])
                                                           if frame.get('batch_aux_destroy')), None),
                              batch_aux_expert_min_center_distance=min(distances))
        if record_cameras:
            report.update(source_camera_frames=len(source_camera_manifest['frames']),
                          replay_camera_frames=len(replay_camera_manifest['frames']),
                          camera_views=list(source_camera_manifest['cameras']),
                          camera_warmup_ticks=5,
                          camera_scope='actual controlled CARLA images; sensor internals not restored')
            if args.record_vad_cameras:
                report.update(vad_camera_agent_sha256=vad_agent_hash, vad_camera_configurations=vad_configs,
                              source_camera_attributes=source_camera_attributes,
                              replay_camera_attributes=replay_camera_attributes)
            if args.record_navigation:
                report.update(navigation_config=nav_config, vad_navigation_specs=nav_specs,
                              source_navigation_frames=len(source_navigation['frames']),
                              replay_navigation_frames=len(replay_navigation['frames']))
        print(json.dumps({key: report[key] for key in ('prefix_ticks', 'lifecycle_operations', 'tm_setting_operations', 'speed_operations',
                                                        'prefix_first_difference', 'suffix_summary')}, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if coordinator is not None:
                coordinator.close()
            if pdm_worker is not None:
                pdm_worker.close()
            if cameras is not None:
                cameras.close()
            if navigation is not None:
                navigation.close()
            if overlay is not None:
                overlay.cleanup()
            if args.include_batch and 'remove_batch_actor' in locals():
                remove_batch_actor()
            prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog) if actors and catalog else None)
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output_dir / 'report.json', report)


if __name__ == '__main__':
    main()

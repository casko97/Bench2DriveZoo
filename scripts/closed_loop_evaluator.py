"""Shared evaluator instrumentation for standard and feedback entry points."""

import runpy
import json
import os
import sys
import time

if len(sys.argv) > 1 and sys.argv[1] == '--feedback-pipeline' and os.environ.get('FEEDBACK_RANDOM_SEED'):
    from Bench2DriveZoo.feedback_pipeline.global_seeds import seed_feedback_process
    print('[feedback] process RNG seed: {}'.format(seed_feedback_process(os.environ['FEEDBACK_RANDOM_SEED'])), flush=True)

from Bench2DriveZoo.team_code import eval_telemetry
from Bench2DriveZoo.team_code import live_events
from Bench2DriveZoo.team_code.collision_stop import SustainedCollisionStop
from leaderboard.scenarios.scenario_manager import ScenarioManager
from leaderboard.autoagents.agent_wrapper import AgentWrapper
from leaderboard.envs.sensor_interface import SensorInterface
from srunner.scenariomanager.scenarioatomics.atomic_criteria import CollisionTest, Criterion, RouteCompletionTest
from srunner.scenariomanager.traffic_events import TrafficEvent

feedback_mode = len(sys.argv) > 1 and sys.argv[1] == '--feedback-pipeline'
if feedback_mode:
    del sys.argv[1]
    from Bench2DriveZoo.feedback_pipeline.carla_triggers import adapter_from_environment
    from Bench2DriveZoo.feedback_pipeline.carla_windows import CarlaWindowCapture, config_from_environment, control_dict
    from Bench2DriveZoo.feedback_pipeline.post_wrapper_capture import PostWrapperCapture
    from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
    from srunner.scenariomanager.timer import GameTime

trace_enabled = feedback_mode and os.environ.get('FEEDBACK_DETERMINISM_TRACE', '0') == '1'
provider_trace_option = os.environ.get('FEEDBACK_PROVIDER_MUTATION_TRACE', '1') if trace_enabled else '0'
if provider_trace_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_PROVIDER_MUTATION_TRACE must be 0 or 1')
provider_trace_enabled = trace_enabled and provider_trace_option == '1'
batch_rpc_option = os.environ.get('FEEDBACK_BATCH_RPC_TRACE', '0') if feedback_mode else '0'
if batch_rpc_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_BATCH_RPC_TRACE must be 0 or 1')
if batch_rpc_option == '1' and not trace_enabled:
    raise RuntimeError('Batch RPC tracing requires determinism tracing')
batch_rpc_enabled = batch_rpc_option == '1'
spawn_recipe_option = os.environ.get('FEEDBACK_SPAWN_RECIPE_TRACE', '0') if feedback_mode else '0'
if spawn_recipe_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_SPAWN_RECIPE_TRACE must be 0 or 1')
if spawn_recipe_option == '1' and not trace_enabled:
    raise RuntimeError('Spawn recipe tracing requires determinism tracing')
spawn_recipe_enabled = spawn_recipe_option == '1'
provider_fix_option = os.environ.get('FEEDBACK_PROVIDER_BATCH_FIX', '0') if feedback_mode else '0'
if provider_fix_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_PROVIDER_BATCH_FIX must be 0 or 1')
if provider_fix_option == '1' and not provider_trace_enabled:
    raise RuntimeError('Provider batch fix requires determinism and provider mutation tracing')
provider_fix_enabled = provider_trace_enabled and provider_fix_option == '1'
background_trace_option = os.environ.get('FEEDBACK_BACKGROUND_MUTATION_TRACE', '0') if trace_enabled else '0'
if background_trace_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_BACKGROUND_MUTATION_TRACE must be 0 or 1')
background_trace_enabled = trace_enabled and background_trace_option == '1'
background_rpc_option = os.environ.get('FEEDBACK_BACKGROUND_RPC_TRACE', '0') if feedback_mode else '0'
if background_rpc_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_BACKGROUND_RPC_TRACE must be 0 or 1')
if background_rpc_option == '1' and not trace_enabled:
    raise RuntimeError('Background RPC tracing requires determinism tracing')
background_rpc_enabled = trace_enabled and background_rpc_option == '1'
background_tm_option = os.environ.get('FEEDBACK_BACKGROUND_TM_TRACE', '0') if feedback_mode else '0'
if background_tm_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_BACKGROUND_TM_TRACE must be 0 or 1')
if background_tm_option == '1' and not trace_enabled:
    raise RuntimeError('Background TM tracing requires determinism tracing')
background_tm_enabled = trace_enabled and background_tm_option == '1'
background_speed_option = os.environ.get('FEEDBACK_BACKGROUND_SPEED_TRACE', '0') if feedback_mode else '0'
if background_speed_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_BACKGROUND_SPEED_TRACE must be 0 or 1')
if background_speed_option == '1' and not background_tm_enabled:
    raise RuntimeError('Background speed tracing requires determinism and background TM tracing')
background_speed_enabled = background_tm_enabled and background_speed_option == '1'
if background_trace_enabled and background_rpc_enabled:
    raise RuntimeError('Background boundary and RPC tracing cannot be enabled together')
parked_trace_option = os.environ.get('FEEDBACK_PARKED_MUTATION_TRACE', '0') if trace_enabled else '0'
if parked_trace_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_PARKED_MUTATION_TRACE must be 0 or 1')
parked_trace_enabled = trace_enabled and parked_trace_option == '1'
frame_scheduler_enabled = feedback_mode and os.environ.get('FEEDBACK_FRAME_SCENARIO_SCHEDULER', '0') == '1'
preflight_option = os.environ.get('FEEDBACK_CHECKPOINT_PREFLIGHT', '0') if feedback_mode else '0'
if preflight_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_CHECKPOINT_PREFLIGHT must be 0 or 1')
preflight_enabled = preflight_option == '1'
rolling_option = os.environ.get('FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT', '0') if feedback_mode else '0'
if rolling_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT must be 0 or 1')
rolling_enabled = rolling_option == '1'
if rolling_enabled and (not preflight_enabled or os.environ.get('FEEDBACK_TRIGGERS', '0') != '1' or
                        os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') != '1'):
    raise RuntimeError('Rolling preflight requires startup preflight, triggers and window capture')
align_anchor_option = os.environ.get('FEEDBACK_ALIGN_PREFLIGHT_ANCHOR', '0') if feedback_mode else '0'
if align_anchor_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_ALIGN_PREFLIGHT_ANCHOR must be 0 or 1')
align_preflight_anchor = align_anchor_option == '1'
if align_preflight_anchor and not rolling_enabled:
    raise RuntimeError('Preflight anchor alignment requires rolling preflight')
scenario_inventory_option = os.environ.get('FEEDBACK_SCENARIO_TREE_INVENTORY', '0') if feedback_mode else '0'
if scenario_inventory_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_SCENARIO_TREE_INVENTORY must be 0 or 1')
scenario_inventory_enabled = scenario_inventory_option == '1'
if scenario_inventory_enabled and not rolling_enabled:
    raise RuntimeError('Scenario tree inventory requires rolling preflight')
node_state_option = os.environ.get('FEEDBACK_SCENARIO_NODE_STATE', '0') if feedback_mode else '0'
if node_state_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_SCENARIO_NODE_STATE must be 0 or 1')
node_state_enabled = node_state_option == '1'
if node_state_enabled and not scenario_inventory_enabled:
    raise RuntimeError('Scenario node state observation requires scenario tree inventory')
if frame_scheduler_enabled and not trace_enabled:
    raise RuntimeError('The experimental frame scenario scheduler requires determinism tracing')
control_replay_path = os.environ.get('FEEDBACK_CONTROL_REPLAY_TRACE', '') if feedback_mode else ''
if control_replay_path and (not trace_enabled or os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') != '0' or
                            os.environ.get('FEEDBACK_TRIGGERS', '0') != '1'):
    raise RuntimeError('Control replay requires determinism tracing, triggers and disabled event-window capture')
control_replay_until = os.environ.get('FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME', '') if control_replay_path else ''
if control_replay_until and not control_replay_until.isdecimal():
    raise RuntimeError('FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME must be a non-negative integer')
control_replay_tree_frame = os.environ.get('FEEDBACK_CONTROL_REPLAY_TREE_FRAME', '') if feedback_mode else ''
if control_replay_tree_frame and (not control_replay_path or not control_replay_tree_frame.isdecimal()):
    raise RuntimeError('Replay tree frame requires a source trace and a non-negative integer')
control_replay_camera_frame = os.environ.get('FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME', '') if feedback_mode else ''
if control_replay_camera_frame and (not control_replay_path or not control_replay_camera_frame.isdecimal()):
    raise RuntimeError('Replay camera frame requires a source trace and a non-negative integer')
control_replay = None
replay_candidate_images = None
if control_replay_path:
    from Bench2DriveZoo.feedback_pipeline.benchmark_control_replay import BenchmarkControlReplay
    control_replay = BenchmarkControlReplay(control_replay_path,
        until_frame=int(control_replay_until) if control_replay_until else None)
    if control_replay_tree_frame and int(control_replay_tree_frame) not in {row['frame'] for row in control_replay.controls}:
        raise RuntimeError('Replay tree frame is outside the selected source stream')
    if control_replay_camera_frame:
        from Bench2DriveZoo.feedback_pipeline.replay_candidate_images import ReplayCandidateImages
        capture_frame = int(control_replay_camera_frame)
        if capture_frame not in {row['frame'] for row in control_replay.controls}:
            raise RuntimeError('Replay camera frame is outside the selected source stream')
        replay_candidate_images = ReplayCandidateImages(os.path.join(os.environ['SAVE_PATH'], 'replay_candidate_images'), capture_frame)
benchmark_trace = None
if trace_enabled:
    from Bench2DriveZoo.feedback_pipeline.benchmark_trace import BenchmarkTrace
    benchmark_trace = BenchmarkTrace(os.path.join(os.environ['SAVE_PATH'], 'determinism_trace.jsonl'))

# Bench2Drive hardcodes GNSS/IMU noise magnitudes in AgentWrapper. CARLA 0.9.15
# exposes a per-sensor `noise_seed` blueprint attribute, so set it as sensors
# are created without modifying the adjacent Bench2Drive checkout.
sensor_noise_seed = int(os.environ.get('CARLA_SENSOR_NOISE_SEED', '0'))
original_preprocess_sensor_spec = AgentWrapper._preprocess_sensor_spec


def preprocess_sensor_spec_with_noise_seed(self, sensor_spec):
    type_, id_, transform, attributes = original_preprocess_sensor_spec(self, sensor_spec)
    if type_ == 'sensor.other.gnss':
        attributes['noise_seed'] = str(sensor_noise_seed)
    elif type_ == 'sensor.other.imu':
        attributes['noise_seed'] = str(sensor_noise_seed + 1)
    return type_, id_, transform, attributes


AgentWrapper._preprocess_sensor_spec = preprocess_sensor_spec_with_noise_seed

original_criterion_init = Criterion.__init__
original_set_dict = TrafficEvent.set_dict


def emit_feedback_event(event, change):
    if feedback_triggers is None:
        return
    if event.get_type().name not in ('COLLISION_STATIC', 'COLLISION_VEHICLE',
                                     'COLLISION_PEDESTRIAN', 'OUTSIDE_ROUTE_LANES_INFRACTION'):
        return
    snapshot = CarlaDataProvider.get_world().get_snapshot()
    frame = GameTime.get_frame() if change == 'updated' else event.get_frame()
    feedback_triggers.benchmark_event(event, change, frame,
                                      snapshot.timestamp.elapsed_seconds)


class FeedbackEventList(live_events.EventList):
    def append(self, event):
        super().append(event)
        emit_feedback_event(event, 'created')


def criterion_init_with_events(self, *args, **kwargs):
    original_criterion_init(self, *args, **kwargs)
    self.events = FeedbackEventList(self.name) if feedback_mode else live_events.EventList(self.name)


def set_dict_with_events(self, dictionary):
    original_set_dict(self, dictionary)
    criterion = getattr(self, '_live_event_criterion', None)
    if criterion is not None:
        live_events.write_event(self, criterion, 'updated')
        if feedback_mode:
            emit_feedback_event(self, 'updated')


Criterion.__init__ = criterion_init_with_events
TrafficEvent.set_dict = set_dict_with_events

collision_stop = SustainedCollisionStop(int(os.environ.get('SUSTAINED_COLLISION_FRAMES', '1')))
feedback_triggers = adapter_from_environment() if feedback_mode else None
if benchmark_trace is not None and feedback_triggers is None:
    raise RuntimeError('Determinism tracing requires feedback triggers to be enabled')
window_capture = None
rolling_preflight = None
window_config = (config_from_environment() if feedback_triggers is not None and
                 os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') == '1' else None)
original_collision_callback = CollisionTest._count_collisions
original_load_scenario = ScenarioManager.load_scenario
def collision_callback_with_stop(self, event):
    previous_count = len(self.events)
    original_collision_callback(self, event)
    accepted = any(e.get_type().name in ('COLLISION_STATIC', 'COLLISION_VEHICLE', 'COLLISION_PEDESTRIAN')
                   for e in self.events[previous_count:])
    collision_stop.observe(event.other_actor.id, event.frame, accepted)


def load_scenario_with_stop_reset(self, *args, **kwargs):
    global window_capture, rolling_preflight
    collision_stop.reset()
    result = original_load_scenario(self, *args, **kwargs)
    preflight_ref = None
    if preflight_enabled:
        from Bench2DriveZoo.feedback_pipeline.checkpoint_preflight import record_preflight
        backend_path = os.environ.get('CARLA_CHECKPOINT_CAPABILITY_PATH')
        if not backend_path and os.environ.get('CARLA_ROOT'):
            backend_path = os.path.join(os.environ['CARLA_ROOT'], 'checkpoint-workspace',
                                        'scripts', 'checkpoint_capability.py')
        preflight_ref = record_preflight(CarlaDataProvider.get_world(), backend_path=backend_path,
            output_dir=os.path.join(os.environ['SAVE_PATH'], 'checkpoint_preflight'),
            route_index=self.route_index, repetition=self.repetition_number,
            scenario=getattr(self.scenario, 'name', None))
        print('[feedback] checkpoint preflight: {} ({})'.format(
            preflight_ref['status'], preflight_ref['path']), flush=True)
    if feedback_triggers is not None:
        feedback_triggers.reset({'route_index': self.route_index,
                                 'repetition': self.repetition_number})
        if benchmark_trace is not None:
            world = CarlaDataProvider.get_world()
            settings = world.get_settings()
            if control_replay is not None:
                control_replay.validate_route(scenario=getattr(self.scenario, 'name', None),
                    route_index=self.route_index, repetition=self.repetition_number, map_name=world.get_map().name,
                    fixed_delta_seconds=settings.fixed_delta_seconds, synchronous_mode=settings.synchronous_mode,
                    substepping=settings.substepping, max_substep_delta_time=settings.max_substep_delta_time,
                    max_substeps=settings.max_substeps, deterministic_ragdolls=settings.deterministic_ragdolls,
                    process_seed=os.environ.get('FEEDBACK_RANDOM_SEED'),
                    python_hash_seed=os.environ.get('PYTHONHASHSEED'),
                    traffic_manager_seed=os.environ.get('TRAFFIC_MANAGER_SEED'),
                    sensor_noise_seed=os.environ.get('CARLA_SENSOR_NOISE_SEED'),
                    scenario_seed=getattr(CarlaDataProvider, '_random_seed', None))
            benchmark_trace.emit('run_settings', route_index=self.route_index, repetition=self.repetition_number,
                scenario=getattr(self.scenario, 'name', None), map=world.get_map().name,
                synchronous_mode=settings.synchronous_mode, fixed_delta_seconds=settings.fixed_delta_seconds,
                substepping=settings.substepping, max_substep_delta_time=settings.max_substep_delta_time,
                max_substeps=settings.max_substeps, deterministic_ragdolls=settings.deterministic_ragdolls,
                traffic_manager_seed=os.environ.get('TRAFFIC_MANAGER_SEED'),
                sensor_noise_seed=os.environ.get('CARLA_SENSOR_NOISE_SEED'),
                process_seed=os.environ.get('FEEDBACK_RANDOM_SEED'),
                python_hash_seed=os.environ.get('PYTHONHASHSEED'),
                scenario_seed=getattr(CarlaDataProvider, '_random_seed', None),
                scenario_scheduler='frame_handoff' if frame_scheduler_enabled else 'wall_clock',
                control_replay_source_sha256=(control_replay.sha256 if control_replay is not None else None),
                control_replay_source_first_frame=(control_replay.controls[0]['frame'] if control_replay is not None else None),
                control_replay_source_last_frame=(control_replay.controls[-1]['frame'] if control_replay is not None else None),
                provider_mutation_trace=provider_trace_enabled,
                spawn_recipe_trace=spawn_recipe_enabled,
                batch_rpc_trace=batch_rpc_enabled,
                provider_batch_fix=provider_fix_enabled,
                provider_batch_fix_source_hashes=(provider_batch_fix_hashes if provider_fix_enabled else None),
                background_destruction_trace=background_trace_enabled,
                parked_mutation_trace=parked_trace_enabled,
                background_rpc_trace=background_rpc_enabled,
                background_tm_trace=background_tm_enabled,
                background_speed_trace=background_speed_enabled,
                background_speed_source_sha256=(background_speed_trace.source_sha256 if background_speed_enabled else None),
                background_rpc_source_sha256=(background_rpc_trace.source_sha256 if background_rpc_enabled else None))
        if window_config is not None or benchmark_trace is not None:
            agent = self._agent_wrapper._agent
            if not hasattr(agent, 'pid_metadata') and agent.__class__.__name__ != 'VadAgent':
                raise RuntimeError('Feedback window recording currently supports VadAgent only')
            if window_config is not None:
                if rolling_enabled:
                    from Bench2DriveZoo.feedback_pipeline.rolling_checkpoint_preflight import RollingCheckpointPreflight
                    inventory = None
                    if scenario_inventory_enabled:
                        from Bench2DriveZoo.feedback_pipeline.scenario_tree_inventory import observe_scenario_tree
                        inventory = lambda: observe_scenario_tree(CarlaDataProvider.get_world(), self.scenario_tree,
                            include_node_state=node_state_enabled)
                    rolling_preflight = RollingCheckpointPreflight(CarlaDataProvider.get_world(), backend_path,
                        lambda event: window_capture.trigger(event),
                        interval_frames=int(os.environ.get('FEEDBACK_PREFLIGHT_INTERVAL_FRAMES', '20')),
                        lookback_seconds=float(os.environ.get('FEEDBACK_PREFLIGHT_LOOKBACK_SECONDS', '1.0')),
                        scenario_inventory=inventory)
                window_capture = CarlaWindowCapture(os.path.join(os.environ['SAVE_PATH'], 'feedback_data'),
                    agent, self.scenario, self.route_index, self.repetition_number,
                    CarlaDataProvider.get_world(), self.ego_vehicles[0], window_config, feedback_triggers.monitor,
                    scenario_seed=getattr(CarlaDataProvider, '_random_seed', None), checkpoint_preflight=preflight_ref,
                    align_preflight_anchor=align_preflight_anchor)
                if rolling_enabled:
                    feedback_triggers.on_trigger = rolling_preflight.trigger
                else:
                    feedback_triggers.on_trigger = window_capture.trigger
            original_run_step = agent.run_step
            coordinator = None
            tree_capture_done = False
            if window_capture is not None or benchmark_trace is not None:
                def capture_after_wrapper(input_data, previous, policy_command, submitted_command):
                    nonlocal tree_capture_done
                    if (control_replay is not None and control_replay_tree_frame and not tree_capture_done and
                            control_replay.controls[control_replay.index-1]['frame'] == int(control_replay_tree_frame)):
                        try:
                            from Bench2DriveZoo.feedback_pipeline.scenario_tree_inventory import observe_scenario_tree
                            world = CarlaDataProvider.get_world()
                            frame = world.get_snapshot().frame
                            inventory = observe_scenario_tree(world, self.scenario_tree, include_node_state=True)
                            inventory['matches_candidate_frame'] = (inventory.get('start_frame') == frame and inventory.get('end_frame') == frame)
                            benchmark_trace.emit('replay_scenario_tree', frame=frame,
                                source_frame=int(control_replay_tree_frame), inventory=inventory)
                            tree_capture_done = True
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='replay_scenario_tree', error=str(exc))
                    if benchmark_trace is not None:
                        try:
                            benchmark_trace.submitted_control(CarlaDataProvider.get_world(), policy_command, submitted_command)
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='submitted_control', error=str(exc))
                    if rolling_preflight is not None:
                        rolling_preflight.observe()
                    if window_capture is not None:
                        window_capture.capture(input_data, previous, policy_command, submitted_command)
                coordinator = PostWrapperCapture(capture_after_wrapper)
                self._agent_wrapper._feedback_post_wrapper_capture = coordinator

            def run_step_with_capture(input_data, timestamp):
                previous = [control_dict(control) for control in getattr(agent, 'prev_control_cache', [])]
                observation = None
                if benchmark_trace is not None:
                    try:
                        observation = benchmark_trace.observation_inputs(CarlaDataProvider.get_world(), input_data)
                    except Exception as exc:
                        benchmark_trace.emit('trace_error', operation='observation_inputs', error=str(exc))
                if control_replay is None:
                    result = original_run_step(input_data, timestamp)
                else:
                    import carla
                    target_frame = CarlaDataProvider.get_world().get_snapshot().frame
                    source_frame, result = control_replay.next(target_frame, carla.VehicleControl)
                    if replay_candidate_images is not None:
                        try:
                            replay_candidate_images.capture(source_frame, target_frame, input_data)
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='replay_candidate_images', error=str(exc))
                    benchmark_trace.emit('replayed_control', frame=target_frame, source_frame=source_frame,
                                         source_trace_sha256=control_replay.sha256)
                if benchmark_trace is not None and observation is not None:
                    try:
                        benchmark_trace.observation(observation, result)
                    except Exception as exc:
                        benchmark_trace.emit('trace_error', operation='observation', error=str(exc))
                if coordinator is not None:
                    coordinator.prepare(input_data, previous, control_dict(result))
                return result

            agent.run_step = run_step_with_capture
    return result


CollisionTest._count_collisions = collision_callback_with_stop
ScenarioManager.load_scenario = load_scenario_with_stop_reset

original_stop_scenario = ScenarioManager.stop_scenario


def stop_scenario_with_window_flush(self, *args, **kwargs):
    global window_capture, rolling_preflight, replay_candidate_images
    try:
        return original_stop_scenario(self, *args, **kwargs)
    finally:
        if replay_candidate_images is not None:
            try:
                replay_candidate_images.close()
            except Exception as exc:
                benchmark_trace.emit('trace_error', operation='replay_candidate_images_close', error=str(exc))
            replay_candidate_images = None
        if window_capture is not None:
            with feedback_triggers.lock:
                feedback_triggers.on_trigger = None
            if rolling_preflight is not None:
                summary = rolling_preflight.close()
                if scenario_inventory_enabled:
                    latest = rolling_preflight.latest_report_bytes()
                    if latest is not None:
                        path = os.path.join(os.environ['SAVE_PATH'], 'checkpoint_preflight',
                            'route-{}-rep-{}-latest-scenario-inventory.json'.format(
                                self.route_index, self.repetition_number))
                        try:
                            with open(path, 'xb') as stream:
                                stream.write(latest)
                            print('[feedback] latest scenario inventory: {}'.format(path), flush=True)
                        except OSError as exc:
                            print('[feedback] could not save latest scenario inventory: {}'.format(exc), flush=True)
                print('[feedback] rolling checkpoint preflight: {}'.format(
                    json.dumps(summary, sort_keys=True, allow_nan=False)), flush=True)
                rolling_preflight = None
            window_capture.close()
            window_capture = None


ScenarioManager.stop_scenario = stop_scenario_with_window_flush

def instrument(cls, method, label):
    original = getattr(cls, method)
    def timed(*args, **kwargs):
        with eval_telemetry.measure(label):
            return original(*args, **kwargs)
    setattr(cls, method, timed)


original_tick_scenario = ScenarioManager._tick_scenario


def tick_scenario_with_stop(self):
    with eval_telemetry.measure('simulation_step'):
        result = original_tick_scenario(self)
    if benchmark_trace is not None and self.ego_vehicles:
        try:
            benchmark_trace.frame(CarlaDataProvider.get_world(), self.ego_vehicles[0].id)
        except Exception as exc:
            benchmark_trace.emit('trace_error', operation='frame', error=str(exc))
    if control_replay is not None and control_replay.done:
        benchmark_trace.emit('replay_control_complete', frame=CarlaDataProvider.get_world().get_snapshot().frame,
                             source_frame=control_replay.controls[-1]['frame'], count=control_replay.index)
        self._running = False
    stop = collision_stop.take_stop()
    if stop is not None:
        live_events.write_stop(stop)
        self._running = False
    return result


ScenarioManager._tick_scenario = tick_scenario_with_stop

if benchmark_trace is not None:
    from leaderboard.scenarios.route_scenario import RouteScenario
    def trace_context():
        try:
            return benchmark_trace.context(CarlaDataProvider.get_world())
        except Exception as exc:
            benchmark_trace.emit('trace_error', operation='context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}
    def trace_route_method(name):
        original = getattr(RouteScenario, name)
        def traced(self, *args, **kwargs):
            before = trace_context()
            benchmark_trace.emit('scenario_worker_begin', method=name, **before)
            try:
                return original(self, *args, **kwargs)
            finally:
                after = trace_context()
                benchmark_trace.emit('scenario_worker_end', method=name, **after)
        setattr(RouteScenario, name, traced)
    trace_route_method('build_scenarios')
    trace_route_method('spawn_parked_vehicles')

    if batch_rpc_enabled:
        import carla
        from Bench2DriveZoo.feedback_pipeline.benchmark_batch_rpc_trace import BatchRpcTrace
        batch_rpc_trace = BatchRpcTrace(benchmark_trace, trace_context)
        batch_rpc_trace.install(carla)

    original_request_actor = CarlaDataProvider.request_new_actor
    def trace_request_actor(model, spawn_point, *args, **kwargs):
        start = trace_context()
        location = getattr(spawn_point, 'location', None)
        attempt = {'model': model, 'location': ([location.x, location.y, location.z] if location is not None else None),
                   'autopilot': kwargs.get('autopilot', args[1] if len(args) > 1 else False)}
        benchmark_trace.emit('spawn_attempt', **start, **attempt)
        actor = None
        failure = None
        try:
            actor = original_request_actor(model, spawn_point, *args, **kwargs)
            return actor
        except Exception as exc:
            failure = '{}: {}'.format(type(exc).__name__, exc)
            raise
        finally:
            end = trace_context()
            benchmark_trace.emit('spawn_result', **end, **attempt,
                                 actor_id=actor.id if actor is not None else None,
                                 actor_type=actor.type_id if actor is not None else None, error=failure)
    CarlaDataProvider.request_new_actor = staticmethod(trace_request_actor)

    if provider_trace_enabled:
        from Bench2DriveZoo.feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace
        provider_mutation_trace = ProviderMutationTrace(benchmark_trace, trace_context)
        if provider_fix_enabled:
            import carla
            from Bench2DriveZoo.feedback_pipeline.provider_batch_fix import install as install_provider_batch_fix
            from Bench2DriveZoo.feedback_pipeline.benchmark_provider_batch_fix_trace import ProviderBatchFixTrace
            provider_batch_fix_trace = ProviderBatchFixTrace(benchmark_trace, trace_context,
                                                            provider_mutation_trace.current_call_id)
            provider_batch_fix_hashes = install_provider_batch_fix(CarlaDataProvider, carla, provider_batch_fix_trace)
        provider_mutation_trace.install(CarlaDataProvider)
    if spawn_recipe_enabled:
        from Bench2DriveZoo.feedback_pipeline.benchmark_spawn_recipe_trace import SpawnRecipeTrace
        provider_call = provider_mutation_trace.current_call_id if provider_trace_enabled else lambda: None
        spawn_recipe_trace = SpawnRecipeTrace(benchmark_trace, trace_context, provider_call)
        spawn_recipe_trace.install(CarlaDataProvider, original_request_actor)
    if parked_trace_enabled:
        from Bench2DriveZoo.feedback_pipeline.benchmark_parked_trace import ParkedVehicleTrace
        parked_vehicle_trace = ParkedVehicleTrace(benchmark_trace, trace_context)
        parked_vehicle_trace.install(RouteScenario)
    if background_trace_enabled:
        from srunner.scenarios.background_activity import BackgroundBehavior
        from Bench2DriveZoo.feedback_pipeline.benchmark_background_trace import BackgroundDestructionTrace
        background_destruction_trace = BackgroundDestructionTrace(benchmark_trace, trace_context)
        background_destruction_trace.install(BackgroundBehavior)
    if background_rpc_enabled:
        from srunner.scenarios.background_activity import BackgroundBehavior
        from Bench2DriveZoo.feedback_pipeline.benchmark_background_rpc_trace import BackgroundRpcTrace
        background_rpc_trace = BackgroundRpcTrace(benchmark_trace, trace_context)
        background_rpc_trace.install(BackgroundBehavior)
    if background_tm_enabled:
        from srunner.scenarios.background_activity import BackgroundBehavior
        from Bench2DriveZoo.feedback_pipeline.benchmark_background_tm_trace import BackgroundTrafficManagerTrace
        background_tm_trace = BackgroundTrafficManagerTrace(benchmark_trace, trace_context)
        background_tm_trace.install(BackgroundBehavior)
    if background_speed_enabled:
        from srunner.scenarios.background_activity import BackgroundBehavior
        from Bench2DriveZoo.feedback_pipeline.benchmark_background_speed_trace import BackgroundSpeedTrace
        background_speed_trace = BackgroundSpeedTrace(benchmark_trace, trace_context)
        background_speed_trace.install(BackgroundBehavior)

if feedback_mode:
    original_agent_wrapper_call = AgentWrapper.__call__
    def agent_wrapper_call_with_capture(self):
        coordinator = getattr(self, '_feedback_post_wrapper_capture', None)
        if coordinator is None:
            return original_agent_wrapper_call(self)
        return coordinator.call(lambda: original_agent_wrapper_call(self))
    AgentWrapper.__call__ = agent_wrapper_call_with_capture

instrument(AgentWrapper, '__call__', 'agent_total')
instrument(SensorInterface, 'get_data', 'sensor_wait')

if frame_scheduler_enabled:
    from Bench2DriveZoo.feedback_pipeline.frame_scenario_worker import install_frame_scenario_worker
    install_frame_scenario_worker(ScenarioManager, trace_context, benchmark_trace.emit, interval_frames=1)

stop_monitor = eval_telemetry.start_monitor(
    os.path.join(os.environ['SAVE_PATH'], 'telemetry.jsonl'))

original_update = RouteCompletionTest.update
original_terminate = RouteCompletionTest.terminate


def report_progress(criterion):
    print("[route progress] {:.2f}% complete".format(criterion.actual_value), flush=True)


def update_with_progress(criterion):
    result = original_update(criterion)
    now = time.monotonic()
    if now - getattr(criterion, "_progress_log_time", float("-inf")) >= 30:
        report_progress(criterion)
        criterion._progress_log_time = now
    return result


def terminate_with_progress(criterion, new_status):
    result = original_terminate(criterion, new_status)
    report_progress(criterion)
    return result


RouteCompletionTest.update = update_with_progress
RouteCompletionTest.terminate = terminate_with_progress

evaluator = sys.argv[1]
sys.argv = sys.argv[1:]
try:
    runpy.run_path(evaluator, run_name="__main__")
finally:
    if benchmark_trace is not None:
        benchmark_trace.close()
    if stop_monitor:
        stop_monitor.set()

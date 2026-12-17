"""Shared evaluator instrumentation for standard and feedback entry points."""

import contextlib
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
from leaderboard.autoagents.autonomous_agent import AutonomousAgent
from leaderboard.envs.sensor_interface import SensorInterface
from srunner.scenariomanager.scenarioatomics.atomic_criteria import CollisionTest, Criterion, InRouteTest, RouteCompletionTest
from srunner.scenariomanager.traffic_events import TrafficEvent

feedback_mode = len(sys.argv) > 1 and sys.argv[1] == '--feedback-pipeline'
if feedback_mode:
    del sys.argv[1]
    from Bench2DriveZoo.feedback_pipeline.carla_triggers import adapter_from_environment
    from Bench2DriveZoo.feedback_pipeline.carla_windows import CarlaWindowCapture, config_from_environment, control_dict
    from Bench2DriveZoo.feedback_pipeline.post_wrapper_capture import PostWrapperCapture
    from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
    from srunner.scenariomanager.timer import GameTime

diagnostic_disable_hybrid = os.environ.get('FEEDBACK_DIAGNOSTIC_DISABLE_HYBRID_PHYSICS', '0') if feedback_mode else '0'
if diagnostic_disable_hybrid not in ('0', '1'):
    raise RuntimeError('FEEDBACK_DIAGNOSTIC_DISABLE_HYBRID_PHYSICS must be 0 or 1')

sensor_header_option = os.environ.get('FEEDBACK_CAPTURE_SENSOR_HEADERS', '0') if feedback_mode else '0'
if sensor_header_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_CAPTURE_SENSOR_HEADERS must be 0 or 1')
sensor_header_observer = None
if sensor_header_option == '1':
    if os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') != '1':
        raise RuntimeError('Sensor header observation requires event-window capture')
    from leaderboard.envs.sensor_interface import CallBack
    from Bench2DriveZoo.feedback_pipeline.sensor_header_observation import SensorHeaderObserver, install_sensor_header_observer
    sensor_header_observer = SensorHeaderObserver()
    install_sensor_header_observer(CallBack, sensor_header_observer)

stop_after_window_option = os.environ.get('FEEDBACK_STOP_AFTER_COMPLETE_WINDOW', '0') if feedback_mode else '0'
if stop_after_window_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_STOP_AFTER_COMPLETE_WINDOW must be 0 or 1')
if stop_after_window_option == '1' and (os.environ.get('FEEDBACK_TRIGGERS', '0') != '1' or
                                        os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') != '1' or
                                        os.environ.get('SUSTAINED_COLLISION_FRAMES', '1') != '0'):
    raise RuntimeError('Stopping after a complete window requires triggers, window capture and disabled collision stop')

trace_enabled = feedback_mode and os.environ.get('FEEDBACK_DETERMINISM_TRACE', '0') == '1'
sensor_lifecycle_option = os.environ.get('FEEDBACK_SENSOR_LIFECYCLE_TRACE', '0') if feedback_mode else '0'
if sensor_lifecycle_option not in ('0', '1') or (sensor_lifecycle_option == '1' and not trace_enabled):
    raise RuntimeError('Sensor lifecycle observation requires determinism tracing and a 0 or 1 setting')
actor_mutation_option = os.environ.get('FEEDBACK_ACTOR_MUTATION_TRACE', '0') if feedback_mode else '0'
if actor_mutation_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_ACTOR_MUTATION_TRACE must be 0 or 1')
if actor_mutation_option == '1' and not trace_enabled:
    raise RuntimeError('Actor mutation observation requires determinism tracing')
walker_control_option = os.environ.get('FEEDBACK_WALKER_CONTROL_TRACE', '0') if feedback_mode else '0'
if walker_control_option not in ('0', '1') or (walker_control_option == '1' and not trace_enabled):
    raise RuntimeError('Walker control observation requires determinism tracing and a 0 or 1 setting')
target_velocity_option = os.environ.get('FEEDBACK_TARGET_VELOCITY_TRACE', '0') if feedback_mode else '0'
if target_velocity_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_TARGET_VELOCITY_TRACE must be 0 or 1')
if target_velocity_option == '1' and not trace_enabled:
    raise RuntimeError('Target velocity observation requires determinism tracing')
background_controls_option = os.environ.get('FEEDBACK_TRACE_BACKGROUND_CONTROLS', '0') if feedback_mode else '0'
if background_controls_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_TRACE_BACKGROUND_CONTROLS must be 0 or 1')
if background_controls_option == '1' and not trace_enabled:
    raise RuntimeError('Background control observation requires determinism tracing')
worker_guard_option = os.environ.get('FEEDBACK_SCENARIO_OBSERVATION_GUARD', '0') if feedback_mode else '0'
if worker_guard_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_SCENARIO_OBSERVATION_GUARD must be 0 or 1')
if worker_guard_option == '1' and not trace_enabled:
    raise RuntimeError('Scenario observation guard requires determinism tracing')
scenario_observation_guard = None
if worker_guard_option == '1':
    from Bench2DriveZoo.feedback_pipeline.scenario_worker_observation_guard import ScenarioWorkerObservationGuard
    scenario_observation_guard = ScenarioWorkerObservationGuard()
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
diagnostic_vehicle_build_id = os.environ.get('FEEDBACK_DIAGNOSTIC_VEHICLE_BUILD_ID', '') if feedback_mode else ''
diagnostic_origin_rpc = os.environ.get('FEEDBACK_DIAGNOSTIC_ORIGIN_RPC', '') if feedback_mode else ''
diagnostic_lights_build_id = os.environ.get('FEEDBACK_DIAGNOSTIC_LIGHTS_BUILD_ID', '') if feedback_mode else ''
diagnostic_lights_rpc = os.environ.get('FEEDBACK_DIAGNOSTIC_LIGHTS_RPC', '') if feedback_mode else ''
diagnostic_pdm_context_option = os.environ.get('FEEDBACK_CAPTURE_PDM_CONTEXT', '0') if feedback_mode else '0'
if diagnostic_pdm_context_option not in ('0', '1') or (diagnostic_pdm_context_option == '1' and not rolling_enabled):
    raise RuntimeError('PDM context observation requires FEEDBACK_CAPTURE_PDM_CONTEXT=1 and rolling preflight')
if diagnostic_vehicle_build_id:
    import re
    if not rolling_enabled or re.fullmatch(r'[0-9a-f]{64}', diagnostic_vehicle_build_id) is None:
        raise RuntimeError('Diagnostic vehicle checkpoints require rolling preflight and a 64-digit build ID')
if diagnostic_origin_rpc and (not diagnostic_vehicle_build_id or not os.path.isfile(diagnostic_origin_rpc) or
                              not os.access(diagnostic_origin_rpc, os.X_OK)):
    raise RuntimeError('Diagnostic origin RPC requires vehicle capture and an executable helper')
if diagnostic_lights_build_id or diagnostic_lights_rpc:
    import re
    if (not rolling_enabled or re.fullmatch(r'[0-9a-f]{64}', diagnostic_lights_build_id) is None or
            not os.path.isfile(diagnostic_lights_rpc) or not os.access(diagnostic_lights_rpc, os.X_OK)):
        raise RuntimeError('Diagnostic traffic lights require rolling preflight, a build ID and an executable helper')
retain_preflight_candidates_option = os.environ.get('FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES', '0') if feedback_mode else '0'
if retain_preflight_candidates_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES must be 0 or 1')
if retain_preflight_candidates_option == '1' and not rolling_enabled:
    raise RuntimeError('Retaining preflight candidates requires rolling preflight')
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
replay_tree_through = os.environ.get('FEEDBACK_REPLAY_TREE_THROUGH_FRAME', '') if feedback_mode else ''
replay_tree_stride = os.environ.get('FEEDBACK_REPLAY_TREE_STRIDE', '10') if feedback_mode else '10'
if replay_tree_through:
    if (not control_replay_tree_frame or not control_replay_until or not replay_tree_through.isdecimal()
            or not replay_tree_stride.isdecimal() or int(replay_tree_stride) < 1
            or int(replay_tree_through) < int(control_replay_tree_frame)
            or int(replay_tree_through) > int(control_replay_until)
            or (int(replay_tree_through) - int(control_replay_tree_frame)) // int(replay_tree_stride) >= 1000):
        raise RuntimeError('Replay tree series requires a bounded replay, start, end and positive stride')
replay_street_lights = os.environ.get('FEEDBACK_REPLAY_STREET_LIGHTS', '0') if feedback_mode else '0'
if replay_street_lights not in ('0', '1') or (replay_street_lights == '1' and not control_replay_tree_frame):
    raise RuntimeError('Street-light observation requires a replay tree frame')
control_replay_camera_frame = os.environ.get('FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME', '') if feedback_mode else ''
if control_replay_camera_frame and (not control_replay_path or not control_replay_camera_frame.isdecimal()):
    raise RuntimeError('Replay camera frame requires a source trace and a non-negative integer')
control_replay = None
replay_candidate_images = None
diagnostic_pdm_frame = os.environ.get('FEEDBACK_DIAGNOSTIC_PDM_FRAME', '') if feedback_mode else ''
diagnostic_pdm_python = os.environ.get('FEEDBACK_DIAGNOSTIC_PDM_PYTHON', '') if feedback_mode else ''
diagnostic_reanchor = os.environ.get('FEEDBACK_DIAGNOSTIC_PDM_REANCHOR', '0') if feedback_mode else '0'
if diagnostic_reanchor not in ('0', '1') or (diagnostic_reanchor == '1' and not diagnostic_pdm_frame):
    raise RuntimeError('PDM reanchoring requires an enabled diagnostic')
diagnostic_pdm_worker = None
diagnostic_pdm_initialized = False
diagnostic_pdm_video = None
diagnostic_multicamera = None
# PDM keeps driving this many frames after the recorded controls end. These
# frames have their own record kinds and image folder, so checks of the first
# three seconds are unaffected.
pdm_extension_option = os.environ.get('FEEDBACK_DIAGNOSTIC_PDM_EXTENSION_FRAMES', '0') if feedback_mode else '0'
if not pdm_extension_option.isdecimal() or (pdm_extension_option != '0' and
        (not diagnostic_pdm_frame or not control_replay_until)):
    raise RuntimeError('PDM extension requires PDM diagnostic and an explicit replay end')
pdm_extension_frames, pdm_extension_index = int(pdm_extension_option), 0
pdm_extension_capture = None
# The extension is then a limit: the run ends once PDM resolved the situation.
until_resolved_option = os.environ.get('FEEDBACK_DIAGNOSTIC_PDM_UNTIL_RESOLVED', '0') if feedback_mode else '0'
if until_resolved_option not in ('0', '1') or (until_resolved_option == '1' and not pdm_extension_frames):
    raise RuntimeError('Driving until resolved requires a PDM extension as its limit')
pdm_resolution = None
multicamera_option = os.environ.get('FEEDBACK_DIAGNOSTIC_MULTICAMERA', '0') if feedback_mode else '0'
if multicamera_option not in ('0', '1') or (multicamera_option == '1' and
        (not diagnostic_pdm_frame or not control_replay_until)):
    raise RuntimeError('Diagnostic multicamera capture requires PDM diagnostic and an explicit replay end')
physical_option = os.environ.get('FEEDBACK_DIAGNOSTIC_PHYSICAL', '0') if feedback_mode else '0'
if physical_option not in ('0', '1') or (physical_option == '1' and
        (not diagnostic_pdm_frame or not control_replay_until)):
    raise RuntimeError('Diagnostic physical observation requires PDM diagnostic and an explicit replay end')
lidar_option = os.environ.get('FEEDBACK_LIDAR_CAPTURE', '0') if feedback_mode else '0'
if lidar_option not in ('0', '1'):
    raise RuntimeError('FEEDBACK_LIDAR_CAPTURE must be 0 or 1')
if diagnostic_pdm_frame and (not control_replay_path or not diagnostic_pdm_frame.isdecimal() or
                             not diagnostic_pdm_python or not os.path.isfile(diagnostic_pdm_python)):
    raise RuntimeError('PDM diagnostic requires a source replay, frame and worker Python')
if control_replay_path:
    from Bench2DriveZoo.feedback_pipeline.benchmark_control_replay import BenchmarkControlReplay
    control_replay = BenchmarkControlReplay(control_replay_path,
        until_frame=int(control_replay_until) if control_replay_until else None)
    if control_replay.settings.get('diagnostic_tm_hybrid_disabled', False) is not (diagnostic_disable_hybrid == '1'):
        raise RuntimeError('source and replay Traffic Manager hybrid settings differ')
    if diagnostic_pdm_frame and int(diagnostic_pdm_frame) not in {row['frame'] for row in control_replay.controls}:
        raise RuntimeError('PDM diagnostic frame is outside the selected source stream')
    if multicamera_option == '1':
        from Bench2DriveZoo.feedback_pipeline.diagnostic_multicamera_capture import (
            DiagnosticMulticameraCapture, diagnostic_capture_start)
        from Bench2DriveZoo.feedback_pipeline.saved_images import jpeg_requested
        first = diagnostic_capture_start(control_replay.controls[0]['frame'], int(diagnostic_pdm_frame),
                                         lidar_option == '1')
        diagnostic_multicamera = DiagnosticMulticameraCapture(
            os.path.join(os.environ['SAVE_PATH'], 'diagnostic_multicamera'), first,
            control_replay.controls[-1]['frame'], int(diagnostic_pdm_frame), include_lidar=lidar_option == '1',
            jpeg=jpeg_requested())
        if pdm_extension_frames:
            first = control_replay.controls[-1]['frame'] + 1
            pdm_extension_capture = DiagnosticMulticameraCapture(
                os.path.join(os.environ['SAVE_PATH'], 'pdm_extension'), first, first + pdm_extension_frames - 1, first,
                jpeg=jpeg_requested())
    if control_replay_tree_frame and int(control_replay_tree_frame) not in {row['frame'] for row in control_replay.controls}:
        raise RuntimeError('Replay tree frame is outside the selected source stream')
    if control_replay_camera_frame:
        from Bench2DriveZoo.feedback_pipeline.replay_candidate_images import ReplayCandidateImages
        capture_frame = int(control_replay_camera_frame)
        if capture_frame not in {row['frame'] for row in control_replay.controls}:
            raise RuntimeError('Replay camera frame is outside the selected source stream')
        replay_candidate_images = ReplayCandidateImages(os.path.join(os.environ['SAVE_PATH'], 'replay_candidate_images'), capture_frame)
benchmark_trace = None
stop_sensor_lifecycle = None
if trace_enabled:
    from Bench2DriveZoo.feedback_pipeline.benchmark_trace import BenchmarkTrace
    benchmark_trace = BenchmarkTrace(os.path.join(os.environ['SAVE_PATH'], 'determinism_trace.jsonl'),
                                     background_vehicle_controls=(background_controls_option == '1'))
    if sensor_lifecycle_option == '1':
        from leaderboard.envs.sensor_interface import CallBack
        from Bench2DriveZoo.feedback_pipeline.sensor_lifecycle_trace import install_navigation_sensor_lifecycle
        stop_sensor_lifecycle = install_navigation_sensor_lifecycle(CallBack, benchmark_trace,
            lambda: benchmark_trace.context(CarlaDataProvider.get_world()))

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
    elif lidar_option == '1' and type_ == 'sensor.lidar.ray_cast' and id_ == 'LIDAR_TOP':
        from Bench2DriveZoo.feedback_pipeline.lidar_capture import collector_lidar_attributes
        attributes = collector_lidar_attributes(attributes)
    return type_, id_, transform, attributes


AgentWrapper._preprocess_sensor_spec = preprocess_sensor_spec_with_noise_seed

if diagnostic_pdm_frame or diagnostic_origin_rpc:
    original_agent_init = AutonomousAgent.__init__
    def agent_init_with_endpoint(self, carla_host, carla_port, debug=False):
        self._feedback_carla_host, self._feedback_carla_port = carla_host, carla_port
        return original_agent_init(self, carla_host, carla_port, debug)
    AutonomousAgent.__init__ = agent_init_with_endpoint

if lidar_option == '1':
    original_setup_sensors = AgentWrapper.setup_sensors
    def setup_sensors_with_lidar(self, vehicle):
        from Bench2DriveZoo.feedback_pipeline.lidar_capture import collector_lidar_spec
        original_sensors = self._agent.sensors
        def sensors_with_lidar():
            sensors = list(original_sensors())
            if any(item.get('id') == 'LIDAR_TOP' for item in sensors):
                raise ValueError('agent already defines LIDAR_TOP')
            return sensors + [collector_lidar_spec()]
        self._agent.sensors = sensors_with_lidar
        return original_setup_sensors(self, vehicle)
    AgentWrapper.setup_sensors = setup_sensors_with_lidar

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
window_stop = None
if stop_after_window_option == '1':
    from Bench2DriveZoo.feedback_pipeline.event_window_stop import StopAfterCompleteWindow
    window_stop = StopAfterCompleteWindow(feedback_triggers.monitor if feedback_triggers else None)
if benchmark_trace is not None and feedback_triggers is None:
    raise RuntimeError('Determinism tracing requires feedback triggers to be enabled')
window_capture = None
rolling_preflight = None
window_config = (config_from_environment() if feedback_triggers is not None and
                 os.environ.get('FEEDBACK_CAPTURE_WINDOWS', '1') == '1' else None)
pdm_takeover_refused = False


@contextlib.contextmanager
def report_refused_takeover(frame, source_frame):
    """Record why PDM could not start, then let the route end."""
    global pdm_takeover_refused
    from Bench2DriveZoo.feedback_pipeline.pdm_worker_client import PdmTakeoverRefused
    try:
        yield
    except PdmTakeoverRefused as exc:
        pdm_takeover_refused = True
        benchmark_trace.emit('pdm_takeover_refused', frame=frame, source_frame=source_frame, code=exc.code, detail=exc.detail)
        raise


original_collision_callback = CollisionTest._count_collisions
original_load_scenario = ScenarioManager.load_scenario
def collision_callback_with_stop(self, event):
    previous_count = len(self.events)
    original_collision_callback(self, event)
    accepted = any(e.get_type().name in ('COLLISION_STATIC', 'COLLISION_VEHICLE', 'COLLISION_PEDESTRIAN')
                   for e in self.events[previous_count:])
    collision_stop.observe(event.other_actor.id, event.frame, accepted)


def load_scenario_with_stop_reset(self, *args, **kwargs):
    global window_capture, rolling_preflight, diagnostic_pdm_worker, diagnostic_pdm_initialized
    collision_stop.reset()
    if route_end_hold is not None:
        route_end_hold.reset()
    if diagnostic_disable_hybrid == '1':
        tm = CarlaDataProvider.get_client().get_trafficmanager(CarlaDataProvider.get_traffic_manager_port())
        tm.set_hybrid_physics_mode(False)
        print('[feedback] diagnostic: Traffic Manager hybrid physics disabled', flush=True)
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
                diagnostic_tm_hybrid_disabled=(diagnostic_disable_hybrid == '1'),
                sensor_noise_seed=os.environ.get('CARLA_SENSOR_NOISE_SEED'),
                process_seed=os.environ.get('FEEDBACK_RANDOM_SEED'),
                python_hash_seed=os.environ.get('PYTHONHASHSEED'),
                scenario_seed=getattr(CarlaDataProvider, '_random_seed', None),
                scenario_scheduler='frame_handoff' if frame_scheduler_enabled else 'wall_clock',
                scenario_observation_guard=(scenario_observation_guard is not None),
                background_vehicle_control_observation=(background_controls_option == '1'),
                background_vehicle_speed_limit_observation=(background_controls_option == '1'),
                target_velocity_trace=(target_velocity_option == '1'),
                actor_mutation_trace=(actor_mutation_option == '1'),
                actor_mutation_methods=(list(actor_mutation_trace.METHODS) if actor_mutation_option == '1' else []),
                walker_control_trace=(walker_control_option == '1'),
                sensor_lifecycle_trace=(sensor_lifecycle_option == '1'),
                stop_after_complete_window=(stop_after_window_option == '1'),
                diagnostic_lidar=(lidar_option == '1'),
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
            try:
                benchmark_trace.dense_route(self.scenario.gps_route, self.scenario.route)
            except Exception as exc:
                benchmark_trace.emit('trace_error', operation='dense_route', error=str(exc))
            if diagnostic_pdm_frame:
                from Bench2DriveZoo.feedback_pipeline.pdm_worker_client import PdmWorkerClient, diagnostic_worker_ports
                worker_path = os.path.join(os.path.dirname(__file__), 'pdm_reactive_worker.py')
                actual_port, actual_tm_port = diagnostic_worker_ports(self._agent_wrapper._agent,
                                                                      CarlaDataProvider.get_traffic_manager_port())
                diagnostic_pdm_worker = PdmWorkerClient(diagnostic_pdm_python, worker_path,
                    port=actual_port, tm_port=actual_tm_port,
                    episode_id=world.id, log_path=os.path.join(os.environ['SAVE_PATH'], 'diagnostic_pdm_worker.log'))
                diagnostic_pdm_initialized = False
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
                        walker_inventory_saved = [False]
                        def inventory():
                            observe = lambda: observe_scenario_tree(CarlaDataProvider.get_world(), self.scenario_tree,
                                                                     include_node_state=node_state_enabled)
                            result = (scenario_observation_guard.observe(observe) if scenario_observation_guard else observe())
                            if os.environ.get('FEEDBACK_SAVE_RUNNING_WALKER_INVENTORY', '0') == '1' and not walker_inventory_saved[0]:
                                nodes = [n for n in result.get('nodes', []) if n.get('type') ==
                                    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.KeepVelocity' and
                                    n.get('status') == 'RUNNING' and n.get('state_observation', {}).get('status') == 'partial']
                                if nodes and result.get('same_frame') and result.get('scenario_game_time', {}).get('status') == 'observed':
                                    path = os.path.join(os.environ['SAVE_PATH'], 'checkpoint_preflight',
                                        'route-{}-rep-{}-running-walker-inventory.json'.format(self.route_index, self.repetition_number))
                                    os.makedirs(os.path.dirname(path), exist_ok=True)
                                    with open(path, 'x') as stream:
                                        json.dump(result, stream, sort_keys=True, allow_nan=False)
                                    walker_inventory_saved[0] = True
                            return result
                    vehicle_sampler = None
                    vehicle_sample_sink = None
                    lights_sampler = None
                    pdm_context_sampler = None
                    if diagnostic_pdm_context_option == '1':
                        from Bench2DriveZoo.feedback_pipeline.benchmark_pdm_context import inspect_crossing_context
                        from srunner.scenarios import object_crash_vehicle
                        garage_root = os.environ.get('CARLA_GARAGE_ROOT',
                            '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage')
                        def pdm_context_sampler():
                            observe = lambda: inspect_crossing_context(self.scenario, object_crash_vehicle.__file__,
                                os.path.join(garage_root, 'scenario_runner_autopilot/srunner/scenarios/object_crash_vehicle.py'),
                                os.path.join(garage_root, 'team_code/autopilot.py'))
                            return scenario_observation_guard.observe(observe) if scenario_observation_guard else observe()
                    if diagnostic_lights_build_id:
                        from Bench2DriveZoo.feedback_pipeline.diagnostic_traffic_lights_checkpoint import capture_traffic_lights_sample
                        from Bench2DriveZoo.feedback_pipeline.pdm_worker_client import diagnostic_worker_ports
                        lights_port, _ = diagnostic_worker_ports(agent, CarlaDataProvider.get_traffic_manager_port())
                        def lights_sampler():
                            sample = capture_traffic_lights_sample(CarlaDataProvider.get_world(),
                                diagnostic_lights_build_id, lights_port, diagnostic_lights_rpc)
                            sample['rpc_endpoint'] = {'host': '127.0.0.1', 'port': lights_port}
                            return sample
                    if diagnostic_vehicle_build_id:
                        from Bench2DriveZoo.feedback_pipeline.diagnostic_vehicle_checkpoint import capture_vehicle_sample, make_origin_probe
                        origin_probe = None
                        origin_endpoint = None
                        if diagnostic_origin_rpc:
                            origin_endpoint, origin_probe = make_origin_probe(
                                agent, CarlaDataProvider.get_traffic_manager_port(), diagnostic_origin_rpc)
                        def vehicle_sampler():
                            sample = capture_vehicle_sample(CarlaDataProvider.get_world(), diagnostic_vehicle_build_id,
                                                            origin_probe=origin_probe, allow_partial=True)
                            if origin_probe is not None:
                                sample['origin_rpc_endpoint'] = origin_endpoint
                            return sample
                        if os.environ.get('FEEDBACK_SAVE_RUNNING_WALKER_INVENTORY', '0') == '1':
                            saved_vehicle_sample = {'first': False, 'complete': False}
                            def vehicle_sample_sink(envelope, raw):
                                observed = envelope.get('scenario_tree_inventory', {})
                                sample = envelope.get('diagnostic_vehicle_checkpoints')
                                if (not observed.get('matches_candidate_frame') or not isinstance(sample, dict) or
                                        (saved_vehicle_sample['first'] and
                                         (saved_vehicle_sample['complete'] or sample.get('complete') is not True))):
                                    return
                                running = [n for n in observed.get('nodes', []) if n.get('type') ==
                                    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.KeepVelocity' and
                                    n.get('status') == 'RUNNING' and n.get('state_observation', {}).get('status') == 'partial']
                                if not running:
                                    return
                                labels = []
                                if not saved_vehicle_sample['first']:
                                    labels.append(('first', 'running-walker-vehicle-sample'))
                                if sample.get('complete') is True and not saved_vehicle_sample['complete']:
                                    labels.append(('complete', 'running-walker-vehicle-complete-sample'))
                                for key, label in labels:
                                    path = os.path.join(os.environ['SAVE_PATH'], 'checkpoint_preflight',
                                        'route-{}-rep-{}-{}.json'.format(self.route_index, self.repetition_number, label))
                                    os.makedirs(os.path.dirname(path), exist_ok=True)
                                    with open(path, 'xb') as stream:
                                        stream.write(raw)
                                    saved_vehicle_sample[key] = True
                    rolling_preflight = RollingCheckpointPreflight(CarlaDataProvider.get_world(), backend_path,
                        lambda event: window_capture.trigger(event),
                        interval_frames=int(os.environ.get('FEEDBACK_PREFLIGHT_INTERVAL_FRAMES', '20')),
                        lookback_seconds=float(os.environ.get('FEEDBACK_PREFLIGHT_LOOKBACK_SECONDS', '1.0')),
                        scenario_inventory=inventory, retain_candidates=(retain_preflight_candidates_option == '1'),
                        diagnostic_vehicle_sample=vehicle_sampler, diagnostic_sample_sink=vehicle_sample_sink,
                        diagnostic_traffic_lights_sample=lights_sampler,
                        diagnostic_pdm_context=pdm_context_sampler,
                        diagnostic_retry_frames=(int(os.environ.get('FEEDBACK_DIAGNOSTIC_VEHICLE_RETRY_FRAMES', '3'))
                                                 if vehicle_sampler is not None else 0))
                if sensor_header_observer is not None:
                    agent._feedback_sensor_header_observer = sensor_header_observer
                window_capture = CarlaWindowCapture(os.path.join(os.environ['SAVE_PATH'], 'feedback_data'),
                    agent, self.scenario, self.route_index, self.repetition_number,
                    CarlaDataProvider.get_world(), self.ego_vehicles[0], window_config, feedback_triggers.monitor,
                    scenario_seed=getattr(CarlaDataProvider, '_random_seed', None), checkpoint_preflight=preflight_ref,
                    align_preflight_anchor=align_preflight_anchor)
                if benchmark_trace is not None:
                    from Bench2DriveZoo.feedback_pipeline.benchmark_event_source_bundle import emit_collection_run_binding
                    emit_collection_run_binding(benchmark_trace, window_capture, self.route_index, self.repetition_number)
                if rolling_enabled:
                    feedback_triggers.on_trigger = rolling_preflight.trigger
                else:
                    feedback_triggers.on_trigger = window_capture.trigger
            original_run_step = agent.run_step
            coordinator = None
            tree_capture_done = False
            physical_map = CarlaDataProvider.get_world().get_map() if physical_option == '1' else None
            if window_capture is not None or benchmark_trace is not None:
                def capture_extension(input_data, policy_command, submitted_command):
                    world = CarlaDataProvider.get_world()
                    source_frame = control_replay.controls[-1]['frame'] + pdm_extension_index
                    if physical_map is not None:
                        from Bench2DriveZoo.feedback_pipeline.diagnostic_physical_observation import observe_physical
                        benchmark_trace.emit('pdm_extension_physical_observation', source_frame=source_frame,
                                             **observe_physical(world, physical_map, self.ego_vehicles[0].id))
                    benchmark_trace.submitted_control(world, policy_command, submitted_command)
                    if pdm_extension_capture is not None:
                        snapshot = world.get_snapshot()
                        pdm_extension_capture.capture(source_frame, snapshot.frame, snapshot.timestamp.elapsed_seconds,
                                                      input_data, control_dict(submitted_command), None)

                def capture_after_wrapper(input_data, previous, policy_command, submitted_command):
                    nonlocal tree_capture_done
                    if pdm_extension_index:
                        capture_extension(input_data, policy_command, submitted_command)
                        return
                    if control_replay is not None and replay_tree_through:
                        source_frame = control_replay.controls[control_replay.index-1]['frame']
                        start = int(control_replay_tree_frame)
                        if start <= source_frame <= int(replay_tree_through) and (source_frame-start) % int(replay_tree_stride) == 0:
                            try:
                                from Bench2DriveZoo.feedback_pipeline.scenario_tree_inventory import observe_scenario_tree
                                world = CarlaDataProvider.get_world()
                                frame = world.get_snapshot().frame
                                observe = lambda: observe_scenario_tree(world, self.scenario_tree, include_node_state=True)
                                inventory = (scenario_observation_guard.observe(observe) if scenario_observation_guard else observe())
                                inventory['matches_candidate_frame'] = (inventory.get('start_frame') == frame and inventory.get('end_frame') == frame)
                                benchmark_trace.emit('replay_scenario_series', frame=frame,
                                    source_frame=source_frame, inventory=inventory)
                            except Exception as exc:
                                benchmark_trace.emit('trace_error', operation='replay_scenario_series', error=str(exc))
                    if physical_map is not None:
                        source_frame = control_replay.controls[control_replay.index-1]['frame']
                        if source_frame >= int(diagnostic_pdm_frame) - 20:
                            from Bench2DriveZoo.feedback_pipeline.diagnostic_physical_observation import observe_physical
                            observed = observe_physical(CarlaDataProvider.get_world(), physical_map, self.ego_vehicles[0].id)
                            benchmark_trace.emit('diagnostic_physical_observation', source_frame=source_frame,
                                                 **observed)
                    if (control_replay is not None and control_replay_tree_frame and not tree_capture_done and
                            control_replay.controls[control_replay.index-1]['frame'] == int(control_replay_tree_frame)):
                        try:
                            from Bench2DriveZoo.feedback_pipeline.scenario_tree_inventory import observe_scenario_tree
                            world = CarlaDataProvider.get_world()
                            frame = world.get_snapshot().frame
                            observe = lambda: observe_scenario_tree(world, self.scenario_tree, include_node_state=True)
                            inventory = (scenario_observation_guard.observe(observe) if scenario_observation_guard else observe())
                            inventory['matches_candidate_frame'] = (inventory.get('start_frame') == frame and inventory.get('end_frame') == frame)
                            benchmark_trace.emit('replay_scenario_tree', frame=frame,
                                source_frame=int(control_replay_tree_frame), inventory=inventory)
                            if replay_street_lights == '1':
                                from Bench2DriveZoo.feedback_pipeline.street_light_observation import observe_street_lights
                                street_lights = observe_street_lights(world, self.ego_vehicles[0])
                                benchmark_trace.emit('replay_street_lights', frame=frame,
                                    source_frame=int(control_replay_tree_frame), observation=street_lights)
                            from Bench2DriveZoo.feedback_pipeline.benchmark_pdm_context import inspect_junction_context, inspect_crossing_context
                            from srunner.scenarios import t_junction
                            configs = self.scenario.scenario_configurations
                            if len(configs) == 1 and configs[0].type == 'DynamicObjectCrossing':
                                from srunner.scenarios import object_crash_vehicle
                                garage = os.environ.get('CARLA_GARAGE_ROOT', '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage')
                                context = inspect_crossing_context(self.scenario, object_crash_vehicle.__file__,
                                    os.path.join(garage, 'scenario_runner_autopilot/srunner/scenarios/object_crash_vehicle.py'),
                                    os.path.join(garage, 'team_code/autopilot.py'))
                            else:
                                context = inspect_junction_context(self.scenario, t_junction.__file__)
                            benchmark_trace.emit('replay_pdm_scenario_context', frame=frame,
                                source_frame=int(control_replay_tree_frame), context=context)
                            tree_capture_done = True
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='replay_scenario_tree', error=str(exc))
                    if benchmark_trace is not None:
                        try:
                            benchmark_trace.submitted_control(CarlaDataProvider.get_world(), policy_command, submitted_command)
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='submitted_control', error=str(exc))
                    if (diagnostic_multicamera is not None and
                            control_replay.controls[control_replay.index-1]['frame'] >= diagnostic_multicamera.first):
                        from Bench2DriveZoo.feedback_pipeline.sensor_pose_observation import observe_camera_snapshot_poses
                        world = CarlaDataProvider.get_world()
                        snapshot = world.get_snapshot()
                        source_frame = control_replay.controls[control_replay.index-1]['frame']
                        interface = getattr(agent, 'sensor_interface', None)
                        sensors = getattr(interface, '_sensors_objects', None)
                        from Bench2DriveZoo.feedback_pipeline.replay_candidate_images import CAMERAS
                        poses = observe_camera_snapshot_poses(snapshot, input_data, sensors, CAMERAS)
                        diagnostic_multicamera.capture(source_frame, snapshot.frame, snapshot.timestamp.elapsed_seconds,
                                                       input_data, control_dict(submitted_command), poses)
                    if rolling_preflight is not None:
                        rolling_preflight.observe()
                    if window_capture is not None:
                        window_capture.capture(input_data, previous, policy_command, submitted_command)
                        world = CarlaDataProvider.get_world()
                        snapshot = world.get_snapshot()
                        feedback_triggers.observe_motion(self.ego_vehicles[0], lambda: world.get_actors().filter('vehicle.*'),
                                                         snapshot.frame, snapshot.timestamp.elapsed_seconds)
                coordinator = PostWrapperCapture(capture_after_wrapper)
                self._agent_wrapper._feedback_post_wrapper_capture = coordinator

            def observe_resolution():
                if pdm_resolution is not None:
                    place = self.ego_vehicles[0].get_location()
                    pdm_resolution.observe((place.x, place.y), diagnostic_pdm_worker.last_diagnostic)

            def run_step_with_capture(input_data, timestamp):
                global diagnostic_pdm_worker, diagnostic_pdm_video, diagnostic_pdm_initialized, pdm_extension_index, pdm_resolution
                previous = [control_dict(control) for control in getattr(agent, 'prev_control_cache', [])]
                observation = None
                if benchmark_trace is not None:
                    try:
                        observation = benchmark_trace.observation_inputs(CarlaDataProvider.get_world(), input_data)
                    except Exception as exc:
                        benchmark_trace.emit('trace_error', operation='observation_inputs', error=str(exc))
                if control_replay is None:
                    result = original_run_step(input_data, timestamp)
                elif control_replay.done:
                    import carla
                    snapshot = CarlaDataProvider.get_world().get_snapshot()
                    imu_frame, imu = input_data['IMU']
                    if imu_frame != snapshot.frame:
                        raise RuntimeError('PDM diagnostic IMU is not synchronized')
                    pdm_extension_index += 1
                    control = diagnostic_pdm_worker.step(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                                                         [float(value) for value in imu])
                    result = carla.VehicleControl(**control)
                    benchmark_trace.emit('pdm_extension_control', frame=snapshot.frame,
                        source_frame=control_replay.controls[-1]['frame'] + pdm_extension_index, control=control,
                        policy_diagnostic=diagnostic_pdm_worker.last_diagnostic, training_ready=False)
                    observe_resolution()
                else:
                    import carla
                    target_frame = CarlaDataProvider.get_world().get_snapshot().frame
                    source_frame, result = control_replay.next(target_frame, carla.VehicleControl)
                    if diagnostic_pdm_frame and source_frame >= int(diagnostic_pdm_frame) - 20:
                        import cv2
                        camera_frame, pixels = input_data['CAM_FRONT']
                        if camera_frame != target_frame:
                            raise RuntimeError('PDM diagnostic camera is not synchronized')
                        if diagnostic_pdm_video is None:
                            path = os.path.join(os.environ['SAVE_PATH'], 'diagnostic_pdm_front.mp4')
                            diagnostic_pdm_video = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), 20, (800, 450))
                            if not diagnostic_pdm_video.isOpened():
                                raise RuntimeError('PDM diagnostic video writer failed')
                        diagnostic_pdm_video.write(cv2.resize(pixels[:, :, :3], (800, 450)))
                        benchmark_trace.emit('diagnostic_pdm_video_frame', frame=target_frame, source_frame=source_frame,
                            policy='pdm' if source_frame >= int(diagnostic_pdm_frame) else 'recorded_source_control',
                            training_ready=False)
                    if replay_candidate_images is not None:
                        try:
                            replay_candidate_images.capture(source_frame, target_frame, input_data)
                        except Exception as exc:
                            benchmark_trace.emit('trace_error', operation='replay_candidate_images', error=str(exc))
                    if diagnostic_pdm_frame and source_frame >= int(diagnostic_pdm_frame):
                        if not diagnostic_pdm_initialized:
                            from Bench2DriveZoo.feedback_pipeline.pdm_scenario_context import inspect_pdm_context
                            from Bench2DriveZoo.feedback_pipeline.controlled_route import serialize_dense_route
                            world = CarlaDataProvider.get_world()
                            garage = os.environ.get('CARLA_GARAGE_ROOT', '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage')
                            context = inspect_pdm_context(self.scenario, self.ego_vehicles[0],
                                                          os.path.join(garage, 'team_code/autopilot.py'))
                            if not context['supported']:
                                from Bench2DriveZoo.feedback_pipeline.pdm_worker_client import PdmTakeoverRefused
                                with report_refused_takeover(target_frame, source_frame):
                                    raise PdmTakeoverRefused('scenario_state', '; '.join(context['unsupported_reasons']))
                            route_path = os.path.join(os.environ['SAVE_PATH'], 'diagnostic_benchmark_route.json')
                            with open(route_path, 'x', encoding='utf-8') as stream:
                                json.dump(serialize_dense_route(self.scenario.gps_route, self.scenario.route), stream, allow_nan=False)
                            vehicle_ids = [actor.id for actor in world.get_actors().filter('vehicle.*')]
                            with report_refused_takeover(target_frame, source_frame):
                                diagnostic_pdm_worker.initialize(ego_id=self.ego_vehicles[0].id, actor_ids=vehicle_ids,
                                    route=route_path, frame=target_frame, align_route=True, diagnostic_benchmark=True,
                                    diagnostic_reanchor=(diagnostic_reanchor == '1'),
                                    active_scenarios=context['active_scenarios'])
                            diagnostic_pdm_initialized = True
                            benchmark_trace.emit('diagnostic_pdm_start', frame=target_frame, source_frame=source_frame,
                                context=context, provenance=diagnostic_pdm_worker.provenance, training_ready=False)
                            if until_resolved_option == '1':
                                from Bench2DriveZoo.feedback_pipeline.pdm_resolution import (
                                    ResolutionMonitor, obstacle_places, route_points)
                                places = {a.id: (a.get_location().x, a.get_location().y) for a in world.get_actors()}
                                pdm_resolution = ResolutionMonitor(
                                    route_points(serialize_dense_route(self.scenario.gps_route, self.scenario.route)),
                                    obstacle_places(context, places))
                        imu_frame, imu = input_data['IMU']
                        if imu_frame != target_frame:
                            raise RuntimeError('PDM diagnostic IMU is not synchronized')
                        snapshot_time = CarlaDataProvider.get_world().get_snapshot().timestamp.elapsed_seconds
                        with report_refused_takeover(target_frame, source_frame):
                            control = diagnostic_pdm_worker.step(target_frame, snapshot_time, [float(value) for value in imu])
                        result = carla.VehicleControl(**control)
                        benchmark_trace.emit('diagnostic_pdm_control', frame=target_frame, source_frame=source_frame,
                                             control=control, policy_diagnostic=diagnostic_pdm_worker.last_diagnostic,
                                             training_ready=False)
                        observe_resolution()
                    else:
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
    global window_capture, rolling_preflight, replay_candidate_images, diagnostic_pdm_worker, diagnostic_pdm_video, diagnostic_pdm_initialized, diagnostic_multicamera, pdm_extension_capture, pdm_resolution
    pdm_resolution = None
    try:
        return original_stop_scenario(self, *args, **kwargs)
    finally:
        if diagnostic_multicamera is not None:
            try:
                summary = diagnostic_multicamera.close()
                print('[feedback] diagnostic multicamera: {}'.format(json.dumps(summary)), flush=True)
            except Exception as exc:
                if not pdm_takeover_refused:  # Then PDM's images are missing for a known reason.
                    benchmark_trace.emit('trace_error', operation='diagnostic_multicamera_close', error=str(exc))
                print('[feedback] diagnostic multicamera failed: {}'.format(exc), flush=True)
            diagnostic_multicamera = None
        if pdm_extension_capture is not None:
            try:
                pdm_extension_capture.close()
            except Exception as exc:  # Also when the route ends early; the written frames stay usable.
                print('[feedback] PDM extension incomplete: {}'.format(exc), flush=True)
            pdm_extension_capture = None
        if diagnostic_pdm_video is not None:
            diagnostic_pdm_video.release()
            diagnostic_pdm_video = None
        if diagnostic_pdm_worker is not None:
            diagnostic_pdm_worker.close()
            diagnostic_pdm_worker = None
            diagnostic_pdm_initialized = False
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
    if control_replay is not None and control_replay.done and (
            pdm_extension_index >= pdm_extension_frames or (pdm_resolution is not None and pdm_resolution.complete)):
        if pdm_extension_capture is not None and pdm_extension_index:
            pdm_extension_capture.end_here()
        benchmark_trace.emit('replay_control_complete', frame=CarlaDataProvider.get_world().get_snapshot().frame,
                             source_frame=control_replay.controls[-1]['frame'], count=control_replay.index)
        self._running = False
    if window_stop is not None and window_stop.ready(window_capture):
        if benchmark_trace is not None:
            benchmark_trace.emit('feedback_stop_after_complete_window',
                                 frame=CarlaDataProvider.get_world().get_snapshot().frame)
        print('[feedback] stopped route: event window {}'.format('saved' if window_capture.recorder.completed_window_count else 'incomplete, see feedback_data'), flush=True)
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
                return (scenario_observation_guard.run_worker(original, self, *args, **kwargs)
                        if scenario_observation_guard else original(self, *args, **kwargs))
            finally:
                after = trace_context()
                benchmark_trace.emit('scenario_worker_end', method=name, **after)
        setattr(RouteScenario, name, traced)
    trace_route_method('build_scenarios')
    trace_route_method('spawn_parked_vehicles')

    if target_velocity_option == '1':
        import carla
        from Bench2DriveZoo.feedback_pipeline.benchmark_target_velocity_trace import TargetVelocityTrace
        target_velocity_trace = TargetVelocityTrace(benchmark_trace, trace_context)
        target_velocity_trace.install(carla.Actor)

    if actor_mutation_option == '1':
        import carla
        from Bench2DriveZoo.feedback_pipeline.benchmark_actor_mutation_trace import ActorMutationTrace
        actor_mutation_trace = ActorMutationTrace(benchmark_trace, trace_context)
        actor_mutation_trace.install(carla.Actor)

    if walker_control_option == '1':
        import carla
        from Bench2DriveZoo.feedback_pipeline.benchmark_walker_control_trace import WalkerControlTrace
        walker_control_trace = WalkerControlTrace(benchmark_trace, trace_context)
        walker_control_trace.install(carla.Walker)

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



def more_driving_needed():
    if diagnostic_pdm_initialized:  # PDM drives until the replay ends itself.
        return True
    return window_stop is not None and window_stop.waiting(window_capture)


route_end_hold = None
if feedback_mode:
    import py_trees
    from Bench2DriveZoo.feedback_pipeline.route_end_hold import RouteEndHold
    # 7 s: longer than the window after an event and the default PDM continuation.
    route_end_hold = RouteEndHold(more_driving_needed, 140, py_trees.common.Status)
    original_in_route_update = InRouteTest.update
    InRouteTest.update = lambda criterion: route_end_hold.update(criterion, original_in_route_update(criterion))

original_update = RouteCompletionTest.update
original_terminate = RouteCompletionTest.terminate


def report_progress(criterion):
    print("[route progress] {:.2f}% complete".format(criterion.actual_value), flush=True)


def update_with_progress(criterion):
    result = original_update(criterion)
    if route_end_hold is not None:
        result = route_end_hold.update(criterion, result, completion=True)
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

if feedback_mode:
    import carla
    import subprocess
    import time
    from Bench2DriveZoo.feedback_pipeline.carla_startup import (install_ready_wait, keep_other_simulators,
                                                                skip_fixed_wait)
    install_ready_wait(carla)
    skip_fixed_wait(time)
    keep_other_simulators(subprocess)

evaluator = sys.argv[1]
sys.argv = sys.argv[1:]
try:
    runpy.run_path(evaluator, run_name="__main__")
finally:
    if stop_sensor_lifecycle is not None:
        stop_sensor_lifecycle()
    if benchmark_trace is not None:
        benchmark_trace.close()
    if stop_monitor:
        stop_monitor.set()

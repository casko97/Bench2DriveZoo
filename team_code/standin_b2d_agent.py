"""Cheap stand-in for VAD, for validating the feedback pipeline only.

It follows the route and ignores all traffic, obstacles and lights, so it
causes failures quickly. Sensors and recording are those of VadAgent; the model
is neither loaded nor run. Its recordings are NOT VAD data: the run is marked by
``standin_driver.json`` and the pair command copies that mark to its result.
"""
import json
import os
from pathlib import Path

import carla

from Bench2DriveZoo.team_code import eval_telemetry, vad_b2d_agent
from Bench2DriveZoo.team_code.standin_driver import RouteFollower, recorded_controls, shift_left


def get_entry_point():
    return 'StandinAgent'


class _NoModel:
    """Accepts the calls VadAgent.setup makes on a model."""
    def __init__(self):
        self.pts_bbox_head = self

    def _unused(self, *args, **kwargs):
        raise RuntimeError('the stand-in driver has no model')

    extract_feat = simple_test_pts = forward = get_bboxes = _unused

    def cuda(self):
        return self

    eval = cuda


class StandinAgent(vad_b2d_agent.VadAgent):
    def setup(self, path_to_conf_file):
        build, load = vad_b2d_agent.build_model, vad_b2d_agent.load_checkpoint
        vad_b2d_agent.build_model = lambda *args, **kwargs: _NoModel()
        vad_b2d_agent.load_checkpoint = lambda *args, **kwargs: None
        try:
            super().setup(path_to_conf_file)
        finally:
            vad_b2d_agent.build_model, vad_b2d_agent.load_checkpoint = build, load
        self.pid_metadata = {}  # The window recorder requires it before the first step.
        self.target_speed = float(os.environ.get('STANDIN_SPEED', '8'))
        # Repeats a known failure; the last control is held after the recording ends.
        trace = os.environ.get('STANDIN_CONTROLS')
        self.controls = recorded_controls(trace) if trace else []
        self.played = 0
        if os.environ.get('SAVE_PATH'):
            Path(os.environ['SAVE_PATH'], 'standin_driver.json').write_text(json.dumps(
                {'driver': 'playback of ' + trace if trace else 'route follower ignoring traffic', 'is_vad': False, 'target_speed_mps': self.target_speed,
                 'left_offset_m': float(os.environ.get('STANDIN_LEFT_OFFSET', '0'))}))

    def set_global_plan(self, global_plan_gps, global_plan_world_coord):
        super().set_global_plan(global_plan_gps, global_plan_world_coord)
        points = [(p[0].location.x, p[0].location.y) for p in global_plan_world_coord]
        # Driving off-centre provokes failures in scenarios a centred car survives.
        self.follower = RouteFollower(shift_left(points, float(os.environ.get('STANDIN_LEFT_OFFSET', '0'))), getattr(self, 'target_speed', 8.))

    def run_step(self, input_data, timestamp):
        if not self.initialized:
            self._init()
        with eval_telemetry.measure('agent_sensor_preprocessing'):
            tick_data = self.tick(input_data)
        from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
        pose = CarlaDataProvider.get_hero_actor().get_transform()
        steer, throttle, brake = self.follower.step(pose.location.x, pose.location.y, pose.rotation.yaw,
                                                    float(tick_data['speed']))
        if self.controls:
            steer, throttle, brake = self.controls[min(self.played, len(self.controls) - 1)]
            self.played += 1
        control = carla.VehicleControl(steer=steer, throttle=throttle, brake=brake)
        # Same shape as VAD's plan: six points at 0.5 s, for each of six commands.
        plan = [[0., self.follower.speed * .5 * (i + 1)] for i in range(6)]
        command = tick_data['command_near']
        self.pid_metadata = {'agent': 'standin_not_vad', 'steer': control.steer, 'throttle': control.throttle,
                             'brake': control.brake, 'speed': float(tick_data['speed']), 'plan': plan,
                             'command': int(command) - 1 if command >= 0 else 3, 'all_plan': [plan] * 6}
        self.metric_info[self.step] = self.get_metric_info()
        if vad_b2d_agent.SAVE_PATH is not None and self.step % 10 == 0:
            self.save(tick_data)
        self.prev_control = control
        self.prev_control_cache = (self.prev_control_cache + [control])[-10:]
        return control

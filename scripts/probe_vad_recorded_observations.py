#!/usr/bin/env python3
"""Run the real VAD agent twice on an existing recorded feedback window.

Offline diagnostic: the route target and previous controls are supplied from
recorded metadata. It does not restore the original planner, PID or VAD state,
and it does not run or reconstruct a CARLA world.
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import random
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
BENCH = Path(os.environ.get('BENCH2DRIVE_ROOT', '/home/casko/phd-code/Bench2Drive'))
CARLA_ROOT = Path(os.environ.get('CARLA_ROOT', '/home/casko/phd-code/carla-casko/deterministic-cpt'))
sys.path[:0] = [str(ROOT), str(BENCH / 'leaderboard'), str(BENCH / 'leaderboard/team_code'),
                str(BENCH / 'scenario_runner'), str(CARLA_ROOT / 'PythonAPI/carla')]
from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window, route_node
from feedback_pipeline.vad_runtime_state import capture_vad_runtime, restore_vad_runtime


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for chunk in iter(lambda: handle.read(8 * 1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--window', required=True)
    parser.add_argument('--output', required=True, help='new directory')
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--lat-ref', type=float, required=True)
    parser.add_argument('--lon-ref', type=float, required=True)
    parser.add_argument('--compare-openloop-preprocessing', action='store_true',
                        help='compare channel and padding variants without changing the agent source')
    args = parser.parse_args()
    recorded = read_window(args.feedback_data, args.window)
    expected = recorded['training_round']['policy_checkpoint'].get('sha256')
    actual = file_sha256(args.checkpoint)
    if not expected or expected != actual:
        raise ValueError('VAD checkpoint differs from the recorded policy')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    config = ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
    report = {'scope': 'offline VAD inference on existing recorded observations; recorded route target and prior controls',
              'window_id': args.window, 'run_id': recorded['run']['id'], 'checkpoint_sha256': actual,
              'current_config_sha256': file_sha256(config),
              'frame_count': len(recorded['frames']), 'lat_ref': args.lat_ref, 'lon_ref': args.lon_ref,
              'limitations': ['no simulator checkpoint or closed-loop replay', 'recorded route targets and prior controls are supplied',
                              'original VAD temporal BEV and PID history are unavailable',
                              'latitude and longitude references are caller-supplied',
                              'the historical recording did not include a config or environment digest'], 'failure': None}
    try:
        with tempfile.TemporaryDirectory(prefix='vad-replay-import-') as overlay:
            os.symlink(str(ROOT), str(Path(overlay) / 'Bench2DriveZoo'))
            sys.path.insert(0, overlay)
            os.environ['IS_BENCH2DRIVE'] = '1'
            os.environ.pop('SAVE_PATH', None)
            os.environ['B2D_TELEMETRY'] = '0'
            import carla
            import numpy as np
            import torch
            from vad_b2d_agent import VadAgent
            from Bench2DriveZoo.team_code.pid_controller import PIDController

            agent = VadAgent.__new__(VadAgent)
            print('loading recorded VAD checkpoint', flush=True)
            agent.setup(str(config) + '+' + str(Path(args.checkpoint).resolve()))
            agent.initialized = True
            agent.lat_ref, agent.lon_ref = args.lat_ref, args.lon_ref
            agent.get_metric_info = lambda: {}
            agent.metric_info = {}

            class RecordedTarget:
                target = None
                compass = None
                command = None
                def run_step(self, position):
                    return route_node(position, self.compass, self.target), self.command + 1
            planner = RecordedTarget()
            agent._route_planner = planner
            original = [frame['policy_context']['planned_trajectories'] for frame in recorded['frames']]
            inputs = []
            for frame in recorded['frames']:
                number = frame['frame_number']
                values = frame['policy_context']['sensor_values']
                sensor_input = {name: (number, read_image(args.feedback_data, frame['artifacts'][name])) for name in CAMERAS}
                sensor_input['GPS'] = (number, np.asarray(values['GPS']['value'], dtype=np.float64))
                sensor_input['IMU'] = (number, np.asarray(values['IMU']['value'], dtype=np.float64))
                sensor_input['SPEED'] = (number, {'speed': np.float64(values['SPEED']['value']['speed'])})
                inputs.append(sensor_input)
            branches = []
            warm_snapshot = None
            warmup_frames = 5
            if len(inputs) <= warmup_frames:
                raise ValueError('window is too short for the warm-state replay')
            def run_frame(frame, input_data, baseline):
                previous = frame['policy_context']['previous_controls']
                agent.prev_control_cache = [carla.VehicleControl(
                    throttle=item['throttle'], steer=item['steer'], brake=item['brake'],
                    hand_brake=item['hand_brake'], reverse=item['reverse'], gear=item['gear']) for item in previous]
                planner.target = baseline['target']
                planner.command = baseline['command']
                planner.compass = float(input_data['IMU'][1][-1])
                start = time.monotonic()
                control = agent.run_step(input_data, frame['simulation_time_seconds'])
                return {'frame': frame['frame_number'], 'seconds': time.monotonic() - start,
                        'controls': {'steer': float(control.steer), 'throttle': float(control.throttle),
                                     'brake': float(control.brake)},
                        'all_plan': copy.deepcopy(agent.pid_metadata['all_plan'])}
            for branch in range(2):
                random.seed(0); np.random.seed(0); torch.manual_seed(0); torch.cuda.manual_seed_all(0)
                torch.backends.cudnn.benchmark = False
                torch.backends.cudnn.deterministic = True
                agent.model.prev_frame_info = {'prev_bev': None, 'scene_token': None, 'prev_pos': 0, 'prev_angle': 0}
                agent.model.prev_frame_infos = []
                agent.pidcontroller = PIDController()
                agent.prev_control_cache = []
                agent.step = -1
                rows = []
                print('running VAD pass {} of 2'.format(branch + 1), flush=True)
                for index, (frame, input_data, baseline) in enumerate(zip(recorded['frames'], inputs, original)):
                    rows.append(run_frame(frame, input_data, baseline))
                    if branch == 0 and index + 1 == warmup_frames:
                        warm_snapshot = capture_vad_runtime(agent)
                branches.append(rows)
            if warm_snapshot is None or warm_snapshot.prev_frame_info['prev_bev'] is None:
                raise RuntimeError('warm VAD state has no temporal BEV')
            print('restoring warm VAD state and replaying remaining frames', flush=True)
            restore_vad_runtime(agent, warm_snapshot)
            resumed = [run_frame(frame, input_data, baseline)
                       for frame, input_data, baseline in zip(recorded['frames'][warmup_frames:],
                                                              inputs[warmup_frames:], original[warmup_frames:])]
            snapshot_plan_error = max(float(np.max(np.abs(np.asarray(a['all_plan']) - np.asarray(b['all_plan']))))
                                      for a, b in zip(branches[0][warmup_frames:], resumed))
            snapshot_control_error = max(abs(a['controls'][key] - b['controls'][key])
                                         for a, b in zip(branches[0][warmup_frames:], resumed) for key in a['controls'])
            preprocessing_variants = {}
            if args.compare_openloop_preprocessing:
                import cv2
                original_tick = agent.tick
                original_transforms = list(agent.inference_only_pipeline.transforms)
                no_early_pad = [item for item in original_transforms if type(item).__name__ != 'PadMultiViewImage']
                if len(no_early_pad) != len(original_transforms) - 1:
                    raise RuntimeError('unexpected VAD inference preprocessing layout')
                for name, use_bgr, remove_pad in (('channel_only', True, False),
                                                   ('padding_only', False, True),
                                                   ('openloop_style', True, True)):
                    random.seed(0); np.random.seed(0); torch.manual_seed(0); torch.cuda.manual_seed_all(0)
                    agent.model.prev_frame_info = {'prev_bev': None, 'scene_token': None, 'prev_pos': 0, 'prev_angle': 0}
                    agent.model.prev_frame_infos = []
                    agent.pidcontroller = PIDController()
                    agent.prev_control_cache = []
                    agent.step = -1
                    agent.inference_only_pipeline.transforms = no_early_pad if remove_pad else original_transforms
                    if use_bgr:
                        def tick_with_bgr(input_data):
                            data = original_tick(input_data)
                            for camera_name in CAMERAS:
                                data['imgs'][camera_name] = cv2.cvtColor(input_data[camera_name][1], cv2.COLOR_BGRA2BGR)
                            return data
                        agent.tick = tick_with_bgr
                    else:
                        agent.tick = original_tick
                    print('running preprocessing variant {}'.format(name), flush=True)
                    rows = [run_frame(frame, input_data, baseline)
                            for frame, input_data, baseline in zip(recorded['frames'], inputs, original)]
                    differences = []
                    for reference, candidate, historical in zip(branches[0], rows, original):
                        ref_plan = np.asarray(reference['all_plan'])
                        candidate_plan = np.asarray(candidate['all_plan'])
                        historical_plan = np.asarray(historical['all_plan'])
                        if (ref_plan.shape != (6, 6, 2) or candidate_plan.shape != ref_plan.shape or
                                historical_plan.shape != ref_plan.shape or
                                not all(np.isfinite(plan).all() for plan in (ref_plan, candidate_plan, historical_plan))):
                            raise ValueError('invalid preprocessing-variant trajectory')
                        differences.append({'frame': reference['frame'],
                            'plan_max_abs_m': float(np.max(np.abs(ref_plan - candidate_plan))),
                            'selected_plan_max_abs_m': float(np.max(np.abs(ref_plan[historical['command']] - candidate_plan[historical['command']]))),
                            'historical_plan_max_abs_m': float(np.max(np.abs(historical_plan - candidate_plan))),
                            'control_max_abs': max(abs(reference['controls'][key] - candidate['controls'][key])
                                                   for key in reference['controls']),
                            'reference_controls': reference['controls'], 'variant_controls': candidate['controls'],
                            'historical_controls': {key: float(historical[key]) for key in reference['controls']}})
                    preprocessing_variants[name] = {'max_plan_difference_m': max(row['plan_max_abs_m'] for row in differences),
                        'max_selected_plan_difference_m': max(row['selected_plan_max_abs_m'] for row in differences),
                        'max_control_difference': max(row['control_max_abs'] for row in differences),
                        'per_frame': differences}
                agent.tick = original_tick
                agent.inference_only_pipeline.transforms = original_transforms
            comparisons = []
            for index, (a, b, baseline) in enumerate(zip(branches[0], branches[1], original)):
                a_plan = np.asarray(a['all_plan'], dtype=np.float64)
                b_plan = np.asarray(b['all_plan'], dtype=np.float64)
                ref_plan = np.asarray(baseline['all_plan'], dtype=np.float64)
                if a_plan.shape != (6, 6, 2) or b_plan.shape != a_plan.shape or ref_plan.shape != a_plan.shape:
                    raise ValueError('unexpected planned trajectory shape')
                if not all(np.isfinite(plan).all() for plan in (a_plan, b_plan, ref_plan)):
                    raise ValueError('non-finite planned trajectory')
                comparisons.append({'frame': a['frame'],
                    'pass_plan_max_abs_m': float(np.max(np.abs(a_plan - b_plan))),
                    'original_plan_max_abs_m': float(np.max(np.abs(a_plan - ref_plan))),
                    'pass_control_max_abs': max(abs(a['controls'][key] - b['controls'][key]) for key in a['controls']),
                    'original_control_max_abs': max(abs(a['controls'][key] - float(baseline[key])) for key in a['controls'])})
            report.update({'comparison': comparisons, 'passes': branches, 'resumed_pass': resumed,
                'snapshot_scope': 'same agent and process: temporal BEV, PID, control cache, step and RNG; not route planner',
                'snapshot_warmup_frames': warmup_frames, 'snapshot_replayed_frames': len(resumed),
                'snapshot_plan_max_abs_difference_m': snapshot_plan_error,
                'snapshot_control_max_abs_difference': snapshot_control_error,
                'preprocessing_variants': preprocessing_variants,
                'max_between_pass_plan_difference_m': max(x['pass_plan_max_abs_m'] for x in comparisons),
                'max_between_pass_control_difference': max(x['pass_control_max_abs'] for x in comparisons),
                'max_original_plan_difference_m': max(x['original_plan_max_abs_m'] for x in comparisons),
                'max_original_control_difference': max(x['original_control_max_abs'] for x in comparisons),
                'mean_seconds_per_frame': sum(row['seconds'] for branch in branches for row in branch) / (2 * len(comparisons))})
            agent.destroy()
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    summary = {key: value for key, value in report.items() if key not in ('passes', 'comparison', 'resumed_pass')}
    summary['preprocessing_variants'] = {name: {key: value for key, value in variant.items() if key != 'per_frame'}
                                         for name, variant in report.get('preprocessing_variants', {}).items()}
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == '__main__':
    main()

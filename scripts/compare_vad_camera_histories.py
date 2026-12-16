#!/usr/bin/env python3
"""Compare VAD outputs for two recorded camera histories, with shared context.

This offline sensitivity probe does not restore VAD's original temporal state or
validate a reconstructed simulator. Run only on trusted local recordings.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BENCH = Path(os.environ.get('BENCH2DRIVE_ROOT', '/home/casko/phd-code/Bench2Drive'))
CARLA = Path(os.environ.get('CARLA_ROOT', '/home/casko/phd-code/carla-casko/deterministic-cpt'))
sys.path[:0] = [str(ROOT), str(BENCH / 'leaderboard'), str(BENCH / 'leaderboard/team_code'),
                str(BENCH / 'scenario_runner'), str(CARLA / 'PythonAPI/carla')]
from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window, route_node
from feedback_pipeline.benchmark_trace_compare import read_trace
from probe_vad_recorded_observations import file_sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('feedback-data', 'source-bundle', 'source-trace', 'target-trace', 'capture', 'checkpoint', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    parser.add_argument('--lat-ref', required=True, type=float)
    parser.add_argument('--lon-ref', required=True, type=float)
    args = parser.parse_args()
    bundle = json.loads(args.source_bundle.read_text())
    if file_sha256(args.source_trace) != bundle['trace_sha256']:
        raise ValueError('source trace digest does not match bundle')
    source_events, _, _ = read_trace(args.source_trace)
    target_events, _, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != bundle['trace_sha256']:
        raise ValueError('target trace does not reference source trace')
    source_obs = {r['frame']: r for r in source_events if r['kind'] == 'observation'}
    target_obs = {r['frame']: r for r in target_events if r['kind'] == 'observation'}
    markers = {r['frame']: r for r in target_events if r['kind'] == 'replayed_control'}
    recorded = read_window(args.feedback_data, bundle['window_id'])
    digest = file_sha256(args.checkpoint)
    if recorded['training_round']['policy_checkpoint'].get('sha256') != digest:
        raise ValueError('checkpoint does not match source recording')
    summary = json.loads((args.capture / 'summary.json').read_text())
    if (summary.get('status') != 'complete' or summary.get('training_ready') is not False or
            summary.get('boundary_source_frame') != bundle['candidate_frame']):
        raise ValueError('invalid diagnostic capture')
    rows = [json.loads(line) for line in (args.capture / 'frames.jsonl').read_text().splitlines()]
    history = [row for row in rows if row['policy'] == 'recorded_source_control']
    if (not history or [row['source_frame'] for row in history] !=
            list(range(history[0]['source_frame'], bundle['candidate_frame']))):
        raise ValueError('diagnostic history is incomplete')
    frames = {frame['frame_number']: frame for frame in recorded['frames']}
    if any(row['source_frame'] not in frames for row in history):
        raise ValueError('source history missing from window')
    args.output.mkdir(parents=True, exist_ok=False)
    report = {'scope': 'offline paired camera sensitivity from shared cold VAD state; not reconstruction acceptance',
              'training_ready': False, 'window_id': bundle['window_id'], 'checkpoint_sha256': digest,
              'source_trace_sha256': bundle['trace_sha256'], 'lat_ref': args.lat_ref, 'lon_ref': args.lon_ref,
              'frames': [r['source_frame'] for r in history],
              'limitations': ['original VAD temporal state and PID history are not restored',
                  'recorded original GPS, IMU, speed, route target and previous controls are supplied to every branch',
                  'caller supplies geographic reference', 'no simulator or scenario state is validated'], 'failure': None}
    try:
        with tempfile.TemporaryDirectory(prefix='vad-camera-import-') as overlay:
            os.symlink(str(ROOT), str(Path(overlay) / 'Bench2DriveZoo'))
            sys.path.insert(0, overlay)
            os.environ['IS_BENCH2DRIVE'] = '1'
            os.environ.pop('SAVE_PATH', None)
            os.environ['B2D_TELEMETRY'] = '0'
            import carla
            import cv2
            import numpy as np
            import torch
            from vad_b2d_agent import VadAgent
            from Bench2DriveZoo.team_code.pid_controller import PIDController

            config = ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
            report['config_sha256'] = file_sha256(config)
            agent = VadAgent.__new__(VadAgent)
            agent.setup(str(config) + '+' + str(args.checkpoint.resolve()))
            agent.initialized = True
            agent.lat_ref, agent.lon_ref = args.lat_ref, args.lon_ref
            agent.get_metric_info = lambda: {}
            agent.metric_info = {}
            class RecordedTarget:
                def run_step(self, position):
                    return route_node(position, self.compass, self.target), self.command + 1
            planner = RecordedTarget()
            agent._route_planner = planner
            branches = {}
            for branch in ('source', 'source_repeat', 'reconstructed'):
                random.seed(0); np.random.seed(0); torch.manual_seed(0); torch.cuda.manual_seed_all(0)
                torch.backends.cudnn.benchmark = False
                torch.backends.cudnn.deterministic = True
                agent.model.prev_frame_info = {'prev_bev': None, 'scene_token': None, 'prev_pos': 0, 'prev_angle': 0}
                agent.model.prev_frame_infos = []
                agent.pidcontroller = PIDController()
                agent.prev_control_cache = []
                agent.step = -1
                branch_rows = []
                print('running {}'.format(branch), flush=True)
                for row in history:
                    number = row['source_frame']
                    target_frame = row['target_frame']
                    if markers.get(target_frame, {}).get('source_frame') != number:
                        raise ValueError('replay frame association mismatch')
                    frame = frames[number]
                    context = frame['policy_context']
                    values = context['sensor_values']
                    inputs = {}
                    for name in CAMERAS:
                        if branch != 'reconstructed':
                            image = read_image(args.feedback_data, frame['artifacts'][name])
                            expected_raw = source_obs[number]['sensors'][name]['sha256']
                        else:
                            item = row['cameras'][name]
                            if item['file'] != '{:08d}_{}.png'.format(number, name):
                                raise ValueError('unexpected image filename')
                            data = (args.capture / item['file']).read_bytes()
                            if hashlib.sha256(data).hexdigest() != item['png_sha256']:
                                raise ValueError('PNG digest mismatch')
                            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
                            if (image is None or image.shape != (900, 1600, 4) or
                                    hashlib.sha256(image.tobytes()).hexdigest() != item['raw_sha256']):
                                raise ValueError('raw camera digest or shape mismatch')
                            expected_raw = target_obs[target_frame]['sensors'][name]['sha256']
                        if hashlib.sha256(image.tobytes()).hexdigest() != expected_raw:
                            raise ValueError('image does not match recorded trace')
                        inputs[name] = (number, image)
                    inputs['GPS'] = (number, np.asarray(values['GPS']['value'], dtype=np.float64))
                    inputs['IMU'] = (number, np.asarray(values['IMU']['value'], dtype=np.float64))
                    inputs['SPEED'] = (number, {'speed': np.float64(values['SPEED']['value']['speed'])})
                    agent.prev_control_cache = [carla.VehicleControl(throttle=x['throttle'], steer=x['steer'],
                        brake=x['brake'], hand_brake=x['hand_brake'], reverse=x['reverse'], gear=x['gear'])
                        for x in context['previous_controls']]
                    baseline = context['planned_trajectories']
                    planner.target, planner.command = baseline['target'], baseline['command']
                    planner.compass = float(inputs['IMU'][1][-1])
                    control = agent.run_step(inputs, frame['simulation_time_seconds'])
                    plan = np.asarray(agent.pid_metadata['all_plan'], dtype=np.float64)
                    if plan.shape != (6, 6, 2) or not np.isfinite(plan).all():
                        raise ValueError('invalid model plan')
                    branch_rows.append({'frame': number, 'command': baseline['command'], 'plan': plan.tolist(),
                        'controls': {k: float(getattr(control, k)) for k in ('steer', 'throttle', 'brake')}})
                branches[branch] = branch_rows
            comparisons = {}
            for name in ('source_repeat', 'reconstructed'):
                entries = []
                for a, b in zip(branches['source'], branches[name]):
                    difference = np.abs(np.asarray(a['plan']) - np.asarray(b['plan']))
                    entries.append({'frame': a['frame'], 'plan_max_abs_m': float(difference.max()),
                        'selected_plan_max_abs_m': float(difference[a['command']].max()),
                        'control_max_abs': max(abs(a['controls'][k] - b['controls'][k]) for k in a['controls']),
                        'source_controls': a['controls'], 'other_controls': b['controls']})
                comparisons[name] = {'per_frame': entries,
                    'max_plan_abs_m': max(v['plan_max_abs_m'] for v in entries),
                    'max_selected_plan_abs_m': max(v['selected_plan_max_abs_m'] for v in entries),
                    'max_control_abs': max(v['control_max_abs'] for v in entries)}
            report.update({'comparisons': comparisons, 'branches': branches})
            agent.destroy()
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        (args.output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({k: {x: y for x, y in v.items() if x != 'per_frame'}
                      for k, v in report['comparisons'].items()}))


if __name__ == '__main__':
    main()

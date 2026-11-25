#!/usr/bin/env python3
"""Reconstruct one saved controlled feedback event and replay its ego controls.

Requires a dedicated checkpoint-enabled CARLA server; reloads its world. This
validates only recorded vehicle state, not arbitrary simulator or policy state.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
CARLA_WORKSPACE = Path(os.environ.get('CARLA_CHECKPOINT_WORKSPACE', '/home/casko/phd-code/carla-casko'))
sys.path[:0] = [str(ROOT), str(CARLA_WORKSPACE / 'scripts'),
                str(CARLA_WORKSPACE / 'deterministic-cpt/checkpoint-workspace/scripts'),
                str(CARLA_WORKSPACE / 'deterministic-cpt/PythonAPI/examples')]
import carla
import checkpoint_tm_prefix_reconstruction as reactive
import multi_vehicle_physics_checkpoint as multi
from feedback_pipeline.carla_windows import state
from feedback_pipeline.checkpoint_replay import compare_frames
from feedback_pipeline.contracts import Rerun, Validation
from feedback_pipeline.store import FeedbackStore


def trace_state(states):
    def convert(value):
        return {'location': [value['location'][axis] for axis in ('x', 'y', 'z')],
                'rotation': [value['rotation_degrees'][axis] for axis in ('pitch', 'yaw', 'roll')]}
    return {'states': {label: convert(value) for label, value in states.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--anchor', required=True)
    parser.add_argument('--output', required=True, help='new directory')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    with FeedbackStore(args.feedback_data) as store:
        anchor = store.get(args.anchor)
        if anchor.kind != 'anchor' or anchor.status != 'pending' or 'simulator_checkpoint' not in anchor.artifacts:
            raise ValueError('expected a pending anchor with a checkpoint artifact')
        windows = [store.get(identifier) for identifier in store.list_ids('event_window')]
        windows = [window for window in windows if window.trigger_id == anchor.trigger_id]
        if len(windows) != 1 or windows[0].status != 'complete':
            raise ValueError('expected exactly one complete event window')
        frames = [store.get(identifier) for identifier in windows[0].frame_ids]
        frames = [frame for frame in frames if frame.frame_number >= store.get(anchor.frame_id).frame_number]
        if len(frames) < 2 or frames[0].id != anchor.frame_id or any(
                b.frame_number != a.frame_number + 1 for a, b in zip(frames, frames[1:])):
            raise ValueError('checkpoint and subsequent window frames must be contiguous')
        source = []
        for frame in frames:
            if len(frame.actor_states) != 1:
                raise ValueError('controlled test requires exactly one traffic actor')
            source.append({'expert': frame.ego_state, 'traffic': frame.actor_states[0]})
        actions = [frame.policy_context['applied_control'] for frame in frames[1:]]
        recipe_path = output / 'checkpoint.json'
        recipe_path.write_bytes(store.read_artifact(anchor.artifacts['simulator_checkpoint']))
        client = carla.Client('127.0.0.1', args.port)
        client.set_timeout(360)
        original = client.get_world().get_settings()
        actors, tm = {}, None
        try:
            print('reconstructing saved feedback checkpoint', flush=True)
            world, actors, tm, checkpoint, recipe = reactive.reconstruct(client, str(recipe_path), args.tm_port)
            recorded = [{label: state(actor) for label, actor in actors.items()}]
            for action in actions:
                multi.step(client, world, actors, {'expert': action})
                recorded.append({label: state(actor) for label, actor in actors.items()})
            comparison = compare_frames(source, recorded)
            report = {'scope': 'controlled ego and one reactive TM vehicle; recorded vehicle vectors only',
                      'anchor_id': anchor.id, 'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
                      'checkpoint_boundary_exact': True, 'comparison': comparison,
                      'limitations': ['no policy inference or sensors', 'traffic controls, traffic lights and hidden simulator state are not compared']}
            (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
            trace = {'baseline': [{'observation': trace_state(row)} for row in source],
                     'candidate': [trace_state(row) for row in recorded]}
            (output / 'traces.json').write_text(json.dumps(trace, allow_nan=False))
            validation = Validation(status='accepted' if comparison['accepted'] else 'rejected',
                reasons=[] if comparison['accepted'] else ['recorded vehicle state exceeded replay tolerances'], metrics=comparison)
            rerun = Rerun(uuid.uuid4().hex, anchor_id=anchor.id, status='complete' if comparison['accepted'] else 'failed',
                reason=None if comparison['accepted'] else 'recorded vehicle state exceeded replay tolerances',
                simulator={'map': recipe['map'], 'scope': report['scope']}, state_match=validation,
                metadata={'checkpoint_boundary_exact': True, 'limitations': report['limitations']},
                artifacts={'report': store.put_artifact((output / 'report.json').read_bytes(), 'application/json')})
            anchor.metadata['replay_verified'] = comparison['accepted']
            anchor.metadata['replay_verification_scope'] = report['scope']
            store.save(anchor, rerun)
            print(json.dumps(report, indent=2), flush=True)
            return 0 if comparison['accepted'] else 1
        finally:
            reactive.close(tm, actors, args.tm_port, reactive.traffic_labels(recipe['actors']) if actors else None)
            client.get_world().apply_settings(original)


if __name__ == '__main__':
    raise SystemExit(main())

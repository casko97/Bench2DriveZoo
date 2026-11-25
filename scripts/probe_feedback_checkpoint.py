#!/usr/bin/env python3
"""Exercise feedback trigger-to-checkpoint persistence on a disposable server.

This controlled probe emits a synthetic route-lane event. It is not a VAD or
Bench2Drive scenario; the experimental CARLA backend does not support those yet.
"""
import argparse
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
CARLA_WORKSPACE = Path(os.environ.get('CARLA_CHECKPOINT_WORKSPACE', '/home/casko/phd-code/carla-casko'))
sys.path[:0] = [str(ROOT), str(CARLA_WORKSPACE / 'scripts'),
                str(CARLA_WORKSPACE / 'deterministic-cpt/checkpoint-workspace/scripts'),
                str(CARLA_WORKSPACE / 'deterministic-cpt/PythonAPI/examples')]
import carla
import checkpoint_rolling
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
import multi_vehicle_physics_checkpoint as multi
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.carla_windows import state
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.contracts import CollectionRun, TrainingRound
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame


class SyntheticLaneEvent:
    def get_type(self):
        return SimpleNamespace(name='OUTSIDE_ROUTE_LANES_INFRACTION')

    def get_dict(self):
        return {'synthetic': True}

    def get_message(self):
        return 'Synthetic event for checkpoint integration test; no infraction claimed'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--output', required=True)
    args = p.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = None
    actors, tm, recorder, coordinator = {}, None, None, None
    try:
        original = client.get_world().get_settings()
        print('loading controlled scenario', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
        weather = common.get_weather(world)
        backend = checkpoint_rolling.ReactivePrefixBuffer(world)
        recorder = AsyncWindowRecorder(output / 'feedback_data', TrainingRound('controlled-round'),
            CollectionRun('controlled-run', round_id='controlled-round', simulator={'map': 'Town01'},
                          seeds={'traffic_manager': 17}), before=7., after=5., queue_size=512)
        coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
            'actors': actors, 'guard': guard, 'specs': specs, 'seed': 17, 'initial_weather': weather},
            recorder.trigger)
        adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
        adapter.reset({'scenario': 'controlled', 'synthetic_trigger': True})
        adapter.on_trigger = coordinator.trigger
        for index in range(260):
            action = {'brake': 1.0} if index < 160 else {'throttle': .4}
            multi.step(client, world, actors, {'expert': action})
            snapshot = world.get_snapshot()
            recorder.frame(CapturedFrame(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                state(actors['expert']), [state(actors['traffic'])], [],
                {'applied_control': action, 'synthetic_probe': True}, {}))
            coordinator.observe(action)
            if index == 159:
                adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snapshot.frame,
                                        snapshot.timestamp.elapsed_seconds)
        coordinator.close()
        coordinator = None
        recorder.close()
        recorder = None
        with FeedbackStore(output / 'feedback_data') as store:
            triggers, anchors, windows = (store.list_ids(name) for name in ('trigger', 'anchor', 'event_window'))
            if len(triggers) != 1 or len(anchors) != 1 or len(windows) != 1:
                raise RuntimeError('expected exactly one trigger, anchor and event window')
            trigger, anchor, window = store.get(triggers[0]), store.get(anchors[0]), store.get(windows[0])
            checkpoint = trigger.metadata['simulator_checkpoint']
            if checkpoint['status'] != 'captured' or window.status != 'complete':
                raise RuntimeError('checkpoint or window is incomplete')
            recipe = json.loads(store.read_artifact(anchor.artifacts['simulator_checkpoint']))
            if not 5.0 - 1e-6 <= checkpoint['actual_before_seconds'] <= 6.0 + 1e-6:
                raise RuntimeError('selected checkpoint is outside expected lookback')
            if recipe.get('schema') != 'carla-tm-prefix-reconstruction-v1':
                raise RuntimeError('unexpected checkpoint schema')
            report = {'scope': 'controlled Town01, synthetic trigger, no cameras or ScenarioRunner',
                'trigger_id': trigger.id, 'anchor_id': anchor.id, 'window_id': window.id,
                'trigger_frame': int(trigger.frame_id.rsplit(':', 1)[1]),
                'checkpoint_frame': checkpoint['frame'], 'actual_before_seconds': checkpoint['actual_before_seconds'],
                'checkpoint_artifact_sha256': anchor.artifacts['simulator_checkpoint'].digest,
                'checkpoint_prefix_frames': len(recipe['prefix']), 'window_frame_count': len(window.frame_ids),
                'window_status': window.status, 'anchor_status': anchor.status, 'replay_verified': False,
                'native_vehicle_checkpoints': sorted(recipe['rolling_vehicle_checkpoints'])}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps(report, indent=2), flush=True)
    finally:
        if coordinator is not None:
            coordinator.close()
        if recorder is not None:
            recorder.close()
        reactive.close(tm, actors, args.tm_port)
        if original is not None:
            client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()

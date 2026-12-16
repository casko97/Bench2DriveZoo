#!/usr/bin/env python3
"""Tick an actual restored walker node against observed positions, offline."""
import argparse
import json
import logging
from pathlib import Path
from types import SimpleNamespace

import carla
import py_trees
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import KeepVelocity
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.timer import GameTime

from feedback_pipeline.walker_behavior_restore import select_running_walker_state, restore_running_walker


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inventory', type=Path, required=True)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--actor-id', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    inventory = json.loads(args.inventory.read_text())
    source = select_running_walker_state(inventory, args.actor_id, inventory['start_frame'])
    state = source['state']
    actor = SimpleNamespace(id=1, is_alive=True)
    node = object.__new__(KeepVelocity)
    limit = lambda v: float('inf') if v == 'unbounded' else v
    node.__dict__.update(_actor=actor, _type='walker', status=py_trees.common.Status.INVALID,
        _distance=0, _start_time=0, _location=None, _target_velocity=state['target_velocity'],
        _forced_speed=state['forced_speed'], _duration=limit(state['duration']),
        _target_distance=limit(state['target_distance']), _control=carla.WalkerControl(),
        logger=logging.getLogger('offline-walker-behavior'))
    restore_running_walker(node, state, source_game_time=source['source_game_time'],
        target_game_time=source['source_game_time'], source_actor_id=args.actor_id, target_actor=actor,
        location_factory=lambda *v: carla.Location(*v),
        control_factory=lambda d, v, j: carla.WalkerControl(direction=carla.Vector3D(*d), speed=v, jump=j))
    rows = [json.loads(line) for line in args.trace.open()]
    settings = [r for r in rows if r.get('kind') == 'run_settings']
    if len(settings) != 1 or settings[0].get('synchronous_mode') is not True or settings[0].get('fixed_delta_seconds') != .05:
        raise ValueError('trace is not a single synchronous 20 Hz run')
    samples = [r for r in rows if r.get('kind') == 'frame' and r.get('frame', -1) > source['source_frame']]
    result = []
    previous_frame = source['source_frame']
    for row in samples:
        if row['frame'] != previous_frame + 1:
            raise ValueError('source trajectory has a frame gap or duplicate')
        previous_frame = row['frame']
        matches = [a for a in row.get('actors', []) if a.get('id') == args.actor_id]
        if not matches:
            break
        position = matches[0]['transform']['location']
        CarlaDataProvider.get_location = staticmethod(lambda _a, p=position: carla.Location(*p))
        time = source['source_game_time'] + (row['frame'] - source['source_frame']) * .05
        GameTime.get_time = staticmethod(lambda t=time: t)
        status = node.update().name
        result.append({'frame': row['frame'], 'status': status, 'distance': node._distance})
        if status != 'RUNNING':
            break
    if not result:
        raise ValueError('no post-boundary walker observations')
    stop_calls = [r for r in rows if r.get('kind') == 'walker_control_begin' and
                  r.get('actor_id') == args.actor_id and r.get('control', {}).get('speed') == 0]
    args.output.write_text(json.dumps({'source_frame': source['source_frame'], 'samples': result,
        'observed_zero_speed_frames': [r.get('frame') for r in stop_calls],
        'scope': 'offline node update with observed root positions and assumed fixed 20 Hz clock; not a scenario replay',
        'training_ready': False}, indent=2) + '\n')
    print('processed {} frames, final {}'.format(len(result), result[-1]['status']))


if __name__ == '__main__':
    main()

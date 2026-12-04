#!/usr/bin/env python3
"""Exercise the local ScenarioRunner speed method using synthetic actor proxies."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_speed_state import capture_speed_state, restore_speed_state


class Actor:
    def __init__(self, ident):
        self.id = ident


class Manager:
    def __init__(self):
        self.calls = []

    def set_desired_speed(self, actor, speed):
        self.calls.append([actor.id, speed])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    source_actors = [Actor(101), Actor(102), Actor(103)]
    target_actors = [Actor(501), Actor(502), Actor(503)]
    original = object.__new__(BackgroundBehavior)
    original._actors_speed_perc = dict(zip(source_actors, (25, 100, 200)))
    original._ego_target_speed = 60.0
    original._scenario_max_speed = 0
    original._tm = Manager()
    restored = object.__new__(BackgroundBehavior)
    restored._tm = Manager()
    state = json.loads(json.dumps(capture_speed_state(original), allow_nan=False))
    restore_speed_state(restored, state, dict(zip((a.id for a in source_actors), target_actors)))
    cases = []
    for maximum in (0, 40):
        original._scenario_max_speed = restored._scenario_max_speed = maximum
        original._tm.calls.clear()
        restored._tm.calls.clear()
        original._set_actors_speed()
        restored._set_actors_speed()
        normalized = [[source_actors[target_actors.index(actor)].id, speed]
                      for actor_id, speed in restored._tm.calls
                      for actor in target_actors if actor.id == actor_id]
        if original._tm.calls != normalized:
            raise RuntimeError('restored speed commands differ')
        cases.append({'scenario_max_speed': maximum, 'original_calls': list(original._tm.calls),
                      'restored_calls': list(restored._tm.calls), 'normalized_restored_calls': normalized})
    result = {'scope': 'synthetic actor test of one actual ScenarioRunner method',
              'scenario_runner_source': inspect.getsourcefile(BackgroundBehavior),
              'method_source_sha256': hashlib.sha256(inspect.getsource(BackgroundBehavior._set_actors_speed).encode()).hexdigest(),
              'captured_speed_subset': state, 'cases': cases,
              'limitations': ['no live CARLA or Traffic Manager', 'no full BackgroundBehavior initialization',
                              'does not restore route, actors, simulator, TM or other ScenarioRunner state']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()

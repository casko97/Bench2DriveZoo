#!/usr/bin/env python3
"""Exercise one real ScenarioRunner road-speed calculation with CARLA geometry."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
from types import SimpleNamespace
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe


class Actor:
    def __init__(self, ident):
        self.id = ident


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    original_velocity_map = CarlaDataProvider._actor_velocity_map
    cases = []
    try:
        # CARLA geometry and the actual ScenarioRunner methods, with no server.
        for label, actor_location, yaw, junction, multiplier in [
                ('front', (35., 0., 0.), 0., False, .8),
                ('behind', (-12., 0., 0.), 0., False, 1.),
                ('junction_behind', (-12., 0., 0.), 0., True, 1.),
                ('rotated_front', (0., 35., 0.), 90., False, 1.)]:
            ego, actor, target_ego, target_actor = Actor(1), Actor(2), Actor(101), Actor(102)
            route_transform = carla.Transform(carla.Location(0., 0., 0.), carla.Rotation(0., yaw, 0.))
            behavior = object.__new__(BackgroundBehavior)
            behavior._route = [SimpleNamespace(transform=route_transform)]
            behavior._route_index = 0
            behavior._ego_wp = SimpleNamespace(transform=route_transform)
            behavior._ego_actor = ego
            behavior._min_radius, behavior._max_radius = 30., 45.
            behavior._scenario_junction_entry = junction
            behavior._scenario_junction_entry_distance = 15.
            behavior._ego_target_speed = 30.
            behavior._actors_speed_perc = {}
            location = carla.Location(*actor_location)
            CarlaDataProvider._actor_velocity_map = {ego: 5.0}
            state = capture_road_speed_inputs(behavior, actor, location, multiplier,
                                              CarlaDataProvider.get_velocity(ego))
            state = json.loads(json.dumps(state, allow_nan=False))
            behavior._set_road_actor_speed(location, actor, multiplier)
            expected = behavior._actors_speed_perc[actor]
            restored, restored_location, restored_multiplier, velocity = build_road_speed_probe(
                state, BackgroundBehavior, carla, target_ego)
            CarlaDataProvider._actor_velocity_map = {target_ego: velocity}
            restored._set_road_actor_speed(restored_location, target_actor, restored_multiplier)
            actual = restored._actors_speed_perc[target_actor]
            if expected != actual:
                raise RuntimeError('{} calculation differs'.format(label))
            case = {'case': label, 'source_actor_id': actor.id, 'target_actor_id': target_actor.id,
                    'inputs': state, 'original_percentage': expected, 'restored_percentage': actual}
            if junction:
                # The provider cache is an independent input to this branch.
                CarlaDataProvider._actor_velocity_map = {target_ego: 9.0}
                restored._set_road_actor_speed(restored_location, target_actor, restored_multiplier)
                case['percentage_with_ego_velocity_9'] = restored._actors_speed_perc[target_actor]
                if case['percentage_with_ego_velocity_9'] == actual:
                    raise RuntimeError('junction branch did not respond to changed ego velocity')
            cases.append(case)
    finally:
        CarlaDataProvider._actor_velocity_map = original_velocity_map
    source = lambda method: hashlib.sha256(inspect.getsource(method).encode()).hexdigest()
    result = {'scope': 'controlled road-speed calculation using actual ScenarioRunner and CARLA geometry',
              'scenario_runner_source': inspect.getsourcefile(BackgroundBehavior),
              'source_sha256': {'road_speed': source(BackgroundBehavior._set_road_actor_speed),
                                'behind_ego': source(BackgroundBehavior._is_location_behind_ego)},
              'cases': cases,
              'limitations': ['no live simulator or actual waypoint lookup',
                              'synthetic actor and provider cache values',
                              'only one road-speed calculation, not full behavior update or replay']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()

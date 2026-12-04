#!/usr/bin/env python3
"""Exercise the actual narrow-lane update branch with synthetic actors."""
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
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership


class Actor:
    def __init__(self, ident):
        self.id = ident
        self.calls = []

    def set_target_velocity(self, velocity):
        self.calls.append(['set_target_velocity', [velocity.x, velocity.y, velocity.z]])

    def get_light_state(self):
        return carla.VehicleLightState(0)

    def set_light_state(self, lights):
        self.calls.append(['set_light_state', int(lights)])

    def set_autopilot(self, enabled, port):
        self.calls.append(['set_autopilot', enabled, port])


class Waypoint:
    lane_width = 2.0

    def next(self, distance):
        assert distance == .5
        return [SimpleNamespace(lane_width=1.5)]


class Map:
    def get_waypoint(self, location):
        return Waypoint()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    source, stopped, target, target_stopped = Actor(1), Actor(2), Actor(101), Actor(102)
    original = object.__new__(BackgroundBehavior)
    original._road_dict = {'lane': SimpleNamespace(actors=[source, stopped])}
    original._scenario_stopped_actors = [stopped]
    original._scenario_stopped_back_actors = []
    original._actors_speed_perc = {source: 55, stopped: 17}
    original._ego_target_speed, original._scenario_max_speed = 30, 0
    original._map, original._lane_width_threshold, original._tm_port, original.debug = Map(), 2.25, 8600, False
    state = json.loads(json.dumps(capture_road_membership(original), allow_nan=False))
    reconstructed = object.__new__(BackgroundBehavior)
    restore_road_membership(reconstructed, state, {1: target, 2: target_stopped})
    reconstructed._map, reconstructed._lane_width_threshold = Map(), 2.25
    reconstructed._tm_port, reconstructed.debug = 8600, False
    saved = CarlaDataProvider._actor_location_map
    try:
        CarlaDataProvider._actor_location_map = {
            source: carla.Location(1., 2., 0.), stopped: carla.Location(3., 4., 0.),
            target: carla.Location(1., 2., 0.), target_stopped: carla.Location(3., 4., 0.)}
        original._update_road_actors()
        reconstructed._update_road_actors()
    finally:
        CarlaDataProvider._actor_location_map = saved
    if (source.calls != target.calls or len(source.calls) != 3 or stopped.calls or target_stopped.calls or
            original._actors_speed_perc[source] != 0 or reconstructed._actors_speed_perc[target] != 0 or
            original._actors_speed_perc[stopped] != 17 or reconstructed._actors_speed_perc[target_stopped] != 17):
        raise RuntimeError('road update effects differ')
    result = {'scope': 'synthetic narrow-lane branch of actual ScenarioRunner road update',
              'source_sha256': hashlib.sha256(inspect.getsource(BackgroundBehavior._update_road_actors).encode()).hexdigest(),
              'captured_membership': state, 'original_effects': source.calls, 'restored_effects': target.calls,
              'original_speed_percentage': original._actors_speed_perc[source],
              'restored_speed_percentage': reconstructed._actors_speed_perc[target],
              'stopped_actor_percentage': original._actors_speed_perc[stopped],
              'stopped_actor_effects': stopped.calls,
              'limitations': ['synthetic actor proxies, waypoint and provider cache',
                              'no live simulator or actual TM controller',
                              'not a complete update, checkpoint or replay']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Inspect Garage's route-start branches with a stub map, not a simulator run."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--offset-m', type=float, default=2.2)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
garage = Path(os.environ.get('CARLA_GARAGE_ROOT', '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage'))
sys.path.insert(0, str(garage / 'team_code'))
import carla
from agents.navigation.local_planner import RoadOption
from privileged_route_planner import PrivilegedRoutePlanner


class Waypoint:
    def __init__(self, location):
        self.transform = carla.Transform(location)

    def previous(self, distance):
        return []

    def next(self, distance):
        return []


class StubMap:
    def get_waypoint(self, location):
        return Waypoint(location)


def run(parking_exit):
    planner = PrivilegedRoutePlanner.__new__(PrivilegedRoutePlanner)
    planner.extra_route_length = 0
    planner.points_per_meter = 1
    planner.smooth_and_supersample = lambda points, commands: (points, commands)
    planner.compute_route_info = lambda world, carla_map: None
    route = [(carla.Transform(carla.Location(x=x)), RoadOption.LANEFOLLOW) for x in (0., 5., 10.)]
    planner.setup_route(route, None, StubMap(), parking_exit, carla.Location(x=0, y=args.offset_m))
    return {'parking_exit': parking_exit, 'commands': [command.name for command in planner.commands],
            'route_points': planner.route_points.tolist()}


planner_path = garage / 'team_code/privileged_route_planner.py'
report = {'scope': 'stub map and stub smoothing; no CARLA simulation, driving or safety validation',
          'offset_m': args.offset_m, 'planner_sha256': hashlib.sha256(planner_path.read_bytes()).hexdigest(),
          'normal': run(False), 'parking_exit': run(True)}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'scope': report['scope']}))

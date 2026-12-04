#!/usr/bin/env python3
"""Compare sampled TM followers from two controlled lead-vehicle experiments."""
import argparse
import json
import math
from pathlib import Path


def compare(moving_dir, stationary_dir):
    def load(directory, name):
        return json.loads((directory / name).read_text())
    moving_report, stationary_report = load(moving_dir, 'report.json'), load(stationary_dir, 'report.json')
    if (moving_report.get('failure') is not None or stationary_report.get('failure') is not None or
            moving_report.get('lead_behavior') != 'drive_then_brake' or
            stationary_report.get('lead_behavior') != 'stationary'):
        raise ValueError('expected completed moving- and stationary-lead experiments')
    moving_recipe, stationary_recipe = load(moving_dir, 'recipe.json'), load(stationary_dir, 'recipe.json')
    moving, stationary = load(moving_dir, 'source_samples.json'), load(stationary_dir, 'source_samples.json')
    if (moving_recipe != stationary_recipe or not moving or len(moving) != len(stationary) or
            moving[0]['vehicle'] != stationary[0]['vehicle'] or
            moving[0]['lead']['location'] != stationary[0]['lead']['location'] or
            moving[0]['blocker'] != stationary[0]['blocker']):
        raise ValueError('recorded recipes or initial sampled conditions differ')
    first = next((i + 1 for i, (a, b) in enumerate(zip(moving, stationary))
                  if a['vehicle']['control'] != b['vehicle']['control']), None)
    return {'scope': 'controlled cross-episode lead-variation observation', 'ticks': len(moving),
            'recipes_equal': True, 'first_sample_vehicle_and_blocker_equal': True,
            'first_sample_lead_locations_equal': True, 'first_tm_control_difference': first,
            'moving_control_at_first_difference': moving[first - 1]['vehicle']['control'] if first else None,
            'stationary_control_at_first_difference': stationary[first - 1]['vehicle']['control'] if first else None,
            'end_follower_separation_m': math.dist(moving[-1]['vehicle']['location'], stationary[-1]['vehicle']['location']),
            'limitations': ['different episodes, not branches from a restored live checkpoint',
                'equal sampled starts do not establish all simulator or TM hidden state',
                'scripted world setup and TM settings are not complete benchmark journals']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--moving', type=Path, required=True)
    parser.add_argument('--stationary', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.moving, args.stationary)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

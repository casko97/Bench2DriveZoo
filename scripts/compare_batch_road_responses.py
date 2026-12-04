#!/usr/bin/env python3
"""Compare controlled TM batch-actor responses to two expert continuations."""
import argparse
import json
import math
from pathlib import Path


def compare(moving_dir, stationary_dir):
    def load(directory, name):
        return json.loads((directory / name).read_text())
    moving, stationary = load(moving_dir, 'report.json'), load(stationary_dir, 'report.json')
    for value, behavior in ((moving, 'moving'), (stationary, 'stationary')):
        if (value.get('failure') is not None or value.get('batch_road_reactive') is not True or
                value.get('continuation_expert_behavior') != behavior or
                'prefix_first_difference' not in value or value['prefix_first_difference'] is not None or
                value.get('suffix_summary', {}).get('exact') is not True):
            raise ValueError('each run must have a matching prefix and continuation replay')
    if (load(moving_dir, 'projected_journal.json') != load(stationary_dir, 'projected_journal.json') or
            moving['source_prefix'] != stationary['source_prefix']):
        raise ValueError('recorded prefix journal or samples differ')
    a, b = moving['source_suffix'], stationary['source_suffix']
    if not a or len(a) != len(b):
        raise ValueError('continuations must be nonempty and equal length')
    first = next((i + 1 for i, (x, y) in enumerate(zip(a, b))
                  if x['batch_aux']['state']['control'] != y['batch_aux']['state']['control']), None)
    def position(row):
        return row['batch_aux']['state']['location']
    return {'scope': 'controlled cross-episode expert-variation observation', 'ticks': len(a),
            'prefix_journals_equal': True, 'prefix_samples_equal': True,
            'both_sampled_replays_exact': True, 'first_batch_aux_control_difference': first,
            'moving_control_at_first_difference': a[first - 1]['batch_aux']['state']['control'] if first else None,
            'stationary_control_at_first_difference': b[first - 1]['batch_aux']['state']['control'] if first else None,
            'moving_aux_displacement_m': math.dist(position(a[0]), position(a[-1])),
            'stationary_aux_displacement_m': math.dist(position(b[0]), position(b[-1])),
            'final_aux_separation_m': math.dist(position(a[-1]), position(b[-1])),
            'moving_min_ego_aux_center_distance_m': min(row['batch_aux']['ego_center_distance_m'] for row in a),
            'stationary_min_ego_aux_center_distance_m': min(row['batch_aux']['ego_center_distance_m'] for row in b),
            'limitations': ['separate fresh episodes, not branches from a restored live checkpoint',
                'matching prefix observations do not establish all hidden simulator or TM state',
                'synthetic road membership and manually controlled ego are not a benchmark event',
                'sampled center distances do not establish collision outcomes']}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--moving', type=Path, required=True)
    p.add_argument('--stationary', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    result = compare(args.moving, args.stationary)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()

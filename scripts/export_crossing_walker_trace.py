#!/usr/bin/env python3
"""Extract one observed walker trajectory; this is not a replay checkpoint."""
import argparse
import json
from pathlib import Path


def extract(records, actor_id):
    begins = [r for r in records if r.get('kind') == 'walker_control_begin' and r.get('actor_id') == actor_id]
    ends = [r for r in records if r.get('kind') == 'walker_control_end']
    controls = []
    for begin in begins:
        matches = [r for r in ends if r.get('call_id') == begin.get('call_id')]
        if (len(matches) != 1 or matches[0].get('actor_id') != actor_id or
                matches[0].get('error') is not None or matches[0].get('returned_none') is not True or
                type(begin.get('sequence')) is not int or type(matches[0].get('sequence')) is not int or
                matches[0]['sequence'] <= begin['sequence']):
            raise ValueError('incomplete or failed walker control')
        controls.append({'begin': begin, 'end': matches[0]})
    samples = []
    for row in records:
        if row.get('kind') != 'frame':
            continue
        matches = [a for a in row.get('actors', []) if a.get('id') == actor_id]
        if len(matches) > 1:
            raise ValueError('duplicate actor in frame')
        if matches:
            samples.append({'frame': row['frame'], 'actor': matches[0]})
    if not controls or not samples or len({s['frame'] for s in samples}) != len(samples):
        raise ValueError('missing or duplicate walker observations')
    types = {s['actor'].get('type') for s in samples}
    if len(types) != 1 or not isinstance(next(iter(types)), str) or not next(iter(types)).startswith('walker.'):
        raise ValueError('actor identity is not a unique walker type')
    return {'schema': 'feedback-crossing-walker-observation-v1', 'actor_id': actor_id,
            'actor_type': next(iter(types)), 'samples': samples, 'control_calls': controls,
            'replayable': False, 'limitations': ['observations do not capture hidden walker or scenario state',
                                                  'recorded frames and calls are not an atomic replay journal']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--actor-id', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with args.trace.open() as stream:
        data = extract([json.loads(line) for line in stream], args.actor_id)
    args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    print('exported {} walker samples and {} control calls'.format(len(data['samples']), len(data['control_calls'])))


if __name__ == '__main__':
    main()

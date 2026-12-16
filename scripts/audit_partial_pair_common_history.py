#!/usr/bin/env python3
"""Audit observed nearby physical state before a diagnostic PDM handoff."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.partial_pair_common_history import compare_sample


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--probe', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--radius-m', type=float, default=60.)
    args = p.parse_args()
    if not math.isfinite(args.radius_m) or args.radius_m <= 0:
        raise ValueError('radius must be positive and finite')
    pair_raw, probe_raw = args.pair.read_bytes(), args.probe.read_bytes()
    pair, probe = json.loads(pair_raw), json.loads(probe_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or pair.get('probe_sha256') != sha(probe_raw) or
            probe.get('status') != 'completed' or probe.get('training_ready') is not False):
        raise ValueError('incompatible pair or probe provenance')
    anchor = pair['candidate_source_frame']
    samples = [s for s in pair['samples'] if s['original_source_frame'] <= anchor]
    if ([s['original_source_frame'] for s in samples] != list(range(anchor-20, anchor+1, 2)) or
            any(abs(s['relative_time_seconds']-(s['original_source_frame']-anchor)*.05) > 1e-8 for s in samples) or
            any(s['reconstructed']['policy'] != 'recorded_source_control' for s in samples[:-1]) or
            samples[-1]['reconstructed']['policy'] != 'pdm'):
        raise ValueError('incomplete or inconsistent history and handoff')
    target_ego_id = probe['ego_spawn']['target_actor_id']
    for sample in samples:
        egos = [a for a in sample['reconstructed']['actor_states'] if a['id'] == target_ego_id]
        if (len(egos) != 1 or egos[0]['type'] != sample['original']['ego_state']['type'] or
                egos[0]['location'] != sample['reconstructed']['ego_state']['location']):
            raise ValueError('target ego observation is missing or inconsistent')
    rows = [compare_sample(s, args.radius_m, target_ego_id) for s in samples]
    metrics = ('position_m', 'rotation_deg', 'velocity_mps', 'angular_velocity_degps', 'acceleration_mps2')
    actors = [a for row in rows for a in row['actors']]
    report = {'scope': 'sampled physical history through PDM handoff, diagnostic only', 'training_ready': False,
              'pair_sha256': sha(pair_raw), 'probe_sha256': sha(probe_raw), 'radius_m': args.radius_m,
              'samples': rows, 'matched_actor_observations': len(actors),
              'max_ego_errors': {key: max(row['ego_errors'][key] for row in rows) for key in metrics},
              'max_actor_errors': {key: max((row[key] for row in actors), default=None) for key in metrics},
              'unmatched_frames': sum(bool(row['unmatched_source'] or row['unmatched_target']) for row in rows),
              'actor_type_mismatches': sum(not row['type_match'] for row in actors),
              'limitations': ['source actor observations are radius-limited before this comparison',
                  'actor identity mapping is observational and reads are not atomic',
                  'history was reconstructed by applying recorded controls; handoff is before PDM control takes effect',
                  'traffic lights, static geometry, sensor noise and hidden scenario state need separate validation',
                  'this is not an acceptance gate or evidence for other events']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: report[key] for key in ('matched_actor_observations', 'max_ego_errors',
                                                   'max_actor_errors', 'unmatched_frames', 'actor_type_mismatches')}))


if __name__ == '__main__':
    main()

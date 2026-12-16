"""Compare sampled scenario evolution in two replays of the same source."""
from .benchmark_scenario_inventory_compare import compare_scenario_inventories


def compare_replay_scenario_series(left, left_settings, right, right_settings, *, start, end, stride):
    if any(type(x) is not int for x in (start, end, stride)) or start < 0 or end < start or stride < 1:
        raise ValueError('invalid sampling interval')
    if (end-start) // stride >= 1000:
        raise ValueError('sampling interval too large')
    digest = left_settings.get('control_replay_source_sha256')
    if (not isinstance(digest, str) or len(digest) != 64 or
            any(c not in '0123456789abcdef' for c in digest) or
            digest != right_settings.get('control_replay_source_sha256')):
        raise ValueError('replays do not identify the same source trace')
    expected = list(range(start, end + 1, stride))

    def collect(records):
        samples, markers = {}, {}
        for row in records:
            kind, frame = row.get('kind'), row.get('source_frame')
            if kind == 'replay_scenario_series':
                if frame in samples:
                    raise ValueError('duplicate scenario sample')
                samples[frame] = row
            if kind in ('replayed_control', 'diagnostic_pdm_control'):
                if frame in markers:
                    raise ValueError('duplicate control marker')
                markers[frame] = row
        if sorted(samples) != expected:
            raise ValueError('scenario series has missing or unexpected source frames')
        for frame in expected:
            sample, marker = samples[frame], markers.get(frame)
            if marker is None or type(sample.get('frame')) is not int or sample.get('frame') != marker.get('frame'):
                raise ValueError('scenario sample is not aligned with its control marker')
        if any(samples[y]['frame'] - samples[x]['frame'] != y-x for x, y in zip(expected, expected[1:])):
            raise ValueError('scenario sample frame mapping is not consecutive')
        return samples, markers

    a, am = collect(left)
    b, bm = collect(right)
    comparisons = []
    for frame in expected:
        comparison = compare_scenario_inventories(a[frame]['inventory'], b[frame]['inventory'])
        comparisons.append({'source_frame': frame, 'left_frame': a[frame]['frame'], 'right_frame': b[frame]['frame'],
                            'left_control_kind': am[frame]['kind'], 'right_control_kind': bm[frame]['kind'],
                            'comparison': comparison})
    return {'scope': 'sampled scenario evolution in two replays, diagnostic only',
            'source_trace_sha256': digest, 'sample_frames': expected, 'comparisons': comparisons,
            'frames_with_observed_differences': [r['source_frame'] for r in comparisons
                                                 if not r['comparison']['compared_fields_match']],
            'scenario_state_validated': False, 'training_ready': False,
            'limitations': ['compared runs may use different ego controls, so differences can be legitimate responses',
                            'tree observations are partial and may race scenario worker or callbacks',
                            'matching sampled observations does not prove complete state or continuity between samples']}

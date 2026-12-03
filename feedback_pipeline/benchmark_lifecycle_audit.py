"""Audit observed benchmark actor coverage without inferring replayable lifecycle."""
from collections import Counter, defaultdict


def _category(type_id):
    if type_id.startswith('vehicle.'):
        return 'vehicle'
    if type_id.startswith('walker.pedestrian.'):
        return 'walker'
    if type_id.startswith('static.prop.'):
        return 'prop'
    return 'other'


def audit_lifecycle(records, frames, settings):
    """Summarize snapshot membership and the limited instrumented spawn results.

    A matching actor ID is only correlation within this trace. Snapshot
    membership changes are not evidence that a spawn or destruction occurred.
    Caller must validate trace integrity with benchmark_trace_compare.read_trace.
    """
    if not frames:
        raise ValueError('no frames')
    observed, appearances, disappearances, gaps = {}, [], [], []
    previous = None
    identities = {}
    for index, frame in enumerate(frames):
        if index and frame['frame'] != frames[index - 1]['frame'] + 1:
            gaps.append({'after': frames[index - 1]['frame'], 'before': frame['frame']})
        current = {}
        for actor in frame['actors']:
            actor_id = actor['id']
            if actor_id in current:
                raise ValueError('duplicate actor id within snapshot')
            identity = (actor['type'], actor['role'])
            if actor_id in identities and identities[actor_id] != identity:
                raise ValueError('actor identity changed within trace')
            identities[actor_id] = identity
            current[actor_id] = actor
            observed.setdefault(actor_id, {'first_frame': frame['frame'], 'type': actor['type'],
                                           'role': actor['role'], 'first_offset': frame['offset']})
        if previous is not None:
            for actor_id in sorted(current.keys() - previous.keys()):
                appearances.append({'id': actor_id, 'frame': frame['frame'], 'offset': frame['offset'],
                                    'type': current[actor_id]['type']})
            for actor_id in sorted(previous.keys() - current.keys()):
                disappearances.append({'id': actor_id, 'frame': frame['frame'], 'offset': frame['offset'],
                                       'type': previous[actor_id]['type']})
        previous = current
    spawn_rows = [row for row in records if row.get('kind') == 'spawn_result']
    successful = [row for row in spawn_rows if row.get('actor_id') is not None]
    results = defaultdict(list)
    for row in successful:
        results[row['actor_id']].append(row)
    initial = set(actor['id'] for actor in frames[0]['actors'])
    later = set(observed) - initial
    matched = later & results.keys()
    observations = []
    for actor_id in sorted(later):
        actor = observed[actor_id]
        matched_rows = results.get(actor_id, [])
        observations.append({'id': actor_id, **actor, 'spawn_result_frames': [r.get('frame') for r in matched_rows],
                             'spawn_result_actor_types': [r.get('actor_type') for r in matched_rows]})
    categories = Counter(_category(row['type']) for row in observed.values())
    later_categories = Counter(_category(observed[actor_id]['type']) for actor_id in later)
    matched_categories = Counter(_category(observed[actor_id]['type']) for actor_id in matched)
    return {
        'scope': 'observed benchmark trace actor lifecycle audit',
        'replayable_journal': False,
        'route': settings.get('scenario'),
        'frames': {'first': frames[0]['frame'], 'last': frames[-1]['frame'], 'count': len(frames),
                   'nonconsecutive_intervals': gaps,
                   'racing_snapshots': sum(frame.get('end_frame') != frame['frame'] for frame in frames),
                   'snapshots_with_failures': sum(bool(frame.get('failures')) for frame in frames),
                   'snapshot_failure_count': sum(len(frame.get('failures', [])) for frame in frames)},
        'observations': {'unique_actor_ids': len(observed), 'initial_actor_ids': len(initial),
                         'later_first_observed_actor_ids': len(later), 'category_counts': dict(sorted(categories.items())),
                         'later_category_counts': dict(sorted(later_categories.items())),
                         'appearance_events': len(appearances), 'disappearance_events': len(disappearances),
                         'reappearing_actor_ids': sum(sum(row['id'] == actor_id for row in appearances) > 1 or
                            (actor_id in initial and any(row['id'] == actor_id for row in appearances)) for actor_id in observed)},
        'spawn_results': {'attempt_records': sum(row.get('kind') == 'spawn_attempt' for row in records),
                          'result_records': len(spawn_rows), 'successful_result_records': len(successful),
                          'unsuccessful_result_records': len(spawn_rows)-len(successful),
                          'successful_actor_ids': len(results), 'successful_ids_observed': len(results.keys() & observed.keys()),
                          'successful_ids_not_observed': len(results.keys() - observed.keys()),
                          'later_actor_ids_with_matching_result': len(matched),
                          'later_actor_ids_without_matching_result': len(later-matched),
                          'later_matched_category_counts': dict(sorted(matched_categories.items())),
                          'multiple_results_for_id': sorted(actor_id for actor_id, rows in results.items() if len(rows) > 1)},
        'later_first_observations': observations,
        'appearance_events': appearances, 'disappearance_events': disappearances,
        'limitations': ['only selected vehicle, pedestrian and static prop snapshot actors are included',
            'appearance and disappearance do not prove spawn and destruction',
            'matching actor IDs only correlates a sampled actor with an instrumented result in this episode',
            'not all spawn paths or destruction calls are instrumented; matching results do not prove complete coverage',
            'worker calls can overlap snapshots; result frames bracket observation rather than prove mutation timing',
            'actor attributes, full spawn transforms, TM registration and settings, applied controls and ScenarioRunner state are not captured',
            'trace begins after episode initialization and may miss transient actors and between-frame mutations',
            'race-free sampled frames do not establish atomic or complete simulator state'],
    }

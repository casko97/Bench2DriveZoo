"""Audit recorded-control benchmark replay and locate observed divergence."""
import math

from .benchmark_trace import WEATHER_FIELDS
from .benchmark_trace_compare import compare_traces
from .benchmark_submitted_control_audit import audit_submitted_controls, audit_submitted_control_prefix


def audit_control_replay(source_records, source_frames, source_settings, target_records, target_frames,
                         target_settings, source_sha256):
    if target_settings.get('control_replay_source_sha256') != source_sha256:
        raise ValueError('target replay source digest differs')
    first = target_settings.get('control_replay_source_first_frame')
    last = target_settings.get('control_replay_source_last_frame')
    if type(first) is not int or type(last) is not int or last < first:
        raise ValueError('target replay frame bounds are absent')
    source_commands = {r['frame']: r['submitted_command'] for r in source_records if r.get('kind') == 'submitted_control'}
    target_commands = {r['frame']: r['submitted_command'] for r in target_records if r.get('kind') == 'submitted_control'}
    markers = [r for r in target_records if r.get('kind') == 'replayed_control']
    errors = []
    if not audit_submitted_control_prefix(source_records, source_frames, last)['valid']:
        errors.append('source submitted-control prefix audit failed')
    if not audit_submitted_controls(target_records, target_frames)['valid']:
        errors.append('target submitted-control audit failed')
    if len(markers) != len(target_commands) or len({m.get('frame') for m in markers}) != len(markers):
        errors.append('target commands and replay markers are missing or duplicated')
    for i, marker in enumerate(markers):
        source_frame, target_frame = marker.get('source_frame'), marker.get('frame')
        if source_frame != first+i or marker.get('source_trace_sha256') != source_sha256:
            errors.append('source frame mapping or digest differs at index {}'.format(i))
        if type(target_frame) is not int or (i and
                (type(markers[i-1].get('frame')) is not int or target_frame != markers[i-1]['frame'] + 1)):
            errors.append('target replay frames are not consecutive at index {}'.format(i))
        if source_frame not in source_commands or target_frame not in target_commands or source_commands[source_frame] != target_commands[target_frame]:
            errors.append('submitted control differs at index {}'.format(i))
    completions = [r for r in target_records if r.get('kind') == 'replay_control_complete']
    complete = len(markers) == last-first+1 and len(completions) == 1 and \
        completions[0].get('source_frame') == last and completions[0].get('count') == len(markers)
    if not complete:
        errors.append('planned source control stream did not complete')
    selected = [frame for frame in source_frames if first <= frame['frame'] <= last]
    if not selected or selected[0]['frame'] != first or selected[-1]['frame'] != last:
        raise ValueError('planned source frame range is incomplete')
    comparison = compare_traces(source_records, selected, source_settings, target_records, target_frames, target_settings)
    first_differences = comparison['first_differences']
    source_world = {row['frame']: row for row in selected}
    target_world = {row['frame']: row for row in target_frames}
    # compare_traces pairs world observations by trace offset. Explicitly
    # verify that this is the same alignment as the replay-control markers.
    for i, marker in enumerate(markers):
        a, b = source_world.get(marker.get('source_frame')), target_world.get(marker.get('frame'))
        if a is None or b is None or a.get('offset') != b.get('offset'):
            errors.append('world trace offsets do not align with replay marker at index {}'.format(i))
            break
    for i, marker in enumerate(markers):
        a, b = source_world.get(marker.get('source_frame')), target_world.get(marker.get('frame'))
        wa = a.get('weather') if a else None
        wb = b.get('weather') if b else None
        if not isinstance(wa, dict) or not isinstance(wb, dict) or any(
                key not in wa or key not in wb or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                    for v in (wa.get(key), wb.get(key))) for key in WEATHER_FIELDS):
            first_differences['weather_missing'] = {'offset': i, 'detail': 'weather observations incomplete'}
            break
        changed = {key: [wa[key], wb[key]] for key in WEATHER_FIELDS if abs(wa[key]-wb[key]) > .01}
        if changed:
            first_differences['weather'] = {'offset': i, 'detail': changed}
            break
    paired_actors = 0
    missing_actor_sets = 0
    mismatched_identity = 0
    actor_read_failures = 0
    max_actor_errors = {'position_m': 0.0, 'rotation_deg': 0.0, 'velocity_mps': 0.0,
                        'angular_velocity_degps': 0.0, 'acceleration_mps2': 0.0}
    for marker in markers:
        a, b = source_world.get(marker.get('source_frame')), target_world.get(marker.get('frame'))
        if (a is None or b is None or a.get('end_frame') != a.get('frame') or
                b.get('end_frame') != b.get('frame') or not isinstance(a.get('failures'), list) or
                not isinstance(b.get('failures'), list) or a['failures'] or b['failures']):
            actor_read_failures += 1
            continue
        try:
            aa, bb = {x['id']: x for x in a['actors']}, {x['id']: x for x in b['actors']}
            if len(aa) != len(a['actors']) or len(bb) != len(b['actors']):
                raise ValueError('duplicate actor id')
            if set(aa) != set(bb):
                missing_actor_sets += 1
            for actor_id in aa.keys() & bb.keys():
                x, y = aa[actor_id], bb[actor_id]
                if (x['type'], x['role']) != (y['type'], y['role']):
                    mismatched_identity += 1
                    continue
                for name, field in (('velocity_mps', 'velocity'), ('angular_velocity_degps', 'angular_velocity'),
                                    ('acceleration_mps2', 'acceleration')):
                    max_actor_errors[name] = max(max_actor_errors[name], math.dist(x[field], y[field]))
                max_actor_errors['position_m'] = max(max_actor_errors['position_m'],
                    math.dist(x['transform']['location'], y['transform']['location']))
                max_actor_errors['rotation_deg'] = max(max_actor_errors['rotation_deg'],
                    max(abs((u-v+180)%360-180) for u, v in zip(x['transform']['rotation'], y['transform']['rotation'])))
                paired_actors += 1
        except (KeyError, TypeError, ValueError):
            actor_read_failures += 1
    earliest = min((value['offset'] for value in first_differences.values()), default=None)
    return {'scope': 'fresh benchmark with recorded controls; not a checkpoint reconstruction or acceptance',
            'source_first_frame': first, 'source_last_frame': last, 'markers': len(markers),
            'planned_controls': last-first+1, 'control_stream_complete': complete, 'control_errors': errors,
            'earliest_observed_difference_offset': earliest,
            'earliest_categories': sorted(name for name, value in first_differences.items() if value['offset'] == earliest),
            'earliest_difference_scope': 'frame and sensor categories only; worker and spawn differences are reported separately',
            'same_id_actor_observations': {'pairs': paired_actors, 'frames_with_different_id_sets': missing_actor_sets,
                'id_type_role_mismatches': mismatched_identity, 'read_failures': actor_read_failures,
                'maximum_errors': max_actor_errors,
                'note': 'matching episode-local IDs, types and roles are observational, not proof of identity'},
            'comparison': comparison,
            'limitations': ['scenario, actor lifecycle and hidden simulator state were not restored',
                            'frame-relative comparisons do not prove actor identity or simulator determinism']}

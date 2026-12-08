"""Validate the controlled synthetic callback against captured source frames."""
import math
import re

from .controlled_reactive_boundary import SCHEMA, digest, validate_boundary


def candidate_filenames(report):
    """Accept only known local candidate names, with no duplicates or path traversal."""
    entries = report.get('trigger_candidates')
    if not isinstance(entries, list) or not entries or any(not isinstance(item, dict) for item in entries):
        raise ValueError('invalid controlled candidate file list')
    names = [entry.get('file') for entry in entries]
    if (any(not isinstance(name, str) or not (name in ('controlled_boundary.json', 'earlier_controlled_boundary.json')
            or re.fullmatch(r'controlled_boundary_offset_[1-7]\.json', name)
            or re.fullmatch(r'controlled_boundary_prefix_(?:[2-3][0-9]|40)\.json', name)
            or re.fullmatch(r'controlled_boundary_continuation_(?:[1-9]|[1-9][0-9]|1[0-9]{2}|200)\.json', name)) for name in names)
            or len(set(names)) != len(names)):
        raise ValueError('invalid controlled candidate file list')
    return names


def audit_synthetic_trigger(report, event, boundary, source_rows, prefix_count, candidate_records=None):
    boundary = validate_boundary(boundary)
    scopes = ('synthetic callback with one explicitly captured controlled candidate',
              'synthetic callback with explicitly captured controlled candidates')
    if (boundary['schema'] != SCHEMA or report.get('trigger_scope') not in scopes or
            not isinstance(event, dict) or event.get('type') != 'outside_route_lanes_infraction' or
            event.get('route', {}).get('synthetic') is not True or
            event.get('evidence', {}).get('details', {}).get('synthetic') is not True):
        raise ValueError('not an explicitly synthetic timed trigger')
    selected = event.get('_checkpoint', {})
    expected_digest = report.get('selected_boundary_sha256', report.get('controlled_boundary_sha256'))
    if (not isinstance(selected, dict) or selected.get('status') != 'captured' or
            selected.get('sha256') != digest(boundary) or selected.get('sha256') != expected_digest or
            selected.get('frame') != boundary['frame'] or selected.get('episode_id') != boundary['episode_id'] or
            report.get('trigger_selected_frame') != boundary['frame'] or
            event.get('frame') != report.get('trigger_frame')):
        raise ValueError('synthetic trigger selected boundary metadata differs')
    if (type(prefix_count) is not int or prefix_count < 1 or len(source_rows) <= prefix_count or
            source_rows[prefix_count - 1]['frame'] != boundary['frame'] or
            source_rows[prefix_count - 1]['elapsed_seconds'] != boundary['elapsed_seconds']):
        raise ValueError('selected boundary is not the recorded prefix boundary')
    matches = [row for row in source_rows if row['frame'] == event['frame']]
    if len(matches) != 1 or event['frame'] <= boundary['frame']:
        raise ValueError('synthetic trigger frame is absent or precedes the boundary')
    trigger_time = matches[0]['elapsed_seconds']
    actual = trigger_time - boundary['elapsed_seconds']
    values = (trigger_time, actual, selected.get('trigger_time_seconds'), selected.get('simulation_time_seconds'),
              selected.get('actual_before_seconds'), event.get('simulation_time_seconds'),
              report.get('trigger_actual_before_seconds'), report.get('trigger_requested_before_seconds'))
    if (any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
            report['trigger_requested_before_seconds'] < 0 or actual + 1e-6 < report['trigger_requested_before_seconds'] or
            any(abs(value - trigger_time) > 1e-6 for value in (selected['trigger_time_seconds'], event['simulation_time_seconds'])) or
            abs(selected['simulation_time_seconds'] - boundary['elapsed_seconds']) > 1e-6 or
            abs(selected['actual_before_seconds'] - actual) > 1e-6 or
            abs(report['trigger_actual_before_seconds'] - actual) > 1e-6):
        raise ValueError('synthetic trigger timing differs from source frames')
    candidates = report.get('trigger_candidates')
    if candidates is None:
        candidates = [{'frame': boundary['frame'], 'elapsed_seconds': boundary['elapsed_seconds'],
                       'sha256': digest(boundary), 'file': 'controlled_boundary.json'}]
        candidate_records = {'controlled_boundary.json': boundary}
    if not isinstance(candidates, list) or not candidates or not isinstance(candidate_records, dict):
        raise ValueError('missing controlled candidate records')
    checked = []
    for candidate in candidates:
        if (not isinstance(candidate, dict) or set(candidate) != {'frame', 'elapsed_seconds', 'sha256', 'file'} or
                candidate['file'] not in candidate_records):
            raise ValueError('invalid controlled candidate metadata')
        value = validate_boundary(candidate_records[candidate['file']])
        matching = [row for row in source_rows if row['frame'] == candidate['frame']]
        if (value['schema'] != SCHEMA or value['episode_id'] != boundary['episode_id'] or
                value['frame'] != candidate['frame'] or value['elapsed_seconds'] != candidate['elapsed_seconds'] or
                digest(value) != candidate['sha256'] or len(matching) != 1 or
                matching[0]['elapsed_seconds'] != candidate['elapsed_seconds'] or
                (checked and candidate['frame'] <= checked[-1]['frame'])):
            raise ValueError('controlled candidate does not match recorded source')
        checked.append(candidate)
    eligible = [candidate for candidate in checked if candidate['frame'] <= event['frame'] and
                candidate['elapsed_seconds'] <= trigger_time - report['trigger_requested_before_seconds'] + 1e-9]
    if not eligible or eligible[-1]['sha256'] != selected['sha256']:
        raise ValueError('trigger did not select the latest eligible candidate')
    return {'synthetic': True, 'trigger_frame': event['frame'], 'boundary_frame': boundary['frame'],
            'requested_before_seconds': report['trigger_requested_before_seconds'], 'actual_before_seconds': actual,
            'selected_sha256': selected['sha256'], 'candidate_count': len(checked)}

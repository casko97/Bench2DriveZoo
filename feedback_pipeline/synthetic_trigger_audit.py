"""Validate the controlled synthetic callback against captured source frames."""
import math

from .controlled_reactive_boundary import SCHEMA, digest, validate_boundary


def audit_synthetic_trigger(report, event, boundary, source_rows, prefix_count):
    boundary = validate_boundary(boundary)
    if (boundary['schema'] != SCHEMA or report.get('trigger_scope') !=
            'synthetic callback with one explicitly captured controlled candidate' or
            not isinstance(event, dict) or event.get('type') != 'outside_route_lanes_infraction' or
            event.get('route', {}).get('synthetic') is not True or
            event.get('evidence', {}).get('details', {}).get('synthetic') is not True):
        raise ValueError('not an explicitly synthetic timed trigger')
    selected = event.get('_checkpoint', {})
    if (not isinstance(selected, dict) or selected.get('status') != 'captured' or
            selected.get('sha256') != digest(boundary) or selected.get('sha256') != report.get('controlled_boundary_sha256') or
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
    return {'synthetic': True, 'trigger_frame': event['frame'], 'boundary_frame': boundary['frame'],
            'requested_before_seconds': report['trigger_requested_before_seconds'], 'actual_before_seconds': actual,
            'selected_sha256': selected['sha256'], 'candidate_count': 1}

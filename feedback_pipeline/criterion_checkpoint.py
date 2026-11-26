"""Load the controlled criterion experiment's checkpoint and reference safely."""
import hashlib
import json
from pathlib import Path


def load_criterion_checkpoint(source):
    source = Path(source)
    report = json.loads((source / 'report.json').read_text())
    if not isinstance(report, dict) or report.get('failure') is not None:
        raise ValueError('source criterion experiment did not succeed')
    events = report.get('events')
    if (not isinstance(events, list) or len(events) != 1 or not isinstance(events[0], dict) or
            events[0].get('type') != 'outside_route_lanes_infraction' or
            type(report.get('actual_criterion_events')) is not int or report['actual_criterion_events'] < 1 or
            type(report.get('accepted_triggers')) is not int or report['accepted_triggers'] != 1 or
            not isinstance(events[0].get('checkpoint'), dict) or events[0]['checkpoint'].get('status') != 'captured'):
        raise ValueError('source must contain one successful real criterion event')
    data = (source / 'selected_checkpoint.json').read_bytes()
    if hashlib.sha256(data).hexdigest() != events[0]['checkpoint'].get('sha256'):
        raise ValueError('checkpoint digest differs from event')
    reference_data = (source / 'selected_reference.json').read_bytes()
    if hashlib.sha256(reference_data).hexdigest() != report.get('selected_reference_sha256'):
        raise ValueError('selected observation digest differs from report')
    recipe, reference = json.loads(data), json.loads(reference_data)
    if (not isinstance(recipe, dict) or not isinstance(reference, dict) or
            set(reference) != {'state', 'navigation'} or not all(isinstance(value, dict) for value in reference.values())):
        raise ValueError('invalid checkpoint or observation')
    try:
        json.dumps((recipe, reference), allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ValueError('invalid checkpoint or observation') from exc
    return report, events[0], recipe, reference

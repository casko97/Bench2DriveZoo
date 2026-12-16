"""Experimental restoration of two crossing requests on an isolated blackboard."""
import math

from .background_inventory_observation import _waypoint


def restore_crossing_requests(board, observed, world_map, *, tolerance=0.001):
    import py_trees
    if type(board) is not py_trees.blackboard.Blackboard or not isinstance(observed, dict):
        raise ValueError('unsupported blackboard observation')
    if (observed.get('status') != 'observed' or 'leave_space_in_front' not in observed or
            'leave_crossing_space' not in observed or type(tolerance) not in (int, float) or
            not math.isfinite(tolerance) or tolerance <= 0):
        raise ValueError('crossing requests were not observed or tolerance is invalid')
    keys = ('BA_LeaveSpaceInFront', 'BA_LeaveCrossingSpace')
    if any(board.get(key) is not None for key in keys):
        raise ValueError('target has pending crossing requests')
    space = observed.get('leave_space_in_front')
    if space is not None and (type(space) not in (int, float) or not math.isfinite(space) or space < 0):
        raise ValueError('invalid pending leave-space request')
    row = observed.get('leave_crossing_space')
    waypoint = None
    if row is not None:
        if not isinstance(row, dict):
            raise ValueError('invalid crossing waypoint')
        try:
            if (any(type(row[k]) is not int for k in ('road_id', 'lane_id', 'section_id')) or
                    type(row['s']) not in (int, float) or not math.isfinite(row['s']) or
                    any(not isinstance(row[k], list) or len(row[k]) != 3 or
                        any(type(x) not in (int, float) or not math.isfinite(x) for x in row[k])
                        for k in ('location', 'rotation'))):
                raise ValueError('invalid crossing waypoint values')
            waypoint = world_map.get_waypoint_xodr(row['road_id'], row['lane_id'], row['s'])
            actual = _waypoint(waypoint)
            if (actual is None or any(actual[k] != row[k] for k in ('road_id', 'lane_id', 'section_id')) or
                    abs(actual['s'] - row['s']) > tolerance or
                    math.dist(actual['location'], row['location']) > tolerance or
                    any(abs(a-b) > tolerance for a, b in zip(actual['rotation'], row['rotation']))):
                raise ValueError('crossing waypoint differs')
        except (KeyError, TypeError, AttributeError) as exc:
            raise ValueError('invalid crossing waypoint') from exc
    board.set(keys[0], space)
    board.set(keys[1], waypoint)
    return {'training_ready': False, 'scope': 'two request values only; effects and worker state are not restored'}

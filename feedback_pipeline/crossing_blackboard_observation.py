"""Read crossing background requests without mutating ScenarioRunner state."""
import math

from .background_inventory_observation import _waypoint


def observe_crossing_requests(board):
    import py_trees
    if type(board) is not py_trees.blackboard.Blackboard:
        raise ValueError('unsupported ScenarioRunner blackboard')
    space = board.get('BA_LeaveSpaceInFront')
    crossing = board.get('BA_LeaveCrossingSpace')
    if space is not None and (type(space) not in (int, float) or not math.isfinite(space)):
        raise ValueError('unsupported pending leave-space request')
    return {'status': 'observed', 'leave_space_in_front': space,
            'leave_crossing_space': _waypoint(crossing) if crossing is not None else None,
            'scope': 'two request values only; not a complete background or blackboard snapshot',
            'limitations': ['reads are not atomic with the scenario worker',
                            'consumed requests and their effects cannot be inferred from empty values']}

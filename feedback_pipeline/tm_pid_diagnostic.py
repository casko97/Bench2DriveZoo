"""Select physical-vehicle PID observations for a partial TM experiment."""
import json
import math
from pathlib import Path


def select_pid_entries(path, frame, source_ids):
    """Select the state stored after each actor's decision at the source frame.

    The trace is observational and is not an atomic TM checkpoint. The caller
    must independently bind it to the source run and map target actor IDs.
    """
    if (type(frame) is not int or frame < 0 or not isinstance(source_ids, list) or not source_ids or
            any(type(i) is not int or i < 1 for i in source_ids) or len(set(source_ids)) != len(source_ids)):
        raise ValueError('invalid PID source frame or actors')
    found = {}
    with Path(path).open() as stream:
        for line in stream:
            row = json.loads(line)
            if not isinstance(row, dict):
                raise ValueError('invalid TM trace row')
            ident = row.get('actor_id')
            if row.get('frame') != frame or ident not in source_ids:
                continue
            if ident in found:
                raise ValueError('duplicate PID decision at source frame')
            values = [row.get(k) for k in ('angular_deviation', 'velocity_deviation', 'steer')]
            if (any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
                    not -1 <= values[2] <= 1):
                raise ValueError('incomplete or invalid PID decision')
            found[ident] = values
    if set(found) != set(source_ids):
        raise ValueError('missing PID decision at source frame')
    return found

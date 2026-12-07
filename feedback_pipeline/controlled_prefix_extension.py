"""Extend the settled tail of a restricted controlled lifecycle plan."""
import copy


def extend_prefix(journal, extra_ticks):
    if (type(extra_ticks) is not int or not 0 <= extra_ticks <= 20 or not isinstance(journal, dict) or
            not isinstance(journal.get('frames'), list) or not journal['frames']):
        raise ValueError('invalid controlled prefix extension')
    frames = journal['frames']
    if (not isinstance(frames[-1], dict) or set(frames[-1]) != {'events', 'control'} or
            frames[-1]['events'] or not isinstance(frames[-1]['control'], dict)):
        raise ValueError('controlled prefix must end in an event-free control')
    result = copy.deepcopy(journal)
    for _ in range(extra_ticks):
        result['frames'].append({'events': [], 'control': copy.deepcopy(frames[-1]['control'])})
    return result

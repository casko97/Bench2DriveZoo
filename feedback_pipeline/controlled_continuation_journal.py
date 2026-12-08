"""Check a projected controlled continuation against its source observations."""


def validate_extended_journal(prefix, extended, rows, requested_controls):
    if (not isinstance(prefix, dict) or not isinstance(extended, dict) or
            prefix.get('schema') != 'controlled-tm-settings-batch-prefix-v2' or
            prefix.get('replayable_benchmark_journal') is not False or
            {key: value for key, value in prefix.items() if key != 'frames'} !=
            {key: value for key, value in extended.items() if key != 'frames'} or
            not isinstance(prefix.get('frames'), list) or not isinstance(extended.get('frames'), list) or
            not isinstance(rows, list) or not isinstance(requested_controls, list) or
            not rows or len(rows) != len(requested_controls) or
            extended['frames'][:len(prefix['frames'])] != prefix['frames'] or
            len(extended['frames']) != len(prefix['frames']) + len(rows)):
        raise ValueError('extended journal does not contain the original controlled prefix')
    for frame, row, control in zip(extended['frames'][len(prefix['frames']):], rows, requested_controls):
        if (not isinstance(frame, dict) or set(frame) != {'events', 'control', 'speed_updates', 'tm_settings', 'batch_aux_speed'} or
                frame['events'] or frame['tm_settings'] or frame['control'] != control or
                not isinstance(row, dict) or not isinstance(row.get('batch_aux'), dict) or
                frame['speed_updates'] != [{'label': 'traffic_new', 'speed': row.get('desired_speed')}] or
                frame['batch_aux_speed'] != row['batch_aux'].get('desired_speed')):
            raise ValueError('continuation journal differs from recorded controls or road-speed calls')
    return {'prefix_ticks': len(prefix['frames']), 'continuation_ticks': len(rows)}

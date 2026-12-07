"""Validate the narrow bridge from an earlier controlled boundary."""
import copy
import math

from .controlled_reactive_boundary import validate_boundary


def prepare_bridge(earlier, later):
    earlier, later = validate_boundary(earlier), validate_boundary(later)
    old, full = earlier['journal']['frames'], later['journal']['frames']
    if (earlier['episode_id'] != later['episode_id'] or earlier['frame'] >= later['frame'] or
            earlier.get('elapsed_seconds', -1) < 0 or later.get('elapsed_seconds', -1) <= earlier.get('elapsed_seconds', -1) or
            {k: v for k, v in earlier['journal'].items() if k != 'frames'} !=
            {k: v for k, v in later['journal'].items() if k != 'frames'} or
            any(earlier[k] != later[k] for k in ('initial_weather', 'fixed_props', 'identity', 'actor_attributes')) or
            len(old) >= len(full) or full[:len(old)] != old or
            later['frame'] - earlier['frame'] != len(full) - len(old) or
            earlier['source_actor_ids'] != later['source_actor_ids'] or
            earlier['auxiliary_actor_id'] != later['auxiliary_actor_id'] or
            earlier['source_prefix'] != later['source_prefix'][:len(old)]):
        raise ValueError('earlier boundary is not a prefix of the later boundary')
    bridge = full[len(old):]
    for frame in bridge:
        if (not isinstance(frame, dict) or set(frame) != {'events', 'control', 'speed_updates', 'tm_settings', 'batch_aux_speed'} or
                frame['events'] or frame['tm_settings'] or not isinstance(frame['control'], dict) or
                not isinstance(frame['speed_updates'], list) or len(frame['speed_updates']) != 1 or
                not isinstance(frame['speed_updates'][0], dict) or
                set(frame['speed_updates'][0]) != {'label', 'speed'} or
                frame['speed_updates'][0].get('label') != 'traffic_new' or
                any(type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 90
                    for value in (frame['speed_updates'][0].get('speed'), frame['batch_aux_speed']))):
            raise ValueError('intervening mutations exceed controlled road-speed replay')
    return {'controls': [copy.deepcopy(frame['control']) for frame in bridge],
            'traffic_speeds': [frame['speed_updates'][0]['speed'] for frame in bridge],
            'auxiliary_speeds': [frame['batch_aux_speed'] for frame in bridge],
            'expected_samples': copy.deepcopy(later['source_prefix'][len(old):])}

"""Align a controlled VAD source to an earlier PDM takeover boundary."""
import copy
import math

from .controlled_control_observation import observe_control
from .controlled_earlier_replay import prepare_bridge
from .controlled_vad_policy import journalable_vad_control


def selected_source_rows(source, replay, selected_prefix, source_prefix, continuation_ticks):
    if (type(selected_prefix) is not int or type(source_prefix) is not int or type(continuation_ticks) is not int or
            selected_prefix < 1 or source_prefix < selected_prefix or continuation_ticks < 1 or
            len(replay) != selected_prefix + continuation_ticks or len(source) < len(replay) or
            len(source) < source_prefix):
        raise ValueError('invalid earlier source comparison window')
    if ([row['phase'] for row in source] != ['prefix'] * source_prefix + ['continuation'] * (len(source) - source_prefix) or
            [row['phase'] for row in replay] != ['prefix'] * selected_prefix + ['continuation'] * continuation_ticks):
        raise ValueError('source or replay phases do not match selected boundary')
    return source[:len(replay)]


def continuation_candidate_rows(source, replay, selected_prefix, source_prefix, continuation_ticks):
    """Align a later candidate without relabeling the original source phases."""
    if (type(selected_prefix) is not int or type(source_prefix) is not int or type(continuation_ticks) is not int or
            source_prefix < 1 or selected_prefix <= source_prefix or continuation_ticks < 1 or
            len(source) != len(replay) or len(replay) != selected_prefix + continuation_ticks):
        raise ValueError('invalid continuation candidate comparison window')
    phases = ['prefix'] * source_prefix + ['continuation'] * (len(source) - source_prefix)
    if [row['phase'] for row in source] != phases or [row['phase'] for row in replay] != phases:
        raise ValueError('continuation candidate observation phases differ')
    return source


def align_source(earlier, later, source_suffix, decisions, source_observations, trace, prefix_road_percentages, ticks):
    bridge = prepare_bridge(earlier, later)
    start = len(earlier['journal']['frames'])
    end = len(later['journal']['frames'])
    gap = end - start
    if (type(ticks) is not int or ticks < gap or len(source_suffix) < ticks - gap or
            len(decisions) < start - 1 + ticks or len(source_observations) < ticks - gap or
            not isinstance(trace, dict) or len(trace.get('ticks', [])) < end or
            len(prefix_road_percentages) < end):
        raise ValueError('insufficient source history or continuation for earlier takeover')
    actions = [copy.deepcopy(row['action']) for row in decisions[start - 1:start - 1 + ticks]]
    rows, controls = [], []
    for offset, sample in enumerate(bridge['expected_samples']):
        index = start + offset
        frame = later['journal']['frames'][index]
        tick = trace['ticks'][index]
        batch = tick['control_batch']
        action = actions[offset]
        if (journalable_vad_control(action) != frame['control'] or batch['requested_control'] != frame['control'] or
                decisions[index - 1]['frame'] != batch['frame_before'] or
                batch['frame_after_tick'] != batch['frame_before'] + 1 or batch['response_errors'] != ['']):
            raise ValueError('intervening VAD action or control-batch evidence differs')
        controls.append(observe_control(batch['frame_before'], batch['frame_after_tick'], action, batch['observed_control']))
        state = sample['boundary']
        expert, traffic = state['vehicles']['expert'], state['vehicles']['traffic_new']
        auxiliary = copy.deepcopy(sample['batch_aux'])
        auxiliary['desired_speed'] = frame['batch_aux_speed']
        percentages = prefix_road_percentages[index]
        if not isinstance(percentages, dict) or set(percentages) != {'traffic', 'auxiliary'}:
            raise ValueError('missing source road percentages')
        auxiliary['road_percentage'] = percentages['auxiliary']
        auxiliary['ego_center_distance_m'] = sample['batch_aux_expert_center_distance']
        rows.append({'states': {'expert': copy.deepcopy(expert), 'traffic': copy.deepcopy(traffic)},
                     'traffic_control': copy.deepcopy(state['traffic_control']['traffic_new']),
                     'center_distance_m': math.dist(expert['location'], traffic['location']),
                     'provider': {'expert': copy.deepcopy(sample['provider']['expert']),
                                  'traffic': copy.deepcopy(sample['provider']['traffic_new'])},
                     'road_percentage': percentages['traffic'], 'desired_speed': frame['speed_updates'][0]['speed'],
                     'batch_aux': auxiliary})
    rows.extend(copy.deepcopy(source_suffix[:ticks - gap]))
    controls.extend(copy.deepcopy(source_observations[:ticks - gap]))
    if [row['requested'] for row in controls] != actions:
        raise ValueError('selected VAD actions do not match observed control evidence')
    return {'gap_ticks': gap, 'source_suffix': rows, 'actions': actions, 'control_observations': controls}

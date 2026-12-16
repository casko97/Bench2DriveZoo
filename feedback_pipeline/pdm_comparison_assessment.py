"""Conservative diagnostic assessment of a constrained PDM comparison."""
import math
from .pdm_handoff_comparison import PDM_HANDOFF_FIELDS

DEFAULT_TOLERANCES = {'position_m': .05, 'rotation_deg': .5, 'velocity_mps': .05,
                      'angular_velocity_degps': .5, 'acceleration_mps2': 1.0}


def assess_comparisons(reports, tolerances=None):
    limits = dict(DEFAULT_TOLERANCES if tolerances is None else tolerances)
    if (set(limits) != set(DEFAULT_TOLERANCES) or any(type(v) not in (int, float) or
            not math.isfinite(v) or v < 0 for v in limits.values())):
        raise ValueError('invalid PDM diagnostic tolerances')
    names = ('prefix', 'pdm_controls', 'actor_motion', 't_junction', 'triggerer', 'lane',
             'route_completion', 'in_route')
    reasons = []
    if not isinstance(reports, dict) or set(reports) != set(names):
        return {'status': 'incomplete', 'reasons': ['comparison reports missing or unexpected'],
                'tolerances': limits, 'training_ready': False}
    try:
        if any(not isinstance(reports[name], dict) or reports[name].get('training_ready') is not False for name in names):
            raise ValueError('comparison reports lack diagnostic status')
        prefix, control, motion = (reports[name] for name in names[:3])
        candidate = prefix['handoff_source_frame']
        if type(candidate) is not int or type(prefix['prefix_controls']) is not int or prefix['prefix_controls'] < 1:
            raise ValueError('invalid prefix coverage')
        if prefix['source_frame_range'] != [candidate-prefix['prefix_controls'], candidate-1]:
            raise ValueError('prefix does not end at candidate')
        for name in ('background_speed', 'background_tm'):
            item = prefix['streams'][name]
            if (item['source_calls'] != item['target_calls'] or item['differing_frames'] != 0 or
                    item['first_difference'] is not None):
                reasons.append('{} prefix calls differ'.format(name))
        if control['paired_controls'] != 60 or control['control_differences']:
            reasons.append('PDM controls differ or horizon is incomplete')
        handoff = control['pdm_handoff']
        if (handoff['planner_initializations_match'] is not True or handoff['missing_fields'] or
                handoff['differing_fields'] or handoff['compared_fields'] != list(PDM_HANDOFF_FIELDS)):
            reasons.append('observed PDM handoff inputs differ or are incomplete')
        if (motion['paired_frames'] != 60 or motion['control_differences'] or
                [row['source_frame'] for row in motion['frames']] != list(range(candidate, candidate+60))):
            raise ValueError('actor comparison horizon is incomplete')
        matched_count = sum(len(row['matched']) for row in motion['frames'])
        if matched_count < 1 or motion['matched_actor_observations'] != matched_count:
            raise ValueError('matched actor observations are missing or inconsistent')
        if any(row['unmatched_source'] or row['unmatched_target'] for row in motion['frames']):
            reasons.append('dynamic actors could not all be associated')
        for label, metrics in (('actor', motion['max_errors']), ('ego', motion['max_ego_errors']),
                               ('direct ego', control['max_direct_ego_errors'])):
            if not isinstance(metrics, dict) or set(metrics) != set(limits):
                raise ValueError('{} metrics missing'.format(label))
            for key, threshold in limits.items():
                value = metrics[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                    raise ValueError('{} metric invalid'.format(label))
                if value > threshold:
                    reasons.append('{} {} exceeds tolerance'.format(label, key))
        for name in names[3:]:
            samples = reports[name]['samples']
            if [x['benchmark_source_frame'] for x in samples] != list(range(candidate, candidate+60, 10)):
                raise ValueError('{} sampled horizon incomplete'.format(name))
            if name == 't_junction':
                if any(not x['behavior']['compared_fields_match'] or x['behavior']['differences_truncated'] or
                       not x['criteria']['compared_fields_match'] or x['criteria']['differences_truncated'] or
                       x['blocked_differences'] for x in samples):
                    reasons.append('T-junction observed fields differ')
            elif any(x['differences'] for x in samples):
                reasons.append('{} observed fields differ'.format(name))
    except (KeyError, TypeError, ValueError) as exc:
        return {'status': 'incomplete', 'reasons': reasons + [str(exc)], 'tolerances': limits, 'training_ready': False}
    return {'status': 'mismatch' if reasons else 'observed_checks_passed', 'reasons': reasons,
            'tolerances': limits, 'training_ready': False,
            'limitations': ['compares only recorded fields of the supported partial scenario',
                'actor association is observational and some scenario state is unobserved',
                'does not establish complete reconstruction, safety or dataset compatibility',
                'weather and pixel equality are not acceptance requirements']}

from types import SimpleNamespace
import copy
import pytest
from feedback_pipeline.benchmark_event_source_bundle import build_event_source_bundle


def inputs():
    controls = {'steer': 0., 'throttle': .5, 'brake': 0., 'gear': 0,
                'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    records, world, frames = [], [], []
    for number in (10, 11, 12):
        records += [{'kind': 'observation', 'frame': number, 'policy_command': controls},
                    {'kind': 'submitted_control', 'frame': number, 'policy_command': controls,
                     'submitted_command': controls}]
        world.append({'frame': number, 'elapsed_seconds': number * .05})
        if number >= 11:
            frames.append(SimpleNamespace(id='f{}'.format(number), run_id='run', frame_number=number,
                simulation_time_seconds=number * .05,
                policy_context={'policy_command': controls, 'benchmark_submitted_command': controls}))
    anchor = SimpleNamespace(kind='anchor', id='anchor', trigger_id='trigger', frame_id='f11')
    trigger = SimpleNamespace(kind='trigger', id='trigger', run_id='run', frame_id='f12')
    window = SimpleNamespace(kind='event_window', id='window', trigger_id='trigger', status='complete',
                             frame_ids=['f11', 'f12'])
    return [records, world, {}, anchor, trigger, window, frames, {'candidate_frame': 11}, 'a' * 64]


def test_bundle_aligns_all_window_commands_and_preserves_full_prefix():
    args = inputs()
    bundle = build_event_source_bundle(*args)
    assert [row['frame'] for row in bundle['ticks']] == [10, 11, 12]
    assert bundle['candidate_frame'] == 11 and bundle['trigger_frame'] == 12
    assert bundle['replayable'] is False
    bad = copy.deepcopy(args)
    bad[6][0].policy_context['benchmark_submitted_command'] = dict(bad[6][0].policy_context['benchmark_submitted_command'], throttle=.9)
    with pytest.raises(ValueError, match='disagree'):
        build_event_source_bundle(*bad)


def test_bundle_rejects_missing_prefix_control_and_candidate_mismatch():
    args = inputs()
    args[0] = [row for row in args[0] if not (row['kind'] == 'submitted_control' and row['frame'] == 10)]
    with pytest.raises(ValueError, match='trace is incomplete'):
        build_event_source_bundle(*args)
    args = inputs()
    args[7]['candidate_frame'] = 10
    with pytest.raises(ValueError, match='candidate'):
        build_event_source_bundle(*args)

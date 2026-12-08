from copy import deepcopy

import pytest

from feedback_pipeline.controlled_control_observation import observe_control
from feedback_pipeline.controlled_reactive_boundary import make_boundary
from feedback_pipeline.controlled_vad_policy import journalable_vad_control
from feedback_pipeline.earlier_policy_alignment import align_source, selected_source_rows, continuation_candidate_rows


def fixture():
    action = {'throttle': .5, 'steer': .1, 'brake': 0., 'hand_brake': False,
              'reverse': False, 'manual_gear_shift': False, 'gear': 0}
    frame = {'events': [], 'control': journalable_vad_control(action),
             'speed_updates': [{'label': 'traffic_new', 'speed': 20.}], 'tm_settings': [], 'batch_aux_speed': 18.}
    state = {'location': [0., 0., 0.], 'rotation': [0., 0., 0.], 'velocity': [0., 0., 0.],
             'acceleration': [0., 0., 0.], 'angular_velocity': [0., 0., 0.]}
    sample = {'boundary': {'vehicles': {'expert': state, 'traffic_new': state},
                           'traffic_control': {'traffic_new': action}},
              'provider': {'expert': {}, 'traffic_new': {}},
              'batch_aux': {'state': state, 'provider': {}}, 'batch_aux_expert_center_distance': 5.}
    def boundary(count):
        journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
                   'frames': [deepcopy(frame) for _ in range(count)]}
        return make_boundary(episode_id=1, frame=10 + count, elapsed_seconds=count * .05,
            journal=journal, source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
            provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
            road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
            source_prefix=[deepcopy(sample) for _ in range(count)], initial_weather={}, fixed_props=[],
            identity={}, actor_attributes={})
    observed = {**action, 'gear': 1}
    trace = {'ticks': [{}, {}, {'control_batch': {'requested_control': journalable_vad_control(action),
              'frame_before': 12, 'frame_after_tick': 13, 'response_errors': [''], 'observed_control': observed}}]}
    decisions = [{'frame': n, 'action': deepcopy(action)} for n in (11, 12, 13)]
    observations = [observe_control(13, 14, action, observed)]
    return boundary(2), boundary(3), [{'sentinel': True}], decisions, observations, trace, [None, None, {'traffic': 50., 'auxiliary': 60.}]


def test_aligns_intervening_vad_action_and_recorded_observation():
    data = fixture()
    result = align_source(*data, ticks=2)
    assert result['gap_ticks'] == 1
    assert result['source_suffix'][0]['road_percentage'] == 50.
    assert result['source_suffix'][0]['batch_aux']['road_percentage'] == 60.
    assert result['source_suffix'][1] == {'sentinel': True}
    assert [row['command_frame'] for row in result['control_observations']] == [12, 13]


def test_rejects_misaligned_intervening_decision():
    data = fixture()
    data[3][1]['frame'] = 999
    with pytest.raises(ValueError, match='intervening VAD action'):
        align_source(*data, ticks=2)


def test_source_view_aligns_prefix_frames_to_earlier_takeover():
    source = [{'phase': 'prefix'} for _ in range(3)] + [{'phase': 'continuation'} for _ in range(3)]
    replay = [{'phase': 'prefix'} for _ in range(2)] + [{'phase': 'continuation'} for _ in range(3)]
    assert selected_source_rows(source, replay, 2, 3, 3) == source[:5]
    replay[2]['phase'] = 'prefix'
    with pytest.raises(ValueError, match='phases'):
        selected_source_rows(source, replay, 2, 3, 3)


def test_continuation_candidate_preserves_recorded_source_phases():
    source = [{'phase': 'prefix'} for _ in range(2)] + [{'phase': 'continuation'} for _ in range(4)]
    replay = deepcopy(source)
    assert continuation_candidate_rows(source, replay, 4, 2, 2) == source
    replay[2]['phase'] = 'prefix'
    with pytest.raises(ValueError, match='phases'):
        continuation_candidate_rows(source, replay, 4, 2, 2)


def test_continuation_candidate_rejects_wrong_length_or_boundary():
    rows = [{'phase': 'prefix'}, {'phase': 'continuation'}, {'phase': 'continuation'}]
    for args in ((1, 1, 2), (2, 1, 2), (2, 1, 0)):
        with pytest.raises(ValueError):
            continuation_candidate_rows(rows, rows, *args)

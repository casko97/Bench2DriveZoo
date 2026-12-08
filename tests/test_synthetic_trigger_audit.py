import pytest
from copy import deepcopy

from feedback_pipeline.controlled_reactive_boundary import digest, make_boundary
from feedback_pipeline.synthetic_trigger_audit import audit_synthetic_trigger, candidate_filenames


def sample():
    journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
               'frames': [{'control': {'brake': 1.}}]}
    boundary = make_boundary(episode_id=1, frame=10, elapsed_seconds=.5, journal=journal,
        source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
        provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
        road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
        source_prefix=[{}], initial_weather={}, fixed_props=[], identity={}, actor_attributes={})
    event = {'type': 'outside_route_lanes_infraction', 'route': {'synthetic': True},
             'evidence': {'details': {'synthetic': True}}, 'frame': 12, 'simulation_time_seconds': .6,
             '_checkpoint': {'status': 'captured', 'frame': 10, 'episode_id': 1, 'sha256': digest(boundary),
                             'actual_before_seconds': .1, 'simulation_time_seconds': .5, 'trigger_time_seconds': .6}}
    report = {'trigger_scope': 'synthetic callback with one explicitly captured controlled candidate',
              'trigger_frame': 12, 'trigger_selected_frame': 10, 'trigger_requested_before_seconds': .1,
              'trigger_actual_before_seconds': .1, 'controlled_boundary_sha256': digest(boundary)}
    rows = [{'frame': 10, 'elapsed_seconds': .5}, {'frame': 11, 'elapsed_seconds': .55},
            {'frame': 12, 'elapsed_seconds': .6}]
    return report, event, boundary, rows


def test_synthetic_selection_matches_recorded_timing_and_digest():
    report, event, boundary, rows = sample()
    result = audit_synthetic_trigger(report, event, boundary, rows, 1)
    assert result['trigger_frame'] == 12
    assert result['actual_before_seconds'] == pytest.approx(.1)


@pytest.mark.parametrize('which', ['digest', 'event', 'time', 'lookback'])
def test_rejects_mismatched_selection(which):
    report, event, boundary, rows = sample()
    if which == 'digest':
        event['_checkpoint']['sha256'] = 'incorrect'
    elif which == 'event':
        event['evidence']['details']['synthetic'] = False
    elif which == 'time':
        rows[-1]['elapsed_seconds'] = .7
    else:
        report['trigger_requested_before_seconds'] = .2
    with pytest.raises(ValueError):
        audit_synthetic_trigger(report, event, boundary, rows, 1)


def test_audits_multiple_candidates_and_rejects_modified_earlier_record():
    report, event, boundary, rows = sample()
    earlier = deepcopy(boundary)
    earlier['frame'], earlier['elapsed_seconds'] = 9, .45
    rows.insert(0, {'frame': 9, 'elapsed_seconds': .45})
    report['trigger_scope'] = 'synthetic callback with explicitly captured controlled candidates'
    report['trigger_candidates'] = [
        {'frame': 9, 'elapsed_seconds': .45, 'sha256': digest(earlier), 'file': 'earlier_controlled_boundary.json'},
        {'frame': 10, 'elapsed_seconds': .5, 'sha256': digest(boundary), 'file': 'controlled_boundary.json'}]
    records = {'earlier_controlled_boundary.json': earlier, 'controlled_boundary.json': boundary}
    assert audit_synthetic_trigger(report, event, boundary, rows, 2, records)['candidate_count'] == 2
    earlier['initial_weather']['cloudiness'] = 1.
    with pytest.raises(ValueError, match='controlled candidate'):
        audit_synthetic_trigger(report, event, boundary, rows, 2, records)


def test_audits_selected_earlier_candidate():
    report, event, later, rows = sample()
    earlier = deepcopy(later)
    earlier['frame'], earlier['elapsed_seconds'] = 9, .45
    rows.insert(0, {'frame': 9, 'elapsed_seconds': .45})
    event['_checkpoint'].update(frame=9, sha256=digest(earlier), simulation_time_seconds=.45,
                                actual_before_seconds=.15)
    report.update(trigger_scope='synthetic callback with explicitly captured controlled candidates',
                  trigger_selected_frame=9, trigger_requested_before_seconds=.12,
                  trigger_actual_before_seconds=.15, selected_boundary_sha256=digest(earlier))
    report['trigger_candidates'] = [
        {'frame': 9, 'elapsed_seconds': .45, 'sha256': digest(earlier), 'file': 'earlier_controlled_boundary.json'},
        {'frame': 10, 'elapsed_seconds': .5, 'sha256': digest(later), 'file': 'controlled_boundary.json'}]
    records = {'earlier_controlled_boundary.json': earlier, 'controlled_boundary.json': later}
    result = audit_synthetic_trigger(report, event, earlier, rows, 1, records)
    assert result['boundary_frame'] == 9 and result['candidate_count'] == 2


def test_selects_middle_of_three_candidates_and_checks_all_digests():
    report, event, latest, rows = sample()
    middle, first = deepcopy(latest), deepcopy(latest)
    middle['frame'], middle['elapsed_seconds'] = 9, .45
    first['frame'], first['elapsed_seconds'] = 8, .4
    rows[:0] = [{'frame': 8, 'elapsed_seconds': .4}, {'frame': 9, 'elapsed_seconds': .45}]
    event['_checkpoint'].update(frame=9, sha256=digest(middle), simulation_time_seconds=.45,
                                actual_before_seconds=.15)
    report.update(trigger_scope='synthetic callback with explicitly captured controlled candidates',
                  trigger_selected_frame=9, trigger_requested_before_seconds=.12,
                  trigger_actual_before_seconds=.15, selected_boundary_sha256=digest(middle))
    records = {'controlled_boundary_offset_2.json': first, 'controlled_boundary_offset_1.json': middle,
               'controlled_boundary.json': latest}
    report['trigger_candidates'] = [dict(frame=value['frame'], elapsed_seconds=value['elapsed_seconds'],
                                         sha256=digest(value), file=name) for name, value in records.items()]
    assert len(candidate_filenames(report)) == 3
    assert audit_synthetic_trigger(report, event, middle, rows, 2, records)['boundary_frame'] == 9
    report['trigger_requested_before_seconds'] = .1
    with pytest.raises(ValueError, match='latest eligible'):
        audit_synthetic_trigger(report, event, middle, rows, 2, records)
    report['trigger_requested_before_seconds'] = .18
    with pytest.raises(ValueError, match='timing'):
        audit_synthetic_trigger(report, event, middle, rows, 2, records)


@pytest.mark.parametrize('name', ['../controlled_boundary.json', 'controlled_boundary_offset_8.json',
                                  'controlled_boundary_offset_01.json', 'controlled_boundary_prefix_41.json',
                                  'controlled_boundary_continuation_0.json', 'controlled_boundary_continuation_201.json',
                                  'controlled_boundary_continuation_01.json', None])
def test_candidate_filenames_rejects_unexpected_paths(name):
    with pytest.raises(ValueError, match='candidate file list'):
        candidate_filenames({'trigger_candidates': [{'file': name}]})


def test_periodic_candidate_filename_is_accepted():
    assert candidate_filenames({'trigger_candidates': [{'file': 'controlled_boundary_prefix_20.json'}]}) == [
        'controlled_boundary_prefix_20.json']


def test_trigger_selects_continuation_candidate_not_later_captures():
    report, event, selected, rows = sample()
    before, after = deepcopy(selected), deepcopy(selected)
    before['frame'], before['elapsed_seconds'] = 9, .45
    after['frame'], after['elapsed_seconds'] = 13, .65
    rows.insert(0, {'frame': 9, 'elapsed_seconds': .45})
    rows.append({'frame': 13, 'elapsed_seconds': .65})
    records = {'controlled_boundary.json': before, 'controlled_boundary_continuation_5.json': selected,
               'controlled_boundary_continuation_10.json': after}
    report.update(trigger_scope='synthetic callback with explicitly captured controlled candidates',
                  selected_boundary_sha256=digest(selected))
    report['trigger_candidates'] = [dict(frame=value['frame'], elapsed_seconds=value['elapsed_seconds'],
                                         sha256=digest(value), file=name) for name, value in records.items()]
    assert len(candidate_filenames(report)) == 3
    result = audit_synthetic_trigger(report, event, selected, rows, 2, records)
    assert result['boundary_frame'] == 10 and result['candidate_count'] == 3

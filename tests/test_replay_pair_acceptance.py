import copy
import json

import pytest

from feedback_pipeline.benchmark_trace import WEATHER_FIELDS
from feedback_pipeline.replay_pair_acceptance import (assess_extension, assess_pdm, assess_start, closest_approach,
                                                      contact_before_takeover,
                                                      replay_blockers)

CANDIDATE, SHIFT = 105, 900


def frame(number, x=0.):
    zero = [0., 0., 0.]
    return {'frame': number, 'end_frame': number, 'failures': [], 'weather': dict.fromkeys(WEATHER_FIELDS, 1.),
            'traffic_lights': [{'id': 9, 'state': 'Green', 'frozen': False}],
            'actors': [{'id': 1, 'type': 'vehicle.a', 'role': 'hero', 'velocity': list(zero), 'acceleration': list(zero),
                        'angular_velocity': list(zero), 'transform': {'location': [x, 0., 0.], 'rotation': list(zero)}}]}


def traces():
    command = {'steer': 0.}
    source = [{'kind': 'dense_route', 'route': [1, 2]}]
    target = copy.deepcopy(source) + [{'kind': 'run_settings', 'control_replay_source_first_frame': 100},
                                      {'kind': 'diagnostic_pdm_start', 'source_frame': CANDIDATE, 'frame': CANDIDATE + SHIFT}]
    for n in range(100, CANDIDATE):
        source.append({'kind': 'submitted_control', 'frame': n, 'submitted_command': dict(command)})
        target += [{'kind': 'submitted_control', 'frame': n + SHIFT, 'submitted_command': dict(command)},
                   {'kind': 'replayed_control', 'source_frame': n, 'frame': n + SHIFT}]
    frames = range(100, CANDIDATE + 1)
    return source, [frame(n) for n in frames], target, [frame(n + SHIFT) for n in frames]


def test_identical_prefix_passes_including_takeover_frame():
    result = assess_start(*traces(), CANDIDATE)
    assert result['passed'] and result['replayed_frames'] == 5 and result['actor_observations'] == 6


@pytest.mark.parametrize('change,reason', [
    (lambda f: f['actors'][0]['transform'].update(location=[.06, 0., 0.]), 'actor position_m exceeds tolerance'),
    (lambda f: f['actors'][0].update(velocity=[float('nan'), 0., 0.]), 'actor velocity_mps exceeds tolerance'),
    (lambda f: f['actors'].clear(), 'actor set differs'),
    (lambda f: f['traffic_lights'][0].update(state='Red'), 'traffic lights differ'),
    (lambda f: f['weather'].update(wetness=2.), 'weather differs'),
])
def test_mismatch_at_takeover_frame_is_rejected(change, reason):
    data = traces()
    change(data[3][-1])
    result = assess_start(*data, CANDIDATE)
    assert not result['passed'] and result['reasons'] == [reason]
    assert result['first_mismatch_source_frame'] == CANDIDATE


def other(number, role='background', kind='vehicle.b', x=20.):
    return dict(frame(0, x)['actors'][0], id=number, role=role, type=kind)


def test_same_actors_with_other_ids_are_matched_by_spawn_order():
    data = traces()
    for f in data[1]:
        f['actors'] += [other(5), other(6, kind='static.prop.mesh', x=50.)]
    for f in data[3]:  # The map tile was loaded before the car was spawned.
        f['actors'] += [other(6), other(5, kind='static.prop.mesh', x=50.)]
    result = assess_start(*data, CANDIDATE)
    assert result['passed'] and result['renumbered_actors'] == {'6': 5} and result['actor_observations'] == 12
    data[3][0]['actors'].pop()  # Loaded later, but before the takeover.
    result = assess_start(*data, CANDIDATE)
    assert result['passed'] and result['frames_with_different_map_loading'] == 1
    data[3][-1]['actors'].pop()
    assert assess_start(*data, CANDIDATE)['reasons'] == ['loaded map objects differ']


def test_an_actor_may_not_change_its_counterpart():
    data = traces()
    for f in data[1] + data[3]:
        f['actors'].append(other(5))
    data[3][2]['actors'][-1]['id'] = 7
    assert assess_start(*data, CANDIDATE)['reasons'] == ['actor set differs']


@pytest.mark.parametrize('role,index,change,passed', [
    ('background', 2, {'velocity': [.3, 0., 0.]}, True), ('background', -1, {'velocity': [.3, 0., 0.]}, False),
    ('scenario', 2, {'velocity': [.3, 0., 0.]}, False), ('hero', 2, {'velocity': [.3, 0., 0.]}, False),
    ('background', 2, {'transform': {'location': [20.06, 0., 0.], 'rotation': [0., 0., 0.]}}, False)])
def test_only_background_traffic_may_deviate_and_only_before_the_takeover(role, index, change, passed):
    data = traces()
    for f in data[1] + data[3]:
        f['actors'].append(other(5, role))
    data[3][index]['actors'][-1].update(change)
    result = assess_start(*data, CANDIDATE)
    assert result['passed'] is passed and result['tolerated_background_observations'] == int(passed)


def test_changed_control_is_rejected_and_missing_prefix_is_an_error():
    data = traces()
    next(r for r in data[2] if r['kind'] == 'submitted_control')['submitted_command']['steer'] = .1
    assert assess_start(*data, CANDIDATE)['reasons'] == ['replayed controls differ from the source']
    data = traces()
    data[2].remove(next(r for r in data[2] if r['kind'] == 'replayed_control'))
    with pytest.raises(ValueError, match='prefix is incomplete'):
        assess_start(*data, CANDIDATE)


def pdm_inputs(progress, hazard=False, distance=.5, entries=(), slowed=None, distances=None, beyond=None):
    target = [{'kind': 'diagnostic_pdm_control', 'source_frame': CANDIDATE + i, 'frame': 1005 + i} for i in range(61)]
    target.insert(0, {'kind': 'diagnostic_pdm_start', 'source_frame': CANDIDATE, 'frame': 1005,
                      'context': {'active_scenarios': [{'type': e} for e in entries]}})
    distances = distances or [.5] + [distance] * 60
    rows = [{'source': {'route': {'progress_m': float(i)}},
             'pdm': {'route': {'progress_m': progress * i / 60, 'lateral_distance_m': distances[i],
                               'beyond_route_end_m': float(beyond is not None and i >= beyond)}},
             'policy': {'walker_hazard': hazard, 'speed_reduced_by_obj_type': slowed}} for i in range(61)]
    geometry = {'frames': 61, 'per_frame': rows, 'pdm': {'max_route_distance_m': distance}, 'full_steer_frames': 0}
    physical = {'frames': 61, 'frames_with_planar_overlap': 0, 'frames_with_missing_boxes': 0, 'minimum_axis_gap_m': 2.}
    return target, geometry, physical


def check(progress=8., events=(), **options):
    target, geometry, physical = pdm_inputs(progress, **options)
    return assess_pdm(target, events, geometry, physical, CANDIDATE)


def test_pdm_continuation_rules():
    assert check()['passed']
    assert check(0., hazard=True)['passed']
    assert check(0.)['reasons'] == ['PDM stopped without a reported hazard']
    assert check(-2., hazard=True)['reasons'] == ['PDM moved backwards along the route']
    assert check(distance=3.)['reasons'] == ['PDM too far from the route']
    hit = {'type': 'COLLISION_PEDESTRIAN', 'frame': 1030}
    assert check(events=[hit])['reasons'] == ['PDM COLLISION_PEDESTRIAN']
    assert check(events=[dict(hit, frame=1000)])['reasons'] == ['violation before takeover: COLLISION_PEDESTRIAN']
    assert check(events=[{'type': 'MIN_SPEED_INFRACTION', 'frame': 1030}])['passed']


def test_driving_past_the_route_end_is_not_a_deviation():
    far = [.5] * 50 + [1. + i for i in range(11)]
    assert check(distances=far)['reasons'] == ['PDM too far from the route']
    result = check(distances=far, beyond=50)
    assert result['passed'] and result['max_route_distance_m'] == .5 and result['frames_after_route_end'] == 11


def test_pdm_may_return_a_car_that_already_left_the_route():
    assert check(distances=[2.9] * 20 + [.4] * 41)['passed']
    assert check(distances=[2.9] * 61)['reasons'] == ['PDM did not return to the route']
    assert check(distances=[2.9] + [3.6] * 30 + [.4] * 30)['reasons'] == ['PDM too far from the route']


def test_obstacle_rules():
    assert check(distance=3.6, entries=['Accident'])['passed']
    assert not check(distance=6., entries=['Accident'])['passed']
    assert check(0., slowed='vehicle.a')['passed']


def test_incomplete_pdm_continuation_is_an_error():
    target, geometry, physical = pdm_inputs(8.)
    with pytest.raises(ValueError, match='incomplete'):
        assess_pdm(target[:-1], [], geometry, physical, CANDIDATE)


def test_restore_only_reasons_do_not_block_replay():
    reasons = ['unhandled walker control before boundary', 'missing required window frames: [1]']
    assert replay_blockers({'reasons': reasons}) == reasons[1:]


def test_contact_before_takeover_uses_boxes_and_ignores_later_contact():
    box = {'location': {'x': 0., 'y': 0.}, 'extent': {'x': 2., 'y': 1.}, 'rotation_degrees': {'yaw': 0.}}
    target = [{'kind': 'diagnostic_pdm_start', 'source_frame': 5, 'frame': 12},
              {'kind': 'diagnostic_physical_observation', 'actors': [{'id': i, 'bounding_box': box} for i in (1, 2)]}]

    def frames(gaps):
        rows = []
        for n, gap in enumerate(gaps):
            row = dict(frame(10 + n), ego_id=1)
            row['actors'].append(dict(copy.deepcopy(row['actors'][0]), id=2, role='scenario'))
            row['actors'][1]['transform']['location'][0] = 4. + gap
            rows.append(row)
        return rows

    assert contact_before_takeover(target, frames([1., .5, .1, -1.])) is None
    assert contact_before_takeover(target, frames([1., -.1, 1.])) == {
        'frames_before_takeover': 1, 'actor_id': 2, 'type': 'vehicle.a'}


def test_closest_approach_to_a_car_that_was_far_at_takeover_can_be_saved():
    box = {'location': {'x': 0., 'y': 0.}, 'extent': {'x': 2., 'y': 1.}, 'rotation_degrees': {'yaw': 0.}}
    target = [{'kind': 'diagnostic_pdm_start', 'source_frame': 5, 'frame': 10},
              {'kind': 'diagnostic_physical_observation', 'actors': [{'id': i, 'bounding_box': box} for i in (1, 2)]}]
    rows = []
    for n, gap in enumerate((50., 1.)):
        row = dict(frame(10 + n), ego_id=1)
        row['actors'].append(dict(copy.deepcopy(row['actors'][0]), id=2, role='scenario'))
        row['actors'][1]['transform']['location'][0] = 4. + gap
        rows.append(row)
    result = closest_approach(target, rows)
    assert result['gap_m'] == pytest.approx(1.) and result['gap_at_takeover_m'] is None
    json.dumps(result, allow_nan=False)


def extension(count, touching=None):
    first = CANDIDATE + SHIFT
    box = {'location': {'x': 0., 'y': 0.}, 'extent': {'x': 2., 'y': 1.}, 'rotation_degrees': {'yaw': 0.}}
    target = [{'kind': 'diagnostic_pdm_start', 'source_frame': CANDIDATE, 'frame': first},
              {'kind': 'diagnostic_pdm_control', 'source_frame': CANDIDATE + 60, 'frame': first + 60},
              {'kind': 'pdm_extension_physical_observation', 'actors': [{'id': i, 'bounding_box': box} for i in (1, 2)]}]
    target += [{'kind': 'pdm_extension_control', 'source_frame': CANDIDATE + 60 + i, 'frame': first + 60 + i}
               for i in range(1, count + 1)]
    frames = [frame(first + i) for i in range(61 + count)]
    for f in frames:
        other = copy.deepcopy(f['actors'][0])
        other['id'], other['transform']['location'] = 2, [3. if f['frame'] - first == touching else 10., 0., 0.]
        f['actors'].append(other)
        f['ego_id'] = 1
    return target, frames


def test_extension_may_end_early_but_not_touch_anyone():
    assert assess_extension(*extension(40), 60)['passed'] and assess_extension(*extension(40), 60)['frames'] == 40
    assert assess_extension(*extension(0), 60)['passed']
    # The first three seconds have their own overlap check.
    assert assess_extension(*extension(40, touching=30), 60)['passed']
    result = assess_extension(*extension(40, touching=80), 60)
    assert not result['passed'] and result['contact']['actor_id'] == 2


def test_extension_with_a_missing_frame_is_an_error():
    target, frames = extension(5)
    target.pop(-2)
    with pytest.raises(ValueError, match='sequence'):
        assess_extension(target, frames, 60)


def test_refused_takeover_still_proves_the_same_situation():
    from feedback_pipeline.replay_pair_acceptance import takeover_refusal, violations_before
    data = traces()
    start = next(r for r in data[2] if r['kind'] == 'diagnostic_pdm_start')
    data[2].remove(start)
    data[2].append({'kind': 'pdm_takeover_refused', 'frame': start['frame'], 'source_frame': CANDIDATE, 'code': 'off_route', 'detail': 'x'})
    del data[3][-1]  # The run ended inside the takeover frame.
    assert takeover_refusal(data[2])['code'] == 'off_route' and assess_start(*data, CANDIDATE)['passed']
    data[3][-1]['actors'][0]['transform']['location'][0] += 1.
    assert not assess_start(*data, CANDIDATE)['passed']
    events = [{'type': 'COLLISION_VEHICLE', 'frame': 5}, {'type': 'TRAFFIC_LIGHT_INFRACTION', 'frame': 5}]
    assert violations_before(events, 6) == ['violation before takeover: COLLISION_VEHICLE'] and not violations_before(events, 5)

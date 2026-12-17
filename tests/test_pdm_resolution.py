import pytest

from feedback_pipeline.diagnostic_multicamera_capture import DiagnosticMulticameraCapture
from feedback_pipeline.pdm_resolution import (ResolutionMonitor, RouteLine, assess_resolution, name_phases, obstacle_places,
                                              phase_at, select_for_training)

ROUTE = [(0., 0.), (500., 0.)]


def seen(speed, **changes):
    return dict({'speed': speed, 'junction': False, 'light_hazard': False, 'stop_sign_hazard': False}, **changes)


def drive(speeds, obstacles=(), lateral=0., **changes):
    monitor, x, done = ResolutionMonitor(ROUTE, obstacles), 0., None
    for i, speed in enumerate(speeds):
        x += speed * .05
        monitor.observe((x, lateral), seen(speed, **changes))
        if monitor.complete and done is None:
            done = i
    return monitor, done


def test_route_position_is_searched_near_the_previous_one():
    line = RouteLine([(0, 0), (100, 0), (100, 1), (0, 1)])  # There and back.
    assert line.locate((50, .9), 0, 80) == (50, pytest.approx(.9))
    assert line.locate((50, .9), 120, 200)[0] == 151


def test_resolved_after_fifteen_metres_and_the_run_continues_three_seconds():
    monitor, done = drive([10.] * 200)
    assert monitor.resolved_index == 30 and done == 120  # 15 m; at least six seconds in total.
    monitor, done = drive([0.] * 400 + [10.] * 200)
    assert monitor.resolved_index == 429 and done == 429 + 60


def test_a_new_stop_restarts_the_distance():
    assert drive([10.] * 20 + [0.] * 100)[0].resolved_index is None
    assert drive([10.] * 20 + [0.] * 100 + [10.] * 40)[0].resolved_index == 149


@pytest.mark.parametrize('changes,missing', [
    ({'light_hazard': True}, 'no red light'), ({'stop_sign_hazard': True}, 'no stop sign'),
    ({'junction': True}, 'outside a junction'), ({'lateral': 3.}, 'back on the route')])
def test_other_conditions(changes, missing):
    monitor, _ = drive([10.] * 100, **changes)
    assert monitor.resolved_index is None and monitor.missing == [missing]


def test_the_whole_obstacle_must_be_passed():
    assert drive([10.] * 100, obstacles=[(20., 3.), (40., 3.)])[0].resolved_index == 91  # 46 m.


def test_moving_obstacles_are_ignored():
    context = {'active_scenarios': [{'type': 'YieldToEmergencyVehicle', 'data': [{'actor_id': 1}, None]},
                                    {'type': 'ParkedObstacleTwoWays', 'data': [{'actor_id': 2}, None, 'right', False]}]}
    assert obstacle_places(context, {2: (1., 2., 3.)}) == [(1., 2., 3.)]


def trace(speeds, **last):
    rows, frames, x = [{'kind': 'dense_route', 'route': [{'location': {'x': a, 'y': b, 'z': 0.}} for a, b in ROUTE]},
                       {'kind': 'diagnostic_pdm_start', 'frame': 0, 'context': {'active_scenarios': []}}], [], 0.
    for i, speed in enumerate(speeds):
        x += speed * .05
        rows.append({'kind': 'diagnostic_pdm_control' if i <= 60 else 'pdm_extension_control', 'frame': i,
                     'policy_diagnostic': seen(speed, **(last if i > len(speeds) - 5 else {}))})
        frames.append({'frame': i, 'ego_id': 1, 'actors': [{'id': 1, 'transform': {'location': [x, 0., 0.]}}]})
    return rows, frames


def test_only_a_stuck_event_must_be_resolved():
    waiting = trace([5.] * 20 + [0.] * 101)
    result = assess_resolution(*waiting, 'stuck', 121)
    assert result['outcome'] == 'unresolved' and result['reasons'] == ['PDM did not resolve the situation']
    assert assess_resolution(*waiting, 'collision', 121)['reasons'] == []
    result = assess_resolution(*trace([5.] * 20 + [0.] * 101, light_hazard=True), 'stuck', 121)
    assert result['outcome'] == 'red_light' and result['reasons'] == ['PDM still waits at a red light']


def test_driving_off_the_route_end_counts_but_standing_there_does_not():
    assert assess_resolution(*trace([0.] * 70 + [5.] * 20), 'stuck', 901)['outcome'] == 'resolved'
    assert assess_resolution(*trace([0.] * 90), 'stuck', 901)['outcome'] == 'unresolved'
    assert assess_resolution(*trace([0.] * 70 + [5.] * 20), 'stuck', 90)['outcome'] == 'unresolved'  # At the limit.


def test_phases_of_waiting_and_passing():
    speeds = [5.] * 40 + [0.] * 100 + [.5] * 10 + [0.] * 50 + [5.] * 100  # Creeps once while waiting.
    phases = name_phases(speeds, 260)
    assert [p[0] for p in phases] == ['approach', 'waiting', 'go', 'passing', 'after']
    assert phases[2][1:] == [pytest.approx(8.95), pytest.approx(10.95)]
    later = name_phases(speeds + [0.] * 100, 260)  # Stops again at the next light.
    assert later[:4] == phases[:4] and later[-1][0] == 'waiting'
    assert phase_at(phases, 5.) == 'waiting' and phase_at(phases, 99.) is None


def test_waiting_is_thinned_but_go_is_kept():
    samples = [{'driver': 'recorded', 'planning_target': True, 'phase': None}] + [
        {'driver': 'pdm', 'planning_target': True, 'phase': p} for p in ['waiting'] * 25 + ['go'] * 20] + [
        {'driver': 'pdm', 'planning_target': False, 'phase': 'after'}]
    chosen = [s['phase'] for s in select_for_training(samples) if s['training']]
    assert chosen == ['waiting'] * 3 + ['go'] * 20


def test_capture_may_end_before_its_limit(tmp_path):
    capture = DiagnosticMulticameraCapture(tmp_path / 'c', 10, 900, 10)
    capture.accepted = capture.written = 5
    capture.end_here()
    summary = capture.close()
    assert summary['frames'] == 5 and summary['last_source_frame'] == 14

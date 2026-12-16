from types import SimpleNamespace

import pytest

from feedback_pipeline.pdm_actor_observation import VehicleInputObserver, WalkerForecastObserver
from feedback_pipeline.pdm_actor_input_audit import audit_vehicle_inputs


def test_observes_actual_vehicle_list_without_replacing_it():
    vehicles = [SimpleNamespace(id=9, type_id='vehicle.a'), SimpleNamespace(id=3, type_id='vehicle.b')]
    calls = []
    def policy(*args):
        calls.append(args)
        return 'original result'
    observer = VehicleInputObserver(policy)
    assert observer(1, 2, 'waypoints', vehicles, 'route') == 'original result'
    assert calls[0][3] is vehicles
    assert observer.samples == [[{'id': 3, 'type': 'vehicle.b'}, {'id': 9, 'type': 'vehicle.a'}]]


def test_observes_walker_forecast_without_changing_policy_result():
    walkers = [SimpleNamespace(id=8, type_id='walker.pedestrian.0007')]
    actors = SimpleNamespace(filter=lambda pattern: walkers)
    result = ([['box1', 'box2']], [8])
    calls = []
    def forecast(*args):
        calls.append(args)
        return result
    observer = WalkerForecastObserver(forecast)
    assert observer(actors, 'ego', 2) is result
    assert calls == [(actors, 'ego', 2)]
    assert observer.samples == [{'available_walkers': [{'id': 8, 'type': 'walker.pedestrian.0007'}],
                                 'forecast_walker_ids': [8], 'forecast_lengths': [2]}]


def test_rejects_forecast_ids_not_present_in_input():
    actors = SimpleNamespace(filter=lambda pattern: [])
    observer = WalkerForecastObserver(lambda *args: ([[]], [8]))
    with pytest.raises(ValueError, match='identities'):
        observer(actors, 'ego', 2)


def test_duplicate_ids_rejected():
    actor = SimpleNamespace(id=4, type_id='vehicle.a')
    with pytest.raises(ValueError, match='duplicate'):
        VehicleInputObserver(lambda *args: None)(0, 0, None, [actor, actor], None)


def test_audit_tracks_later_arrivals_and_reports_missing_policy_input():
    a = {'id': 1, 'type': 'vehicle.ego'}
    b = {'id': 2, 'type': 'vehicle.new'}
    rows = [
        {'kind': 'frame', 'frame': 10, 'end_frame': 10, 'failures': [], 'actors': [a]},
        {'kind': 'diagnostic_pdm_control', 'frame': 10, 'source_frame': 100,
         'policy_diagnostic': {'vehicle_inputs': [a]}},
        {'kind': 'frame', 'frame': 11, 'end_frame': 11, 'failures': [], 'actors': [a, b]},
        {'kind': 'diagnostic_pdm_control', 'frame': 11, 'source_frame': 101,
         'policy_diagnostic': {'vehicle_inputs': [a, b]}},
        {'kind': 'frame', 'frame': 12, 'end_frame': 12, 'failures': [], 'actors': [a, b]},
        {'kind': 'diagnostic_pdm_control', 'frame': 12, 'source_frame': 102,
         'policy_diagnostic': {'vehicle_inputs': [a]}},
    ]
    report = audit_vehicle_inputs(rows)
    assert report['later_first_seen_vehicle_inputs'][0]['id'] == 2
    assert report['world_input_differences'][0]['world_only'] == [2]
    assert report['world_input_differences'][0]['source_frame'] == 102

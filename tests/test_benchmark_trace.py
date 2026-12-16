import hashlib
import json
from types import SimpleNamespace
import numpy as np
from feedback_pipeline.benchmark_trace import BenchmarkTrace, WEATHER_FIELDS


def vector(x=0, y=0, z=0):
    return SimpleNamespace(x=x, y=y, z=z)


def state(x):
    transform = SimpleNamespace(location=vector(x), rotation=SimpleNamespace(pitch=0, yaw=0, roll=0))
    return SimpleNamespace(get_transform=lambda: transform, get_velocity=lambda: vector(1),
                           get_acceleration=lambda: vector(), get_angular_velocity=lambda: vector())


def control():
    return SimpleNamespace(steer=.1, throttle=.5, brake=0, reverse=False,
                           hand_brake=False, gear=1, manual_gear_shift=False)


def test_trace_captures_observations_actor_changes_and_light_state(tmp_path):
    path = tmp_path / 'trace.jsonl'
    trace = BenchmarkTrace(path)
    ego = SimpleNamespace(id=1, type_id='vehicle.test', attributes={'role_name': 'hero'}, get_control=control)
    other = SimpleNamespace(id=2, type_id='vehicle.other', attributes={'role_name': 'background'})
    light = SimpleNamespace(id=3, type_id='traffic.traffic_light', attributes={},
                            get_state=lambda: 'Green', get_elapsed_time=lambda: 2.0, is_frozen=lambda: False)
    snapshot = SimpleNamespace(frame=100, timestamp=SimpleNamespace(elapsed_seconds=5.0),
                               find=lambda actor_id: state(actor_id))
    actor_list = [ego, light]
    world = SimpleNamespace(get_snapshot=lambda: snapshot, get_actors=lambda: actor_list,
                            get_weather=lambda: SimpleNamespace(**{key: 0. for key in WEATHER_FIELDS}))
    image = np.zeros((2, 2, 4), dtype=np.uint8)
    captured = trace.observation_inputs(world, {'CAM_FRONT': (100, image), 'GPS': (100, np.array([1., 2., 3.]))})
    trace.observation(captured, control())
    trace.frame(world, 1)
    actor_list.append(other)
    snapshot.frame, snapshot.timestamp.elapsed_seconds = 101, 5.05
    trace.frame(world, 1)
    actor_list.remove(other)
    snapshot.frame, snapshot.timestamp.elapsed_seconds = 102, 5.1
    trace.frame(world, 1)
    trace.close()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert [row['sequence'] for row in rows] == list(range(len(rows)))
    observation = rows[0]
    assert observation['sensors']['CAM_FRONT']['sha256'] == hashlib.sha256(image.tobytes()).hexdigest()
    assert observation['sensors']['GPS']['value'] == [1., 2., 3.]
    first = next(row for row in rows if row['kind'] == 'frame')
    assert first['offset'] == 0 and first['traffic_lights'][0]['state'] == 'Green'
    assert set(first['weather']) == set(WEATHER_FIELDS)
    assert first['actors'][0]['observed_control']['steer'] == .1
    changes = [(row['kind'], row['offset']) for row in rows if row['kind'].startswith('actor_')]
    assert changes == [('actor_first_observed', 1), ('actor_no_longer_observed', 2)]
    assert rows[-1]['kind'] == 'trace_complete' and rows[-1]['dropped'] == 0


def test_trace_records_wrapper_returned_control_separately_from_policy(tmp_path):
    path = tmp_path / 'trace.jsonl'
    trace = BenchmarkTrace(path)
    snapshot = SimpleNamespace(frame=42, timestamp=SimpleNamespace(elapsed_seconds=2.1))
    world = SimpleNamespace(get_snapshot=lambda: snapshot)
    policy = {'steer': .3, 'throttle': .5, 'brake': 0, 'gear': 1,
              'reverse': False, 'hand_brake': False, 'manual_gear_shift': True}
    submitted = control()
    trace.submitted_control(world, policy, submitted)
    trace.close()
    row = json.loads(path.read_text().splitlines()[0])
    assert row['kind'] == 'submitted_control' and row['frame'] == 42
    assert row['policy_command']['manual_gear_shift'] is True
    assert row['submitted_command']['manual_gear_shift'] is False
    assert row['submitted_command']['steer'] == .1


def test_optional_background_controls_are_sampled_and_failures_reported(tmp_path):
    path = tmp_path / 'trace.jsonl'
    trace = BenchmarkTrace(path, background_vehicle_controls=True)
    ego = SimpleNamespace(id=1, type_id='vehicle.test', attributes={'role_name': 'hero'}, get_control=control,
                          get_speed_limit=lambda: 30.)
    other = SimpleNamespace(id=2, type_id='vehicle.other', attributes={'role_name': 'background'}, get_control=control,
                            get_speed_limit=lambda: 50.)
    def failed_control():
        raise RuntimeError('actor destroyed')
    failed = SimpleNamespace(id=3, type_id='vehicle.other', attributes={'role_name': 'background'},
                             get_control=failed_control)
    snapshot = SimpleNamespace(frame=100, timestamp=SimpleNamespace(elapsed_seconds=5.), find=lambda ident: state(ident))
    world = SimpleNamespace(get_snapshot=lambda: snapshot, get_actors=lambda: [ego, other, failed],
                            get_weather=lambda: SimpleNamespace(**{key: 0. for key in WEATHER_FIELDS}))
    trace.frame(world, 1)
    trace.close()
    row = next(json.loads(line) for line in path.read_text().splitlines() if json.loads(line)['kind'] == 'frame')
    assert next(actor for actor in row['actors'] if actor['id'] == 2)['observed_control']['throttle'] == .5
    assert next(actor for actor in row['actors'] if actor['id'] == 2)['observed_speed_limit_kmh'] == 50.
    assert row['failures'][0]['id'] == 3


def test_trace_records_full_paired_route_before_downsampling(tmp_path):
    path = tmp_path / 'trace.jsonl'
    trace = BenchmarkTrace(path)
    option = SimpleNamespace(value=4)
    gps = [({'lat': 1., 'lon': 2., 'z': 3.}, option),
           ({'lat': 1.1, 'lon': 2.1, 'z': 3.}, option)]
    world = [(SimpleNamespace(location=vector(i, 2, 3),
                              rotation=SimpleNamespace(pitch=0., yaw=90., roll=0.)), option)
             for i in range(2)]
    trace.dense_route(gps, world)
    gps[0][0]['lat'] = 999.
    trace.close()
    route = json.loads(path.read_text().splitlines()[0])
    assert route['kind'] == 'dense_route'
    assert len(route['route']) == 2
    assert route['route'][0]['gps']['lat'] == 1.
    assert route['route'][1]['location']['x'] == 1
    assert route['route'][0]['road_option'] == 4

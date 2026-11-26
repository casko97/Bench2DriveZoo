import hashlib
import json
from types import SimpleNamespace
import numpy as np
from feedback_pipeline.benchmark_trace import BenchmarkTrace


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
    world = SimpleNamespace(get_snapshot=lambda: snapshot, get_actors=lambda: actor_list)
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
    assert first['actors'][0]['observed_control']['steer'] == .1
    changes = [(row['kind'], row['offset']) for row in rows if row['kind'].startswith('actor_')]
    assert changes == [('actor_first_observed', 1), ('actor_no_longer_observed', 2)]
    assert rows[-1]['kind'] == 'trace_complete' and rows[-1]['dropped'] == 0

from types import SimpleNamespace

import pytest
from feedback_pipeline.controlled_root_pdm_rollout import ControlledPdmDecisionStream, reference_expert_locations


ACTION = {'throttle': .5, 'steer': .1, 'brake': 0., 'hand_brake': False, 'reverse': False,
          'manual_gear_shift': False, 'gear': 0}


class World:
    frame = 10
    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame * .05))


def test_first_and_next_decision_are_frame_checked():
    world = World()
    navigation = SimpleNamespace(rows=[{'frame': 10, 'IMU': {'frame': 10, 'values': [0.] * 7}}])
    calls = []
    worker = SimpleNamespace(step=lambda frame, time, imu: calls.append((frame, time, imu)) or dict(ACTION))
    stream = ControlledPdmDecisionStream(worker, world, navigation, dict(ACTION))
    first = stream.next()
    assert first['frame'] == 10 and 'gear' not in first['requested_control'] and not calls
    world.frame = 11
    with pytest.raises(RuntimeError, match='navigation frame'):
        stream.next()
    navigation.rows.append({'frame': 11, 'IMU': {'frame': 11, 'values': [0.] * 7}})
    assert stream.next()['frame'] == 11 and len(calls) == 1
    world.frame = 13
    with pytest.raises(RuntimeError, match='navigation frame'):
        stream.next()


def test_reference_locations_cross_recorded_prefix_and_continuation():
    def prefix(x):
        return {'boundary': {'vehicles': {'expert': {'location': [x, 0., 0.]}}}}
    def suffix(x):
        return {'physics': {'states': {'expert': {'location': [x, 0., 0.]}}}}
    payload = {'prefix_samples': [prefix(0), prefix(1), prefix(2)], 'continuation': [suffix(3), suffix(4)]}
    assert reference_expert_locations(payload, 2, 3) == [[2, 0., 0.], [3, 0., 0.], [4, 0., 0.]]
    with pytest.raises(ValueError, match='exceeds'):
        reference_expert_locations(payload, 2, 4)

from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from feedback_pipeline.controlled_vad_policy import (input_from_capture, validate_applied_decisions,
    validate_boundary_navigation, journalable_vad_control, validate_vad_prefix_decisions)


def captures(tmp_path):
    (tmp_path / 'CAM_FRONT').mkdir()
    image = np.array([[[1, 2, 3], [4, 5, 6]]], dtype=np.uint8)
    assert cv2.imwrite(str(tmp_path / 'CAM_FRONT/0000000042.png'), image)
    camera = SimpleNamespace(targets=[{'frame': 42}], output=tmp_path, names=['CAM_FRONT'],
                             configs={'CAM_FRONT': {'height': 1, 'width': 2}})
    nav = SimpleNamespace(rows=[{'frame': 42, 'GPS': {'frame': 42, 'values': [1, 2, 3]},
                                 'IMU': {'frame': 42, 'values': list(range(7))}, 'speed_mps': 4.5}])
    return SimpleNamespace(frame=42), camera, nav


def test_bridge_reads_same_frame_and_preserves_channel_order(tmp_path):
    snapshot, camera, nav = captures(tmp_path)
    inputs = input_from_capture(snapshot, camera, nav, cv2, np)
    assert inputs['CAM_FRONT'][0] == 42
    assert inputs['CAM_FRONT'][1][0, 0].tolist() == [1, 2, 3, 255]
    assert inputs['GPS'][1].tolist() == [1, 2, 3]
    assert inputs['SPEED'][1]['speed'] == 4.5


@pytest.mark.parametrize('which', ['camera', 'navigation', 'gps'])
def test_bridge_rejects_misaligned_observations(tmp_path, which):
    snapshot, camera, nav = captures(tmp_path)
    if which == 'camera':
        camera.targets[-1]['frame'] -= 1
    elif which == 'navigation':
        nav.rows[-1]['frame'] -= 1
    else:
        nav.rows[-1]['GPS']['frame'] -= 1
    with pytest.raises(ValueError, match='aligned'):
        input_from_capture(snapshot, camera, nav, cv2, np)


def test_continuation_controls_come_from_preceding_observations():
    rows = [{'frame': n, 'phase': 'prefix' if n < 3 else 'continuation'} for n in range(1, 5)]
    decisions = [{'frame': n, 'action': {'throttle': n / 10}} for n in range(1, 4)]
    actions = [decisions[1]['action'], decisions[2]['action']]
    validate_applied_decisions(decisions, actions, rows)
    with pytest.raises(ValueError, match='applied controls'):
        validate_applied_decisions(decisions, list(reversed(actions)), rows)
    with pytest.raises(ValueError, match='observation frames'):
        validate_applied_decisions(decisions[:-1] + [{'frame': 4, 'action': actions[-1]}], actions, rows)


def test_boundary_navigation_rejects_mismatch():
    source = {'frame': 5, 'phase': 'prefix', 'GPS': {'values': [1, 2, 3]},
              'IMU': {'values': [0] * 7}, 'speed_mps': 1.5}
    replay = {**source, 'frame': 99}
    validate_boundary_navigation(source, replay, 99)
    replay['speed_mps'] = 1.6
    with pytest.raises(ValueError, match='boundary navigation'):
        validate_boundary_navigation(source, replay, 99)


def test_boundary_navigation_accepts_continuation_phase_only_when_requested():
    source = {'frame': 5, 'phase': 'continuation', 'GPS': {'values': [1, 2, 3]},
              'IMU': {'values': [0] * 7}, 'speed_mps': 1.5}
    replay = {**source, 'frame': 99}
    validate_boundary_navigation(source, replay, 99, phase='continuation')
    with pytest.raises(ValueError, match='boundary navigation'):
        validate_boundary_navigation(source, replay, 99)


def test_vad_prefix_uses_previous_observation_and_automatic_gear():
    def action(steer):
        return {'throttle': .5, 'steer': steer, 'brake': 0., 'hand_brake': False,
                'reverse': False, 'manual_gear_shift': False, 'gear': 0}
    decisions = [{'frame': 10, 'action': action(.1)}, {'frame': 11, 'action': action(.2)},
                 {'frame': 12, 'action': action(.3)}]
    journal = [{'control': {'brake': 1.}}, {'control': journalable_vad_control(decisions[0]['action'])},
               {'control': journalable_vad_control(decisions[1]['action'])}]
    rows = [{'frame': n} for n in (10, 11, 12)]
    validate_vad_prefix_decisions(decisions, journal, rows)
    assert 'gear' not in journal[1]['control']
    journal[1]['control'] = journalable_vad_control(decisions[1]['action'])
    with pytest.raises(ValueError, match='previous observation'):
        validate_vad_prefix_decisions(decisions, journal, rows)
    invalid = action(.1)
    invalid['manual_gear_shift'] = True
    with pytest.raises(ValueError, match='automatic gears'):
        journalable_vad_control(invalid)

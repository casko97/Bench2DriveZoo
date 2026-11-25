from dataclasses import dataclass
from types import SimpleNamespace
import random

import numpy as np
import pytest
import torch

from feedback_pipeline.vad_runtime_state import capture_vad_runtime, restore_vad_runtime


@dataclass
class Control:
    throttle: float = 0.
    steer: float = 0.
    brake: float = 0.
    hand_brake: bool = False
    reverse: bool = False
    manual_gear_shift: bool = False
    gear: int = 0


def agent():
    return SimpleNamespace(step=4,
        model=SimpleNamespace(prev_frame_info={'prev_bev': torch.tensor([1., 2.]),
                    'scene_token': 'scene', 'prev_pos': np.array([3., 4., 5.]), 'prev_angle': np.float64(1.)},
                    prev_frame_infos=[]),
        pidcontroller=SimpleNamespace(window=[1., 2.]), prev_control=Control(steer=.2),
        prev_control_cache=[Control(steer=.1)])


def test_snapshot_restores_model_controller_controls_and_rng_without_aliasing():
    instance = agent()
    random.seed(42); np.random.seed(42); torch.manual_seed(42)
    snapshot = capture_vad_runtime(instance)
    expected_rng = (random.random(), np.random.random(), torch.rand(1).item())
    instance.model.prev_frame_info['prev_bev'][0] = 99
    instance.model.prev_frame_info['prev_pos'][0] = 99
    instance.pidcontroller.window.append(99)
    instance.prev_control_cache[0].steer = .9
    instance.step = 22
    restore_vad_runtime(instance, snapshot)
    assert instance.step == 4
    assert instance.model.prev_frame_info['prev_bev'].tolist() == [1., 2.]
    assert instance.model.prev_frame_info['prev_pos'].tolist() == [3., 4., 5.]
    assert instance.pidcontroller.window == [1., 2.]
    assert instance.prev_control_cache[0].steer == .1
    assert (random.random(), np.random.random(), torch.rand(1).item()) == expected_rng
    instance.model.prev_frame_info['prev_bev'][0] = 42
    restore_vad_runtime(instance, snapshot)
    assert instance.model.prev_frame_info['prev_bev'].tolist() == [1., 2.]


def test_snapshot_rejects_different_agent_and_unrecognized_temporal_fields():
    first = agent()
    snapshot = capture_vad_runtime(first)
    with pytest.raises(ValueError, match='different agent'):
        restore_vad_runtime(agent(), snapshot)
    first.model.prev_frame_info['unknown'] = 1
    with pytest.raises(ValueError, match='unexpected VAD temporal state fields'):
        capture_vad_runtime(first)


def test_snapshot_rejects_unvalidated_temporal_history_queues():
    instance = agent()
    instance.model.prev_frame_num = 1
    with pytest.raises(ValueError, match='history queues'):
        capture_vad_runtime(instance)

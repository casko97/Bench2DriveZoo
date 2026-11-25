"""In-process snapshots of the VAD temporal model and controller state.

Experimental partial snapshot for the same agent instance; does not include
route-planner state, scenario state, sensor internals, or CARLA state. It is
not a portable serialization format.
"""
import copy
from dataclasses import dataclass
import random

import numpy as np


@dataclass(frozen=True)
class _Tensor:
    value: object
    device: str


def _capture(value):
    import torch
    if isinstance(value, torch.Tensor):
        return _Tensor(value.detach().to('cpu').clone(), str(value.device))
    if isinstance(value, np.ndarray):
        return value.copy()
    if isinstance(value, np.generic):
        return value.copy()
    if isinstance(value, dict):
        return {key: _capture(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_capture(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_capture(item) for item in value)
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    raise TypeError('unsupported VAD temporal state: {}'.format(type(value).__name__))


def _restore(value):
    if isinstance(value, _Tensor):
        return value.value.to(value.device).clone()
    if isinstance(value, np.ndarray):
        return value.copy()
    if isinstance(value, np.generic):
        return value.copy()
    if isinstance(value, dict):
        return {key: _restore(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_restore(item) for item in value]
    if isinstance(value, tuple):
        return tuple(_restore(item) for item in value)
    return value


_CONTROL_FIELDS = ('throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')


def _capture_control(control):
    if control is None:
        return None
    return (type(control), {key: getattr(control, key) for key in _CONTROL_FIELDS})


def _restore_control(saved):
    if saved is None:
        return None
    cls, values = saved
    return cls(**values)


@dataclass(frozen=True)
class VadRuntimeSnapshot:
    agent_id: int
    model_id: int
    step: int
    prev_frame_info: object
    prev_frame_infos: object
    pidcontroller: object
    prev_control: object
    prev_control_cache: object
    python_rng: object
    numpy_rng: object
    torch_rng: object
    cuda_rng: object


def capture_vad_runtime(agent):
    """Copy a paused agent's temporal BEV, PID and control cache to host memory."""
    import torch
    model = agent.model
    if not isinstance(model.prev_frame_info, dict) or not isinstance(model.prev_frame_infos, list):
        raise ValueError('unexpected VAD temporal state')
    if getattr(model, 'prev_frame_num', 0) != 0 or model.prev_frame_infos:
        raise ValueError('VAD temporal history queues are not supported by this snapshot')
    if set(model.prev_frame_info) != {'prev_bev', 'scene_token', 'prev_pos', 'prev_angle'}:
        raise ValueError('unexpected VAD temporal state fields')
    return VadRuntimeSnapshot(id(agent), id(model), agent.step,
        _capture(model.prev_frame_info), _capture(model.prev_frame_infos),
        copy.deepcopy(agent.pidcontroller), _capture_control(agent.prev_control),
        tuple(_capture_control(control) for control in agent.prev_control_cache),
        random.getstate(), copy.deepcopy(np.random.get_state()), torch.get_rng_state().clone(),
        [state.cpu().clone() for state in torch.cuda.get_rng_state_all()] if torch.cuda.is_available() else [])


def restore_vad_runtime(agent, snapshot):
    """Restore a snapshot to its original agent and model without aliasing it."""
    import torch
    if not isinstance(snapshot, VadRuntimeSnapshot) or id(agent) != snapshot.agent_id or id(agent.model) != snapshot.model_id:
        raise ValueError('snapshot belongs to a different agent or model')
    # Materialize before mutating the agent, so incompatible state fails early.
    temporal = _restore(snapshot.prev_frame_info)
    temporal_history = _restore(snapshot.prev_frame_infos)
    pid = copy.deepcopy(snapshot.pidcontroller)
    previous = _restore_control(snapshot.prev_control)
    controls = [_restore_control(control) for control in snapshot.prev_control_cache]
    if snapshot.cuda_rng and len(snapshot.cuda_rng) != torch.cuda.device_count():
        raise ValueError('CUDA device count differs from snapshot')
    agent.model.prev_frame_info = temporal
    agent.model.prev_frame_infos = temporal_history
    agent.pidcontroller = pid
    agent.prev_control = previous
    agent.prev_control_cache = controls
    agent.step = snapshot.step
    random.setstate(snapshot.python_rng)
    np.random.set_state(copy.deepcopy(snapshot.numpy_rng))
    torch.set_rng_state(snapshot.torch_rng.clone())
    if snapshot.cuda_rng:
        torch.cuda.set_rng_state_all([state.clone() for state in snapshot.cuda_rng])

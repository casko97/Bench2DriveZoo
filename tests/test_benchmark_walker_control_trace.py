from types import SimpleNamespace

import pytest

from feedback_pipeline.benchmark_walker_control_trace import WalkerControlTrace
from feedback_pipeline.benchmark_background_bootstrap import audit_actor_mutation_support


class Trace:
    def __init__(self):
        self.events = []

    def emit(self, kind, **fields):
        self.events.append(dict(kind=kind, **fields))


class Walker:
    id = 42
    type_id = 'walker.pedestrian.0007'

    def apply_control(self, control):
        if control.speed < 0:
            raise RuntimeError('invalid speed')
        return 'original result'


def control(speed=1.5):
    return SimpleNamespace(direction=SimpleNamespace(x=1, y=0, z=0), speed=speed, jump=False)


def test_records_control_and_preserves_return_and_exception():
    events = Trace()
    observer = WalkerControlTrace(events, lambda: {'frame': 12, 'elapsed_seconds': .6})
    original = Walker.apply_control
    observer.install(Walker)
    try:
        assert Walker().apply_control(control()) == 'original result'
        with pytest.raises(RuntimeError, match='invalid speed'):
            Walker().apply_control(control(-1))
        begin, end, failed_begin, failed_end = events.events
        assert begin['control'] == {'direction': [1., 0., 0.], 'speed': 1.5, 'jump': False}
        assert begin['actor_id'] == 42 and begin['frame'] == 12
        assert end['call_id'] == begin['call_id'] and end['error'] is None
        assert failed_end['call_id'] == failed_begin['call_id']
        assert failed_end['error']['type'] == 'RuntimeError'
    finally:
        observer.uninstall()
    assert Walker.apply_control is original


def test_partial_bootstrap_fails_closed_on_prior_walker_control():
    row = {'kind': 'walker_control_begin', 'sequence': 7, 'frame': 9}
    with pytest.raises(ValueError, match='unhandled walker control'):
        audit_actor_mutation_support([row], stop_frame=10, stop_sequence=8)
    row['sequence'] = 9
    audit_actor_mutation_support([row], stop_frame=10, stop_sequence=8)
    row['sequence'] = None
    with pytest.raises(ValueError, match='unsequenced walker control'):
        audit_actor_mutation_support([row], stop_frame=10, stop_sequence=8)

from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_target_velocity_trace import TargetVelocityTrace


def test_observes_call_and_preserves_return_and_exceptions():
    rows = []
    class Actor:
        id = 12
        def set_target_velocity(self, velocity):
            if velocity.x < 0:
                raise RuntimeError('failed')
            return None
    trace = TargetVelocityTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                                lambda: {'frame': 4, 'elapsed_seconds': .2})
    original = Actor.set_target_velocity
    trace.install(Actor)
    try:
        assert Actor().set_target_velocity(SimpleNamespace(x=1, y=2, z=3)) is None
        with pytest.raises(RuntimeError, match='failed'):
            Actor().set_target_velocity(SimpleNamespace(x=-1, y=2, z=3))
        assert rows[0]['velocity'] == [1., 2., 3.] and rows[0]['actor_id'] == 12
        assert rows[1]['returned_none'] is True and rows[1]['error'] is None
        assert rows[2]['call_id'] == rows[3]['call_id'] == 1
        assert rows[3]['error']['message'] == 'failed' and rows[3]['returned_none'] is None
        assert rows[0]['caller']['function'] == 'test_observes_call_and_preserves_return_and_exceptions'
    finally:
        trace.uninstall()
    assert Actor.set_target_velocity is original


def test_bad_observation_does_not_prevent_original_call():
    rows = []
    class Actor:
        id = 1
        def set_target_velocity(self, velocity):
            return 'original result'
    trace = TargetVelocityTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                                lambda: {'frame': 4, 'elapsed_seconds': .2})
    trace.install(Actor)
    try:
        assert Actor().set_target_velocity(object()) == 'original result'
        assert rows[0]['kind'] == 'trace_error'
        assert rows[1]['velocity'] is None
        assert rows[2]['returned_none'] is False
    finally:
        trace.uninstall()

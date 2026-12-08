from types import SimpleNamespace

import pytest


@pytest.mark.parametrize('before,expected', [
    (True, ['root', 'provider', 'world', 'provider_tick']),
    (False, ['provider', 'world', 'provider_tick', 'root']),
])
def test_root_tick_order_around_controlled_world_step(monkeypatch, before, expected):
    pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    pytest.importorskip('checkpoint_tm_prefix_reconstruction')
    from scripts import probe_reconstructed_scenario_triggerer as probe
    timeline = []
    status = py_trees.common.Status.RUNNING
    child = lambda: SimpleNamespace(status=status)
    criteria = SimpleNamespace(status=status, current_index=1, children=[child(), child(), child()])
    root = SimpleNamespace(status=status, children=[child(), criteria], tick_once=lambda: timeline.append('root'))
    triggerer = SimpleNamespace(status=status)
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=10))
    monkeypatch.setattr(probe, 'capture_triggerer', lambda triggerer, board: {})
    monkeypatch.setattr(probe, 'provider_by_label', lambda actors: timeline.append('provider') or {})
    monkeypatch.setattr(probe, 'record_step', lambda *args: timeline.append('world') or {})
    monkeypatch.setattr(probe.CarlaDataProvider, 'on_carla_tick', lambda: timeline.append('provider_tick'))
    rows = probe.continuation(None, world, {}, triggerer, None, 1, route_root=root, root_before_step=before)
    assert timeline == expected
    assert rows[0]['route_root']['status'] == 'RUNNING'

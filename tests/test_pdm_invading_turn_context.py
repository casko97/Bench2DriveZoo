from hashlib import sha256
import sys
from types import SimpleNamespace

import pytest
import feedback_pipeline.pdm_invading_turn_context as context


def test_pinned_invading_turn_translates_garage_cone_order(tmp_path, monkeypatch):
    benchmark, garage = tmp_path / 'benchmark.py', tmp_path / 'garage.py'
    benchmark.write_text('benchmark')
    garage.write_text('garage')
    monkeypatch.setattr(context, 'BENCHMARK_SOURCE_SHA256', sha256(benchmark.read_bytes()).hexdigest())
    monkeypatch.setattr(context, 'GARAGE_SOURCE_SHA256', sha256(garage.read_bytes()).hexdigest())
    monkeypatch.setitem(sys.modules, 'srunner.scenarios.invading_turn', SimpleNamespace(__file__=str(benchmark)))
    scenario = type('InvadingTurn', (), {'__module__': 'srunner.scenarios.invading_turn'})()
    scenario.config = SimpleNamespace(type='InvadingTurn')
    cones = [SimpleNamespace(id=i, type_id='static.prop.trafficcone01', is_alive=True) for i in (4, 5, 6)]
    scenario.other_actors, scenario._true_offset = cones, -1.5
    projected = context.project_invading_turn(scenario, benchmark, garage)
    assert projected['first_cone']['id'] == 6
    assert projected['last_cone']['id'] == 4
    actors = {cone.id: cone for cone in cones}
    world = SimpleNamespace(get_actor=actors.get)
    assert context.resolve_invading_turn(projected, world) == ('InvadingTurn', [cones[-1], cones[0], -1.5])
    mapped = context.remap_invading_turn(projected, {4: 14, 6: 16})
    assert (mapped['first_cone']['id'], mapped['last_cone']['id']) == (16, 14)
    assert projected['first_cone']['id'] == 6
    with pytest.raises(ValueError, match='missing mapped'):
        context.remap_invading_turn(projected, {4: 14})
    with pytest.raises(ValueError, match='one-to-one'):
        context.remap_invading_turn(projected, {4: 14, 6: 14})
    cones[0].is_alive = False
    with pytest.raises(ValueError, match='not alive'):
        context.resolve_invading_turn(projected, world)
    cones[0].is_alive = True
    scenario.other_actors.append(cones[0])
    with pytest.raises(ValueError, match='duplicate'):
        context.project_invading_turn(scenario, benchmark, garage)
    garage.write_text('modified')
    with pytest.raises(ValueError, match='Garage'):
        context.project_invading_turn(scenario, benchmark, garage)

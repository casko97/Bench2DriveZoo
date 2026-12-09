from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_spawn_recipe_trace import SpawnRecipeTrace


class Attribute:
    def __init__(self, name, value, modifiable=True):
        self.id, self.value, self.is_modifiable, self.type = name, value, modifiable, 'String'
    def __str__(self):
        return 'descriptive representation'
    def as_str(self):
        return self.value


class Blueprint:
    id = 'vehicle.test'
    def __iter__(self):
        return iter([Attribute('role_name', 'hero'), Attribute('color', 'red')])


def transform():
    return SimpleNamespace(location=SimpleNamespace(x=1, y=2, z=3),
                           rotation=SimpleNamespace(pitch=4, yaw=5, roll=6))


def make_provider():
    class Provider:
        @staticmethod
        def create_blueprint(model, rolename='scenario', color=None, actor_category='car', attribute_filter=None):
            return Blueprint()
        @staticmethod
        def request_new_actor(model, spawn_point, rolename='scenario', autopilot=False, random_location=False,
                              color=None, actor_category='car', attribute_filter=None, tick=True):
            Provider.create_blueprint(model, rolename, color, actor_category, attribute_filter)
            if model == 'error':
                raise RuntimeError('spawn failed')
            return SimpleNamespace(id=12, type_id='vehicle.test', attributes={'role_name': rolename},
                                   get_transform=transform)
    return Provider


def test_traces_actual_blueprint_and_full_requested_transform():
    rows = []
    provider = make_provider()
    tracer = SpawnRecipeTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                              lambda: {'frame': 7, 'elapsed_seconds': .35}, lambda: 23)
    tracer.install(provider, provider.request_new_actor)
    actor = provider.request_new_actor('vehicle.*', transform(), 'hero', True, tick=False)
    assert actor.id == 12
    assert [row['kind'] for row in rows] == ['spawn_recipe_begin', 'spawn_blueprint_resolved', 'spawn_recipe_end']
    assert rows[0]['request']['spawn_point']['rotation'] == [4., 5., 6.]
    assert rows[0]['request']['rolename'] == 'hero' and rows[0]['request']['autopilot'] is True
    assert rows[1]['call_id'] == rows[0]['call_id'] == rows[2]['call_id']
    assert rows[1]['provider_call_id'] == 23
    assert rows[1]['blueprint']['attributes'][0]['value'] == 'red'
    assert rows[2]['actor']['id'] == 12 and rows[2]['error'] is None


def test_preserves_spawn_failure_and_marks_unserializable_blueprint():
    rows = []
    provider = make_provider()
    tracer = SpawnRecipeTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                              lambda: {'frame': 7, 'elapsed_seconds': .35})
    tracer.install(provider, provider.request_new_actor)
    with pytest.raises(RuntimeError, match='spawn failed'):
        provider.request_new_actor('error', transform())
    assert rows[-1]['kind'] == 'spawn_recipe_end' and rows[-1]['error']['type'] == 'RuntimeError'
    assert rows[-1]['actor'] is None


def test_blueprint_values_use_typed_accessors_not_repr():
    from feedback_pipeline.benchmark_spawn_recipe_trace import _attribute_value
    assert _attribute_value(SimpleNamespace(type='Bool', as_bool=lambda: True)) == ('Bool', 'true')
    assert _attribute_value(SimpleNamespace(type='Int', as_int=lambda: 4)) == ('Int', '4')
    assert _attribute_value(SimpleNamespace(type='Float', as_float=lambda: 1.25)) == ('Float', '1.25')
    assert _attribute_value(SimpleNamespace(type='RGBColor', as_color=lambda: SimpleNamespace(r=1, g=2, b=3))) == ('RGBColor', '1,2,3')
    with pytest.raises(ValueError):
        _attribute_value(SimpleNamespace(type='Unknown'))


def test_observer_failure_does_not_change_successful_spawn():
    rows = []
    provider = make_provider()
    provider.create_blueprint = staticmethod(lambda *args, **kwargs: SimpleNamespace(id='bad'))
    tracer = SpawnRecipeTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                              lambda: {'frame': 7, 'elapsed_seconds': .35})
    tracer.install(provider, provider.request_new_actor)
    assert provider.request_new_actor('vehicle.test', transform()).id == 12
    assert any(row['kind'] == 'trace_error' and row['operation'] == 'spawn_recipe_blueprint' for row in rows)
    assert rows[-1]['kind'] == 'spawn_recipe_end' and rows[-1]['error'] is None


def test_audit_identifies_unpaired_single_and_batch_parent():
    from feedback_pipeline.benchmark_spawn_recipe_audit import audit_spawn_recipes
    rows = [{'kind': 'spawn_recipe_begin', 'call_id': 1},
            {'kind': 'spawn_recipe_end', 'call_id': 1},
            {'kind': 'spawn_blueprint_resolved', 'call_id': None, 'provider_call_id': 4}]
    result = audit_spawn_recipes(rows)
    assert result['single_spawn_calls'] == 1 and not result['all_single_spawns_paired']
    assert result['batch_or_other_blueprints'] == 1
    assert result['batch_or_other_blueprints_without_provider_parent'] == 0

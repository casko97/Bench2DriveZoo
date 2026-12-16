import base64
from types import SimpleNamespace

import pytest

from feedback_pipeline.diagnostic_vehicle_checkpoint import capture_vehicle_sample, restore_vehicle_sample, make_origin_probe


class Actor:
    def __init__(self, ident):
        self.id, self.is_alive, self.type_id = ident, True, 'vehicle.test'
        self.saves = 0

    def save_physics_checkpoint(self):
        self.saves += 1
        return True

    def export_physics_checkpoint(self, build_id):
        return ('{}:{}'.format(build_id, self.id)).encode()

    def import_physics_checkpoint(self, payload, build_id, zero_origin):
        self.imported = (payload, build_id, zero_origin)
        return True

    def restore_physics_checkpoint(self):
        self.restored = True
        return True


class World:
    def __init__(self):
        self.actors = [Actor(2), Actor(1)]
        self.frame = 20

    def get_settings(self):
        return SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=.05)

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame, find=lambda ident: next((a for a in self.actors if a.id == ident), None))

    def get_actors(self):
        return SimpleNamespace(filter=lambda _: list(self.actors))


def test_captures_sorted_digest_checked_payloads():
    world = World()
    sample = capture_vehicle_sample(world, 'a' * 64)
    assert sample['frame'] == 20 and sample['training_ready'] is False
    assert [row['actor_id'] for row in sample['vehicles']] == [1, 2]
    assert base64.b64decode(sample['vehicles'][0]['data_base64']) == (('a' * 64) + ':1').encode()
    assert all(actor.saves == 1 for actor in world.actors)


def test_rejects_world_advance_and_invalid_bound():
    world = World()
    original = world.actors[0].export_physics_checkpoint
    def advancing(build_id):
        world.frame += 1
        return original(build_id)
    world.actors[0].export_physics_checkpoint = advancing
    with pytest.raises(ValueError, match='advanced'):
        capture_vehicle_sample(world, 'a' * 64)
    with pytest.raises(ValueError, match='oversized'):
        capture_vehicle_sample(World(), 'a' * 64, max_vehicles=1)


def test_restore_requires_origin_and_validates_all_payloads_before_import():
    source, target = World(), World()
    sample = capture_vehicle_sample(source, 'a' * 64, origin_probe=lambda: [0, 0, 0])
    mapping = {actor.id: actor for actor in target.actors}
    sample['vehicles'][1]['sha256'] = 'bad'
    with pytest.raises(ValueError, match='payload'):
        restore_vehicle_sample(target, sample, mapping, 'a' * 64, origin_probe=lambda: [0, 0, 0])
    assert not any(hasattr(actor, 'imported') for actor in target.actors)
    sample = capture_vehicle_sample(source, 'a' * 64, origin_probe=lambda: [0, 0, 0])
    result = restore_vehicle_sample(target, sample, mapping, 'a' * 64, origin_probe=lambda: [0, 0, 0])
    assert result['training_ready'] is False
    assert all(actor.restored for actor in target.actors)
    sample['world_origin'] = None
    with pytest.raises(ValueError, match='origin'):
        restore_vehicle_sample(target, sample, mapping, 'a' * 64, origin_probe=lambda: [0, 0, 0])


def test_capture_rejects_origin_change_between_reads():
    values = iter(([0, 0, 0], [1, 0, 0]))
    with pytest.raises(ValueError, match='origin changed'):
        capture_vehicle_sample(World(), 'a' * 64, origin_probe=lambda: next(values))


def test_partial_capture_reports_rejected_actor_and_cannot_be_restored():
    world = World()
    world.actors[0].save_physics_checkpoint = lambda: False
    partial = capture_vehicle_sample(world, 'a' * 64, origin_probe=lambda: [0, 0, 0], allow_partial=True)
    assert partial['complete'] is False
    assert [row['actor_id'] for row in partial['vehicles']] == [1]
    assert partial['failures'][0]['actor_id'] == 2
    assert 'save rejected' in partial['failures'][0]['error']
    with pytest.raises(ValueError):
        restore_vehicle_sample(world, partial, {a.id: a for a in world.actors}, 'a' * 64,
                               origin_probe=lambda: [0, 0, 0])


def test_origin_probe_uses_evaluator_selected_port(monkeypatch):
    import feedback_pipeline.diagnostic_vehicle_checkpoint as module
    calls = []
    monkeypatch.setattr(module.subprocess, 'check_output',
                        lambda args, **kwargs: calls.append(args) or '[0, 0, 0]')
    agent = SimpleNamespace(_feedback_carla_host='localhost', _feedback_carla_port=60002)
    endpoint, probe = make_origin_probe(agent, 11800, '/tmp/origin')
    assert endpoint['port'] == 60002 and probe() == [0, 0, 0]
    assert calls == [['/tmp/origin', '60002']]

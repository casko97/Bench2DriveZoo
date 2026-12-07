from types import SimpleNamespace

import pytest

from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.controlled_boundary_buffer import ControlledBoundaryBuffer
from feedback_pipeline.controlled_reactive_boundary import make_boundary, validate_boundary


class World:
    id = 1
    frame = 10
    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame / 20.))


class SyntheticLane:
    def get_type(self):
        return SimpleNamespace(name='OUTSIDE_ROUTE_LANES_INFRACTION')
    def get_dict(self):
        return {'synthetic': True}
    def get_message(self):
        return 'synthetic callback'


def boundary(world):
    journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
               'frames': [{'control': {'brake': 1.}}]}
    return make_boundary(episode_id=world.id, frame=world.frame,
        elapsed_seconds=world.get_snapshot().timestamp.elapsed_seconds, journal=journal,
        source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
        provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
        road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
        source_prefix=[{}], initial_weather={}, fixed_props=[], identity={}, actor_attributes={})


def test_synthetic_trigger_selects_explicit_timed_candidate(tmp_path):
    world, emitted = World(), []
    backend = ControlledBoundaryBuffer(world, before_seconds=.1)
    expected = backend.add(boundary(world))
    coordinator = CheckpointEvents(world, backend, {}, emitted.append)
    adapter = CarlaTriggerAdapter(str(tmp_path / 'events.jsonl'))
    adapter.reset({'synthetic': True})
    adapter.on_trigger = coordinator.trigger
    coordinator.observe({'brake': 1.})
    for frame in (11, 12):
        world.frame = frame
        coordinator.observe({'throttle': .5})
    adapter.benchmark_event(SyntheticLane(), 'updated', 12, .6)
    assert len(emitted) == 1
    selected = emitted[0]['_checkpoint']
    assert selected['frame'] == 10 and selected['sha256'] == expected.sha256
    assert selected['actual_before_seconds'] == pytest.approx(.1)
    assert validate_boundary(__import__('json').loads(selected['recipe_bytes']))['frame'] == 10
    assert not backend.pins
    coordinator.close()


def test_candidate_pin_prevents_eviction_and_selection_rejects_future():
    world = World()
    backend = ControlledBoundaryBuffer(world, before_seconds=0., max_candidates=1)
    backend.add(boundary(world))
    backend.observe_reactive({})
    pinned = backend.select_and_pin(10, .5)
    world.frame = 11
    with pytest.raises(RuntimeError, match='pinned'):
        backend.add(boundary(world))
    with pytest.raises(ValueError, match='not been observed'):
        backend.select_and_pin(11, .55)
    backend.release(pinned)
    backend.add(boundary(world))
    assert backend.entries[0].frame == 11


def test_selects_latest_candidate_before_time_cutoff():
    world = World()
    backend = ControlledBoundaryBuffer(world, before_seconds=.1)
    for frame in (10, 11, 12, 13):
        world.frame = frame
        if frame in (10, 11, 12):
            backend.add(boundary(world))
        backend.observe_reactive({})
    chosen = backend.select_and_pin(13, .65)
    assert chosen.frame == 11
    backend.release(chosen)
    backend.before_seconds = .3
    with pytest.raises(LookupError, match='requested pre-trigger time'):
        backend.select_and_pin(13, .65)


def test_requires_timed_candidate_and_matching_current_frame():
    world = World()
    backend = ControlledBoundaryBuffer(world, before_seconds=0.)
    legacy = boundary(world)
    legacy['schema'] = 'controlled-reactive-boundary-v1'
    del legacy['elapsed_seconds']
    with pytest.raises(ValueError, match='timed boundary'):
        backend.add(legacy)
    wrong = boundary(world)
    world.frame += 1
    with pytest.raises(ValueError, match='current world frame'):
        backend.add(wrong)


def test_trigger_keeps_selected_bytes_after_subsequent_eviction():
    world, emitted = World(), []
    backend = ControlledBoundaryBuffer(world, before_seconds=.1, max_candidates=3)
    coordinator = CheckpointEvents(world, backend, {}, emitted.append)
    for frame in range(10, 14):
        world.frame = frame
        backend.add(boundary(world))
        coordinator.observe({})
    coordinator.trigger({'frame': 13})
    assert emitted[0]['_checkpoint']['frame'] == 11
    world.frame = 14
    backend.add(boundary(world))
    coordinator.observe({})
    assert 11 not in [candidate.frame for candidate in backend.entries]
    assert validate_boundary(__import__('json').loads(emitted[0]['_checkpoint']['recipe_bytes']))['frame'] == 11
    coordinator.close()

import json
from types import SimpleNamespace

import pytest
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.controlled_root_journal_buffer import (ControlledRootJournalBuffer, make_root_journal_candidate,
                                                             validate_root_journal_candidate)


class World:
    id = 1
    frame = 10
    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame / 20.))


def candidate(world):
    journal = {'schema': 'controlled-tm-lifecycle-speed-prefix-v1', 'initial': ['expert', 'traffic'],
               'tm_config': {'traffic': {}}, 'frames': [{'events': [], 'speed_updates': []}]}
    evidence = [{'tick': 1, 'root_status': 'RUNNING', 'background': None}]
    return make_root_journal_candidate(episode_id=world.id, frame=world.frame,
        elapsed_seconds=world.get_snapshot().timestamp.elapsed_seconds, journal=journal, root_observations=evidence)


def test_selects_immutable_controlled_root_journal_evidence():
    world, emitted = World(), []
    buffer = ControlledRootJournalBuffer(world, before_seconds=.1)
    coordinator = CheckpointEvents(world, buffer, {}, emitted.append)
    item = candidate(world)
    chosen = buffer.add(item)
    item['journal']['frames'].clear()
    coordinator.observe({'brake': 1.0})
    for frame in (11, 12):
        world.frame = frame
        coordinator.observe({'brake': 1.0})
    coordinator.trigger({'frame': 12})
    result = emitted[0]['_checkpoint']
    assert result['status'] == 'captured' and result['frame'] == 10 and result['sha256'] == chosen.sha256
    assert result['actual_before_seconds'] == pytest.approx(.1)
    restored = validate_root_journal_candidate(json.loads(result['recipe_bytes']))
    assert len(restored['journal']['frames']) == 1 and not buffer.pins
    coordinator.close()


def test_rejects_modified_journal_wrong_world_and_bad_evidence():
    world = World()
    buffer = ControlledRootJournalBuffer(world, before_seconds=0.)
    broken = candidate(world)
    broken['journal']['frames'][0]['speed_updates'].append({'label': 'traffic', 'speed': 1.0})
    with pytest.raises(ValueError):
        buffer.add(broken)
    broken = candidate(world)
    broken['root_observations'][0]['root_status'] = 'SUCCESS'
    with pytest.raises(ValueError):
        buffer.add(broken)
    wrong_frame = candidate(world)
    world.frame += 1
    with pytest.raises(ValueError, match='current world frame'):
        buffer.add(wrong_frame)


def test_boundary_candidate_preserves_sample_and_root_snapshots():
    world = World()
    legacy = candidate(world)
    state = {'sample': {'provider': {}, 'boundary': {}, 'vehicle_lights': {}}, 'root_snapshots': {key: {} for key in
        ('triggerer', 'distance', 'timeout', 'parallel', 'sequence', 'criterion', 'root')}}
    enriched = make_root_journal_candidate(episode_id=world.id, frame=world.frame,
        elapsed_seconds=world.get_snapshot().timestamp.elapsed_seconds, journal=legacy['journal'],
        root_observations=legacy['root_observations'], boundary_state=state)
    state['sample']['provider']['changed'] = True
    assert enriched['schema'] == 'controlled-root-journal-candidate-v2'
    assert enriched['boundary_state']['sample']['provider'] == {}
    del enriched['boundary_state']['root_snapshots']['timeout']
    with pytest.raises(ValueError, match='boundary observations'):
        validate_root_journal_candidate(enriched)

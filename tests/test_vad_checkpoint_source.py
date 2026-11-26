import json
import pytest
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.vad_checkpoint_source import load_vad_source


def make_source(store):
    image = store.put_artifact(b'camera', 'image/png')
    checkpoint = store.put_artifact(json.dumps({'prefix': []}).encode(), 'application/json')
    route = store.put_artifact(b'[]', 'application/json')
    training = TrainingRound('round', policy_checkpoint={'sha256': 'model'},
        configuration={'config_sha256': 'config', 'scope': 'controlled real VAD source; test'})
    run = CollectionRun('run', round_id='round')
    frames = [Frame('f{}'.format(i), run_id='run', frame_number=10+i, simulation_time_seconds=0.05*i,
        policy_context={'sampled_simulation': {}, 'action_for_next_tick': {}},
        metadata={'sensor_frames': {'CAM_FRONT': 10+i}}, artifacts={'CAM_FRONT': image}) for i in range(3)]
    trigger = Trigger('trigger', run_id='run', frame_id='f1')
    anchor = Anchor('anchor', trigger_id='trigger', frame_id='f0',
        metadata={'replay_verified': True, 'replay_verification_scope': 'controlled VAD anchor reconstructed; test'},
        artifacts={'simulator_checkpoint': checkpoint, 'dense_route': route})
    window = EventWindow('window', trigger_id='trigger', status='complete', frame_ids=[f.id for f in frames])
    store.save(training, run, *frames, trigger, anchor, window)
    return anchor, frames


def test_loads_verified_source_and_enforces_window_bounds(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_source(store)
        anchor, trigger, training, history, frames, recipe, route = load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])
        assert history == []
        assert [f.frame_number for f in frames] == [10, 11, 12]
        assert trigger.frame_id == 'f1'
        with pytest.raises(ValueError, match='continuation'):
            load_vad_source(store, 'anchor', 3, ['CAM_FRONT'])


def test_rejects_unverified_anchor_and_unsynchronized_source(tmp_path):
    with FeedbackStore(tmp_path) as store:
        anchor, frames = make_source(store)
        anchor.metadata['replay_verified'] = False
        store.save(anchor)
        with pytest.raises(ValueError, match='verified'):
            load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])
        anchor.metadata['replay_verified'] = True
        store.save(anchor)
        frames[1].metadata['sensor_frames']['CAM_FRONT'] = 100
        store.save(frames[1])
        with pytest.raises(ValueError, match='unsynchronized'):
            load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])


def test_loads_and_validates_pre_anchor_observation_history(tmp_path):
    with FeedbackStore(tmp_path) as store:
        anchor, frames = make_source(store)
        anchor.frame_id = frames[1].id
        anchor.observation_history = [frames[0].id]
        # Record links are immutable; replace the fixture with a new anchor.
        store.save(Anchor('history-anchor', trigger_id='trigger', frame_id=frames[1].id,
            observation_history=[frames[0].id], metadata=anchor.metadata, artifacts=anchor.artifacts))
        _, _, _, history, continuation, _, _ = load_vad_source(store, 'history-anchor', 1, ['CAM_FRONT'])
        assert [f.frame_number for f in history] == [10]
        assert [f.frame_number for f in continuation] == [11, 12]
        frames[0].metadata['sensor_frames']['CAM_FRONT'] = 999
        store.save(frames[0])
        with pytest.raises(ValueError, match='unsynchronized'):
            load_vad_source(store, 'history-anchor', 1, ['CAM_FRONT'])


def test_manual_override_source_requires_explicit_opt_in(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_source(store)
        training = store.get('round')
        training.configuration['scope'] = 'controlled mixed-policy source for test'
        training.configuration['source_mode'] = 'vad_replay_then_manual'
        store.save(training)
        with pytest.raises(ValueError, match='explicit opt-in'):
            load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])
        _, _, _, _, frames, _, _ = load_vad_source(
            store, 'anchor', 2, ['CAM_FRONT'], allow_mixed_source=True)
        assert len(frames) == 3


def test_real_criterion_source_requires_real_lane_evidence(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_source(store)
        training = store.get('round')
        training.configuration['source_mode'] = 'vad_standalone_lane_criterion'
        store.save(training)
        with pytest.raises(ValueError, match='real lane criterion'):
            load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])
        trigger = store.get('trigger')
        trigger.evidence = {'source': 'OUTSIDE_ROUTE_LANES_INFRACTION', 'details': {'synthetic': True}}
        store.save(trigger)
        with pytest.raises(ValueError, match='real lane criterion'):
            load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])
        trigger.evidence['details'] = {'percentage': 12.5}
        store.save(trigger)
        load_vad_source(store, 'anchor', 2, ['CAM_FRONT'])

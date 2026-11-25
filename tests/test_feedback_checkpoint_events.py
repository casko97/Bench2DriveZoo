import hashlib
from types import SimpleNamespace

import pytest

from feedback_pipeline import CollectionRun, FeedbackStore, TrainingRound
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame


class World:
    def __init__(self):
        self.frame = 0

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame / 10))


class Buffer:
    def __init__(self, world):
        self.world = world
        self.released = []
        self.selected = []

    def select_and_pin(self, frame, timestamp):
        self.selected.append((frame, timestamp))
        if timestamp < .5:
            raise LookupError('not enough pre-trigger history')
        payload = b'{"schema":"test"}'
        return SimpleNamespace(frame=2, elapsed_seconds=.2, episode_id=42,
                               sha256=hashlib.sha256(payload).hexdigest(), recipe_bytes=payload)

    def release(self, checkpoint):
        self.released.append(checkpoint.frame)


class Backend:
    def __init__(self, world):
        self.buffer = Buffer(world)
        self.actions = []
        self.error = None

    def observe_reactive(self, action, **source):
        if self.error:
            raise RuntimeError(self.error)
        self.actions.append((action, source))


def event(frame, time=100.):
    return {'frame': frame, 'simulation_time_seconds': time, 'type': 'collision', 'evidence': {}}


def test_future_and_late_triggers_use_the_observed_frame_time():
    world, seen = World(), []
    backend = Backend(world)
    coordinator = CheckpointEvents(world, backend, {'seed': 17}, seen.append)
    coordinator.trigger(event(6))
    for frame in range(7):
        world.frame = frame
        coordinator.observe({'steer': frame})
    assert seen[0]['_checkpoint']['trigger_time_seconds'] == .6
    assert backend.buffer.selected == [(6, .6)]
    assert backend.buffer.released == [2]
    coordinator.trigger(event(6, 999.))
    assert seen[1]['_checkpoint']['trigger_time_seconds'] == .6
    assert len(backend.actions) == 7


def test_failures_are_forwarded_and_unobserved_pending_triggers_are_flushed():
    world, seen = World(), []
    backend = Backend(world)
    coordinator = CheckpointEvents(world, backend, {}, seen.append, max_history_frames=2)
    for frame in range(4):
        world.frame = frame
        coordinator.observe({})
    coordinator.trigger(event(0))
    assert seen[-1]['_checkpoint']['status'] == 'failed'
    assert 'timing history' in seen[-1]['_checkpoint']['reason']
    backend.error = 'unsupported sensors'
    world.frame = 4
    coordinator.observe({})
    coordinator.trigger(event(4))
    assert 'unsupported sensors' in seen[-1]['_checkpoint']['reason']
    coordinator.trigger(event(5))
    coordinator.close()
    assert 'route ended' in seen[-1]['_checkpoint']['reason']


def test_pending_limit_and_release_on_writer_failure():
    world = World()
    backend = Backend(world)
    seen = []
    coordinator = CheckpointEvents(world, backend, {}, seen.append, max_pending_events=1)
    coordinator.trigger(event(10))
    coordinator.trigger(event(11))
    assert 'pending checkpoint trigger limit' in seen[0]['_checkpoint']['reason']
    coordinator.close()
    assert 'route ended' in seen[1]['_checkpoint']['reason']
    world.frame = 6
    coordinator = CheckpointEvents(world, backend, {}, lambda event: (_ for _ in ()).throw(RuntimeError('writer failed')))
    coordinator.observe({})
    with pytest.raises(RuntimeError, match='writer failed'):
        coordinator.trigger(event(6))
    assert backend.buffer.released == [2]


def test_triggered_window_persists_checkpoint_artifact_and_anchor(tmp_path):
    world = World()
    backend = Backend(world)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('round'), CollectionRun('run', round_id='round'),
                                   before=.8, after=.1, queue_size=100)
    coordinator = CheckpointEvents(world, backend, {}, recorder.trigger)
    for frame in range(12):
        world.frame = frame
        recorder.frame(CapturedFrame(frame, frame / 10, {'x': frame}, [], [], {}, {}))
        coordinator.observe({'steer': 0})
        if frame == 10:
            coordinator.trigger(event(frame, 1.2))
    coordinator.close()
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        anchor = store.get(store.list_ids('anchor')[0])
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'complete'
        assert trigger.metadata['simulator_checkpoint']['status'] == 'captured'
        assert trigger.metadata['simulator_checkpoint']['trigger_time_seconds'] == 1.0
        assert anchor.frame_id == 'run:2'
        assert anchor.status == 'pending' and anchor.metadata['replay_verified'] is False
        assert store.read_artifact(anchor.artifacts['simulator_checkpoint']) == b'{"schema":"test"}'


def test_missing_checkpoint_frame_does_not_create_a_valid_anchor(tmp_path):
    world = World()
    backend = Backend(world)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('round'), CollectionRun('run', round_id='round'),
                                   before=.2, after=.1, queue_size=100)
    coordinator = CheckpointEvents(world, backend, {}, recorder.trigger)
    for frame in range(12):
        world.frame = frame
        recorder.frame(CapturedFrame(frame, frame / 10, {}, [], [], {}, {}))
        coordinator.observe({})
        if frame == 10:
            coordinator.trigger(event(frame, 1.0))
    coordinator.close()
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        anchor = store.get(store.list_ids('anchor')[0])
        assert anchor.status == 'failed'
        assert store.get(anchor.frame_id).status == 'failed'


def test_incomplete_window_marks_captured_checkpoint_anchor_failed(tmp_path):
    world = World()
    backend = Backend(world)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('round'), CollectionRun('run', round_id='round'),
                                   before=.8, after=.5, queue_size=100)
    coordinator = CheckpointEvents(world, backend, {}, recorder.trigger)
    for frame in range(12):
        world.frame = frame
        recorder.frame(CapturedFrame(frame, frame / 10, {}, [], [], {}, {}))
        coordinator.observe({})
        if frame == 10:
            coordinator.trigger(event(frame, 1.0))
    coordinator.close()
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        anchor = store.get(store.list_ids('anchor')[0])
        assert anchor.frame_id == 'run:2'
        assert anchor.status == 'failed'
        assert 'event window incomplete' in anchor.reason


def test_synthetic_benchmark_callback_selects_rolling_checkpoint(tmp_path):
    from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
    class LaneEvent:
        def get_type(self):
            return SimpleNamespace(name='OUTSIDE_ROUTE_LANES_INFRACTION')
        def get_dict(self):
            return {'synthetic': True}
        def get_message(self):
            return 'synthetic event; no infraction claimed'
    world, selected = World(), []
    backend = Backend(world)
    coordinator = CheckpointEvents(world, backend, {}, selected.append)
    adapter = CarlaTriggerAdapter(str(tmp_path / 'triggers.jsonl'))
    adapter.reset({'scenario': 'controlled', 'synthetic_trigger': True})
    adapter.on_trigger = coordinator.trigger
    for frame in range(7):
        world.frame = frame
        coordinator.observe({'steer': 0.0})
    adapter.benchmark_event(LaneEvent(), 'updated', 6, .6)
    adapter.benchmark_event(LaneEvent(), 'updated', 6, .6)
    assert len(selected) == 1
    event = selected[0]
    assert event['evidence']['details']['synthetic'] is True
    assert event['_checkpoint']['status'] == 'captured'
    assert event['_checkpoint']['frame'] == 2
    assert event['_checkpoint']['actual_before_seconds'] == pytest.approx(.4)
    assert backend.buffer.released == [2]

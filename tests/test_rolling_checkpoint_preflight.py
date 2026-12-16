import hashlib
import json
import copy
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from feedback_pipeline import CollectionRun, FeedbackStore, TrainingRound
from feedback_pipeline.rolling_checkpoint_preflight import RollingCheckpointPreflight
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame, WindowAssembler


class World:
    def __init__(self):
        self.frame = 0
        self.reads = 0

    def get_snapshot(self):
        self.reads += 1
        return SimpleNamespace(frame=self.frame, timestamp=SimpleNamespace(elapsed_seconds=self.frame / 10))


class Backend:
    def inspect_checkpoint_capability(self, world):
        return {'schema': 'carla-reactive-checkpoint-preflight-v1', 'status': 'unsupported',
                'start_frame': world.frame, 'end_frame': world.frame, 'same_frame': True,
                'actors': [], 'actor_counts': {}, 'unsupported_reasons': ['sensors'],
                'unknown_conditions': ['controller_state']}


def rolling(monkeypatch, emit, **kwargs):
    import feedback_pipeline.rolling_checkpoint_preflight as module
    monkeypatch.setattr(module, '_load_backend', lambda path: (Backend(), {'path': path, 'sha256': 'test'}))
    world = World()
    return world, RollingCheckpointPreflight(world, 'backend', emit, **kwargs)


def event(frame):
    return {'frame': frame, 'simulation_time_seconds': 999.0, 'type': 'collision',
            'evidence': {'source': 'COLLISION_VEHICLE'}}


def test_selects_nearest_eligible_sample_using_trigger_frame_time(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=2, lookback_seconds=.1)
    for frame in range(1, 6):
        world.frame = frame
        sampler.observe()
    reads = world.reads
    sampler.trigger(event(5))
    assert world.reads == reads  # callback never reads the simulator
    p = emitted[0]['_preflight']
    assert p['status'] == 'sampled' and p['frame'] == 3
    assert p['trigger_time_seconds'] == .5 and p['actual_before_seconds'] == pytest.approx(.2)
    assert p['checkpoint_capture_allowed'] is False
    assert hashlib.sha256(p['report_bytes']).hexdigest() == p['sha256']
    assert json.loads(p['report_bytes'])['report']['status'] == 'unsupported'


def test_scenario_inventory_is_attached_to_candidate_and_latest_report(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
        scenario_inventory=lambda: {'start_frame': world.frame, 'end_frame': world.frame, 'nodes': []})
    for frame in (1, 2):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(2))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert report['candidate_frame'] == 1
    assert report['scenario_tree_inventory']['matches_candidate_frame'] is True
    assert json.loads(sampler.latest_report_bytes())['candidate_frame'] == 2
    sampler.close()
    assert json.loads(sampler.latest_report_bytes())['candidate_frame'] == 2


def test_vehicle_samples_are_bound_to_selected_pretrigger_frame(monkeypatch):
    emitted = []
    retained = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
        diagnostic_vehicle_sample=lambda: {'schema': 'feedback-diagnostic-vehicle-checkpoints-v1',
            'frame': world.frame, 'training_ready': False, 'vehicles': []},
        diagnostic_sample_sink=lambda envelope, raw: retained.append((envelope['candidate_frame'], json.loads(raw))))
    for frame in (1, 2):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(2))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert report['candidate_frame'] == 1
    assert report['diagnostic_vehicle_checkpoints']['frame'] == 1
    assert report['checkpoint_capture_allowed'] is False
    assert retained[0][0] == 1 and retained[0][1] == report
    sampler.close()
    assert json.loads(sampler.latest_report_bytes())['candidate_frame'] == 2


def test_traffic_light_sample_is_bound_to_selected_pretrigger_frame(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
        diagnostic_traffic_lights_sample=lambda: {'schema': 'feedback-diagnostic-traffic-lights-checkpoint-v1',
                                                   'frame': world.frame, 'training_ready': False})
    for frame in (1, 2):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(2))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert report['candidate_frame'] == 1
    assert report['diagnostic_traffic_lights_checkpoint']['frame'] == 1
    assert report['checkpoint_capture_allowed'] is False


def test_traffic_light_sample_error_is_retained_and_never_accepted(monkeypatch):
    emitted = []
    def fail():
        raise RuntimeError('light export rejected')
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
                             diagnostic_traffic_lights_sample=fail)
    for frame in (1, 2):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(2))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert 'light export rejected' in report['diagnostic_traffic_lights_checkpoint_error']
    assert 'diagnostic_traffic_lights_checkpoint' not in report
    assert report['checkpoint_capture_allowed'] is False


def test_pdm_context_is_bound_to_candidate_and_remains_unvalidated(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
        diagnostic_pdm_context=lambda: {'scenario_state_validated': False, 'empty_garage_context_candidate': True})
    for frame in (1, 2):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(2))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert report['diagnostic_pdm_context']['observed_frame'] == report['candidate_frame'] == 1
    assert report['diagnostic_pdm_context']['scenario_state_validated'] is False
    assert report['checkpoint_capture_allowed'] is False


def test_vehicle_sample_with_wrong_frame_records_error_without_losing_event(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=0,
        diagnostic_vehicle_sample=lambda: {'schema': 'feedback-diagnostic-vehicle-checkpoints-v1',
            'frame': 999, 'training_ready': False})
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    assert emitted[0]['_preflight']['status'] == 'sampled'
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert 'out-of-frame' in report['diagnostic_vehicle_checkpoint_error']
    assert 'diagnostic_vehicle_checkpoints' not in report
    assert report['checkpoint_capture_allowed'] is False


def test_vehicle_capture_retries_on_later_frames_without_claiming_partial_complete(monkeypatch):
    emitted = []
    calls = []
    def vehicle_sample():
        calls.append(world.frame)
        return {'schema': 'feedback-diagnostic-vehicle-checkpoints-v1', 'frame': world.frame,
                'training_ready': False, 'complete': world.frame == 3}
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=20, lookback_seconds=0,
                             diagnostic_vehicle_sample=vehicle_sample, diagnostic_retry_frames=3)
    for frame in range(1, 6):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(5))
    selected = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert calls == [1, 2, 3]
    assert selected['candidate_frame'] == 3
    assert selected['diagnostic_vehicle_checkpoints']['complete'] is True
    assert selected['checkpoint_capture_allowed'] is False


def test_vehicle_capture_prefers_latest_complete_eligible_sample(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=.1,
        diagnostic_vehicle_sample=lambda: {'schema': 'feedback-diagnostic-vehicle-checkpoints-v1',
            'frame': world.frame, 'training_ready': False, 'complete': world.frame == 2})
    for frame in range(1, 5):
        world.frame = frame
        sampler.observe()
    sampler.trigger(event(4))
    assert emitted[0]['_preflight']['frame'] == 2
    assert emitted[0]['_preflight']['selection_policy'] == 'latest_eligible_complete_vehicle_sample'


def test_inventory_error_does_not_invalidate_carla_capability_sample(monkeypatch):
    emitted = []
    def fail():
        raise RuntimeError('tree unavailable')
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=0,
                             scenario_inventory=fail)
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    report = json.loads(emitted[0]['_preflight']['report_bytes'])
    assert report['scenario_tree_inventory_error'] == 'RuntimeError: tree unavailable'
    assert emitted[0]['_preflight']['status'] == 'sampled'


def test_future_trigger_waits_for_frame_and_missing_history_is_explicit(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1,
                             lookback_seconds=.1, max_history_frames=3)
    sampler.trigger(event(2))
    assert not emitted
    for frame in (1, 2, 3, 4, 5):
        world.frame = frame
        sampler.observe()
    assert emitted[0]['_preflight']['frame'] == 1
    sampler.trigger(event(1))
    assert 'outside observed timing history' in emitted[1]['_preflight']['reason']
    sampler.trigger(event(8))
    summary = sampler.close()
    assert 'route ended' in emitted[2]['_preflight']['reason']
    assert summary['observed_frames'] == 5 and summary['samples_taken'] == 5
    assert summary['events_sampled'] == 1 and summary['events_failed'] == 2


def test_missing_lookback_and_sampling_failure_do_not_lose_events(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=1)
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    assert emitted[0]['_preflight']['status'] == 'failed'
    assert 'requested lookback' in emitted[0]['_preflight']['reason']
    sampler.backend.inspect_checkpoint_capability = lambda world: (_ for _ in ()).throw(RuntimeError('unavailable'))
    world.frame = 2
    sampler.observe()
    sampler.trigger(event(2))
    assert 'sampling failed' in emitted[1]['_preflight']['reason']


def test_pending_limit_emits_failure_instead_of_silently_dropping(monkeypatch):
    emitted = []
    _, sampler = rolling(monkeypatch, emitted.append, max_pending_events=1)
    sampler.trigger(event(4))
    sampler.trigger(event(5))
    assert emitted[0]['frame'] == 5
    assert 'pending preflight event limit' in emitted[0]['_preflight']['reason']
    sampler.close()
    assert emitted[1]['frame'] == 4 and emitted[1]['_preflight']['status'] == 'failed'


def test_world_advancing_before_inspection_invalidates_sample(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1)
    original = sampler.backend.inspect_checkpoint_capability
    def racing_backend(world):
        world.frame += 1
        return original(world)
    sampler.backend.inspect_checkpoint_capability = racing_backend
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    assert emitted[0]['_preflight']['status'] == 'failed'
    assert 'world advanced' in emitted[0]['_preflight']['reason']


def test_report_bytes_are_bounded_and_old_samples_are_evicted(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1,
                             lookback_seconds=.1, max_history_frames=3, max_report_bytes=1024)
    for frame in range(1, 9):
        world.frame = frame
        sampler.observe()
        assert sampler.sample_bytes <= 1024
        assert len(sampler.frames) <= 3
    sampler.trigger(event(8))
    assert emitted[0]['_preflight']['status'] == 'sampled'
    assert emitted[0]['_preflight']['frame'] == 7


def test_sample_persists_on_trigger_not_as_checkpoint_or_anchor(monkeypatch, tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=.2, after=.1, queue_size=20)
    world, sampler = rolling(monkeypatch, recorder.trigger, interval_frames=3, lookback_seconds=.1)
    try:
        for number in range(1, 6):
            world.frame = number
            sampler.observe()
            image = np.zeros((2, 2, 4), dtype=np.uint8)
            recorder.frame(CapturedFrame(number, number / 10, {}, [], [], {}, {'CAM_FRONT': (number, image)}))
        sampler.trigger(event(4))
        sampler.close()
    finally:
        recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        p = trigger.metadata['checkpoint_preflight']
        assert p['status'] == 'sampled' and p['frame'] == 1
        report = json.loads(store.read_artifact(trigger.artifacts['checkpoint_preflight']))
        assert report['candidate_frame'] == 1 and not report['checkpoint_capture_allowed']
        anchor = store.get(store.list_ids('anchor')[0])
        assert anchor.frame_id == 'run:3'  # the diagnostic candidate is not the window anchor
        assert 'simulator_checkpoint' not in anchor.artifacts
        assert not anchor.metadata['replay_verified']


@pytest.mark.parametrize('before', [2.2, 1.5])
def test_opt_in_anchor_uses_preflight_candidate_and_checks_window_coverage(monkeypatch, tmp_path, before):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=before, after=2.1, queue_size=100, align_preflight_anchor=True)
    world, sampler = rolling(monkeypatch, recorder.trigger, interval_frames=1, lookback_seconds=1.)
    try:
        for number in range(52):
            world.frame = number
            sampler.observe()
            recorder.frame(CapturedFrame(number, number / 10, {}, [], [], {}, {}))
            if number == 30:
                sampler.trigger(event(30))
        sampler.close()
    finally:
        recorder.close()
    with FeedbackStore(tmp_path) as store:
        anchor = store.get(store.list_ids('anchor')[0])
        trigger = store.get(anchor.trigger_id)
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'complete'
        assert anchor.frame_id == 'run:20' and anchor.status == 'pending'
        assert anchor.metadata['preflight_anchor']['frame'] == 20
        assert trigger.metadata['preflight_anchor']['frame'] == 20
        assert not anchor.metadata['replay_verified'] and 'simulator_checkpoint' not in anchor.artifacts
        assert anchor.metadata['preflight_anchor']['continuation_seconds'] == pytest.approx(3.1)
        assert anchor.metadata['preflight_anchor']['history_seconds'] >= 1.


def test_opt_in_anchor_failure_preserves_trigger_without_midpoint_fallback(tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=10, align_preflight_anchor=True)
    recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {}))
    trigger_event = event(1)
    trigger_event['_preflight'] = {'status': 'failed', 'reason': 'no candidate', 'checkpoint_capture_allowed': False}
    recorder.trigger(trigger_event)
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        assert trigger.metadata['preflight_anchor']['status'] == 'failed'
        assert not store.list_ids('anchor')


def test_rolling_preflight_requires_valid_limits(monkeypatch):
    for kwargs in ({'interval_frames': 0}, {'max_history_frames': 0},
                   {'max_report_bytes': 0}, {'lookback_seconds': float('nan')}):
        with pytest.raises(ValueError):
            rolling(monkeypatch, lambda event: None, **kwargs)


def test_corrupt_preflight_report_is_failed_without_creating_artifact(tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=10)
    recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {}))
    trigger_event = event(1)
    trigger_event['_preflight'] = {'status': 'sampled', 'sha256': 'wrong', 'report_bytes': b'{}'}
    recorder.trigger(trigger_event)
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        assert trigger.metadata['checkpoint_preflight']['status'] == 'failed'
        assert 'checkpoint_preflight' not in trigger.artifacts


def test_optional_candidates_are_bounded_by_recorded_window_and_persisted(monkeypatch, tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=.4, after=.1, queue_size=100)
    world, sampler = rolling(monkeypatch, recorder.trigger, interval_frames=1, lookback_seconds=.1,
        retain_candidates=True, scenario_inventory=lambda: {'start_frame': world.frame,
            'end_frame': world.frame, 'nodes': []})
    try:
        for number in range(1, 8):
            world.frame = number
            sampler.observe()
            recorder.frame(CapturedFrame(number, number / 10, {}, [], [], {}, {}))
            if number == 6:
                sampler.trigger(event(6))
        sampler.close()
    finally:
        recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        metadata = trigger.metadata['checkpoint_preflight_candidates']
        assert metadata['status'] == 'sampled' and metadata['excluded_outside_window'] == 1
        assert [x['frame'] for x in metadata['samples']] == [2, 3, 4, 5]
        for sample in metadata['samples']:
            raw = store.read_artifact(trigger.artifacts[sample['artifact']])
            assert hashlib.sha256(raw).hexdigest() == sample['sha256']
            report = json.loads(raw)
            assert report['candidate_frame'] == sample['frame']
            assert report['scenario_tree_inventory']['matches_candidate_frame'] is True
        from feedback_pipeline.preflight_candidate_reports import load_retained_candidate
        frame, raw, envelope = load_retained_candidate(store, trigger, 3)
        assert frame.frame_number == envelope['candidate_frame'] == 3
        with pytest.raises(ValueError, match='missing or ambiguous'):
            load_retained_candidate(store, trigger, 1)
        corrupted = copy.deepcopy(trigger)
        corrupted.metadata['checkpoint_preflight_candidates']['samples'][1]['sha256'] = 'bad'
        with pytest.raises(ValueError, match='digest'):
            load_retained_candidate(store, corrupted, 3)
        assert trigger.metadata['checkpoint_preflight']['frame'] == 5
        assert trigger.metadata['checkpoint_preflight']['checkpoint_capture_allowed'] is False
        anchor = store.get(store.list_ids('anchor')[0])
        output = tmp_path / 'candidate-audit.json'
        script = Path(__file__).resolve().parents[1] / 'scripts/audit_retained_preflight_candidates.py'
        subprocess.run([sys.executable, str(script), '--feedback-data', str(tmp_path), '--anchor', anchor.id,
                        '--output', str(output)], check=True, capture_output=True)
        audit = json.loads(output.read_text())
        assert [x['frame'] for x in audit['candidates']] == [2, 3, 4, 5]
        assert all(not x['has_one_second_history'] for x in audit['candidates'])
        assert audit['training_ready'] is False


def test_corrupt_retained_candidate_is_reported_without_publishing_artifacts(monkeypatch, tmp_path):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=0,
                             retain_candidates=True)
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    candidate = emitted[0]
    candidate['_preflight_candidates']['samples'][0]['sha256'] = 'bad'
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=10)
    recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {}))
    recorder.trigger(candidate)
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        trigger = store.get(store.list_ids('trigger')[0])
        assert trigger.metadata['checkpoint_preflight_candidates']['status'] == 'failed'
        assert not any(key.startswith('checkpoint_preflight_candidate_') for key in trigger.artifacts)
        assert 'checkpoint_preflight' in trigger.artifacts


def test_candidate_bytes_participate_in_pending_window_budget():
    completed = []
    assembler = WindowAssembler(1, 1, 100, 4, lambda *args: completed.append(args))
    assembler.trigger({'frame': 1, '_preflight_candidates': {'samples': [{'report_bytes': b'x' * 101}]}})
    assert len(completed) == 1
    assert completed[0][-1] == 'window buffer memory limit reached'


def test_retention_is_disabled_by_default(monkeypatch):
    emitted = []
    world, sampler = rolling(monkeypatch, emitted.append, interval_frames=1, lookback_seconds=0)
    world.frame = 1
    sampler.observe()
    sampler.trigger(event(1))
    assert '_preflight_candidates' not in emitted[0]


def test_retention_cannot_exceed_recorder_candidate_bounds(monkeypatch):
    with pytest.raises(ValueError, match='recorder bounds'):
        rolling(monkeypatch, lambda event: None, retain_candidates=True, max_history_frames=401)
    with pytest.raises(ValueError, match='recorder bounds'):
        rolling(monkeypatch, lambda event: None, retain_candidates=True, max_report_bytes=8*1024*1024+1)

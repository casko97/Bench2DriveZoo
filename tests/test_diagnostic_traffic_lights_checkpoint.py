from pathlib import Path
from types import SimpleNamespace

import pytest

from feedback_pipeline.diagnostic_traffic_lights_checkpoint import (
    capture_traffic_lights_sample, restore_traffic_lights_sample)


class World:
    def __init__(self):
        self.frame = 20

    def get_settings(self):
        return SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=.05)

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame)


def test_capture_and_restore_verify_frame_payload_and_identity(monkeypatch):
    calls = []
    def run(args, **kwargs):
        calls.append(args[2])
        if args[2] == 'export':
            Path(args[3]).write_bytes(b'portable-light-state')
        else:
            assert Path(args[3]).read_bytes() == b'portable-light-state'
    monkeypatch.setattr('feedback_pipeline.diagnostic_traffic_lights_checkpoint.subprocess.run', run)
    world = World()
    sample = capture_traffic_lights_sample(world, 'a' * 64, 2000, '/tmp/helper')
    assert sample['frame'] == 20 and sample['training_ready'] is False
    result = restore_traffic_lights_sample(world, sample, 'a' * 64, 2000, '/tmp/helper')
    assert result['target_frame'] == 20 and calls == ['export', 'import']
    sample['sha256'] = 'bad'
    with pytest.raises(ValueError, match='payload mismatch'):
        restore_traffic_lights_sample(world, sample, 'a' * 64, 2000, '/tmp/helper')
    assert calls == ['export', 'import']


def test_capture_rejects_world_advance(monkeypatch):
    world = World()
    def run(args, **kwargs):
        Path(args[3]).write_bytes(b'state')
        world.frame += 1
    monkeypatch.setattr('feedback_pipeline.diagnostic_traffic_lights_checkpoint.subprocess.run', run)
    with pytest.raises(ValueError, match='world advanced'):
        capture_traffic_lights_sample(world, 'a' * 64, 2000, '/tmp/helper')


def test_restore_rejects_wrong_build_before_import_and_frame_advance_after(monkeypatch):
    world = World()
    def run(args, **kwargs):
        if args[2] == 'export':
            Path(args[3]).write_bytes(b'state')
        else:
            world.frame += 1
    monkeypatch.setattr('feedback_pipeline.diagnostic_traffic_lights_checkpoint.subprocess.run', run)
    sample = capture_traffic_lights_sample(world, 'a' * 64, 2000, '/tmp/helper')
    with pytest.raises(ValueError, match='identity'):
        restore_traffic_lights_sample(world, sample, 'b' * 64, 2000, '/tmp/helper')
    assert world.frame == 20
    with pytest.raises(RuntimeError, match='discard'):
        restore_traffic_lights_sample(world, sample, 'a' * 64, 2000, '/tmp/helper')

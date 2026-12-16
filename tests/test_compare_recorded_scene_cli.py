import hashlib
import json
import sys

import pytest

from scripts import compare_recorded_scene


def test_every_frame_comparison_rejects_missing_released_frame(tmp_path, monkeypatch):
    trace = tmp_path / 'trace.jsonl'
    trace.write_bytes(b'bound source trace')
    source_actor = {'id': 1, 'type': 'vehicle.test', 'location': [0, 0, 0],
                    'rotation': [0, 0, 0], 'velocity': [0, 0, 0],
                    'angular_velocity': [0, 0, 0], 'acceleration': [0, 0, 0]}
    target_actor = dict(source_actor, id=11)
    source = {'frame': 10, 'end_frame': 10, 'failures': [], 'ego_id': 1, 'actors': [source_actor]}
    observation = {'source_frame': 10, 'frame': 100, 'end_frame': 100, 'failures': [],
                   'ego_id': 11, 'actors': [target_actor]}
    probe = {'status': 'completed', 'scenario_recorded_controls_scope': 'diagnostic',
             'source_trace_sha256': hashlib.sha256(trace.read_bytes()).hexdigest(),
             'source_actor': {'id': 1}, 'ego_spawn': {'target_actor_id': 11},
             'camera_capture': {'source_replay_frame': 10},
             'background_follow_frames': [{'source_control_frame': 10}, {'source_control_frame': 11}],
             'live_scene_actor_observations': [observation]}
    probe_path = tmp_path / 'probe.json'
    probe_path.write_text(json.dumps(probe))
    monkeypatch.setattr(compare_recorded_scene, 'read_trace', lambda _: (None, [source], None))
    monkeypatch.setattr(sys, 'argv', ['compare_recorded_scene', '--probe', str(probe_path),
        '--replay-trace', str(trace), '--output', str(tmp_path / 'out.json'), '--require-every-frame'])
    with pytest.raises(ValueError, match='scene observation series incomplete'):
        compare_recorded_scene.main()

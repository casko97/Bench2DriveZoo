import hashlib
import json
import sys

import pytest

from scripts import compare_partial_pdm_actor_motion


def test_missing_pdm_frame_is_rejected(tmp_path, monkeypatch):
    replay_path = tmp_path / 'replay.jsonl'
    benchmark_path = tmp_path / 'benchmark.jsonl'
    replay_path.write_bytes(b'replay')
    benchmark_path.write_bytes(b'benchmark')
    probe = {'status': 'completed', 'training_ready': False,
             'source_trace_sha256': hashlib.sha256(replay_path.read_bytes()).hexdigest(),
             'source_actor': {'id': 1}, 'ego_spawn': {'target_actor_id': 11},
             'camera_capture': {'source_replay_frame': 10},
             'background_follow_frames': [{'source_observed_frame': 10, 'actors': []}],
             'event_actor_observations': [],
             'pdm_decisions': [{'source_frame': 10, 'target_frame': 100, 'control': {},
                                'policy_diagnostic': {'vehicle_inputs': []}}]}
    probe_path = tmp_path / 'probe.json'
    probe_path.write_text(json.dumps(probe))
    replay = [{'kind': 'replayed_control', 'frame': 10, 'source_frame': 20}]
    benchmark = [{'kind': 'diagnostic_pdm_control', 'source_frame': 20, 'frame': 200,
                  'control': {}, 'policy_diagnostic': {'vehicle_inputs': []}}]
    def read_trace(path):
        return (replay if path == replay_path else benchmark, [],
                {'control_replay_source_sha256': 'shared-source'})
    monkeypatch.setattr(compare_partial_pdm_actor_motion, 'read_trace', read_trace)
    monkeypatch.setattr(sys, 'argv', ['compare_partial_pdm_actor_motion', '--probe', str(probe_path),
        '--replay-trace', str(replay_path), '--benchmark-pdm-trace', str(benchmark_path),
        '--output', str(tmp_path / 'out.json')])
    with pytest.raises(ValueError, match='missing partial actor observation'):
        compare_partial_pdm_actor_motion.main()

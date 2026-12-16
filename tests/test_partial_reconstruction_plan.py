import pytest
import feedback_pipeline.partial_reconstruction_plan as module


def trace():
    mapped = [{'kind': 'replayed_control', 'frame': 1000+i, 'source_frame': 100+i} for i in range(-22, 61)]
    return mapped + [{'kind': 'batch_rpc_begin', 'call_id': 1, 'frame': 900, 'commands': [{}]},
                     {'kind': 'batch_rpc_end', 'call_id': 1}]


def setup_stubs(monkeypatch):
    monkeypatch.setattr(module, 'project_failed_spawn_batch', lambda begin, end: {'source_frame': begin['frame']})
    monkeypatch.setattr(module, 'project_ego_spawn', lambda records: {'source_end_frame': 890})
    monkeypatch.setattr(module, 'validate_continuation', lambda *args, **kwargs: None)
    monkeypatch.setattr(module, 'validate_observed_prefix_coverage', lambda *args, **kwargs: {'checked': True})
    monkeypatch.setattr(module, 'plan_navigation_start', lambda *args: {'checked': True})


def test_selects_exact_mapped_window_and_bootstrap(monkeypatch):
    setup_stubs(monkeypatch)
    result = module.select_partial_reconstruction(trace(), [], {'candidate_frame': 100})
    assert result['batch_call_id'] == 1 and result['follow_frames'] == 159
    assert result['candidate_replay_frame'] == 1000 and result['training_ready'] is False


def test_rejects_missing_mapping_and_ambiguous_batch(monkeypatch):
    setup_stubs(monkeypatch)
    records = trace()
    records.pop(0)
    with pytest.raises(ValueError, match='window mapping incomplete'):
        module.select_partial_reconstruction(records, [], {'candidate_frame': 100})
    records = trace() + [{'kind': 'batch_rpc_begin', 'call_id': 2, 'frame': 950, 'commands': [{}]}]
    with pytest.raises(ValueError, match='one observed'):
        module.select_partial_reconstruction(records, [], {'candidate_frame': 100})

from pathlib import Path
import pytest

from scripts.run_event_pdm_benchmark import pdm_environment
from test_run_event_recorded_replay import settings


def probe():
    return {'status': 'completed', 'training_ready': False,
            'pdm_decisions': [{'source_frame': i, 'policy_diagnostic': {'planner_alignment': {
                'initialization': {'reanchored': True}}}} for i in range(100, 160)]}


def test_pdm_environment_reanchors_at_candidate_and_preserves_seed():
    env = pdm_environment({'FEEDBACK_DIAGNOSTIC_PDM_REANCHOR': '0'}, settings(), Path('/tmp/source'),
                          Path('/tmp/out'), 100, 30000, 50000, Path('/bin/true'), probe())
    assert env['FEEDBACK_DIAGNOSTIC_PDM_FRAME'] == '100'
    assert env['FEEDBACK_DIAGNOSTIC_PDM_REANCHOR'] == '1'
    assert env['FEEDBACK_RANDOM_SEED'] == '3'


def test_pdm_environment_preserves_executable_symlink(tmp_path):
    python = tmp_path / 'venv' / 'bin' / 'python'
    python.parent.mkdir(parents=True)
    python.symlink_to('/bin/true')
    env = pdm_environment({}, settings(), Path('/tmp/source'), Path('/tmp/out'), 100,
                          30000, 50000, python.absolute(), probe())
    assert env['FEEDBACK_DIAGNOSTIC_PDM_PYTHON'] == str(python)


def test_pdm_environment_rejects_mismatched_policy_or_incomplete_rollout():
    value = probe()
    value['pdm_decisions'][0]['policy_diagnostic']['planner_alignment']['initialization']['reanchored'] = False
    with pytest.raises(ValueError, match='not reanchored'):
        pdm_environment({}, settings(), Path('/tmp/source'), Path('/tmp/out'), 100, 1, 2, Path('/bin/true'), value)
    value = probe()
    value['pdm_decisions'].pop()
    with pytest.raises(ValueError, match='60 consecutive'):
        pdm_environment({}, settings(), Path('/tmp/source'), Path('/tmp/out'), 100, 1, 2, Path('/bin/true'), value)

from types import SimpleNamespace
from feedback_pipeline.pdm_comparison_workflow import run_pdm_comparisons


def test_missing_comparison_reports_cannot_pass(monkeypatch, tmp_path):
    monkeypatch.setattr('feedback_pipeline.pdm_comparison_workflow.subprocess.run',
                        lambda *args, **kwargs: SimpleNamespace(returncode=0))
    result = run_pdm_comparisons(root=tmp_path, python='/bin/true', output=tmp_path,
        source_trace='/tmp/source', replay_trace='/tmp/replay', benchmark_trace='/tmp/pdm', probe='/tmp/probe')
    assert result['observed_assessment']['status'] == 'incomplete'
    assert all(value['status'] == 'failed' for value in result['comparisons'].values())
    assert all('unavailable' in value['detail'] for value in result['comparisons'].values())

from scripts.render_checkpoint_pdm_comparison import comparison_limitations


def test_comparison_manifest_reports_actual_hybrid_setting():
    disabled = comparison_limitations({'settings': {'diagnostic_tm_hybrid_disabled': True}})
    normal = comparison_limitations({'settings': {'diagnostic_tm_hybrid_disabled': False}})
    unknown = comparison_limitations({'settings': {}})
    assert 'source used hybrid physics disabled' in disabled
    assert 'source used hybrid physics disabled' not in normal
    assert 'source hybrid setting is not recorded' in unknown

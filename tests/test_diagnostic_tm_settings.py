import pytest

from feedback_pipeline.diagnostic_tm_settings import project_settings


def call(call_id, frame, value, *, actor=10, error=None):
    return [dict(kind='background_tm_begin', call_id=call_id, frame=frame,
                 method='set_desired_speed', args=[{'actor_id': actor}, value], kwargs={}),
            dict(kind='background_tm_end', call_id=call_id, frame=frame,
                 method='set_desired_speed', method_error=error, sequence=call_id)]


def test_last_successful_pre_boundary_setting_for_present_actor():
    rows = call(1, 3, 10) + call(2, 4, 20) + call(3, 5, 30) + call(4, 4, 90, actor=11)
    assert project_settings(rows, 5, {10}) == [dict(actor_id=10, method='set_desired_speed',
                                                    value=20, frame=4, sequence=2)]


def test_rejects_unpaired_or_spanning_calls():
    with pytest.raises(ValueError, match='unfinished'):
        project_settings(call(1, 3, 10)[:1], 5, {10})
    rows = call(1, 3, 10)
    rows[1]['frame'] = 4
    with pytest.raises(ValueError, match='spans frames'):
        project_settings(rows, 5, {10})

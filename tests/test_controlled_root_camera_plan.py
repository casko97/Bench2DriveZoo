import copy

import pytest
from feedback_pipeline.controlled_root_camera_plan import camera_plan, validate_camera_plan


def test_controlled_camera_plan_is_bounded_and_round_trips():
    plan = camera_plan()
    assert validate_camera_plan(plan, 60, 31) == plan
    previous = copy.deepcopy(plan)
    previous['spawn_after_tick'], previous['first_capture_tick'] = 15, 21
    assert validate_camera_plan(previous, 60, 31) == previous
    for prefix, selected in ((60, 10), (11, 11), (10, 9)):
        with pytest.raises(ValueError):
            validate_camera_plan(plan, prefix, selected)


def test_controlled_camera_plan_rejects_modified_cameras_and_schedule():
    plan = camera_plan()
    wrong = copy.deepcopy(plan)
    wrong['configs']['front']['width'] = 320
    with pytest.raises(ValueError):
        validate_camera_plan(wrong, 60, 31)
    wrong = copy.deepcopy(plan)
    wrong['spawn_after_tick'] = 0
    with pytest.raises(ValueError):
        validate_camera_plan(wrong, 60, 31)

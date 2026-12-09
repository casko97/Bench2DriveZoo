import copy

import pytest
pytest.importorskip('checkpoint_navigation_experiment')
from feedback_pipeline.controlled_root_navigation_plan import (navigation_plan, validate_navigation_plan,
                                                               validate_source_navigation)


def fixture():
    plan = navigation_plan()
    candidate = {'frame': 100, 'journal': {'frames': [{}] * 8}}
    frames = []
    for i in range(7):
        frame = 98 + i
        frames.append({'frame': frame, 'phase': 'prefix' if i < 5 else 'continuation',
            'elapsed_seconds': frame * .05, 'speed_mps': 0., 'snapshot_speed_mps': 0.,
            'GPS': {'frame': frame, 'values': [0., 0., 0.]},
            'IMU': {'frame': frame, 'values': [0.] * 7}})
    source = {'scope': 'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint',
              'config': plan['config'], 'frames': frames}
    return plan, candidate, source


def test_navigation_plan_and_observations_are_frame_aligned():
    plan, candidate, source = fixture()
    assert validate_navigation_plan(plan, 10, 8) == plan
    assert validate_source_navigation(source, plan, candidate, 10, 2) == source


@pytest.mark.parametrize('bad', ['seed', 'frame', 'imu', 'phase', 'length'])
def test_navigation_rejects_mismatched_schedule_or_measurements(bad):
    plan, candidate, source = copy.deepcopy(fixture())
    if bad == 'seed':
        plan['config']['imu']['attributes']['noise_seed'] = '9'
        with pytest.raises(ValueError):
            validate_navigation_plan(plan, 10, 8)
        return
    if bad == 'frame':
        source['frames'][1]['IMU']['frame'] += 1
    elif bad == 'imu':
        source['frames'][1]['IMU']['values'][0] = float('nan')
    elif bad == 'phase':
        source['frames'][0]['phase'] = 'continuation'
    else:
        source['frames'].pop()
    with pytest.raises(ValueError):
        validate_source_navigation(source, plan, candidate, 10, 2)

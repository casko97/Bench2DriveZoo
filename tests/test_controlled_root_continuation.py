import pytest
from feedback_pipeline.controlled_root_continuation import require_matching_continuation


def summary():
    return {'frames': 2, 'triggerer_equal_frames': 2, 'physics_equal_frames': 2,
            'provider_equal_frames': 2, 'drive_distance_equal_frames': 2,
            'timeout_semantic_equal_frames': 2, 'criterion_semantic_equal_frames': 2,
            'scenario_sequence_equal_frames': 2, 'route_root_equal_frames': 2,
            'background_road_exact': True}


def test_matching_continuation_requires_all_observations():
    row = summary()
    require_matching_continuation(row, 2)
    for key in row:
        bad = dict(row)
        del bad[key]
        with pytest.raises(ValueError):
            require_matching_continuation(bad, 2)
    row['physics_equal_frames'] = 1
    with pytest.raises(ValueError):
        require_matching_continuation(row, 2)

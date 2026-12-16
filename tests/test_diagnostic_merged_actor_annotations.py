import pytest

from scripts.export_diagnostic_merged_actor_annotations import target_actor


def test_target_actor_preserves_trace_pose_and_live_box_axes():
    actor = {'id': 7, 'type': 'vehicle.test', 'role': 'background',
             'transform': {'location': [1, 2, 3], 'rotation': [4, 5, 6]}, 'velocity': [7, 8, 9]}
    box = {'id': 7, 'type': 'vehicle.test', 'role': 'background', 'bounding_box': {
        'location': {'x': 1, 'y': 2, 'z': 3}, 'extent': {'x': 4, 'y': 5, 'z': 6},
        'rotation_degrees': {'roll': 9, 'pitch': 7, 'yaw': 8}}}
    result = target_actor(actor, box)
    assert result['location'] == [1, 2, 3]
    assert result['bounding_box']['rotation'] == [7, 8, 9]
    assert result['bounding_box']['extent'] == [4, 5, 6]
    box['type'] = 'vehicle.other'
    with pytest.raises(ValueError, match='identity differ'):
        target_actor(actor, box)

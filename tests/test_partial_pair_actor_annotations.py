import numpy as np

from feedback_pipeline.lidar_capture import collector_lidar_spec
from feedback_pipeline.partial_pair_actor_annotations import annotate_dynamic_actor, load_vad_mapping


def test_actor_count_uses_collector_strict_bounds_and_class_mapping():
    ego = {'location': [0., 0., 0.], 'rotation': [0., 0., 0.]}
    actor = {'id': 5, 'type': 'vehicle.test', 'location': [10., 0., 0.], 'rotation': [0., 0., 0.],
             'velocity': [2., 0., 0.], 'bounding_box': {'location': [0., 0., 0.],
                'extent': [2., 1., 1.], 'rotation': [0., 0., 0.]}}
    points = np.array([[10., 0., 0.], [12., 0., 0.], [20., 0., 0.]])
    result = annotate_dynamic_actor(actor, ego, collector_lidar_spec(), points, points[:1], {'vehicle.test': 'car'})
    assert result['vad_class'] == 'car'
    assert result['num_points_current_half_sweep'] == 1
    assert result['num_points_merged_diagnostic'] == 1
    assert len(result['predicted_box']) == 9
    assert result['visibility'] is None
    actor['bounding_box']['rotation'][1] = 2.
    assert annotate_dynamic_actor(actor, ego, collector_lidar_spec(), points, points, {})['predicted_box'] is None


def test_mapping_is_read_as_literal_without_executing_config(tmp_path):
    path = tmp_path / 'config.py'
    path.write_text("raise RuntimeError('must not execute')\nNameMapping = {'vehicle.a': 'car', 'vehicle.a': 'van'}\n")
    assert load_vad_mapping(path) == {'vehicle.a': 'van'}

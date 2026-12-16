import numpy as np
import pytest

from feedback_pipeline.partial_pair_temporal import derive_boundary_targets, derive_boundary_detection


def infos_with_linear_motion():
    result = []
    for i in range(41):
        world2lidar = np.eye(4)
        world2lidar[0, 3] = -.1 * i
        npc = np.eye(4)
        npc[0, 3] = 10. + .2 * i
        result.append({'sensors': {'LIDAR_TOP': {'world2lidar': world2lidar}},
                       'gt_ids': np.array([7]), 'gt_names': np.array(['vehicle.test'], dtype=object),
                       'gt_boxes': np.zeros((1, 9)), 'npc2world': np.array([npc]), 'command_near': None})
    return result


def test_native_vad_loader_offsets_and_masks():
    from mmcv.datasets.B2D_vad_dataset import B2D_VAD_Dataset
    infos = infos_with_linear_motion()
    result = derive_boundary_targets(B2D_VAD_Dataset, infos, 10, {'vehicle.test': 'car'}, ['car'])
    assert np.asarray(result['ego_history_offsets']) == pytest.approx(np.array([[.5, 0.], [.5, 0.]]))
    assert np.asarray(result['ego_future_offsets']) == pytest.approx(np.array([[.5, 0.]] * 6))
    assert result['ego_future_mask'] == [1.] * 6
    assert np.asarray(result['actors'][0]['future_offsets']) == pytest.approx(np.array([[1., 0.]] * 6))
    assert result['actors'][0]['consecutive_observation_mask'] == [1] * 6
    assert infos[10]['gt_names'].tolist() == ['vehicle.test']


def test_gap_is_flagged_even_when_loader_masks_next_observation():
    from mmcv.datasets.B2D_vad_dataset import B2D_VAD_Dataset
    infos = infos_with_linear_motion()
    infos[20]['gt_ids'] = np.array([], dtype=np.int64)
    infos[20]['gt_names'] = np.array([], dtype=object)
    infos[20]['gt_boxes'] = np.zeros((0, 9))
    infos[20]['npc2world'] = np.zeros((0, 4, 4))
    result = derive_boundary_targets(B2D_VAD_Dataset, infos, 10, {'vehicle.test': 'car'}, ['car'])
    actor = result['actors'][0]
    assert actor['vad_future_mask'][:3] == [1., 0., 1.]
    assert actor['consecutive_observation_mask'][:3] == [1, 0, 0]
    with pytest.raises(ValueError, match='history or continuation'):
        derive_boundary_targets(B2D_VAD_Dataset, infos, 9, {}, ['car'])


def test_native_annotation_loader_filters_zero_point_actors():
    from mmcv.datasets.B2D_vad_dataset import B2D_VAD_Dataset
    infos = infos_with_linear_motion()
    for info in infos:
        info['num_points'] = np.array([0], dtype=np.int64)
    result = derive_boundary_detection(B2D_VAD_Dataset, infos, 10, {'vehicle.test': 'car'}, ['car'])
    assert result['kept_actor_ids'] == []
    assert result['filtered_zero_point_actor_ids'] == [7]
    infos[10]['num_points'][0] = 3
    result = derive_boundary_detection(B2D_VAD_Dataset, infos, 10, {'vehicle.test': 'car'}, ['car'])
    assert result['kept_actor_ids'] == [7]
    assert result['labels'] == [0]
    assert len(result['actor_attributes'][0]) == 34

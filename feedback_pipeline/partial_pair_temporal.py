"""Build boundary-frame VAD temporal targets from a diagnostic paired window."""
import copy
from types import SimpleNamespace

import numpy as np
from .lidar_capture import collector_lidar_spec
from .openloop_actor_geometry import actor_to_mini_world
from .openloop_lidar_calibration import predicted_mini_world_to_lidar


def _vector(value, keys):
    return [value[k] for k in keys] if isinstance(value, dict) else list(value)


def build_branch_infos(pair, annotations, branch):
    if branch not in ('original', 'reconstructed') or len(pair['samples']) != len(annotations['samples']):
        raise ValueError('incompatible temporal inputs')
    infos, omissions, seen_types = [], [], {}
    spec = collector_lidar_spec()
    for sample, ann in zip(pair['samples'], annotations['samples']):
        if (sample['original_source_frame'] != ann['original_source_frame'] or sample['target_frame'] != ann['target_frame']):
            raise ValueError('annotation sample is not aligned with the pair')
        data = sample[branch]
        if branch == 'original':
            ego_loc = _vector(data['ego_state']['location'], ('x', 'y', 'z'))
            ego_rot = _vector(data['ego_state']['rotation_degrees'], ('pitch', 'yaw', 'roll'))
        else:
            ego_loc, ego_rot = data['ego_state']['location'], data['ego_state']['rotation']
        world2lidar = predicted_mini_world_to_lidar(spec, dict(zip(('x', 'y', 'z'), ego_loc)),
                                                   dict(zip(('pitch', 'yaw', 'roll'), ego_rot)))
        actors = {a['id']: a for a in data['actor_states']}
        if len(actors) != len(data['actor_states']):
            raise ValueError('duplicate actor id')
        ids, names, boxes, matrices, counts = [], [], [], [], []
        for item in ann[branch]['dynamic_actors']:
            actor = actors.get(item['id'])
            if actor is None or actor['type'] != item['type']:
                raise ValueError('actor annotation has no matching state')
            if item['predicted_box'] is None or item['vad_class'] is None:
                omissions.append({'source_frame': sample['original_source_frame'], 'id': item['id'],
                                  'reason': 'unmapped type or unsupported predicted box'})
                continue
            old_type = seen_types.setdefault(item['id'], item['type'])
            if old_type != item['type']:
                raise ValueError('actor id was observed with multiple types')
            if branch == 'original':
                loc = _vector(actor['location'], ('x', 'y', 'z'))
                rot = _vector(actor['rotation_degrees'], ('pitch', 'yaw', 'roll'))
            else:
                loc, rot = actor['location'], actor['rotation']
            npc2world = actor_to_mini_world(dict(zip(('x', 'y', 'z'), loc)), dict(zip(('pitch', 'yaw', 'roll'), rot)))
            ids.append(item['id'])
            names.append(item['type'])
            boxes.append(item['predicted_box'])
            matrices.append(npc2world)
            count = item['num_points_current_half_sweep']
            if type(count) is not int or count < 0:
                raise ValueError('invalid current half-sweep point count')
            counts.append(count)
        infos.append({'sensors': {'LIDAR_TOP': {'world2lidar': np.asarray(world2lidar, dtype=np.float64)}},
                      'gt_ids': np.asarray(ids, dtype=np.int64), 'gt_names': np.asarray(names, dtype=object),
                      'gt_boxes': np.asarray(boxes, dtype=np.float64).reshape(-1, 9),
                      'num_points': np.asarray(counts, dtype=np.int64),
                      'npc2world': np.asarray(matrices, dtype=np.float64).reshape(-1, 4, 4),
                      # No command is exported. The loader's command function is stubbed below.
                      'command_near': None})
    return infos, omissions


def derive_boundary_detection(loader_class, infos, anchor_index, mapping, classes, sample_interval=5):
    """Apply the actual VAD annotation loader to the estimated half-sweep counts."""
    from mmcv.core.bbox.structures.box_3d_mode import Box3DMode
    stable_infos = copy.deepcopy(infos)
    if not 0 <= anchor_index < len(stable_infos):
        raise ValueError('anchor outside infos')
    info = stable_infos[anchor_index]
    if len(info['num_points']) != len(info['gt_ids']):
        raise ValueError('point counts and actor IDs differ in length')
    shim = SimpleNamespace(get_data_by_index=lambda index: stable_infos[index],
        is_in_same_route=lambda current, adjacent: 0 <= adjacent < len(stable_infos),
        NameMapping=mapping, CLASSES=tuple(classes), with_velocity=True, box_mode_3d=Box3DMode.LIDAR,
        sample_interval=sample_interval, future_frames=6)
    shim.get_box_attr_labels = lambda index, rate, count: loader_class.get_box_attr_labels(shim, index, rate, count)
    loaded = loader_class.get_ann_info(shim, anchor_index)
    mask = np.asarray(info['num_points']) != 0
    ids = np.asarray(info['gt_ids'])[mask]
    boxes = loaded['gt_bboxes_3d'].tensor.cpu().numpy()
    if len(ids) != len(boxes) or len(ids) != len(loaded['gt_labels_3d']) or len(ids) != len(loaded['attr_labels']):
        raise ValueError('VAD annotation loader output is inconsistent')
    return {'kept_actor_ids': ids.tolist(), 'filtered_zero_point_actor_ids': np.asarray(info['gt_ids'])[~mask].tolist(),
            'labels': loaded['gt_labels_3d'].tolist(), 'names': loaded['gt_names'].tolist(),
            'boxes': boxes.tolist(), 'actor_attributes': loaded['attr_labels'].tolist(),
            'point_count_convention': 'estimated collector-style current half-sweep',
            'limitations': ['point counts and box inputs remain diagnostic estimates',
                            'only the boundary frame was passed through get_ann_info']}


def derive_boundary_targets(loader_class, infos, anchor_index, mapping, classes, sample_interval=5):
    if (type(anchor_index) is not int or type(sample_interval) is not int or sample_interval <= 0 or
            anchor_index - 2*sample_interval < 0 or anchor_index + 6*sample_interval >= len(infos)):
        raise ValueError('boundary lacks required history or continuation')
    stable_infos = copy.deepcopy(infos)
    shim = SimpleNamespace(get_data_by_index=lambda index: stable_infos[index],
        is_in_same_route=lambda current, adjacent: 0 <= adjacent < len(stable_infos),
        command2hot=lambda command: np.zeros(6), NameMapping=mapping, CLASSES=tuple(classes))
    history, future, future_mask, _ = loader_class.get_ego_trajs(shim, anchor_index, sample_interval, 2, 6)
    attrs = loader_class.get_box_attr_labels(shim, anchor_index, sample_interval, 6)
    ids = stable_infos[anchor_index]['gt_ids'].tolist()
    if attrs.shape != (len(ids), 34):
        raise ValueError('unexpected VAD actor attribute shape')
    actor_rows = []
    for index, ident in enumerate(ids):
        presence = [int(ident in stable_infos[anchor_index + j*sample_interval]['gt_ids']) for j in range(7)]
        conservative = [presence[j] * presence[j+1] for j in range(6)]
        actor_rows.append({'id': ident, 'type': infos[anchor_index]['gt_names'][index],
                           'future_offsets': attrs[index, :12].reshape(6, 2).tolist(),
                           'vad_future_mask': attrs[index, 12:18].tolist(),
                           'consecutive_observation_mask': conservative,
                           'goal_class': float(attrs[index, 18]), 'local_features': attrs[index, 19:28].tolist(),
                           'future_yaw_offsets': attrs[index, 28:34].tolist()})
    return {'ego_history_offsets': history.tolist(), 'ego_future_offsets': future.tolist(),
            'ego_future_mask': future_mask.tolist(), 'actors': actor_rows,
            'command': None, 'future_all_valid': bool((future_mask == 1).all()),
            'limitations': ['predicted rigid-mount transforms and actor observations are not accepted ground truth',
                'actor IDs are episode-local and missing observations do not distinguish absence from capture limits',
                'VAD future mask checks the next sample; consecutive mask also requires the prior sample',
                'route command and complete map/static annotations are not reconstructed']}

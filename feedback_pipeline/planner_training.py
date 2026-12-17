"""Train only VAD's planner on cached inputs from the frozen rest of the model.

With perception and motion prediction frozen, the planner's inputs never
change, so they are computed once per sample. No detection or map label is used.
"""
import contextlib

import torch

PLANNER_MODULES = ('ego_query', 'ego_agent_pos_mlp', 'ego_agent_decoder', 'ego_map_pos_mlp', 'ego_map_decoder',
                   'ego_fut_decoder')
LOSSES = ('loss_plan_reg', 'loss_plan_bound', 'loss_plan_col', 'loss_plan_dir')


def planner_parameters(head):
    """Freeze the head except the planner and return the planner's parameters."""
    if head.ego_his_encoder is not None or head.ego_lcf_feat_idx is not None:
        raise ValueError('only the planner without ego history and status inputs is supported')
    for p in head.parameters():
        p.requires_grad_(False)
    chosen = [p for name in PLANNER_MODULES for p in getattr(head, name).parameters()]
    for p in chosen:
        p.requires_grad_(True)
    return chosen


@contextlib.contextmanager
def record_planner_inputs(head):
    """Collect what the two planner decoders receive during a full forward pass."""
    seen, originals = {}, {}

    def wrap(name):
        module = getattr(head, name)
        originals[name] = module.forward

        def forward(*args, **kwargs):
            seen[name] = (args, kwargs)
            return originals[name](*args, **kwargs)
        module.forward = forward
    positions = {}

    def positions_hook(name):
        return lambda module, args: positions.setdefault(name, []).append(args[0])
    handles = [getattr(head, n).register_forward_pre_hook(positions_hook(n))
               for n in ('ego_agent_pos_mlp', 'ego_map_pos_mlp')]
    for name in ('ego_agent_decoder', 'ego_map_decoder'):
        wrap(name)
    result = {}
    try:
        yield result
        for part in ('agent', 'map'):
            kwargs = seen['ego_{}_decoder'.format(part)][1]
            # The first position is the ego vehicle itself, the second the others.
            result[part] = {'query': kwargs['key'], 'position': positions['ego_{}_pos_mlp'.format(part)][-1],
                            'mask': kwargs['key_padding_mask']}
    finally:
        for handle in handles:
            handle.remove()
        for name in originals:
            del getattr(head, name).forward  # Uncovers the class's own method.


def plan(head, inputs):
    """VADHead.forward's planning part: [1, commands, steps, 2] offsets."""
    query = head.ego_query.weight.unsqueeze(1)
    outputs = []
    for part in ('agent', 'map'):
        data, position = inputs[part], getattr(head, 'ego_{}_pos_mlp'.format(part))
        ego = position(torch.zeros((1, 1, 2), device=query.device))
        query = getattr(head, 'ego_{}_decoder'.format(part))(
            query=query, key=data['query'], value=data['query'], query_pos=ego.permute(1, 0, 2),
            key_pos=position(data['position']).permute(1, 0, 2), key_padding_mask=data['mask'])
        outputs.append(query.permute(1, 0, 2))
    return head.ego_fut_decoder(torch.cat(outputs, dim=-1)).reshape(1, head.ego_fut_mode, head.fut_ts, 2)


def constraint_inputs(head, outs):
    """The model's own predictions used by VAD's lane and collision constraints."""
    count = outs['all_traj_preds'].shape[2]
    return [outs['map_all_pts_preds'][-1], outs['map_all_cls_scores'][-1].sigmoid(), outs['all_bbox_preds'][-1][..., :2],
            outs['all_traj_preds'][-1].view(1, count, head.fut_mode, head.fut_ts, 2),
            outs['all_cls_scores'][-1].sigmoid(), outs['all_traj_cls_scores'][-1].view(1, count, head.fut_mode).sigmoid()]


def losses(head, sample):
    predicted = plan(head, sample['inputs'])
    # loss_planning writes into the predictions it is given, so pass copies.
    terms = head.loss_planning(predicted, sample['future'], sample['mask'], sample['command'],
                               *[t.clone() for t in sample['constraints']])
    return {name: terms[name] for name in LOSSES}, predicted


def assign_folds(samples, count):
    """Give each whole event and normal route one fold, spreading the trigger types over the folds."""
    groups = {(s['kind'], s.get('trigger') or '', s['group']) for s in samples}
    folds = {}
    for kind in ('pdm', 'normal'):
        for i, (_, _, name) in enumerate(sorted(g for g in groups if g[0] == kind)):
            folds[name] = i % count
    return folds


def draw(groups, count, rng):
    """Pick a group first, so that long clips do not count more than short ones."""
    if not count:
        return []
    names = sorted(groups)
    return [rng.choice(groups[rng.choice(names)]) for _ in range(count)]


def chosen_path(predicted, sample):
    """Planned positions for the given command, in metres: [steps, (side, forward)]."""
    return predicted[0, int(sample['command'][0].argmax())].cumsum(0)


def path_error(predicted, sample):
    """Distance in metres to the target path at 1, 2 and 3 s for the given command."""
    chosen = chosen_path(predicted, sample)
    distance = (chosen - sample['future'][0].cumsum(0)).norm(dim=-1)
    return [float(distance[i]) for i in (1, 3, 5)]

#!/usr/bin/env python3
"""Small test: can VAD's planner learn PDM's driving from exported clips?

    cache    run frozen VAD once per sample and save the planner's inputs
    train    train the planner on PDM samples mixed with normal Bench2Drive samples

Whole normal routes, and optionally whole events, are held out. The result is a
pipeline check, not a better driver.
"""
import argparse
import json
from pathlib import Path
import pickle
import random
import sys

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.openloop_infos import has_target
from feedback_pipeline.planner_training import (assign_folds, chosen_path, constraint_inputs, draw, losses, path_error,
                                                plan, planner_parameters, record_planner_inputs)


def to(data, device):
    if torch.is_tensor(data):
        return data.to(device)
    if isinstance(data, dict):
        return {k: to(v, device) for k, v in data.items()}
    return [to(v, device) for v in data] if isinstance(data, (list, tuple)) else data


def load_model(args):
    from mmcv import Config
    from mmcv.models import build_model
    from mmcv.utils import load_checkpoint
    cfg = Config.fromfile(str(args.vad_config))
    cfg.model.pretrained = None
    model = build_model(cfg.model, train_cfg=cfg.get('train_cfg'), test_cfg=cfg.get('test_cfg'))
    load_checkpoint(model, str(args.checkpoint), map_location='cpu', strict=True)
    return cfg, model.eval()


def make_dataset(cfg, root, annotation, separated):
    from mmcv.datasets import build_dataset
    data = cfg.data.train.copy()
    # Fixed images: the random colour changes of training would need a new cache each epoch.
    data.pipeline = [s for s in data.pipeline if s['type'] != 'PhotoMetricDistortionMultiViewImage']
    data.update(data_root=str(root), ann_file=str(annotation), map_file=str(Path(annotation).parent),
                use_separated_map_data=True, use_separated_clip_data=separated)  # No map is read.
    dataset = build_dataset(data)
    dataset.filter_empty_gt = False
    dataset.get_map_info = lambda index: (torch.zeros(0), None)  # The planner's losses use no map label.
    return dataset


def choose(args, cfg):
    """Yield (dataset, index, description) for every sample to cache."""
    clips = make_dataset(cfg, args.clips, args.clips / 'infos_meta.pkl', True)
    first = 0
    for name, clip in json.loads((args.clips / 'clips.json').read_text()).items():
        for s in clip['samples']:
            if clip['branch'] == 'pdm' and s.get('training', s['driver'] == 'pdm' and s['planning_target']):
                yield clips, first + s['index'], {'kind': 'pdm', 'group': name, 'index': s['index'],
                                                  'trigger': clip['trigger'], 'phase': s.get('phase')}
        first += len(clip['samples'])
    normal = make_dataset(cfg, args.normal_root, args.normal_infos, False)
    groups = {}
    for i, info in enumerate(pickle.loads(args.normal_infos.read_bytes())):
        groups.setdefault(info['folder'], []).append(i)
    for name, indices in groups.items():
        usable = [i for n, i in enumerate(indices) if n >= 20 and has_target(n, len(indices))]
        for n in np.linspace(0, len(usable) - 1, min(args.per_route, len(usable))).astype(int):
            yield normal, usable[n], {'kind': 'normal', 'group': name, 'index': int(usable[n])}


def cache(args):
    cfg, model = load_model(args)
    model.cuda()
    head, samples, worst = model.pts_bbox_head, [], 0.
    for number, (dataset, index, about) in enumerate(choose(args, cfg)):
        random.seed(0)  # The loader picks the history frames at random.
        data = dataset.prepare_train_data(index)
        metas, images = data['img_metas'].data, data['img'].data[None].cuda()
        with torch.no_grad():
            previous = model.obtain_history_bev(images[:, :-1], [dict(metas)])
            model.eval()  # obtain_history_bev switches to training mode.
            features = model.extract_feat(img=images[:, -1], img_metas=[metas[len(metas) - 1]])
            with record_planner_inputs(head) as inputs:
                outs = head(features, [metas[len(metas) - 1]], previous)
            worst = max(worst, float((plan(head, inputs) - outs['ego_fut_preds']).abs().max()))
        samples.append(dict(about, inputs=to(dict(inputs), 'cpu'), constraints=to(constraint_inputs(head, outs), 'cpu'),
                            future=data['ego_fut_trajs'].data.float().reshape(1, -1, 2),
                            mask=data['ego_fut_masks'].data.float().reshape(1, -1),
                            command=data['ego_fut_cmd'].data.float().reshape(1, -1)))
        if not samples[-1]['mask'].all():
            raise ValueError('incomplete planning target: {}'.format(about))
        if number % 10 == 0:
            print(number, about, 'peak GPU MiB', torch.cuda.max_memory_allocated() >> 20, flush=True)
    if worst > 1e-3:
        raise ValueError('cached inputs do not reproduce the planner: {}'.format(worst))
    torch.save(samples, str(args.cache))
    print('saved', len(samples), 'samples; largest difference from the full model', worst)


def evaluate(head, groups):
    with torch.no_grad():
        return {name: [round(float(v), 3) for v in np.mean([path_error(plan(head, s['inputs']), s) for s in rows], 0)]
                for name, rows in groups.items() if rows}


def describe(head, samples):
    """Plan and target of every sample, for analysis after training."""
    rows = []
    with torch.no_grad():
        for s in samples:
            predicted = plan(head, s['inputs'])
            rows.append({'kind': s['kind'], 'group': s['group'], 'index': s['index'], 'trigger': s.get('trigger'),
                         'phase': s.get('phase'), 'error_m': path_error(predicted, s),
                         'planned': chosen_path(predicted, s).tolist(), 'target': s['future'][0].cumsum(0).tolist()})
    return rows


def train(args):
    random.seed(args.seed), np.random.seed(args.seed), torch.manual_seed(args.seed)
    _, model = load_model(args)
    head = model.pts_bbox_head.to(args.device)
    samples = to(torch.load(str(args.cache)), args.device)
    routes = sorted({s['group'] for s in samples if s['kind'] == 'normal'})
    if args.fold is not None:
        held = {name for name, fold in assign_folds(samples, args.folds).items() if fold == args.fold}
    else:
        held = set(routes[::3]) | {s['group'] for s in samples if args.hold_out and args.hold_out in s['group']}
    part = {(kind, out): [s for s in samples if s['kind'] == kind and (s['group'] in held) == out]
            for kind in ('pdm', 'normal') for out in (False, True)}
    groups = {'{} {}'.format(kind, 'held out' if out else 'trained on'): rows for (kind, out), rows in part.items()}
    trained, held_out = {}, [s for s in samples if s['group'] in held]
    for (kind, out), rows in part.items():
        for s in rows if not out else []:
            trained.setdefault(kind, {}).setdefault(s['group'], []).append(s)
    before = describe(head, held_out)
    if args.keep:
        with torch.no_grad():
            for s in samples:
                s['original'] = plan(head, s['inputs'])
    parameters = planner_parameters(head)
    optimizer = torch.optim.AdamW(parameters, lr=args.lr, weight_decay=.01)
    history = [dict(step=0, error_m=evaluate(head, groups))]
    print({k: len(v) for k, v in groups.items()}, '\n', history[0], flush=True)
    for step in range(1, args.steps + 1):
        optimizer.zero_grad()
        batch = draw(trained.get('pdm'), args.batch_pdm, random) + draw(trained['normal'], args.batch_normal, random)
        for sample in batch:
            terms, predicted = losses(head, sample)
            total = sum(terms.values())
            if args.keep and sample['kind'] == 'normal':
                total = total + args.keep * (predicted - sample['original']).abs().mean()
            total = total / len(batch)
            if not torch.isfinite(total):
                raise ValueError('loss is not finite')
            total.backward()
        torch.nn.utils.clip_grad_norm_(parameters, 35.)
        optimizer.step()
        if step % args.report == 0 or step == args.steps:
            history.append(dict(step=step, error_m=evaluate(head, groups)))
            print(history[-1], flush=True)
    if args.output:
        args.output.mkdir(parents=True)
        (args.output / 'history.json').write_text(json.dumps({'arguments': {k: str(v) for k, v in vars(args).items()},
                                                              'held_out': sorted(held), 'history': history}, indent=1))
        (args.output / 'held_out_plans.json').write_text(json.dumps({'before': before, 'after': describe(head, held_out)}))
        torch.save({'state_dict': {k: v.cpu() for k, v in model.state_dict().items()}}, str(args.output / 'vad_planner.pth'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=('cache', 'train'))
    p.add_argument('--cache', required=True, type=Path)
    p.add_argument('--checkpoint', required=True, type=Path)
    p.add_argument('--vad-config', type=Path, default=ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py')
    p.add_argument('--clips', type=Path)
    p.add_argument('--normal-root', type=Path)
    p.add_argument('--normal-infos', type=Path)
    p.add_argument('--per-route', type=int, default=15)
    p.add_argument('--hold-out', help='part of an event name to keep out of training')
    p.add_argument('--folds', type=int, default=4)
    p.add_argument('--fold', type=int, help='hold out this fold of events and normal routes instead')
    p.add_argument('--keep', type=float, default=0., help='weight of staying close to the original plan on normal samples')
    p.add_argument('--steps', type=int, default=300)
    p.add_argument('--report', type=int, default=50)
    p.add_argument('--batch-pdm', type=int, default=4)
    p.add_argument('--batch-normal', type=int, default=12)
    p.add_argument('--lr', type=float, default=2e-5)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--device', default='cuda')
    p.add_argument('--output', type=Path)
    args = p.parse_args()
    {'cache': cache, 'train': train}[args.mode](args)


if __name__ == '__main__':
    main()

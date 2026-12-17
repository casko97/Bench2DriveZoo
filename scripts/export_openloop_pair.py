#!/usr/bin/env python3
"""Export accepted pairs as Bench2Drive-style clips, one for VAD and one for PDM.

The VAD clip is the whole recorded window. The PDM clip has the same history,
then PDM's driving. OUTPUT is the loader's data root; OUTPUT/infos_meta.pkl its
annotation file. Images are JPEG quality 20 like the dataset, about 20 MB a clip.
"""
import argparse
import json
from pathlib import Path
import pickle
import sys

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.pdm_resolution import phase_at, select_for_training
from feedback_pipeline.replay_pair_acceptance import takeover_refusal
from feedback_pipeline.openloop_infos import (CAMERA_FOLDERS, build_info, build_meta, command_index, has_target,
                                              near_commands, source_actor, trace_actor)
from feedback_pipeline.saved_images import encode, is_jpeg
from feedback_pipeline.vad_observation_replay import read_window


def save_image(source, target):
    """Copy a JPEG unchanged; give a lossless image Bench2Drive's own JPEG quality."""
    data = Path(source).read_bytes()
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data if is_jpeg(data) else encode(cv2.imread(str(source), cv2.IMREAD_COLOR), jpeg=True))


def load_pair(pair, allowed):
    result = json.loads((pair / 'pair/result.json').read_text())
    if result['status'] not in allowed:
        raise ValueError('{} is {}; this is not exported by default'.format(pair.name, result['status']))
    bundle_path = Path(result['event_bundle'])
    run = bundle_path.parents[1]
    bundle = json.loads(bundle_path.read_text())
    source, source_frames, settings = read_trace(run / 'determinism_trace.jsonl')
    target, target_frames, target_settings = read_trace(pair / 'determinism_trace.jsonl')
    if target_settings.get('control_replay_source_sha256') != result['source_trace_sha256']:
        raise ValueError('pair replayed another recording')
    return result, run, bundle, (source, source_frames, settings), (target, target_frames)


def recorded_ids(actors, renumbered, used):
    """Give replayed actors their recorded ids, so that tracks continue across the takeover.

    An actor that only PDM met may carry the id of a recorded one; it gets an unused number.
    """
    def new(number):
        if str(number) in renumbered:
            return renumbered[str(number)]
        return number + 10 ** 6 if renumbered and number in used else number
    return [dict(a, id=new(a['id'])) for a in actors]


def clip_rows(pair, allowed=('accepted',)):
    """Return clip-independent rows for both branches at 10 Hz."""
    result, run, bundle, (source, source_frames, settings), (target, target_frames) = load_pair(pair, allowed)
    window = read_window(run / 'feedback_data', bundle['window_id'])
    candidate = bundle['candidate_frame']
    dense = [r for r in source if r['kind'] == 'dense_route'][0]['route']
    worlds = [{f['frame']: f for f in frames} for frames in (source_frames, target_frames)]

    def ego_position(frame):
        return next(a for a in frame['actors'] if a['id'] == frame['ego_id'])['transform']['location']

    def commands(frames):
        return dict(zip([f['frame'] for f in frames], near_commands(dense, [ego_position(f) for f in frames])))
    planned = [commands(source_frames), commands(target_frames)]

    vad, agreed, checked = [], 0, 0
    for frame in window['frames']:
        number = frame['frame_number']
        # What the driver itself used, checked against the recomputed command.
        recorded = frame['policy_context']['planned_trajectories']['command']
        checked += 1
        agreed += recorded == command_index(planned[0][number])
        if (number - candidate) % 2:
            continue
        blobs = {name: run / 'feedback_data/blobs' / frame['artifacts'][name]['digest'] for name in CAMERA_FOLDERS}
        vad.append({'relative_frames': number - candidate, 'ego': source_actor(frame['ego_state']),
                    'actors': [source_actor(a) for a in frame['actor_states']], 'images': blobs,
                    'sensors': frame['policy_context']['sensor_values'], 'command': recorded + 1,
                    'steer': frame['policy_context']['benchmark_submitted_command']['steer'], 'policy': 'recorded'})
    boxes = {r['frame']: {a['id']: a['bounding_box'] for a in r['actors']}
             for r in target if r['kind'] in ('diagnostic_physical_observation', 'pdm_extension_physical_observation')}
    known = {}
    for frame_boxes in boxes.values():
        known.update(frame_boxes)  # Sizes are fixed; early frames have no own reading.
    renumbered = result.get('start', {}).get('renumbered_actors', {})
    used = set(renumbered.values())
    capture = pair / 'diagnostic_multicamera'
    pdm = []
    captured = [(folder, json.loads(line)) for folder in (capture, pair / 'pdm_extension')
                if (folder / 'frames.jsonl').is_file() for line in (folder / 'frames.jsonl').read_text().splitlines()]
    for folder, row in captured:
        offset = row['source_frame'] - candidate
        if offset < 0 or offset % 2:
            continue
        world = worlds[1][row['target_frame']]
        actors = {a['id']: a for a in world['actors']}
        missing = [a['id'] for a in actors.values()
                   if a['type'].startswith(('vehicle.', 'walker.pedestrian.')) and a['id'] not in known]
        if missing:
            raise ValueError('no box size for actors {}'.format(missing))
        ego, *others = recorded_ids([trace_actor(a, known) for a in [actors[world['ego_id']], *actors.values()]
                                     if a['id'] in known], renumbered, used)
        pdm.append({'relative_frames': offset, 'ego': ego, 'actors': others,
                    'images': {name: folder / row['cameras'][name]['file'] for name in CAMERA_FOLDERS},
                    'sensors': row['navigation'], 'command': planned[1][row['target_frame']],
                    'steer': row['wrapper_submitted_command']['steer'], 'policy': 'pdm'})
    # The start check proved that both runs are identical before the takeover.
    history = [row for row in vad if row['relative_frames'] < 0]
    specs = {s['id']: s for s in window['training_round']['configuration']['sensors']}
    info = {'source_driver': result.get('source_driver', 'policy'), 'scenario': settings['scenario'],
            'town': settings['map'].rsplit('/', 1)[-1], 'trigger': result['trigger_type'],
            'trigger_relative_seconds': (bundle['trigger_frame'] - candidate) * .05,
            'command_agreement': [agreed, checked], 'status': result['status'],
            'correction': result.get('correction'), 'resolution': result.get('resolution')}
    if takeover_refusal(target):
        return info, specs, {'vad': vad}
    return info, specs, {'vad': vad, 'pdm': history + pdm}


def write_clip(root, folder, town, specs, rows, phases=()):
    offsets = [r['relative_frames'] for r in rows]
    if any(b - a != 2 for a, b in zip(offsets, offsets[1:])):
        raise ValueError('clip is not continuous at 10 Hz')
    infos, samples = [], []
    for index, row in enumerate(rows):
        info = build_info(folder=folder, index=index, town=town, specs=specs, ego=row['ego'], actors=row['actors'],
                          sensors=row['sensors'], steer=row['steer'], command=row['command'])
        for name, image in row['images'].items():
            save_image(image, root / info['sensors'][name]['data_path'])
        infos.append(info)
        samples.append({'index': index, 'relative_seconds': row['relative_frames'] * .05, 'driver': row['policy'],
                        'planning_target': has_target(index, len(rows)),
                        'phase': phase_at(phases, row['relative_frames'] * .05) if row['policy'] == 'pdm' else None})
    with (root / 'infos' / (folder + '.pkl')).open('xb') as stream:
        pickle.dump(infos, stream)
    return select_for_training(samples)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('pairs', nargs='+', type=Path, help='output directories of run_event_replay_pair.py')
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--allow-rejected', action='store_true')
    p.add_argument('--allow-needs-correction', action='store_true',
                   help='also export PDM driving labelled unsafe or ineffective; not for training')
    args = p.parse_args()
    allowed = ['accepted'] + ['needs_correction'] * args.allow_needs_correction + ['rejected'] * args.allow_rejected
    root = args.output.resolve()
    (root / 'infos').mkdir(parents=True)
    clips, report = [], {}
    for pair in args.pairs:
        info, specs, branches = clip_rows(pair.resolve(), allowed)
        stand_in = isinstance(info['source_driver'], dict)
        for branch, rows in branches.items():
            driver = 'standin' if branch == 'vad' and stand_in else branch
            folder = '{}_{}'.format(pair.resolve().name, driver)
            samples = write_clip(root, folder, info['town'], specs, rows,
                                 (info['resolution'] or {}).get('phases', ()))
            clips.append((folder, len(samples)))
            report[folder] = dict(info, branch=branch, samples=samples)
    with (root / 'infos_meta.pkl').open('xb') as stream:
        pickle.dump(build_meta(clips, root / 'infos'), stream)
    (root / 'clips.json').write_text(json.dumps(report, indent=1))
    for folder, clip in report.items():
        usable = [s for s in clip['samples'] if s['planning_target']]
        print(folder, len(clip['samples']), 'frames,', len(usable), 'with a full 3 s planning target,',
              sum(s['driver'] == 'pdm' for s in usable), 'of them driven by PDM,',
              sum(s['training'] for s in clip['samples']), 'chosen for training; command agreement', clip['command_agreement'])


if __name__ == '__main__':
    main()

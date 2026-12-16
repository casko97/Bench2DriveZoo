#!/usr/bin/env python3
"""Compare a recorded event's static cameras with a trusted local mini pickle."""
import argparse
import gzip
import json
from pathlib import Path
import pickle
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_camera_calibration import camera_calibration, predicted_world_transforms, snapshot_world_to_camera
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mini-info', required=True, type=Path, help='trusted local pickle only')
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--anchor', required=True)
parser.add_argument('--sample-index', type=int, default=0)
parser.add_argument('--mini-annotation', type=Path, help='optional matching raw CARLA annotation JSON.gz')
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
with args.mini_info.open('rb') as stream:
    samples = pickle.load(stream)
if not isinstance(samples, list) or not 0 <= args.sample_index < len(samples):
    raise ValueError('invalid mini info or sample index')
sample = samples[args.sample_index]
mini = sample['sensors']
annotation = None
if args.mini_annotation:
    with gzip.open(args.mini_annotation, 'rt', encoding='utf-8') as stream:
        annotation = json.load(stream)
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(args.anchor)
    trigger = store.get(anchor.trigger_id)
    run = store.get(trigger.run_id)
    round_record = store.get(run.round_id)
    frame = store.get(anchor.frame_id)
    configs = {spec['id']: spec for spec in round_record.configuration['sensors']}
    result = {}
    for name in CAMERAS:
        if name not in frame.artifacts or name not in configs or name not in mini:
            raise ValueError('missing source image, configuration or mini camera {}'.format(name))
        calculated = camera_calibration(configs[name])
        result[name] = {key + '_max_abs_error': float(np.max(np.abs(
            np.asarray(calculated[key]) - np.asarray(mini[name][key])))) for key in ('cam2ego', 'intrinsic')}
        if annotation is not None:
            raw_ego = annotation['bounding_boxes'][0]['world2ego']
            predicted = predicted_world_transforms(configs[name], raw_ego)
            basis = np.diag([1., -1., 1., 1.])
            optical_to_carla = np.array([[0., 0., 1., 0.], [1., 0., 0., 0.],
                                         [0., -1., 0., 0.], [0., 0., 0., 1.]])
            measured = np.linalg.inv(optical_to_carla) @ np.asarray(annotation['sensors'][name]['world2cam']) @ basis
            result[name]['measured_world2cam_conversion_max_abs_error'] = float(np.max(np.abs(
                measured - np.asarray(mini[name]['world2cam']))))
            raw_sensor = annotation['sensors'][name]
            pose_derived = snapshot_world_to_camera(dict(zip(('x', 'y', 'z'), raw_sensor['location'])),
                dict(zip(('pitch', 'roll', 'yaw'), raw_sensor['rotation'])))
            result[name]['pose_derived_world2cam_max_abs_error'] = float(np.max(np.abs(
                np.asarray(pose_derived) - np.asarray(mini[name]['world2cam']))))
            result[name]['predicted_world2cam_max_abs_error'] = float(np.max(np.abs(
                np.asarray(predicted['world2cam']) - np.asarray(mini[name]['world2cam']))))
            result[name]['world2ego_max_abs_error'] = float(np.max(np.abs(
                np.asarray(predicted['world2ego']) - np.asarray(sample['world2ego']))))
report = {'scope': 'one mini sample and one event camera configuration; not world pose or training acceptance',
          'anchor_id': args.anchor, 'mini_sample_index': args.sample_index, 'cameras': result,
          'limitations': ['does not validate frame synchronization, world2cam, image encoding or source/PDM pair',
                          'does not establish compatibility of all dataset fields']}
if annotation is not None:
    report['mini_annotation'] = str(args.mini_annotation)
    report['limitations'][0] = ('matching annotation supplied by caller; predicted rigid-mount camera pose is not a '
                                'measured event sensor pose and does not validate frame synchronization')
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'cameras': len(result), 'scope': report['scope']}))

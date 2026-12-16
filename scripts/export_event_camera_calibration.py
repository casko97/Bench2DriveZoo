#!/usr/bin/env python3
"""Export diagnostic predicted camera matrices for a recorded event frame."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_camera_calibration import (camera_calibration, carla_transform_matrix,
                                                            predicted_world_transforms, snapshot_world_to_camera)
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--anchor', required=True)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(args.anchor)
    trigger = store.get(anchor.trigger_id)
    frame = store.get(anchor.frame_id)
    run = store.get(trigger.run_id)
    round_record = store.get(run.round_id)
    if frame.run_id != run.id:
        raise ValueError('frame and trigger collection runs differ')
    specs = {spec['id']: spec for spec in round_record.configuration['sensors']}
    ego = frame.ego_state
    raw_world2ego = np.linalg.inv(carla_transform_matrix(ego['location'], ego['rotation_degrees']))
    cameras = {}
    for name in CAMERAS:
        ref = frame.artifacts[name]
        store.read_artifact(ref)  # Verify digest and size before exporting a reference.
        calibration = camera_calibration(specs[name])
        world = predicted_world_transforms(specs[name], raw_world2ego)
        cameras[name] = {'image_sha256': ref.digest, 'image_size_bytes': ref.size,
                         'cam2ego': calibration['cam2ego'], 'intrinsic': calibration['intrinsic'],
                         'predicted_world2cam': world['world2cam']}
        observation = frame.policy_context.get('camera_pose_observations', {}).get(name, {})
        cameras[name]['camera_pose_status'] = observation.get('status', 'unavailable')
        if observation.get('status') == 'observed_snapshot':
            if observation.get('sensor_frame') != frame.frame_number or observation.get('snapshot_frame') != frame.frame_number:
                raise ValueError('camera snapshot and image frame differ for {}'.format(name))
            cameras[name]['snapshot_actor_id'] = observation['actor_id']
            cameras[name]['snapshot_world2cam'] = snapshot_world_to_camera(
                observation['location'], observation['rotation_degrees'])
    report = {'schema': 'feedback-predicted-event-camera-calibration-v1', 'training_ready': False,
              'anchor_id': anchor.id, 'frame_id': frame.id, 'frame_number': frame.frame_number,
              'simulation_time_seconds': frame.simulation_time_seconds,
              'world2ego': world['world2ego'], 'cameras': cameras,
              'scope': 'diagnostic predicted and optional snapshot-derived transforms; not a validated dataset record',
              'limitations': ['camera world poses are predicted from ego state and configured mounts',
                              'snapshot camera pose and renderer image timing are not independently validated',
                              'no accepted reconstructed PDM counterpart or full training annotations']}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'frame': report['frame_number'], 'cameras': len(cameras),
                  'training_ready': False}))

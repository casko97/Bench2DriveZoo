"""Observe registered camera actor poses in a CARLA world snapshot.

This does not prove which pose the renderer used for the corresponding image.
"""


def observe_camera_snapshot_poses(snapshot, input_data, sensor_objects, camera_names):
    result = {}
    for name in camera_names:
        value = input_data.get(name)
        sensor_frame = value[0] if value is not None else None
        row = {'sensor_frame': sensor_frame, 'snapshot_frame': snapshot.frame,
               'status': 'unavailable', 'reason': None}
        actor = sensor_objects.get(name) if sensor_objects is not None else None
        if sensor_frame != snapshot.frame:
            row['reason'] = 'image_absent_or_frame_mismatch'
        elif actor is None or not hasattr(actor, 'id') or getattr(actor, 'type_id', None) != 'sensor.camera.rgb':
            row['reason'] = 'registered_camera_actor_unavailable'
        elif not hasattr(snapshot, 'find'):
            row['reason'] = 'snapshot_actor_lookup_unavailable'
        else:
            row['actor_id'] = actor.id
            try:
                state = snapshot.find(actor.id)
                if state is None:
                    row['reason'] = 'camera_actor_missing_from_snapshot'
                else:
                    transform = state.get_transform()
                    loc, rot = transform.location, transform.rotation
                    row.update(status='observed_snapshot', reason=None,
                               location={'x': loc.x, 'y': loc.y, 'z': loc.z},
                               rotation_degrees={'pitch': rot.pitch, 'yaw': rot.yaw, 'roll': rot.roll})
            except RuntimeError as exc:
                row['reason'] = 'snapshot_actor_error: {}'.format(exc)
        result[name] = row
    return result

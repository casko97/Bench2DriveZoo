"""Read live actor boxes and map waypoints for diagnostic replay frames."""


def _vector(v):
    return {'x': float(v.x), 'y': float(v.y), 'z': float(v.z)}


def _rotation(v):
    return {'pitch': float(v.pitch), 'yaw': float(v.yaw), 'roll': float(v.roll)}


def observe_physical(world, world_map, ego_id):
    """No state is changed; live actor/map reads are not atomic with the snapshot."""
    snapshot = world.get_snapshot()
    actors, failures = [], []
    ego = None
    for actor in world.get_actors():
        if not actor.type_id.startswith(('vehicle.', 'walker.pedestrian.', 'static.prop.')):
            continue
        try:
            box = actor.bounding_box
            row = {'id': actor.id, 'type': actor.type_id,
                   'role': actor.attributes.get('role_name', ''),
                   'bounding_box': {'location': _vector(box.location), 'extent': _vector(box.extent),
                                    'rotation_degrees': _rotation(box.rotation)}}
            actors.append(row)
            if actor.id == ego_id:
                ego = snapshot.find(actor.id)
        except (RuntimeError, AttributeError) as exc:
            failures.append({'id': actor.id, 'type': actor.type_id, 'reason': str(exc)[:300]})
    waypoint = None
    if ego is None:
        failures.append({'id': ego_id, 'reason': 'ego snapshot or bounding box missing'})
    else:
        try:
            point = world_map.get_waypoint(ego.get_transform().location, project_to_road=True)
            if point is None:
                failures.append({'id': ego_id, 'reason': 'no projected map waypoint'})
            else:
                waypoint = {'road_id': int(point.road_id), 'section_id': int(point.section_id),
                    'lane_id': int(point.lane_id), 's': float(point.s), 'lane_width': float(point.lane_width),
                    'lane_type': str(point.lane_type), 'is_junction': bool(point.is_junction),
                    'location': _vector(point.transform.location), 'rotation_degrees': _rotation(point.transform.rotation)}
        except (RuntimeError, AttributeError) as exc:
            failures.append({'id': ego_id, 'reason': 'waypoint: {}'.format(str(exc)[:300])})
    end = world.get_snapshot().frame
    return {'schema': 'feedback-diagnostic-physical-v1', 'frame': snapshot.frame, 'end_frame': end,
            'same_frame': snapshot.frame == end, 'ego_id': ego_id, 'actors': actors,
            'ego_projected_waypoint': waypoint, 'failures': failures, 'training_ready': False,
            'limitations': ['live actor and map reads are not atomic', 'projected waypoint is not a lane compliance verdict',
                            'no collision or safety acceptance']}

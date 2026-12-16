from types import SimpleNamespace as N
from feedback_pipeline.diagnostic_physical_observation import observe_physical


def test_observation_reads_boxes_and_waypoint_without_changing_world():
    v = lambda x, y, z: N(x=x, y=y, z=z)
    rot = N(pitch=0, yaw=90, roll=0)
    box = N(location=v(0, 0, 1), extent=v(2, 1, 1), rotation=rot)
    ego = N(id=1, type_id='vehicle.ego', attributes={'role_name': 'hero'}, bounding_box=box)
    other = N(id=2, type_id='vehicle.other', attributes={}, bounding_box=box)
    transform = N(location=v(5, 6, 0), rotation=rot)
    snap = N(frame=42, find=lambda actor_id: N(get_transform=lambda: transform))
    waypoint = N(road_id=2, section_id=3, lane_id=-1, s=12.5, lane_width=3.5,
                 lane_type='Driving', is_junction=True, transform=transform)
    world = N(get_snapshot=lambda: snap, get_actors=lambda: [ego, other])
    world_map = N(get_waypoint=lambda location, project_to_road: waypoint)
    result = observe_physical(world, world_map, 1)
    assert result['same_frame'] and result['failures'] == []
    assert result['training_ready'] is False
    assert len(result['actors']) == 2
    assert result['actors'][0]['bounding_box']['extent']['x'] == 2
    assert result['ego_projected_waypoint']['lane_width'] == 3.5


def test_missing_snapshot_and_bad_actor_box_are_explicit():
    bad = N(id=1, type_id='vehicle.ego', attributes={})
    world = N(get_snapshot=lambda: N(frame=42, find=lambda _: None), get_actors=lambda: [bad])
    result = observe_physical(world, N(), 1)
    assert result['ego_projected_waypoint'] is None
    assert len(result['failures']) == 2

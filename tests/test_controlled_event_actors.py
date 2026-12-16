from types import SimpleNamespace
import pytest

from feedback_pipeline.controlled_event_actors import observe_event_actors, append_terminal_observation


def test_terminal_actor_observation_follows_last_control_once():
    rows = [{'source_replay_frame': 159}]
    continuation = [{'source_observed_frame': 160, 'target_frame': 460}]
    assert append_terminal_observation(rows, continuation, 100, 1000,
                                       lambda: {'frame': 460, 'end_frame': 460})
    assert rows[-1]['source_replay_frame'] == 160 and rows[-1]['original_source_frame'] == 1060
    assert not append_terminal_observation(rows, continuation, 100, 1000, lambda: {})
    with pytest.raises(ValueError, match='final snapshot'):
        append_terminal_observation([], continuation, 100, 1000, lambda: {'frame': 461, 'end_frame': 461})


def test_actor_observation_uses_snapshot_motion_and_reports_missing_actor():
    vector = SimpleNamespace(x=1., y=2., z=3.)
    rotation = SimpleNamespace(pitch=0., yaw=4., roll=0.)
    transform = SimpleNamespace(location=vector, rotation=rotation)
    state = SimpleNamespace(get_transform=lambda: transform, get_velocity=lambda: vector,
                            get_angular_velocity=lambda: vector, get_acceleration=lambda: vector)
    ego = SimpleNamespace(id=1, type_id='vehicle.ego', attributes={'role_name': 'hero'},
                          bounding_box=SimpleNamespace(location=vector, extent=vector, rotation=rotation))
    missing = SimpleNamespace(id=2, type_id='vehicle.other', attributes={})
    snapshot = SimpleNamespace(frame=42, timestamp=SimpleNamespace(elapsed_seconds=2.1),
                               find=lambda ident: state if ident == 1 else None)
    world = SimpleNamespace(get_snapshot=lambda: snapshot, get_actors=lambda: [ego, missing])
    result = observe_event_actors(world, 1)
    assert result['frame'] == result['end_frame'] == 42
    assert result['actors'][0]['velocity'] == [1., 2., 3.]
    assert result['actors'][0]['bounding_box']['rotation'] == [0., 4., 0.]
    assert result['failures'][0]['id'] == 2

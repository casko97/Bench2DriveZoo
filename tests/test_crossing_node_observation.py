from types import SimpleNamespace as NS

from feedback_pipeline.scenario_tree_state_observation import observe_node_state


PREFIX = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.'


def test_walker_keep_velocity_observes_progress_and_internal_control():
    node = NS(_actor=NS(id=88), _type='walker', _target_velocity=1.5, _forced_speed=False,
              _duration=10., _target_distance=float('inf'), _distance=2.2, _start_time=4.,
              _location=NS(x=1, y=2, z=3),
              _control=NS(direction=NS(x=0, y=1, z=0), speed=1.5, jump=False))
    result = observe_node_state(node, PREFIX + 'KeepVelocity')
    assert result['status'] == 'partial'
    assert result['state'] == {'actor_id': 88, 'target_velocity': 1.5, 'forced_speed': False,
                               'duration': 10., 'target_distance': 'unbounded', 'distance': 2.2,
                               'start_time': 4., 'previous_location': [1., 2., 3.],
                               'control': {'direction': [0., 1., 0.], 'speed': 1.5, 'jump': False}}
    node._control.speed = float('nan')
    assert observe_node_state(node, PREFIX + 'KeepVelocity')['status'] == 'error'
    node._type = 'vehicle'
    assert observe_node_state(node, PREFIX + 'KeepVelocity')['status'] == 'error'


def test_pedestrian_tracking_observes_timer_and_actor_ids():
    node = NS(_actor=NS(id=88), _reference_actor=NS(id=10), _distance=100,
              _displacement=0, _start_time=5, _teleport_time=5)
    result = observe_node_state(node, PREFIX + 'MovePedestrianWithEgo')
    assert result['status'] == 'partial'
    assert result['state'] == {'actor_id': 88, 'reference_actor_id': 10, 'distance': 100.,
                               'displacement': 0., 'start_time': 5., 'teleport_time': 5.}

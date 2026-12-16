"""Exercise the installed ScenarioRunner node without a running simulator."""
import logging
from types import SimpleNamespace

import pytest

pytest.importorskip('srunner')
import carla
import py_trees
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import KeepVelocity
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.timer import GameTime

from feedback_pipeline.walker_behavior_restore import restore_running_walker
from feedback_pipeline.crossing_sequence_restore import EXPECTED
from feedback_pipeline.background_candidate_restore import resume_running_background


def test_restored_real_node_updates_distance_and_terminates(monkeypatch):
    actor = SimpleNamespace(id=99, is_alive=True)
    node = object.__new__(KeepVelocity)
    node.__dict__.update(_actor=actor, _type='walker', status=py_trees.common.Status.INVALID,
        _distance=0, _start_time=0, _location=None, _target_velocity=2., _forced_speed=False,
        _duration=10., _target_distance=4., _control=carla.WalkerControl(),
        logger=logging.getLogger('walker-restore-test'))
    state = {'actor_id': 7, 'target_velocity': 2., 'forced_speed': False, 'duration': 10.,
             'target_distance': 4., 'distance': 3., 'start_time': 4.,
             'previous_location': [0., 0., 0.],
             'control': {'direction': [0., 1., 0.], 'speed': 2., 'jump': False}}
    restore_running_walker(node, state, source_game_time=7., target_game_time=20.,
        source_actor_id=7, target_actor=actor, location_factory=lambda *v: carla.Location(*v),
        control_factory=lambda d, v, j: carla.WalkerControl(direction=carla.Vector3D(*d), speed=v, jump=j))
    monkeypatch.setattr(CarlaDataProvider, 'get_location', lambda _: carla.Location(0., 0.5, 0.))
    monkeypatch.setattr(GameTime, 'get_time', lambda: 20.1)
    assert node.update() == py_trees.common.Status.RUNNING
    assert node._distance == pytest.approx(3.5)
    monkeypatch.setattr(CarlaDataProvider, 'get_location', lambda _: carla.Location(0., 1.1, 0.))
    assert node.update() == py_trees.common.Status.SUCCESS
    assert node._distance == pytest.approx(4.1)


def test_restored_background_tick_does_not_reinitialize():
    from srunner.scenarios.background_activity import BackgroundBehavior
    node = object.__new__(BackgroundBehavior)
    py_trees.behaviour.Behaviour.__init__(node, 'BackgroundBehavior')
    calls = []
    node.initialise = lambda: calls.append('initialise')
    node.update = lambda: calls.append('update') or py_trees.common.Status.RUNNING
    resume_running_background(node)
    list(node.tick())
    assert calls == ['update']
    with pytest.raises(ValueError):
        resume_running_background(node)


def test_real_crossing_tree_resumes_actual_walker_without_setup(monkeypatch):
    from srunner.scenarios.object_crash_vehicle import DynamicObjectCrossing
    from srunner.scenariomanager.scenarioatomics import atomic_behaviors
    import feedback_pipeline.crossing_candidate_restore as coordinated
    from feedback_pipeline.crossing_sequence_restore import OUTER_EXPECTED

    applied = []
    saved_control = carla.WalkerControl(direction=carla.Vector3D(0., 1., 0.), speed=2., jump=False)
    walker = SimpleNamespace(id=99, is_alive=True, type_id='walker.pedestrian.0007',
        get_location=lambda: carla.Location(), get_control=lambda: saved_control,
        apply_control=lambda control: applied.append(control))
    blocker = SimpleNamespace(id=100, is_alive=True)
    ego = SimpleNamespace(id=101, is_alive=True)
    waypoint = SimpleNamespace(transform=carla.Transform())
    scenario = SimpleNamespace(route_mode=True, _distance=12., other_actors=[walker, blocker],
        _adversary_transform=carla.Transform(), _collision_wp=waypoint, ego_vehicles=[ego],
        _reaction_time=2.1, _min_trigger_dist=6., _collision_dist=2.,
        _adversary_speed=2., _ego_end_distance=40.)
    monkeypatch.setattr(atomic_behaviors, 'get_actor_control', lambda _: (carla.WalkerControl(), 'walker'))
    monkeypatch.setattr(CarlaDataProvider, 'get_world', lambda: None)
    monkeypatch.setattr(CarlaDataProvider, 'get_map', lambda: SimpleNamespace(get_waypoint=lambda _: waypoint))
    tree = DynamicObjectCrossing._create_behavior(scenario)
    node = tree.children[4]
    state = {'actor_id': 7, 'target_velocity': 2., 'forced_speed': False, 'duration': 2.,
             'target_distance': 4., 'distance': 1., 'start_time': 4., 'previous_location': [0., 0., 0.],
             'control': {'direction': [0., 1., 0.], 'speed': 2., 'jump': False}}
    rows = [{'name': name, 'type': kind,
             'status': 'SUCCESS' if i < 4 else ('RUNNING' if i == 4 else 'INVALID')}
            for i, (name, kind) in enumerate(EXPECTED)]
    outer = py_trees.composites.Sequence('CrossingActor')
    outer.add_children([py_trees.composites.Parallel('ScenarioTrigger'), tree,
                        py_trees.composites.Sequence('Sequence')])
    outer_rows = [dict(name=name, type=kind, status=status) for name, kind, status in OUTER_EXPECTED]
    selected = {'training_ready': False, 'source_frame': 5, 'walker': {'state': state, 'source_game_time': 4.5},
                'background': {'all_actors': [], 'opposite_actors': [], 'stopped_actors': [],
                    'stopped_back_actors': [], 'road_sources': [], 'opposite_sources': [], 'speed_percentages': []},
                'background_requests': {}, 'inner_children': rows, 'outer_children': outer_rows}
    monkeypatch.setattr(coordinated, 'restore_background_candidate', lambda *_: {'compared_fields_match': True})
    monkeypatch.setattr(coordinated, 'resume_running_background', lambda *_: {'status': 'RUNNING'})
    monkeypatch.setattr(coordinated, 'restore_crossing_requests', lambda *_: {'training_ready': False})
    coordinated.restore_crossing_candidate(selected, board=None, world_map=None, background=None,
        actor_mapping={7: walker}, source_class=None, numpy=None, outer=outer, inner=tree, walker=walker,
        target_game_time=20., location_factory=lambda *v: carla.Location(*v),
        control_factory=lambda d, v, j: carla.WalkerControl(direction=carla.Vector3D(*d), speed=v, jump=j),
        source_world={'kind': 'frame', 'frame': 5, 'end_frame': 5, 'failures': [],
                      'actors': [{'id': 7, 'type': 'walker.pedestrian.0007'}]})
    monkeypatch.setattr(CarlaDataProvider, 'get_location', lambda _: carla.Location(0., .1, 0.))
    monkeypatch.setattr(GameTime, 'get_time', lambda: 20.05)
    list(outer.tick())
    assert outer.current_index == 1
    assert tree.status == py_trees.common.Status.RUNNING
    assert tree.current_index == 4
    assert node._distance == pytest.approx(1.1)
    # KeepVelocity applies walker control only during initialise and termination.
    # Resuming RUNNING skips initialise, so the caller must restore control too.
    assert applied == []
    assert node._control.speed == 2.

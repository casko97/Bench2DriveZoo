"""Experimental resume of the inner crossing sequence; not scenario restore."""
import hashlib
import inspect

EXPECTED = (
    ('LeaveSpaceInFront', 'srunner.tools.background_manager.LeaveSpaceInFront'),
    ('ActorTransformSetter', 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ActorTransformSetter'),
    ('TriggerAdversaryStart', 'py_trees.composites.Parallel'),
    ('LeaveCrossingSpace', 'srunner.tools.background_manager.LeaveCrossingSpace'),
    ('AdversaryCrossing', 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.KeepVelocity'),
    ('DestroyAdversary', 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ActorDestroy'),
    ('DestroyBlocker', 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ActorDestroy'),
    ('EndCondition', 'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance'),
)
OUTER_EXPECTED = (('ScenarioTrigger', 'py_trees.composites.Parallel', 'SUCCESS'),
                  ('CrossingActor', 'py_trees.composites.Sequence', 'RUNNING'),
                  ('Sequence', 'py_trees.composites.Sequence', 'INVALID'))


def select_crossing_restore_components(inventory, actor_id, candidate_frame):
    """Select mutually aligned observed components without authorizing restoration."""
    from .walker_behavior_restore import select_running_walker_state
    walker = select_running_walker_state(inventory, actor_id, candidate_frame)
    path = walker.get('path')
    if not isinstance(path, list) or len(path) < 2 or path[-2:] != [1, 4]:
        raise ValueError('unsupported crossing walker path')
    nodes = inventory['nodes']
    def siblings(parent, expected):
        found = [n for n in nodes if isinstance(n.get('path'), list) and
                 len(n['path']) == len(parent) + 1 and n['path'][:-1] == parent]
        found.sort(key=lambda n: n['path'][-1])
        if ([n['path'][-1] for n in found] != list(range(len(expected))) or
                [(n.get('name'), n.get('type'), n.get('status')) for n in found] != list(expected)):
            raise ValueError('crossing sibling topology or statuses differ')
        return found
    inner_expected = [(name, kind, 'SUCCESS' if i < 4 else ('RUNNING' if i == 4 else 'INVALID'))
                      for i, (name, kind) in enumerate(EXPECTED)]
    inner = siblings(path[:-1], inner_expected)
    outer = siblings(path[:-2], OUTER_EXPECTED)
    backgrounds = [n for n in nodes if n.get('type') == 'srunner.scenarios.background_activity.BackgroundBehavior'
                   and n.get('status') == 'RUNNING' and n.get('state_observation', {}).get('status') == 'partial'
                   and isinstance(n.get('path'), list) and n['path'][:-1] == path[:-3]]
    if len(backgrounds) != 1:
        raise ValueError('expected one observed running background manager')
    background = backgrounds[0]['state_observation']['state']
    if (background.get('schema') != 'feedback-background-observation-v1' or
            background.get('active_junctions') != []):
        raise ValueError('unsupported background observation')
    requests = inventory.get('crossing_background_requests')
    if (not isinstance(requests, dict) or requests.get('status') != 'observed' or
            'leave_space_in_front' not in requests or 'leave_crossing_space' not in requests):
        raise ValueError('crossing background request observation missing')
    return {'source_frame': candidate_frame, 'walker': walker, 'inner_children': inner,
            'outer_children': outer, 'background': background, 'background_requests': requests,
            'training_ready': False, 'scope': 'same-frame partial observations only; no restore acceptance'}


def bind_crossing_world_observation(selected, frame):
    """Verify referenced actors exist in a same-frame trace observation."""
    if (selected.get('training_ready') is not False or frame.get('kind') != 'frame' or
            frame.get('frame') != selected.get('source_frame') or frame.get('end_frame') != frame.get('frame') or
            frame.get('failures') != []):
        raise ValueError('world observation does not match the selected frame')
    actors = frame.get('actors')
    if not isinstance(actors, list) or any(type(a.get('id')) is not int for a in actors):
        raise ValueError('invalid world actors')
    by_id = {a['id']: a for a in actors}
    if len(by_id) != len(actors):
        raise ValueError('duplicate world actor IDs')
    background = selected['background']
    ids = set()
    for key in ('all_actors', 'opposite_actors', 'stopped_actors', 'stopped_back_actors'):
        ids.update(background[key])
    for source in background['road_sources']:
        ids.update(source['source']['actors'])
    for source in background['opposite_sources']:
        ids.update(source['actors'])
    ids.update(row['actor_id'] for row in background['speed_percentages'])
    walker_id = selected['walker']['state']['actor_id']
    if (any(type(i) is not int for i in ids) or not ids.issubset(by_id) or walker_id not in by_id or
            not by_id[walker_id].get('type', '').startswith('walker.pedestrian.')):
        raise ValueError('crossing or background actors absent from world observation')
    if any(not by_id[i].get('type', '').startswith('vehicle.') for i in ids):
        raise ValueError('unsupported non-vehicle background actor')
    return {'source_frame': frame['frame'], 'walker_id': walker_id,
            'background_actor_ids': sorted(ids), 'training_ready': False,
            'scope': 'presence and actor types only; no motion or native-state validation'}


def _check_sequence_implementation():
    import py_trees
    try:
        digest = hashlib.sha256(inspect.getsource(py_trees.composites.Sequence.tick).rstrip('\n').encode()).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError('sequence implementation unavailable') from exc
    if digest != '92fa0cb01deadf02da871fb0c5212b6bb4636ffc6c7ef55e63bf0b3cc5e5242a':
        raise ValueError('unsupported sequence implementation')


def resume_crossing_sequence(sequence, observed_children, restored_walker):
    """Resume a fresh pinned-shape sequence after a separately restored walker.

    This only transfers the sequence cursor and child statuses. The caller must
    recreate the effects of earlier steps, stabilize the scenario worker, and
    restore the remaining tree, provider, actor and background state.
    """
    import py_trees
    status = py_trees.common.Status
    _check_sequence_implementation()
    if type(sequence) is not py_trees.composites.Sequence or sequence.name != 'CrossingActor':
        raise ValueError('unsupported crossing sequence')
    children = list(sequence.children)
    if len(children) != len(EXPECTED) or len(observed_children) != len(EXPECTED):
        raise ValueError('crossing child count differs')
    if sequence.status != status.INVALID or sequence.current_index != -1:
        raise ValueError('crossing sequence must be fresh')
    for index, (child, row, expected) in enumerate(zip(children, observed_children, EXPECTED)):
        cls = type(child)
        identity = (child.name, '{}.{}'.format(cls.__module__, cls.__qualname__))
        expected_status = 'SUCCESS' if index < 4 else ('RUNNING' if index == 4 else 'INVALID')
        if identity != expected or (row.get('name'), row.get('type')) != expected or row.get('status') != expected_status:
            raise ValueError('crossing topology or observed status differs')
        if child.status != (status.RUNNING if index == 4 else status.INVALID):
            raise ValueError('crossing children must be fresh except for restored walker')
    if children[4] is not restored_walker:
        raise ValueError('restored walker is not the crossing child')
    for child in children[:4]:
        child.status = status.SUCCESS
    sequence.current_index = 4
    sequence.status = status.RUNNING
    return {'running_child_index': 4, 'training_ready': False,
            'scope': 'inner sequence cursor and statuses only; no scenario restoration acceptance'}


def resume_crossing_outer_sequence(sequence, observed_children, restored_inner):
    """Resume the already-triggered parent sequence; caller restores trigger effects."""
    import py_trees
    _check_sequence_implementation()
    status = py_trees.common.Status
    if (type(sequence) is not py_trees.composites.Sequence or sequence.name != 'CrossingActor' or
            sequence.status != status.INVALID or sequence.current_index != -1 or
            len(sequence.children) != 3 or len(observed_children) != 3):
        raise ValueError('outer crossing sequence is not fresh or has unsupported shape')
    for i, (child, row, expected) in enumerate(zip(sequence.children, observed_children, OUTER_EXPECTED)):
        cls = type(child)
        identity = (child.name, '{}.{}'.format(cls.__module__, cls.__qualname__))
        if (identity != expected[:2] or (row.get('name'), row.get('type'), row.get('status')) != expected or
                child.status != (status.RUNNING if i == 1 else status.INVALID)):
            raise ValueError('outer crossing topology or observed status differs')
    if sequence.children[1] is not restored_inner:
        raise ValueError('restored inner sequence is not the active child')
    sequence.children[0].status = status.SUCCESS
    sequence.current_index = 1
    sequence.status = status.RUNNING
    return {'running_child_index': 1, 'training_ready': False,
            'scope': 'outer sequence cursor and statuses only; trigger effects are not restored'}

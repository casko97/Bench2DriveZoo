"""Bounded, observational ScenarioRunner behavior-tree inventory."""


def observe_scenario_tree(world, root, *, max_nodes=1024, include_node_state=False):
    if type(max_nodes) is not int or max_nodes <= 0:
        raise ValueError('max_nodes must be a positive integer')
    if type(include_node_state) is not bool:
        raise ValueError('include_node_state must be a Boolean')
    if include_node_state:
        from .scenario_tree_state_observation import observe_node_state, observe_blocked_timeout_pair
    state_nodes = []
    start = world.get_snapshot().frame
    result = {'schema': 'feedback-scenario-tree-inventory-v1', 'start_frame': start,
              'end_frame': None, 'same_frame': None, 'nodes': [], 'truncated': False,
              'errors': [], 'checkpoint_capture_allowed': False,
              'limitations': ['tree and scenario worker are not locked',
                  'node status and topology omit internal behavior state and blackboard',
                  'same-frame reads do not prove an atomic observation',
                  'inventory is not a simulator or ScenarioRunner checkpoint']}
    if root is None:
        result['errors'].append('scenario tree is absent')
    else:
        pending, seen = [((), root)], set()
        while pending:
            if len(result['nodes']) >= max_nodes:
                result['truncated'] = True
                break
            path, node = pending.pop()
            if id(node) in seen:
                result['errors'].append('cycle or shared node at {}'.format(list(path)))
                continue
            seen.add(id(node))
            try:
                children = tuple(getattr(node, 'children', ()))
                name = str(node.name)[:300]
                status = str(getattr(node.status, 'name', node.status))[:100]
                node_type = '{}.{}'.format(type(node).__module__, type(node).__qualname__)
                entry = {'path': list(path), 'name': name, 'type': node_type,
                         'status': status, 'child_count': len(children)}
                if include_node_state:
                    entry['state_observation'] = observe_node_state(node, node_type)
                    state_nodes.append((list(path), node, node_type, status))
                result['nodes'].append(entry)
                available = max_nodes - len(result['nodes']) - len(pending)
                if len(children) > max(0, available):
                    result['truncated'] = True
                for index in reversed(range(min(len(children), max(0, available)))):
                    pending.append((path + (index,), children[index]))
            except Exception as exc:
                result['errors'].append('{}: {}: {}'.format(list(path), type(exc).__name__, str(exc)[:300]))
    if include_node_state:
        result['blocked_timeout_observation'] = observe_blocked_timeout_pair(state_nodes)
        try:
            import math
            from srunner.scenariomanager.timer import GameTime
            game_time = GameTime.get_time()
            if type(game_time) not in (int, float) or not math.isfinite(game_time) or game_time < 0:
                raise ValueError('invalid ScenarioRunner game time')
            result['scenario_game_time'] = {'status': 'observed', 'seconds': float(game_time)}
        except Exception as exc:
            result['scenario_game_time'] = {'status': 'unavailable',
                'reason': '{}: {}'.format(type(exc).__name__, str(exc)[:300])}
        if any(n['name'] == 'AdversaryCrossing' for n in result['nodes']):
            try:
                import py_trees
                from .crossing_blackboard_observation import observe_crossing_requests
                result['crossing_background_requests'] = observe_crossing_requests(py_trees.blackboard.Blackboard())
            except Exception as exc:
                result['crossing_background_requests'] = {'status': 'unavailable',
                    'reason': '{}: {}'.format(type(exc).__name__, str(exc)[:300])}
        result['limitations'].append('controlled node observations do not establish benchmark restore support')
        result['limitations'].append('ScenarioRunner clock and node fields are not read atomically')
    end = world.get_snapshot().frame
    result['end_frame'] = end
    result['same_frame'] = start == end
    return result

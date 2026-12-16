"""Read selected controlled-node state without claiming a restorable checkpoint.

The caller must retain frame bounds and acknowledge that the tree and its
blackboard are not locked against the scenario worker.
"""

_CAPTURE_TYPES = {
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTriggerer': 'triggerer',
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.KeepVelocity': 'walker_keep_velocity',
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.MovePedestrianWithEgo': 'move_pedestrian_with_ego',
    'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance': 'distance',
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout': 'timeout',
    'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest': 'blocked_test',
    'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest': 'collision_test',
    'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest': 'outside_route_lanes',
    'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest': 'route_completion',
    'srunner.scenariomanager.scenarioatomics.atomic_criteria.InRouteTest': 'in_route',
    'srunner.scenarios.background_activity.BackgroundBehavior': 'background',
    'srunner.scenariomanager.lights_sim.RouteLightsBehavior': 'route_lights',
    'srunner.scenariomanager.weather_sim.RouteWeatherBehavior': 'route_weather',
    'srunner.scenariomanager.timer.RouteTimeoutBehavior': 'route_timeout',
    'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.WaitForBlackboardVariable': 'blackboard_wait',
}


def lane_route_digest(transforms):
    """Fingerprint the ordered transforms used by the lane criterion."""
    import hashlib
    import json
    import math
    values = []
    for transform in transforms:
        location, rotation = transform.location, transform.rotation
        row = [float(getattr(location, key)) for key in ('x', 'y', 'z')]
        row += [float(getattr(rotation, key)) for key in ('pitch', 'yaw', 'roll')]
        if not all(math.isfinite(value) for value in row):
            raise ValueError('invalid lane criterion route transform')
        values.append(row)
    if not values:
        raise ValueError('empty lane criterion route')
    return hashlib.sha256(json.dumps(values, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def _observe_benchmark_partial(node, kind, board=None):
    """Selected future-affecting fields only; not a restorable node state."""
    import math
    def integer(name):
        value = getattr(node, name)
        if type(value) is not int or value < 0:
            raise ValueError('invalid {}'.format(name))
        return value
    def number(name, nullable=False):
        value = getattr(node, name)
        if nullable and value is None:
            return None
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('invalid {}'.format(name))
        return float(value)
    def boolean(name):
        value = getattr(node, name)
        if type(value) is not bool:
            raise ValueError('invalid {}'.format(name))
        return value
    def actor_id(actor):
        value = getattr(actor, 'id', None)
        if type(value) is not int or value < 0:
            raise ValueError('invalid actor id')
        return value
    def vector(value):
        result = [getattr(value, key) for key in ('x', 'y', 'z')]
        if any(type(x) not in (int, float) or not math.isfinite(x) for x in result):
            raise ValueError('invalid vector')
        return [float(x) for x in result]
    def limit(name):
        value = getattr(node, name)
        if type(value) not in (int, float) or math.isnan(value) or value < 0:
            raise ValueError('invalid {}'.format(name))
        return 'unbounded' if math.isinf(value) else float(value)
    if kind == 'move_pedestrian_with_ego':
        return {'actor_id': actor_id(node._actor), 'reference_actor_id': actor_id(node._reference_actor),
                'distance': number('_distance'), 'displacement': number('_displacement'),
                'start_time': number('_start_time'), 'teleport_time': number('_teleport_time')}
    if kind == 'walker_keep_velocity':
        if node._type != 'walker':
            raise ValueError('only walker KeepVelocity is observed')
        control = node._control
        speed = float(control.speed)
        if not math.isfinite(speed) or type(control.jump) is not bool:
            raise ValueError('invalid walker control')
        return {'actor_id': actor_id(node._actor), 'target_velocity': number('_target_velocity'),
                'forced_speed': boolean('_forced_speed'), 'duration': limit('_duration'),
                'target_distance': limit('_target_distance'), 'distance': number('_distance'),
                'start_time': number('_start_time'),
                'previous_location': None if node._location is None else vector(node._location),
                'control': {'direction': vector(control.direction), 'speed': speed, 'jump': control.jump}}
    if kind == 'outside_route_lanes':
        from .background_inventory_observation import _waypoint
        actor_id = getattr(node.actor, 'id', None)
        index, length = integer('_current_index'), integer('_route_length')
        total, wrong = number('_total_distance'), number('_wrong_distance')
        if (type(actor_id) is not int or actor_id < 0 or not length or index >= length or
                len(node._route_transforms) != length or
                total < 0 or wrong < 0 or wrong > total + 1e-6 or not isinstance(node.events, list) or
                node.test_status not in ('INIT', 'RUNNING', 'SUCCESS', 'ACCEPTABLE', 'FAILURE')):
            raise ValueError('unsupported lane criterion state')
        lane_ids = {}
        for key in ('_last_road_id', '_last_lane_id'):
            value = getattr(node, key)
            if value is not None and type(value) is not int:
                raise ValueError('invalid {}'.format(key))
            lane_ids[key[1:]] = value
        traffic_event = node._traffic_event
        event = None
        if traffic_event is not None:
            event_type = getattr(traffic_event.get_type(), 'name', None)
            event_frame, message, details = traffic_event.get_frame(), traffic_event.get_message(), traffic_event.get_dict()
            if (event_type != 'OUTSIDE_ROUTE_LANES_INFRACTION' or type(event_frame) is not int or event_frame < 0 or
                    not isinstance(message, str) or not isinstance(details, dict) or
                    set(details) != {'distance', 'percentage'} or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in details.values()) or
                    not any(item is traffic_event for item in node.events)):
                raise ValueError('unsupported lane infraction event')
            event = {'type': event_type, 'frame': event_frame, 'message': message, 'details': dict(details)}
        if board is None:
            import py_trees
            board = py_trees.blackboard.Blackboard()
        key = 'AC_SwitchWrongDirectionTest'
        switch = board.__dict__.get(key)
        if switch is not None and type(switch) is not bool:
            raise ValueError('unsupported wrong-direction switch')
        return {'actor_id': actor_id, 'route_index': index, 'route_length': length,
                'route_transform_sha256': lane_route_digest(node._route_transforms),
                'outside_lane_active': boolean('_outside_lane_active'), 'wrong_lane_active': boolean('_wrong_lane_active'),
                'wrong_direction_active': boolean('_wrong_direction_active'), **lane_ids,
                'last_ego_waypoint': _waypoint(node._last_ego_waypoint), 'total_distance': total,
                'wrong_distance': wrong, 'test_status': node.test_status, 'actual_value': number('actual_value'),
                'event_count': len(node.events), 'traffic_event': event,
                'wrong_direction_switch': {'present': key in board.__dict__, 'value': switch}}
    if kind == 'in_route':
        actor_id, index, length = getattr(node.actor, 'id', None), integer('_current_index'), integer('_route_length')
        values = node._accum_meters
        distance, low, high = number('_out_route_distance'), number('_offroad_min'), number('_offroad_max')
        if (type(actor_id) is not int or actor_id < 0 or not length or index >= length or
                len(node._route_transforms) != length or not isinstance(values, list) or len(values) != length or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
                distance < 0 or not 0 <= low <= high or high <= 0 or not isinstance(node.events, list) or
                node.test_status not in ('INIT', 'RUNNING', 'SUCCESS', 'ACCEPTABLE', 'FAILURE')):
            raise ValueError('unsupported in-route criterion state')
        if board is None:
            import py_trees
            board = py_trees.blackboard.Blackboard()
        present, value = 'InRoute' in board.__dict__, board.__dict__.get('InRoute')
        if value is not None and type(value) is not bool:
            raise ValueError('unsupported InRoute blackboard value')
        return {'actor_id': actor_id, 'route_index': index, 'route_length': length,
                'route_transform_sha256': lane_route_digest(node._route_transforms),
                'route_distance_at_index': float(values[index]), 'total_route_distance': float(values[-1]),
                'out_route_distance': distance, 'in_safe_route': boolean('_in_safe_route'),
                'offroad_min': low, 'offroad_max': high, 'test_status': node.test_status,
                'actual_value': number('actual_value'), 'event_count': len(node.events),
                'terminate_on_failure': boolean('_terminate_on_failure'),
                'in_route_blackboard': {'present': present, 'value': value}}
    if kind == 'route_completion':
        actor_id, index, length = getattr(node.actor, 'id', None), integer('_index'), integer('_route_length')
        values = node._route_accum_perc
        event = node._traffic_event
        if (type(actor_id) is not int or actor_id < 0 or not length or index >= length or
                len(node._route_transforms) != length or not isinstance(values, list) or len(values) != length or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
                not isinstance(node.events, list) or len(node.events) != 1 or node.events[0] is not event or
                getattr(event.get_type(), 'name', None) != 'ROUTE_COMPLETION' or
                type(event.get_frame()) is not int or event.get_frame() < 0 or
                not isinstance(event.get_message(), str) or not isinstance(event.get_dict(), dict) or
                set(event.get_dict()) != {'route_completed'} or
                type(event.get_dict()['route_completed']) not in (int, float) or
                not math.isfinite(event.get_dict()['route_completed']) or
                node.test_status not in ('INIT', 'RUNNING', 'SUCCESS', 'ACCEPTABLE', 'FAILURE')):
            raise ValueError('unsupported route completion criterion state')
        return {'actor_id': actor_id, 'route_index': index, 'route_length': length,
                'route_transform_sha256': lane_route_digest(node._route_transforms),
                'route_percentage_at_index': float(values[index]), 'actual_value': number('actual_value'),
                'test_status': node.test_status, 'terminate_on_failure': boolean('_terminate_on_failure'),
                'event': {'type': 'ROUTE_COMPLETION', 'frame': event.get_frame(),
                          'message': event.get_message(), 'route_completed': event.get_dict()['route_completed']}}
    if kind == 'collision_test':
        actor_id = getattr(node.actor, 'id', None)
        other = node._other_actor
        other_id = None if other is None else getattr(other, 'id', None)
        collision_id = node._collision_id
        collision_type = node._other_actor_type
        if (type(actor_id) is not int or actor_id < 0 or
                (other is not None and (type(other_id) is not int or other_id < 0)) or
                (collision_id is not None and (type(collision_id) is not int or collision_id < 0)) or
                (collision_type is not None and not isinstance(collision_type, str)) or
                node.test_status not in ('INIT', 'RUNNING', 'SUCCESS', 'ACCEPTABLE', 'FAILURE') or
                not isinstance(node.events, list)):
            raise ValueError('unsupported collision criterion state')
        location = node._collision_location
        if location is not None:
            location = [getattr(location, key) for key in ('x', 'y', 'z')]
            if any(type(value) not in (int, float) or not math.isfinite(value) for value in location):
                raise ValueError('invalid collision location')
            location = [float(value) for value in location]
        sensor = node._collision_sensor
        sensor_id = None if sensor is None else getattr(sensor, 'id', None)
        if sensor is not None and (type(sensor_id) is not int or sensor_id < 0):
            raise ValueError('invalid collision sensor id')
        return {'actor_id': actor_id, 'other_actor_id': other_id, 'other_actor_type': collision_type,
                'sensor_id': sensor_id, 'collision_id': collision_id,
                'collision_time': number('_collision_time', nullable=True), 'collision_location': location,
                'test_status': node.test_status, 'actual_value': number('actual_value'),
                'event_count': len(node.events), 'terminate_on_failure': boolean('_terminate_on_failure')}
    if kind == 'route_lights':
        return {'previous_night_mode': boolean('_prev_night_mode'),
                'radius': number('_radius'), 'radius_increase': number('_radius_increase')}
    if kind in ('route_weather', 'route_timeout'):
        index, length = integer('_current_index'), integer('_route_length')
        if not length or index >= length:
            raise ValueError('route index outside route')
        state = {'route_index': index, 'route_length': length, 'window_size': integer('_wsize')}
        if kind == 'route_timeout':
            state.update(start_time=number('_start_time', nullable=True),
                         timeout_value=number('_timeout_value'), timeout=boolean('timeout'))
        return state
    if kind == 'blackboard_wait':
        name, expected = node._variable_name, node._variable_value
        if not isinstance(name, str) or not name or type(expected) not in (bool, int, float, str, type(None)):
            raise ValueError('unsupported blackboard condition')
        if board is None:
            import py_trees
            board = py_trees.blackboard.Blackboard()
        values = board.__dict__
        value = values.get(name)
        if type(value) not in (bool, int, float, str, type(None)):
            raise ValueError('unsupported blackboard value')
        return {'key': name, 'expected': expected, 'present': name in values, 'value': value}
    raise ValueError('unsupported benchmark observer')


def observe_node_state(node, node_type):
    """Return a bounded diagnostic result; never restore or modify the node."""
    kind = _CAPTURE_TYPES.get(node_type)
    if kind is None:
        return {'status': 'unsupported', 'reason': 'no controlled state observer for this node type'}
    board = None
    try:
        if kind in ('distance', 'timeout'):
            import py_trees
            if node.status == py_trees.common.Status.INVALID:
                # INVALID does not prove a node is fresh: py_trees can reset a
                # previously ticked node. Observe fields only; do not make a
                # restorable snapshot or infer its future initialization.
                if kind == 'distance':
                    from .drive_distance_checkpoint import _check_supported, _location, _number
                    _check_supported(node)
                    actor_id = getattr(node._actor, 'id', None)
                    if type(actor_id) is not int:
                        raise ValueError('invalid distance actor id')
                    state = {'target_distance': _number(node._target_distance, 'target distance'),
                             'accumulated_distance': _number(node._distance, 'accumulated distance'),
                             'previous_location': None if node._location is None else _location(node._location),
                             'actor_id': actor_id}
                else:
                    from .scenario_timeout_checkpoint import _check_supported, _board_value, _number
                    board = py_trees.blackboard.Blackboard()
                    _check_supported(node, board)
                    name = node._scenario_name
                    if not isinstance(name, str) or not name or type(node._scenario_timeout) is not bool or type(node._terminated) is not bool:
                        raise ValueError('invalid inactive timeout fields')
                    state = {'scenario_name': name, 'duration': _number(node._duration, 'duration'),
                             'start_time': _number(node._start_time, 'start time'),
                             'scenario_timeout': node._scenario_timeout, 'terminated': node._terminated,
                             'blackboard': {key: _board_value(board, key) for key in
                                            ('AC_SwitchActorBlockedTest', 'ScenarioTimeout_' + name)}}
                return {'status': 'partial', 'state': state,
                        'reason': 'INVALID node fields observed; prior execution and initialization are not established'}
        if kind in ('route_lights', 'route_weather', 'route_timeout', 'blackboard_wait', 'collision_test', 'outside_route_lanes', 'route_completion', 'in_route', 'walker_keep_velocity', 'move_pedestrian_with_ego'):
            state = _observe_benchmark_partial(node, kind)
        elif kind == 'blocked_test':
            import py_trees
            from .blocked_timeout_checkpoint import observe_running_blocked_test
            state = observe_running_blocked_test(node, py_trees.blackboard.Blackboard())
        elif kind == 'background':
            from .background_inventory_observation import observe_background_fields
            state = observe_background_fields(node)
        elif kind == 'distance':
            from .drive_distance_checkpoint import capture_drive_distance
            state = capture_drive_distance(node)
        else:
            import py_trees
            board = py_trees.blackboard.Blackboard()
            if kind == 'triggerer':
                from .running_scenario_triggerer import capture_running_triggerer
                state = capture_running_triggerer(node, board)
            else:
                from .scenario_timeout_checkpoint import capture_scenario_timeout
                # The blocked criterion normally consumes this switch by
                # setting it to None. Record the timeout, but keep the node
                # partial: restoring the consumed switch requires its paired
                # blocked-test state as well.
                state = capture_scenario_timeout(node, board, allow_consumed_switch=True)
        # Fail at the node, rather than losing the entire rolling sample, if an
        # observer ever returns an object that cannot be persisted as strict JSON.
        import json
        json.dumps(state, allow_nan=False)
        partial = kind in ('background', 'route_lights', 'route_weather', 'route_timeout', 'blackboard_wait', 'blocked_test',
                           'collision_test', 'outside_route_lanes', 'route_completion', 'in_route',
                           'walker_keep_velocity', 'move_pedestrian_with_ego')
        if kind == 'timeout' and state['blackboard']['AC_SwitchActorBlockedTest']['value'] is None:
            partial = True
        return {'status': 'partial' if partial else 'observed', 'state': state}
    except Exception as exc:
        result = {'status': 'error', 'reason': '{}: {}'.format(type(exc).__name__, str(exc)[:300])}
        if kind == 'timeout' and board is not None:
            # The benchmark criterion consumes the switch by setting it to None.
            # Keep absence, None, booleans and unexpected types distinguishable.
            try:
                key = 'AC_SwitchActorBlockedTest'
                value = board.__dict__.get(key)
                result['blocked_test_switch'] = {'present': key in board.__dict__,
                    'value': value if value is None or type(value) is bool else None,
                    'value_type': type(value).__name__}
            except Exception as diagnostic_exc:
                result['blocked_test_switch_error'] = '{}: {}'.format(
                    type(diagnostic_exc).__name__, str(diagnostic_exc)[:300])
        return result


def observe_blocked_timeout_pair(nodes):
    """Observe the unique running pair, or report why no pair can be selected."""
    timeout_type = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout'
    blocked_type = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest'
    timeouts = [(path, node) for path, node, kind, status in nodes if kind == timeout_type and status == 'RUNNING']
    blocked = [(path, node) for path, node, kind, status in nodes if kind == blocked_type and status == 'RUNNING']
    if len(timeouts) != 1 or len(blocked) != 1:
        return {'status': 'unsupported', 'reason': 'requires exactly one running timeout and blocked test',
                'running_timeouts': len(timeouts), 'running_blocked_tests': len(blocked)}
    result = {'timeout_path': timeouts[0][0], 'blocked_test_path': blocked[0][0]}
    try:
        import json
        import py_trees
        from .blocked_timeout_checkpoint import capture_blocked_timeout
        state = capture_blocked_timeout(timeouts[0][1], blocked[0][1], py_trees.blackboard.Blackboard())
        json.dumps(state, allow_nan=False)
        result.update(status='observed', state=state)
    except Exception as exc:
        result.update(status='error', reason='{}: {}'.format(type(exc).__name__, str(exc)[:300]))
    return result

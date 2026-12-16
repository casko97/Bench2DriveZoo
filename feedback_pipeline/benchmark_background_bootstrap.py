"""Project selected same-frame background spawns and TM calls for a probe."""
import copy
import math

_METHODS = {'auto_lane_change': 'bool', 'update_vehicle_lights': 'bool',
            'distance_to_leading_vehicle': 'distance', 'vehicle_lane_offset': 'offset',
            'ignore_lights_percentage': 'percentage', 'ignore_signs_percentage': 'percentage',
            'set_desired_speed': 'speed'}


def audit_actor_mutation_support(records, *, stop_frame, stop_sequence):
    """Reject observed actor mutations that this partial bootstrap does not replay."""
    if type(stop_frame) is not int or type(stop_sequence) is not int:
        raise ValueError('invalid actor mutation boundary')
    skipped_spectator = 0
    ends = {}
    for row in records:
        if row.get('kind') == 'walker_control_begin':
            sequence = row.get('sequence')
            if type(sequence) is not int:
                raise ValueError('unsequenced walker control')
            if sequence <= stop_sequence:
                raise ValueError('unhandled walker control before boundary')
        if row.get('kind') == 'actor_mutation_end':
            ends.setdefault(row.get('call_id'), []).append(row)
    for begin in records:
        if begin.get('kind') != 'actor_mutation_begin':
            continue
        sequence, frame = begin.get('sequence'), begin.get('frame')
        if type(sequence) is not int:
            raise ValueError('unsequenced actor mutation')
        if sequence > stop_sequence:
            continue
        if type(frame) is not int or frame > stop_frame:
            raise ValueError('unframed or inconsistent actor mutation before boundary')
        matches = ends.get(begin.get('call_id'), [])
        if (len(matches) != 1 or type(matches[0].get('sequence')) is not int or
                matches[0]['sequence'] <= sequence or matches[0]['sequence'] > stop_sequence or
                type(begin.get('actor_id')) is not int or
                matches[0].get('actor_id') != begin.get('actor_id') or
                matches[0].get('actor_type') != begin.get('actor_type') or
                matches[0].get('method') != begin.get('method') or matches[0].get('error') is not None):
            raise ValueError('incomplete or crossing actor mutation before boundary')
        if begin.get('actor_type') != 'spectator' or begin.get('method') != 'set_transform':
            raise ValueError('unhandled actor mutation before boundary: {} {}'.format(
                begin.get('actor_type'), begin.get('method')))
        skipped_spectator += 1
    return {'skipped_spectator_transforms': skipped_spectator,
            'scope': 'observed Python calls only; skipped spectator movement may affect rendering or streaming'}


def validate_observed_prefix_coverage(records, frames, *, batch_begin, batch_end, stop_frame):
    """Reject observed operations outside the partial bootstrap's replay windows.

    This covers only the instrumented begin records, not unobserved simulator
    operations or atomic RPC ordering. `stop_frame` is the state reached before
    applying the next control, such as a PDM handoff boundary.
    """
    batch_frame = batch_begin.get('frame')
    if (type(batch_frame) is not int or type(stop_frame) is not int or stop_frame <= batch_frame or
            type(batch_begin.get('sequence')) is not int or type(batch_end.get('sequence')) is not int or
            batch_begin.get('call_id') != batch_end.get('call_id') or
            batch_end['sequence'] <= batch_begin['sequence']):
        raise ValueError('invalid prefix coverage boundary')
    frame_map = {r['frame']: r for r in frames}
    controls = [r for r in records if r.get('kind') == 'submitted_control']
    control_map = {r['frame']: r for r in controls}
    if len(frame_map) != len(frames) or len(control_map) != len(controls):
        raise ValueError('duplicate prefix frame or control')
    if any(n not in frame_map for n in range(batch_frame, stop_frame + 1)) or any(
            n not in control_map for n in range(batch_frame + 1, stop_frame)):
        raise ValueError('prefix coverage frame or control missing')
    stop_sequence = frame_map[stop_frame].get('sequence')
    if type(stop_sequence) is not int:
        raise ValueError('invalid prefix stop sequence')
    mutation_support = audit_actor_mutation_support(records, stop_frame=stop_frame, stop_sequence=stop_sequence)
    heroes = [r for r in records if r.get('kind') == 'spawn_recipe_begin' and
              isinstance(r.get('request'), dict) and r['request'].get('rolename') == 'hero']
    if len(heroes) != 1:
        raise ValueError('expected one hero spawn for prefix coverage')
    selected, batches = 0, 0
    for row in records:
        kind, sequence, frame = row.get('kind'), row.get('sequence'), row.get('frame')
        if kind not in ('spawn_recipe_begin', 'background_tm_begin', 'target_velocity_begin', 'batch_rpc_begin'):
            continue
        if type(sequence) is not int:
            raise ValueError('unsequenced observed prefix operation')
        if type(frame) is not int:
            if sequence <= stop_sequence:
                raise ValueError('unframed observed prefix operation')
            continue
        if frame >= stop_frame:
            continue
        if kind == 'batch_rpc_begin':
            if row.get('commands'):
                batches += 1
                if sequence != batch_begin['sequence']:
                    raise ValueError('uncovered nonempty batch before boundary')
            continue
        if kind == 'spawn_recipe_begin' and sequence == heroes[0]['sequence']:
            continue
        if frame == batch_frame:
            covered = batch_end['sequence'] < sequence < frame_map[frame]['sequence']
        elif batch_frame < frame < stop_frame:
            covered = control_map[frame]['sequence'] < sequence < frame_map[frame]['sequence']
        else:
            covered = False
        if not covered:
            raise ValueError('uncovered observed {} at frame {}'.format(kind, frame))
        selected += 1
    if batches != 1:
        raise ValueError('expected one covered nonempty batch')
    return {'stop_frame': stop_frame, 'selected_background_operations': selected,
            'selected_nonempty_batches': batches,
            'actor_mutations': mutation_support,
            'scope': 'instrumented begin records only; not a replay completeness guarantee'}


def validate_continuation(frames, records, *, batch_frame, follow_frames):
    """Reject an unavailable control or next observation before starting CARLA."""
    if type(batch_frame) is not int or type(follow_frames) is not int or follow_frames < 0:
        raise ValueError('invalid continuation range')
    frame_ids = [r['frame'] for r in frames]
    control_ids = [r['frame'] for r in records if r.get('kind') == 'submitted_control']
    if len(set(frame_ids)) != len(frame_ids) or len(set(control_ids)) != len(control_ids):
        raise ValueError('duplicate continuation frame or submitted control')
    frame_ids, control_ids = set(frame_ids), set(control_ids)
    for frame in range(batch_frame + 1, batch_frame + 1 + follow_frames):
        if frame not in frame_ids or frame + 1 not in frame_ids or frame not in control_ids:
            raise ValueError('continuation source frame or control missing at {}'.format(frame))


def project_background_bootstrap(records, *, frame, after_sequence, before_sequence, initial_actor_ids=()):
    if any(type(x) is not int for x in (frame, after_sequence, before_sequence)) or after_sequence >= before_sequence:
        raise ValueError('invalid bootstrap range')
    by_kind = lambda kind: [r for r in records if r.get('kind') == kind]
    events = [r for r in records if r.get('kind') in ('spawn_recipe_begin', 'background_tm_begin', 'target_velocity_begin') and
              after_sequence < r.get('sequence', -1) < before_sequence]
    events.sort(key=lambda r: r['sequence'])
    initial = list(initial_actor_ids)
    if any(type(ident) is not int or ident < 0 for ident in initial) or len(initial) != len(set(initial)):
        raise ValueError('invalid initial actor IDs')
    actors, operations, last_end = set(initial), [], after_sequence
    for row in events:
        if row.get('frame') != frame or row['sequence'] <= last_end or type(row.get('call_id')) is not int:
            raise ValueError('cross-frame or overlapping bootstrap operation')
        kind = row['kind']
        end_kind = {'spawn_recipe_begin': 'spawn_recipe_end', 'background_tm_begin': 'background_tm_end',
                    'target_velocity_begin': 'target_velocity_end'}[kind]
        ends = [r for r in by_kind(end_kind)
                if r.get('call_id') == row['call_id']]
        if (len(ends) != 1 or ends[0].get('frame') != frame or type(ends[0].get('sequence')) is not int or
                not row['sequence'] < ends[0]['sequence'] < before_sequence):
            raise ValueError('unpaired or cross-frame bootstrap operation')
        end = ends[0]
        if kind == 'spawn_recipe_begin':
            resolved = [r for r in by_kind('spawn_blueprint_resolved') if r.get('call_id') == row['call_id']]
            request, actor = row.get('request'), end.get('actor')
            if (len(resolved) != 1 or resolved[0].get('frame') != frame or
                    not row['sequence'] < resolved[0].get('sequence', -1) < end['sequence'] or
                    not isinstance(request, dict) or request.get('random_location') is not False or
                    request.get('tick') is not False or request.get('autopilot') is not True or
                    request.get('rolename') != 'background' or end.get('error') is not None or
                    not isinstance(actor, dict) or type(actor.get('id')) is not int or actor['id'] in actors):
                raise ValueError('unsupported background spawn')
            blueprint, point = resolved[0].get('blueprint'), request.get('spawn_point')
            if (not isinstance(blueprint, dict) or not isinstance(blueprint.get('id'), str) or
                    blueprint['id'] != actor.get('type') or not isinstance(blueprint.get('attributes'), list) or
                    not isinstance(actor.get('attributes'), dict) or not isinstance(point, dict) or
                    set(point) != {'location', 'rotation'}):
                raise ValueError('invalid background spawn evidence')
            attrs = blueprint['attributes']
            if (any(not isinstance(a, dict) or set(a) != {'id', 'type', 'value', 'modifiable'} or
                    not isinstance(a['id'], str) or not isinstance(a['value'], str) or
                    type(a['modifiable']) is not bool for a in attrs) or
                    len({a['id'] for a in attrs}) != len(attrs) or
                    any(actor['attributes'].get(a['id']) != a['value'] for a in attrs) or
                    actor['attributes'].get('role_name') != 'background'):
                raise ValueError('invalid background blueprint')
            for key in ('location', 'rotation'):
                v = point[key]
                if not isinstance(v, list) or len(v) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in v):
                    raise ValueError('invalid background spawn point')
            actors.add(actor['id'])
            operations.append({'kind': 'spawn', 'source_actor_id': actor['id'],
                               'blueprint': copy.deepcopy(blueprint), 'spawn_point': copy.deepcopy(point)})
        elif kind == 'target_velocity_begin':
            ident, velocity = row.get('actor_id'), row.get('velocity')
            if (type(ident) is not int or ident not in actors or end.get('actor_id') != ident or
                    type(row.get('thread_id')) is not int or end.get('thread_id') != row.get('thread_id') or
                    end.get('error') is not None or end.get('returned_none') is not True or
                    not isinstance(velocity, list) or len(velocity) != 3 or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in velocity)):
                raise ValueError('unsupported target velocity call')
            operations.append({'kind': 'target_velocity', 'source_actor_id': ident, 'velocity': list(velocity)})
        else:
            name, args = row.get('method'), row.get('args')
            if (name not in _METHODS or end.get('method') != name or end.get('method_error') is not None or
                    end.get('result') is not None or row.get('kwargs') != {} or not isinstance(args, list) or
                    len(args) != 2 or not isinstance(args[0], dict) or set(args[0]) != {'actor_id'} or
                    type(args[0]['actor_id']) is not int or args[0]['actor_id'] not in actors):
                raise ValueError('unsupported traffic manager call')
            value, spec = args[1], _METHODS[name]
            if ((spec == 'bool' and type(value) is not bool) or
                    (spec != 'bool' and (type(value) not in (int, float) or not math.isfinite(value))) or
                    (spec == 'percentage' and not 0 <= value <= 100) or
                    (spec in ('distance', 'speed') and value < 0)):
                raise ValueError('invalid traffic manager value')
            operations.append({'kind': 'tm', 'source_actor_id': args[0]['actor_id'], 'method': name, 'value': value})
        last_end = end['sequence']
    if not actors:
        raise ValueError('no background spawns observed')
    return {'schema': 'benchmark-background-bootstrap-v1', 'source_frame': frame,
            'operations': operations, 'replayable_benchmark_journal': False}


def execute_background_bootstrap(plan, *, frame, spawn, configure, set_velocity=None, initial_actors=None):
    if not isinstance(plan, dict) or plan.get('schema') != 'benchmark-background-bootstrap-v1' or \
            plan.get('replayable_benchmark_journal') is not False:
        raise ValueError('invalid bootstrap plan')
    if not all(callable(value) for value in (frame, spawn, configure)):
        raise ValueError('invalid bootstrap callbacks')
    before = frame()
    if type(before) is not int:
        raise ValueError('invalid target frame')
    actors = dict(initial_actors or {})
    for item in plan['operations']:
        source_id = item['source_actor_id']
        if item['kind'] == 'spawn':
            if source_id in actors:
                raise ValueError('duplicate actor')
            actors[source_id] = spawn(copy.deepcopy(item))
        elif item['kind'] == 'tm' and source_id in actors and item.get('method') in _METHODS:
            if configure(actors[source_id], item['method'], item['value']) is not None:
                raise RuntimeError('unexpected traffic manager return; discard test world')
        elif item['kind'] == 'target_velocity' and source_id in actors and callable(set_velocity):
            if set_velocity(actors[source_id], copy.deepcopy(item['velocity'])) is not None:
                raise RuntimeError('unexpected target velocity return; discard test world')
        else:
            raise ValueError('unsupported bootstrap operation')
        if frame() != before:
            raise RuntimeError('world advanced during bootstrap; discard test world')
    return actors

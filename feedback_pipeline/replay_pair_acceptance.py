"""Accept or reject a VAD/PDM pair made by replaying an event's route prefix.

The takeover run replays the source controls from the route start, so its own
prefix is checked against the source; no separate baseline replay is needed.
"""
import math

from .benchmark_trace import WEATHER_FIELDS
from .planar_actor_boxes import footprint, separating_axis_gap

HORIZON = 60
START_LIMITS = {'position_m': .05, 'rotation_deg': .5, 'velocity_mps': .05,
                'angular_velocity_degps': .5, 'acceleration_mps2': 1.}
# The route limit is wide enough for normal lane keeping, not for overtaking.
PDM_LIMITS = {'max_route_distance_m': 2., 'max_reverse_m': .5, 'min_progress_m': 1.}
# Passing an obstacle moves PDM's own route by about one lane, not the saved one.
OBSTACLE_ROUTE_DISTANCE_M = 5.5
# PDM may take over a car that VAD already drove off the route, and must return it.
RECOVERY_MARGIN_M = .5
MIN_UNSTUCK_M = 3.  # More than a stuck driver creeps in six seconds.
VIOLATIONS = ('COLLISION_STATIC', 'COLLISION_VEHICLE', 'COLLISION_PEDESTRIAN', 'OUTSIDE_ROUTE_LANES_INFRACTION')
# These readiness rules concern component restoration only. Replaying the whole
# route executes those operations again instead of having to restore them.
RESTORE_ONLY_REASONS = ('unhandled actor mutation before boundary:', 'unhandled walker control before boundary',
                        'source scenario inventory is missing', 'source route-light behavior unsupported:',
                        'source collision criterion unsupported:')


def replay_blockers(readiness):
    """Return only the readiness reasons that matter to whole-route replay."""
    return [r for r in readiness['reasons'] if not r.startswith(RESTORE_ONLY_REASONS)]


def _single(records, kind):
    rows = [r for r in records if r.get('kind') == kind]
    if len(rows) != 1:
        raise ValueError('expected exactly one {} record, found {}'.format(kind, len(rows)))
    return rows[0]


def _actor_errors(x, y):
    a, b = x['transform'], y['transform']
    return {'position_m': math.dist(a['location'], b['location']),
            'rotation_deg': max(abs((u - v + 180) % 360 - 180) for u, v in zip(a['rotation'], b['rotation'])),
            'velocity_mps': math.dist(x['velocity'], y['velocity']),
            'angular_velocity_degps': math.dist(x['angular_velocity'], y['angular_velocity']),
            'acceleration_mps2': math.dist(x['acceleration'], y['acceleration'])}


def is_map_object(actor):
    """Large maps register these while loading tiles, at a moment that varies from run to run."""
    return actor['type'] == 'static.prop.mesh'


def pair_actors(source, target):
    """Match the actors of one frame by spawn order, or return None if they differ.

    Map objects take ids from the same counter, so the ids of later actors can
    differ between runs although the same actors were spawned in the same order.
    """
    a, b = (sorted((x for x in actors if not is_map_object(x)), key=lambda x: x['id']) for actors in (source, target))
    if [(x['type'], x['role']) for x in a] != [(x['type'], x['role']) for x in b]:
        return None
    return list(zip(a, b))


def map_objects(actors):
    return sorted([round(v, 2) for v in x['transform']['location'] + x['transform']['rotation']]
                  for x in actors if is_map_object(x))


def assess_start(source, source_frames, target, target_frames, candidate, limits=None):
    """Compare every replayed frame up to and including the takeover frame.

    If PDM refused the takeover, the run ended there, so that frame is missing.
    Background traffic may deviate briefly before the takeover while it stays
    within the position limit. All limits hold for everything else, and for
    everyone at the takeover.
    """
    refused = takeover_refusal(target)
    limits = dict(START_LIMITS if limits is None else limits)
    reasons, start = [], refused or _single(target, 'diagnostic_pdm_start')
    if start['source_frame'] != candidate:
        raise ValueError('takeover did not start at the candidate frame')
    markers = [r for r in target if r.get('kind') == 'replayed_control']
    first = _single(target, 'run_settings')['control_replay_source_first_frame']
    if [m['source_frame'] for m in markers] != list(range(first, candidate)):
        raise ValueError('replayed prefix is incomplete')
    if _single(source, 'dense_route')['route'] != _single(target, 'dense_route')['route']:
        reasons.append('dense route differs')
    commands = [{r['frame']: r['submitted_command'] for r in rows if r.get('kind') == 'submitted_control'}
                for rows in (source, target)]
    if any(commands[0][m['source_frame']] != commands[1][m['frame']] for m in markers):
        reasons.append('replayed controls differ from the source')
    left, right = ({f['frame']: f for f in frames} for frames in (source_frames, target_frames))
    maximum, boundary = dict.fromkeys(limits, 0.), dict.fromkeys(limits, 0.)
    first_bad, compared, flags = None, 0, set()
    ids, recorded, tolerated, loading = {}, {}, 0, 0
    pairs = [(m['source_frame'], m['frame']) for m in markers] + ([] if refused else [(candidate, start['frame'])])
    for source_frame, target_frame in pairs:
        a, b = left[source_frame], right[target_frame]
        if any(f['failures'] or f['end_frame'] != f['frame'] for f in (a, b)):
            raise ValueError('incomplete world observation at source frame {}'.format(source_frame))
        found = set()
        last = source_frame == pairs[-1][0]
        matched = pair_actors(a['actors'], b['actors'])
        if matched is None or any(
                ids.setdefault(y['id'], x['id']) != x['id'] or recorded.setdefault(x['id'], y['id']) != y['id']
                for x, y in matched):
            found.add('actor set differs')
        if map_objects(a['actors']) != map_objects(b['actors']):
            loading += 1
            if last:
                found.add('loaded map objects differ')
        lights = [{x['id']: (x['state'], x['frozen']) for x in f['traffic_lights']} for f in (a, b)]
        if lights[0] != lights[1]:
            found.add('traffic lights differ')
        if any(abs(a['weather'][k] - b['weather'][k]) > .01 for k in WEATHER_FIELDS):
            found.add('weather differs')
        for x, y in matched or ():
            compared += 1
            exceeded = set()
            for name, value in _actor_errors(x, y).items():
                maximum[name] = max(maximum[name], value)
                if source_frame == candidate:
                    boundary[name] = max(boundary[name], value)
                if not value <= limits[name]:  # Also catches NaN.
                    exceeded.add(name)
            if exceeded and x['role'] == 'background' and not last and 'position_m' not in exceeded:
                tolerated += 1
            else:
                found |= {'actor {} exceeds tolerance'.format(name) for name in exceeded}
        if found and first_bad is None:
            first_bad = source_frame
        flags |= found
    return {'passed': not (reasons or flags), 'reasons': reasons + sorted(flags), 'limits': limits,
            'replayed_frames': len(markers), 'actor_observations': compared, 'max_errors': maximum,
            'tolerated_background_observations': tolerated, 'frames_with_different_map_loading': loading,
            'renumbered_actors': {str(k): v for k, v in sorted(ids.items()) if k != v},  # Replay id: recorded id.
            'takeover_frame_errors': boundary, 'first_mismatch_source_frame': first_bad}


def takeover_refusal(target):
    return next((r for r in target if r.get('kind') == 'pdm_takeover_refused'), None)


def violations_before(live_events, frame):
    return ['violation before takeover: {}'.format(v) for v in sorted(
        {e['type'] for e in live_events if e['type'] in VIOLATIONS and e['frame'] < frame})]


def _gaps(target, target_frames, first, last):
    """Yield frame, road user and planar gap for everyone near the ego."""
    boxes = {a['id']: a['bounding_box'] for r in target
             if r.get('kind') in ('diagnostic_physical_observation', 'pdm_extension_physical_observation')
             for a in r['actors'] if a['bounding_box'] is not None}
    for frame in target_frames:
        if not first <= frame['frame'] <= last:
            continue
        actors = {a['id']: a for a in frame['actors']}
        ego = actors.get(frame['ego_id'])
        if ego is None or ego['id'] not in boxes:
            continue
        own = footprint(ego, boxes[ego['id']])
        for actor in actors.values():
            if (actor is ego or actor['id'] not in boxes or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')) or
                    math.dist(actor['transform']['location'], ego['transform']['location']) > 15.):
                continue
            yield frame['frame'], actor, separating_axis_gap(own, footprint(actor, boxes[actor['id']]))


def _first_contact(target, target_frames, first, last):
    return next(((number, actor) for number, actor, gap in _gaps(target, target_frames, first, last) if gap == 0), None)


def closest_approach(target, target_frames):
    """PDM's smallest gap to a road user during its whole drive, or None."""
    start = _single(target, 'diagnostic_pdm_start')['frame']
    rows = list(_gaps(target, target_frames, start, math.inf))
    if not rows:
        return None
    number, actor, gap = min(rows, key=lambda r: r[2])
    return {'gap_m': gap, 'seconds_after_takeover': round((number - start) * .05, 2), 'actor_id': actor['id'],
            'type': actor['type'], 'gap_at_takeover_m': next(
                (g for n, a, g in rows if n == start and a['id'] == actor['id']), None)}  # None: not nearby then.


def contact_before_takeover(target, target_frames):
    """Return the first touch between ego and a road user up to the takeover, or None.

    Bench2Drive can report a collision seconds after the real contact, which
    would place the takeover after it. Box sizes come from the takeover run.
    """
    start = (takeover_refusal(target) or _single(target, 'diagnostic_pdm_start'))['frame']
    contact = _first_contact(target, target_frames, 0, start)
    return contact and {'frames_before_takeover': start - contact[0], 'actor_id': contact[1]['id'],
                        'type': contact[1]['type']}


def assess_extension(target, target_frames, requested):
    """Check PDM's driving after the first three seconds.

    Driving violations are already covered by assess_pdm, whose events include
    these frames. A route that ends early gives fewer frames, not a rejection.
    """
    last = [r for r in target if r.get('kind') == 'diagnostic_pdm_control'][-1]
    rows = [r for r in target if r.get('kind') == 'pdm_extension_control']
    if [(r['source_frame'], r['frame']) for r in rows] != [
            (last['source_frame'] + i, last['frame'] + i) for i in range(1, len(rows) + 1)] or len(rows) > requested:
        raise ValueError('PDM extension frames are out of sequence')
    contact = _first_contact(target, target_frames, last['frame'] + 1, math.inf) if rows else None
    return {'requested_frames': requested, 'frames': len(rows), 'passed': contact is None,
            'reasons': [] if contact is None else ['PDM touches another road user after three seconds'],
            'contact': contact and {'frame': contact[0], 'actor_id': contact[1]['id'], 'type': contact[1]['type']}}


def assess_unstuck(target, target_frames):
    """For an event where VAD was stuck, PDM must get moving to show anything new."""
    start = _single(target, 'diagnostic_pdm_start')['frame']
    last = [r['frame'] for r in target if r.get('kind') in ('diagnostic_pdm_control', 'pdm_extension_control')][-1]
    places = [next(a for a in f['actors'] if a['id'] == f['ego_id'])['transform']['location']
              for f in target_frames if f['frame'] in (start, last)]
    moved = math.dist(places[0], places[-1])
    return {'moved_m': moved, 'reasons': [] if moved >= MIN_UNSTUCK_M else ['PDM did not get moving either']}


def assess_pdm(target, live_events, geometry, physical, candidate, limits=None):
    """Check PDM's driven three seconds. Progress is waived only for a reported cause."""
    entries = [e['type'] for e in _single(target, 'diagnostic_pdm_start').get('context', {}).get('active_scenarios', [])]
    if limits is None:
        limits = dict(PDM_LIMITS)
        if entries:
            limits['max_route_distance_m'] = OBSTACLE_ROUTE_DISTANCE_M
    limits = dict(limits)
    controls = [r for r in target if r.get('kind') == 'diagnostic_pdm_control']
    if [r['source_frame'] for r in controls] != list(range(candidate, candidate + HORIZON + 1)):
        raise ValueError('PDM continuation is incomplete')
    if geometry['frames'] != len(controls) or physical['frames'] != len(controls):
        raise ValueError('geometry or physical report does not cover the continuation')
    reasons = []
    violations = sorted({e['type'] for e in live_events if e['type'] in VIOLATIONS and e['frame'] >= controls[0]['frame']})
    reasons += ['PDM {}'.format(v) for v in violations]
    reasons += violations_before(live_events, controls[0]['frame'])
    if physical['frames_with_planar_overlap']:
        reasons.append('PDM footprint overlaps another road user')
    if physical['frames_with_missing_boxes']:
        reasons.append('nearby actor boxes missing')
    progress = [row['pdm']['route']['progress_m'] for row in geometry['per_frame']]
    gained, reversed_by = progress[-1] - progress[0], progress[0] - min(progress)
    # After the route end there is no route to compare with.
    on_route = [row['pdm']['route']['lateral_distance_m'] for row in geometry['per_frame']
                if not row['pdm']['route'].get('beyond_route_end_m')]
    started, limit = geometry['per_frame'][0]['pdm']['route']['lateral_distance_m'], limits['max_route_distance_m']
    farthest = max(on_route, default=started)
    if not farthest <= (limit if started <= limit else started + RECOVERY_MARGIN_M):
        reasons.append('PDM too far from the route')
    elif on_route and not on_route[-1] <= limit:
        reasons.append('PDM did not return to the route')
    if not reversed_by <= limits['max_reverse_m']:
        reasons.append('PDM moved backwards along the route')
    hazards = sum(any(row['policy'].get(k) is True for k in ('vehicle_hazard', 'walker_hazard', 'light_hazard'))
                  for row in geometry['per_frame'])
    # PDM also names what it slows for, e.g. an obstacle it waits behind for a gap.
    slowed = sum(row['policy'].get('speed_reduced_by_obj_type') is not None for row in geometry['per_frame'])
    if not gained >= limits['min_progress_m'] and not hazards and not slowed:
        reasons.append('PDM stopped without a reported hazard')
    return {'passed': not reasons, 'reasons': reasons, 'limits': limits,
            # These make the comparison itself invalid; the others concern PDM's driving.
            'situation_reasons': [r for r in reasons if r.startswith(('violation before', 'nearby actor boxes'))], 'violations': violations,
            'progress_m': gained, 'source_progress_m': geometry['per_frame'][-1]['source']['route']['progress_m'] -
            geometry['per_frame'][0]['source']['route']['progress_m'],
            'max_route_distance_m': farthest, 'start_route_distance_m': started,
            'frames_after_route_end': len(controls) - len(on_route), 'hazard_frames': hazards,
            'slowed_for_object_frames': slowed, 'pdm_scenario_entries': entries,
            'minimum_gap_m': physical['minimum_axis_gap_m'], 'full_steer_frames': geometry['full_steer_frames']}

"""Say whether PDM's driving is a good correction, and if not, why.

A pair that needs a better correction is kept, not discarded: it marks an event
for which another expert or a later takeover should be tried. ``unsafe`` means
that PDM broke a safety rule, ``ineffective`` that it drove safely but did not
solve the situation, ``unresolved`` that it was still waiting at a red light when
the run ended, and ``no_takeover`` that PDM could not start from there.
"""
NEAR_MISS_M = .3
INEFFECTIVE = ('no_progress', 'still_stuck', 'not_resolved', 'red_light_wait')
VIOLATION_CODES = {
    'COLLISION_STATIC': 'collision', 'COLLISION_VEHICLE': 'collision', 'COLLISION_PEDESTRIAN': 'collision',
    'OUTSIDE_ROUTE_LANES_INFRACTION': 'left_lane', 'TRAFFIC_LIGHT_INFRACTION': 'red_light', 'STOP_INFRACTION': 'stop_sign'}
REASON_CODES = {
    'PDM footprint overlaps another road user': 'contact', 'PDM too far from the route': 'left_route',
    'PDM did not return to the route': 'left_route', 'PDM moved backwards along the route': 'reversed',
    'PDM stopped without a reported hazard': 'no_progress', 'PDM did not get moving either': 'still_stuck',
    'PDM touches another road user after three seconds': 'contact',
    'PDM did not resolve the situation': 'not_resolved', 'PDM still waits at a red light': 'red_light_wait'}


def label_correction(start_frame, live_events, reasons, approach):
    """``reasons`` are those of the PDM checks, ``approach`` is from closest_approach."""
    found = []
    for kind, code in VIOLATION_CODES.items():
        events = [e for e in live_events if e['type'] == kind and e['frame'] >= start_frame]
        if events:
            first = min(events, key=lambda e: e['frame'])
            found.append({'code': code, 'detail': first.get('message', kind),
                          'seconds_after_takeover': round((first['frame'] - start_frame) * .05, 2)})
    for reason in reasons:
        if reason.startswith('PDM ') and reason[4:] in VIOLATION_CODES:
            continue  # Listed above with its time.
        found.append({'code': REASON_CODES[reason], 'detail': reason, 'seconds_after_takeover': None})
    # A car that VAD already brought this close is not PDM's near miss, unless PDM gets closer.
    if approach and 0 < approach['gap_m'] < NEAR_MISS_M and (
            approach['gap_at_takeover_m'] is None or approach['gap_m'] < approach['gap_at_takeover_m']):
        found.append({'code': 'near_miss', 'detail': '{:.2f} m from {}'.format(approach['gap_m'], approach['type']),
                      'seconds_after_takeover': approach['seconds_after_takeover']})
    codes = {r['code'] for r in found}
    label = ('good' if not codes else 'unsafe' if codes - set(INEFFECTIVE) else
             'unresolved' if 'red_light_wait' in codes else 'ineffective')
    return {'label': label, 'reasons': found}


def label_refusal(refusal):
    return {'label': 'no_takeover', 'reasons': [
        {'code': refusal['code'], 'detail': refusal['detail'], 'seconds_after_takeover': None}]}


def describe(correction):
    return '; '.join('{}{}: {}'.format(r['code'], '' if r['seconds_after_takeover'] is None else
                                       ' after {} s'.format(r['seconds_after_takeover']), r['detail'])
                     for r in correction['reasons'])

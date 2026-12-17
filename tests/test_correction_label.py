from feedback_pipeline.correction_label import REASON_CODES, describe, label_correction


def event(kind, frame):
    return {'type': kind, 'frame': frame, 'message': kind.lower()}


def approach(gap, at_takeover=2.):
    return {'gap_m': gap, 'gap_at_takeover_m': at_takeover, 'type': 'vehicle.a', 'seconds_after_takeover': 1.}


def test_good_driving_has_no_reasons():
    events = [event('TRAFFIC_LIGHT_INFRACTION', 90), event('MIN_SPEED_INFRACTION', 120)]  # Before takeover; not a rule.
    assert label_correction(100, events, [], approach(.5)) == {'label': 'good', 'reasons': []}
    assert label_correction(100, [], [], None)['label'] == 'good'


def test_violations_are_unsafe_and_timed():
    result = label_correction(100, [event('TRAFFIC_LIGHT_INFRACTION', 140), event('COLLISION_VEHICLE', 120)],
                              ['PDM COLLISION_VEHICLE'], None)
    assert result['label'] == 'unsafe'
    assert [(r['code'], r['seconds_after_takeover']) for r in result['reasons']] == [('collision', 1.), ('red_light', 2.)]
    assert 'red_light after 2.0 s' in describe(result)


def test_near_miss_unless_already_that_close():
    assert label_correction(0, [], [], approach(.03))['reasons'][0]['code'] == 'near_miss'
    assert label_correction(0, [], [], approach(.2, at_takeover=.2))['label'] == 'good'
    assert label_correction(0, [], [], approach(.2, at_takeover=None))['label'] == 'unsafe'  # Not nearby at takeover.


def test_every_check_has_a_code_and_not_solving_is_ineffective():
    for reason, code in REASON_CODES.items():
        assert label_correction(0, [], [reason], None)['label'] == (
            'ineffective' if code in ('no_progress', 'still_stuck', 'not_resolved') else
            'unresolved' if code == 'red_light_wait' else 'unsafe')
    both = ['PDM did not get moving either', 'PDM still waits at a red light']
    assert label_correction(0, [], both, None)['label'] == 'unresolved'
    assert label_correction(0, [event('COLLISION_VEHICLE', 5)], both, None)['label'] == 'unsafe'


def test_refused_takeover_has_its_own_label():
    from feedback_pipeline.correction_label import label_refusal
    result = label_refusal({'code': 'off_route', 'detail': 'the car is 4.0 m from the route'})
    assert result['label'] == 'no_takeover' and describe(result) == 'off_route: the car is 4.0 m from the route'

import json
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from feedback_pipeline.carla_triggers import CarlaTriggerAdapter, load_trigger_config
from feedback_pipeline.replay_pair_acceptance import assess_unstuck
from feedback_pipeline.stuck_detector import StuckDetector, waiting_at_light
from feedback_pipeline.triggers import TriggerPolicy

CONFIGS = Path(__file__).resolve().parents[1] / 'feedback_pipeline'


def drive(speed, seconds, waiting=lambda: False, detector=None):
    detector = detector or StuckDetector()
    hits = [i * .05 for i in range(int(seconds * 20) + 1) if detector.observe(i * .05, (speed * i * .05, 0.), waiting)]
    return hits


def test_standing_and_creeping_are_stuck_but_slow_driving_is_not():
    assert drive(0., 12.) == [10.] and drive(.15, 12.) == [10.]
    assert drive(.25, 60.) == []


def test_moving_away_and_back_is_not_stuck():
    detector = StuckDetector()
    assert not any(detector.observe(i * .05, (5. if 80 < i < 120 else 0., 0.), lambda: False) for i in range(201))


def test_a_red_light_restarts_the_period():
    red = [True, False]
    assert drive(0., 25., waiting=lambda: red.pop(0)) == [pytest.approx(20.05)]


def vehicle(number, x, y=0., yaw=0., light=None):
    place = NS(location=NS(x=x, y=y), rotation=NS(yaw=yaw))
    return NS(id=number, get_transform=lambda: place, is_at_traffic_light=lambda: light is not None,
              get_traffic_light_state=lambda: 'carla.libcarla.TrafficLightState.' + (light or 'Green'))


@pytest.mark.parametrize('others,expected', [
    ([], False), ([vehicle(2, 20., light='Red')], True), ([vehicle(2, 20., light='Green')], False),
    ([vehicle(2, -20., light='Red')], False), ([vehicle(2, 20., y=8., light='Red')], False),
    ([vehicle(2, 20., yaw=180., light='Red')], False), ([vehicle(2, 60., light='Red')], False)])
def test_queue_ahead_at_a_red_light(others, expected):
    ego = vehicle(1, 0.)
    assert waiting_at_light(ego, [ego] + others) is expected


def test_own_red_light():
    assert waiting_at_light(vehicle(1, 0., light='Red'), []) and not waiting_at_light(vehicle(1, 0., light='Green'), [])


def test_adapter_reports_once_and_stays_off_by_default(tmp_path):
    ego = NS(get_location=lambda: NS(x=1., y=2., z=0.), is_at_traffic_light=lambda: False, id=1,
             get_transform=vehicle(1, 1.).get_transform)
    events = []
    for name, policy in (('on', TriggerPolicy('once', 2.)), ('off', None)):
        adapter = CarlaTriggerAdapter(str(tmp_path / name), stuck_policy=policy)
        adapter.on_trigger = events.append
        adapter.reset({})
        for i in range(600):
            adapter.observe_motion(ego, lambda: [ego], i, i * .05)
    assert [(e['type'], e['frame']) for e in events] == [('stuck', 200)]


def test_config():
    policies = load_trigger_config(CONFIGS / 'trigger_config_event_once.json')
    assert policies['stuck'].mode == 'once' and policies['stuck_limits'] == {'seconds': 10., 'max_distance_m': 2.}
    assert 'stuck' not in load_trigger_config(CONFIGS / 'trigger_config.json')


@pytest.mark.parametrize('change', [{'seconds': 0}, {'extra': 1}, {'max_distance_m': 'far'}])
def test_bad_stuck_config_is_refused(tmp_path, change):
    config = json.loads((CONFIGS / 'trigger_config_event_once.json').read_text())
    config['stuck'].update(change)
    path = tmp_path / 'config.json'
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError):
        load_trigger_config(path)


def test_pdm_must_get_moving():
    target = [{'kind': 'diagnostic_pdm_start', 'frame': 5}] + [{'kind': k, 'frame': f} for k, f in (
        ('diagnostic_pdm_control', 5), ('diagnostic_pdm_control', 6), ('pdm_extension_control', 7))]

    def frames(x):
        return [{'frame': f, 'ego_id': 1, 'actors': [{'id': 1, 'transform': {'location': [p, 0., 0.]}}]}
                for f, p in ((5, 0.), (6, 1.), (7, x))]
    assert assess_unstuck(target, frames(8.))['reasons'] == []
    assert assess_unstuck(target, frames(1.5))['reasons'] == ['PDM did not get moving either']

from types import SimpleNamespace
from feedback_pipeline.street_light_observation import observe_street_lights, compare_street_lights


def test_observes_nearby_lights_and_reports_ambiguous_mappings():
    def light(ident, x, active):
        return SimpleNamespace(id=ident, location=SimpleNamespace(x=x, y=0, z=0), is_on=active,
                               intensity=2., color=SimpleNamespace(r=1, g=2, b=3), light_group='Street')
    entries = [light(1, 1, True), light(2, 200, False)]
    world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=4),
        get_lightmanager=lambda: SimpleNamespace(get_all_lights=lambda: entries))
    ego = SimpleNamespace(get_location=lambda: SimpleNamespace(x=0, y=0, z=0))
    observed = observe_street_lights(world, ego, radius_m=100)
    assert observed['start_frame'] == observed['end_frame'] == 4
    assert len(observed['lights']) == 1 and observed['lights'][0]['is_on']
    target = {'lights': [dict(observed['lights'][0], is_on=False)]}
    compared = compare_street_lights(observed, target)
    assert compared['matched_unique'] == 1 and len(compared['differences']) == 1
    target['lights'].append(dict(target['lights'][0], id=99))
    assert len(compare_street_lights(observed, target)['ambiguous']) == 1

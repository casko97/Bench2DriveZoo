import copy

import pytest
from feedback_pipeline.controlled_root_journal_buffer import make_root_journal_candidate
from feedback_pipeline.controlled_root_reconstruction_bundle import TREE_SPEC, make_bundle, validate_bundle
from feedback_pipeline.controlled_reactive_boundary import digest
from feedback_pipeline.controlled_root_policy_route import make_policy_route
from feedback_pipeline.controlled_control_observation import observe_control


def payload():
    frame1 = {'events': [], 'speed_updates': [], 'control': {'brake': 1.0}}
    frame2 = {'events': [], 'speed_updates': [{'label': 'traffic', 'speed': 10.}], 'control': {'brake': 1.0}}
    journal = {'schema': 'controlled-tm-lifecycle-speed-prefix-v1', 'actors': [{'id': n} for n in ('expert', 'traffic', 'traffic_new')],
               'initial': ['expert', 'traffic'], 'tm_config': {'traffic': {}, 'traffic_new': {}}, 'frames': [frame1, frame2]}
    one = {'tick': 1, 'root_status': 'RUNNING', 'background': None}
    two = {'tick': 2, 'root_status': 'RUNNING', 'background': {'status': 'RUNNING', 'lane_actor_counts': {'lane': 1},
           'requests': [{'label': 'traffic', 'desired_speed': 10., 'road_percentage': 50.}]}}
    state = {'sample': {'provider': {}, 'boundary': {}, 'vehicle_lights': {}}, 'root_snapshots': {key: {} for key in
        ('triggerer', 'distance', 'timeout', 'parallel', 'sequence', 'criterion', 'root')}}
    bootstrap = {'schema': 'controlled-root-bootstrap-v1', 'map': 'Town02', 'tm_seed': 0, 'weather': {},
        'fixed_props': [], 'identity': {}, 'actor_attributes': {n: {} for n in ('expert', 'traffic', 'traffic_new')},
        'route': [{'x': float(i), 'y': 0., 'z': 0., 'pitch': 0., 'yaw': 0., 'roll': 0.} for i in range(13)],
        'registry': [{'name': n, 'route_index': i} for i, n in enumerate(('a', 'b', 'c'))]}
    partial = copy.deepcopy(journal)
    partial['frames'] = [frame1]
    candidate = make_root_journal_candidate(episode_id=1, frame=10, elapsed_seconds=.5, journal=partial,
        root_observations=[one], boundary_state=state, bootstrap=bootstrap)
    final = {key: {} for key in ('start_evidence', 'triggerer', 'distance', 'timeout', 'parallel',
                                  'sequence', 'criterion', 'root', 'provider_cache', 'background')}
    final.update(source_episode=1, source_actor_ids={'expert': 7, 'traffic_new': 8})
    return {'candidate': candidate, 'full_journal': journal, 'prefix_samples': [state['sample'], {}],
            'root_observations': [one, two], 'continuation': [{}], 'final_state': final,
            'tree_spec': copy.deepcopy(TREE_SPEC), 'trigger_frame': 11}


def test_bundle_round_trip_is_independent_and_rejects_modified_payload():
    source = payload()
    bundle = make_bundle(source)
    source['full_journal']['frames'].clear()
    assert len(validate_bundle(bundle)['payload']['full_journal']['frames']) == 2
    bundle['payload']['trigger_frame'] = 999
    with pytest.raises(ValueError, match='modified'):
        validate_bundle(bundle)


@pytest.mark.parametrize('kind', ['suffix', 'boundary', 'tree', 'trigger', 'observation'])
def test_bundle_rejects_inconsistent_evidence_even_with_recomputed_digest(kind):
    bundle = make_bundle(payload())
    item = bundle['payload']
    if kind == 'suffix':
        item['full_journal']['frames'].pop()
    elif kind == 'boundary':
        item['prefix_samples'][0] = {}
    elif kind == 'tree':
        item['tree_spec']['distance_m'] = 9.
    elif kind == 'trigger':
        item['trigger_frame'] = 99
    else:
        item['root_observations'][1]['root_status'] = 'SUCCESS'
    bundle['payload_sha256'] = digest(item)
    with pytest.raises(ValueError):
        validate_bundle(bundle)


def test_bundle_preserves_optional_synthetic_policy_route():
    data = payload()
    points = [{'gps': {'lat': float(i), 'lon': 0., 'z': 0.}, 'road_option': 4,
               'location': {'x': float(i), 'y': 0., 'z': 0.},
               'rotation': {'pitch': 0., 'yaw': 0., 'roll': 0.}} for i in range(20)]
    data['policy_route'] = make_policy_route(points)
    bundle = make_bundle(data)
    assert len(validate_bundle(bundle)['payload']['policy_route']['points']) == 20
    bundle['payload']['policy_route']['points'][0]['road_option'] = 999
    bundle['payload_sha256'] = digest(bundle['payload'])
    with pytest.raises(ValueError, match='route point'):
        validate_bundle(bundle)


def test_bundle_validates_source_continuation_control_coverage():
    data = payload()
    observed = {'throttle': .4, 'steer': 0., 'brake': 0., 'hand_brake': False, 'reverse': False,
                'manual_gear_shift': False, 'gear': 0}
    data['source_continuation_controls'] = [observe_control(11, 12, {'throttle': .4}, observed)]
    bundle = make_bundle(data)
    assert bundle['payload']['source_continuation_controls'][0]['matches'] is True
    bundle['payload']['source_continuation_controls'][0]['command_frame'] = 10
    bundle['payload_sha256'] = digest(bundle['payload'])
    with pytest.raises(ValueError, match='coverage'):
        validate_bundle(bundle)
    observed['throttle'] = .2
    data['source_continuation_controls'] = [observe_control(11, 12, {'throttle': .4}, observed)]
    with pytest.raises(ValueError, match='control observation differs'):
        make_bundle(data)

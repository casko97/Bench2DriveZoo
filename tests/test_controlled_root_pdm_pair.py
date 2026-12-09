import copy

import pytest
from feedback_pipeline.controlled_control_observation import observe_control
from feedback_pipeline.controlled_root_pdm_pair import build_pair


def fixture():
    def nav(frame, phase):
        return {'frame': frame, 'phase': phase, 'elapsed_seconds': frame * .05, 'speed_mps': 0.,
                'snapshot_speed_mps': 0., 'GPS': {'frame': frame, 'values': [0., 0., 0.]},
                'IMU': {'frame': frame, 'values': [0.] * 7}}
    def images(frame):
        return {'frame': frame, 'elapsed_seconds': (frame % 100) * .05, 'phase': 'prefix',
                'images': {name: {'path': name + '.png', 'sha256': name} for name in ('front', 'overhead')}}
    def source_state(x):
        return {'boundary': {'vehicles': {'expert': {'location': [x, 0., 0.]}, 'traffic_new': {'location': [10., 0., 0.]}}}}
    candidate = {'frame': 101, 'journal': {'frames': [{}, {}]}}
    source_nav = [nav(100 + i, 'prefix') for i in range(3)] + [nav(103 + i, 'continuation') for i in range(2)]
    payload = {'candidate': candidate, 'camera_plan': {'first_capture_tick': 1},
        'navigation_plan': {'first_capture_tick': 1, 'config': {}}, 'policy_route': {'scope': 'synthetic'},
        'full_journal': {'frames': [{}, {}, {'control': {'brake': 1.}}]},
        'prefix_samples': [source_state(0), source_state(1), source_state(2)],
        'continuation': [{'physics': {'states': {'expert': {'location': [3., 0., 0.]}, 'traffic': {'location': [10., 0., 0.]}}}}],
        'source_navigation': {'frames': source_nav}, 'trigger_frame': 102}
    bundle = {'payload_sha256': 'abc', 'payload': payload}
    source = {'failure': None, 'controlled_bundle_sha256': 'abc', 'selected_boundary_exact': True,
              'live_root_continuation_exact': True, 'source_camera_frames': 5,
              'trigger_frame': 102, 'trigger_selected_frame': 101, 'trigger_selected_tick': 2}
    provenance = {'revision': 'test'}
    pdm = {'failure': None, 'bundle_sha256': 'abc', 'selected_boundary_exact': True,
           'selected_boundary_navigation_exact': True, 'prefix_exact': True, 'policy': 'PDM-Lite',
           'pdm_proposal_applied': True, 'pdm_provenance': provenance, 'control_observations': {'mismatched_ticks': 0},
           'camera_frames': 4, 'pdm_rollout_ticks': 2, 'selected_tick': 2, 'selected_target_frame': 501}
    requested = {'throttle': .5, 'steer': .1, 'brake': 0., 'hand_brake': False, 'reverse': False, 'manual_gear_shift': False}
    action = dict(requested, gear=0)
    observed = dict(action)
    ticks = []
    for i in range(2):
        target_frame = 501 + i
        physics = {'states': {'expert': {'location': [float(i + 2), 0., 0.]}, 'traffic': {'location': [10., 0., 0.]}}}
        ticks.append({'tick': i + 1, 'root_status': 'RUNNING',
            'decision': {'frame': target_frame, 'elapsed_seconds': target_frame * .05, 'imu': [0.] * 7,
                         'policy_control': action, 'requested_control': requested},
            'control_observation': observe_control(target_frame, target_frame + 1, requested, observed),
            'physics': physics, 'source_expert_location': [float(i + 2), 0., 0.], 'ego_position_difference_m': 0.})
    rollout = {'scope': 'controlled PDM-Lite rollout from the selected boundary; not a benchmark event',
               'source_boundary_frame': 101, 'target_boundary_frame': 501, 'source_trigger_after_ticks': 1,
               'pdm_provenance': provenance, 'ticks': ticks}
    nav_pdm = {'scope': 'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint', 'config': {},
               'frames': [nav(500, 'prefix'), nav(501, 'prefix'), nav(502, 'continuation'), nav(503, 'continuation')]}
    return bundle, source, pdm, rollout, nav_pdm, {'frames': [images(100+i) for i in range(5)]}, {'frames': [images(500+i) for i in range(4)]}


def test_pairs_states_controls_and_sensor_frames_without_training_label():
    result = build_pair(*fixture())
    assert result['eligible_for_training'] is False
    assert [row['relative_tick'] for row in result['history']] == [-1, 0]
    assert len(result['paired_ticks']) == 2
    assert result['paired_ticks'][0]['source']['requested_control'] == {'brake': 1.}
    assert result['paired_ticks'][1]['source']['requested_control'] is None
    assert set(result['paired_ticks'][0]['pdm']['state']) == {'expert', 'traffic_new'}


def test_pairs_recorded_source_continuation_control_when_available():
    bundle, source, pdm, rollout, nav_pdm, source_cam, pdm_cam = fixture()
    observed = {'throttle': .4, 'steer': 0., 'brake': 0., 'hand_brake': False, 'reverse': False,
                'manual_gear_shift': False, 'gear': 0}
    recorded = observe_control(102, 103, {'throttle': .4}, observed)
    bundle['payload']['source_continuation_controls'] = [recorded]
    result = build_pair(bundle, source, pdm, rollout, nav_pdm, source_cam, pdm_cam)
    assert result['paired_ticks'][1]['source']['requested_control'] == {'throttle': .4}
    assert result['paired_ticks'][1]['source']['control_observation'] == recorded
    assert result['paired_ticks'][0]['source']['control_observation'] is None


@pytest.mark.parametrize('bad', ['imu', 'control', 'source', 'camera', 'provenance'])
def test_pair_rejects_misaligned_or_inconsistent_evidence(bad):
    bundle, source, pdm, rollout, nav_pdm, source_cam, pdm_cam = copy.deepcopy(fixture())
    if bad == 'imu':
        rollout['ticks'][0]['decision']['imu'][0] = 9.
    elif bad == 'control':
        rollout['ticks'][0]['control_observation']['observed_frame'] += 1
    elif bad == 'source':
        rollout['ticks'][0]['source_expert_location'][0] = 99.
    elif bad == 'camera':
        pdm_cam['frames'][2]['frame'] += 1
    else:
        rollout['pdm_provenance'] = {'revision': 'wrong'}
    with pytest.raises(ValueError):
        build_pair(bundle, source, pdm, rollout, nav_pdm, source_cam, pdm_cam)

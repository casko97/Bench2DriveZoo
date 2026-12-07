import json
import pytest
from scripts.compare_controlled_navigation import compare, SCOPE


def write_run(root):
    root.mkdir()
    config, attrs = {'seed': 0}, {'GPS': {'seed': '0'}}
    report = {'failure': None, 'prefix_first_difference': None, 'suffix_summary': {'exact': True},
              'navigation_config': config, 'source_navigation_frames': 1, 'replay_navigation_frames': 1}
    (root / 'report.json').write_text(json.dumps(report))
    for side, frame, time in (('source', 10, 1.), ('replay', 20, 2.)):
        gps = {'frame': frame, 'timestamp': time, 'values': [1., 2., 3.], 'location': [0., 0., 0.], 'rotation': [0., 0., 0.]}
        imu = {'frame': frame, 'timestamp': time, 'values': [0.]*7, 'location': [0., 0., 0.], 'rotation': [0., 0., 0.]}
        row = {'frame': frame, 'phase': 'prefix', 'elapsed_seconds': time, 'GPS': gps, 'IMU': imu,
               'speed_mps': 4., 'snapshot_speed_mps': 4.}
        (root / (side + '_navigation.json')).write_text(json.dumps({'scope': SCOPE, 'config': config,
                                                                     'attributes': attrs, 'frames': [row]}))
        camera = root / (side + '_cameras')
        camera.mkdir()
        (camera / 'manifest.json').write_text(json.dumps({'frames': [{'frame': frame, 'phase': 'prefix',
                                                                      'elapsed_seconds': time}]}))


def test_navigation_audit_requires_camera_frame_correspondence(tmp_path):
    run = tmp_path / 'run'
    write_run(run)
    result = compare(run)
    assert result['within_prior_probe_tolerances'] is True
    assert result['max_absolute_source_replay_error']['GPS'] == [0., 0., 0.]
    assert result['max_absolute_source_replay_sensor_pose_error']['IMU']['location_component_m'] == 0.
    path = run / 'replay_navigation.json'
    value = json.loads(path.read_text())
    value['frames'][0]['GPS']['frame'] += 1
    path.write_text(json.dumps(value))
    with pytest.raises(ValueError, match='measurement'):
        compare(run)


def test_navigation_audit_reports_tolerance_and_snapshot_speed_difference(tmp_path):
    run = tmp_path / 'run'
    write_run(run)
    path = run / 'replay_navigation.json'
    value = json.loads(path.read_text())
    value['frames'][0]['GPS']['values'][0] += 1e-6
    value['frames'][0]['snapshot_speed_mps'] = 3.5
    path.write_text(json.dumps(value))
    result = compare(run)
    assert result['within_prior_probe_tolerances'] is False
    assert result['max_absolute_speed_minus_snapshot_projection_mps']['replay'] == .5

import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import pytest
from feedback_pipeline.vad_camera_marker import load_vad_cameras, NAMES
from scripts.compare_vad_camera_reconstruction import compare, metadata


def make_run(root):
    configs, digest = load_vad_cameras(Path(__file__).resolve().parents[1] / 'team_code/vad_b2d_agent.py')
    report = {'failure': None, 'vad_camera_configurations': configs, 'vad_camera_agent_sha256': digest,
              'source_camera_attributes': {'verified': True}, 'replay_camera_attributes': {'verified': True},
              'prefix_first_difference': None, 'suffix_summary': {'exact': True},
              'source_camera_frames': 1, 'replay_camera_frames': 1}
    root.mkdir()
    (root / 'report.json').write_text(json.dumps(report, sort_keys=True))
    for kind, tick, elapsed, pixel in (('source', 10, 1., 10), ('replay', 20, 3., 11)):
        directory = root / (kind + '_cameras')
        directory.mkdir()
        ok, png = cv2.imencode('.png', np.full((900, 1600, 3), pixel, np.uint8))
        assert ok
        raw = png.tobytes()
        images = {}
        for name in NAMES:
            path = name + '.png'
            (directory / path).write_bytes(raw)
            images[name] = {'path': path, 'sha256': hashlib.sha256(raw).hexdigest(),
                            'measurement_metadata': {'timestamp': elapsed, 'location': [1., 2., 3.],
                                                     'rotation': [0., 0., 0.]}}
        manifest = {'scope': 'controlled camera observations, not a sensor checkpoint',
                    'cameras': {name: configs[name]['pose'] for name in NAMES}, 'camera_configurations': configs,
                    'frames': [{'frame': tick, 'elapsed_seconds': elapsed, 'phase': 'prefix', 'images': images}]}
        (directory / 'manifest.json').write_text(json.dumps(manifest))


def test_full_rig_comparison_audits_images_and_state(tmp_path):
    run = tmp_path / 'run'
    make_run(run)
    result = compare(run, run / 'comparison.mp4')
    assert result['decoded_and_digest_verified_images'] == 12
    assert all(value['mean_absolute_rgb_error_0_255'] == 1 for value in result['cameras'].values())
    assert all(value['source_replay_max_location_component_error_m'] == 0 for value in result['cameras'].values())
    report = json.loads((run / 'report.json').read_text())
    report['suffix_summary']['exact'] = False
    (run / 'report.json').write_text(json.dumps(report))
    with pytest.raises(ValueError, match='state-matched'):
        compare(run, run / 'second.mp4')


def test_rejects_nonfinite_sensor_metadata():
    with pytest.raises(ValueError, match='non-finite'):
        metadata({'measurement_metadata': {'timestamp': float('nan'), 'location': [0, 0, 0], 'rotation': [0, 0, 0]}})

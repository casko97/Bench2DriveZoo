import hashlib
import json
import cv2
import numpy as np
import pytest
from scripts.compare_controlled_camera_frames import compare, read_image


def make_recording(root, frame, pixel):
    root.mkdir()
    rows = {}
    for name in ('front', 'overhead'):
        image = np.full((360, 640, 3), pixel, np.uint8)
        ok, png = cv2.imencode('.png', image)
        assert ok
        data = png.tobytes()
        filename = name + '.png'
        (root / filename).write_bytes(data)
        rows[name] = {'path': filename, 'sha256': hashlib.sha256(data).hexdigest()}
    manifest = {'scope': 'controlled camera observations, not a sensor checkpoint', 'width': 640, 'height': 360,
                'fov': 80, 'sensor_tick': 0.0, 'cameras': {'front': {}, 'overhead': {}},
                'frames': [{'frame': frame, 'elapsed_seconds': .05, 'phase': 'prefix', 'images': rows}]}
    (root / 'manifest.json').write_text(json.dumps(manifest))
    return rows


def test_camera_comparison_validates_digest_and_encodes_video(tmp_path):
    source, replay = tmp_path / 'source', tmp_path / 'replay'
    rows = make_recording(source, 10, 0)
    make_recording(replay, 20, 1)
    report = compare(source, replay, tmp_path / 'comparison.mp4')
    assert report['frames_per_camera'] == 1
    assert report['camera_mean_absolute_rgb_error_0_255']['front']['mean'] == 1.
    assert (tmp_path / 'comparison.mp4').is_file()
    rows['front']['measurement_metadata'] = {'timestamp': .05}
    assert read_image(source, rows['front']).shape == (360, 640, 3)
    rows['front']['sha256'] = 'bad'
    with pytest.raises(ValueError, match='digest'):
        read_image(source, rows['front'])
    rows['front']['path'] = '../outside'
    with pytest.raises(ValueError, match='escapes'):
        read_image(source, rows['front'])


def test_camera_comparison_rejects_out_of_range_markers_before_encoding(tmp_path):
    source, replay = tmp_path / 'source', tmp_path / 'replay'
    make_recording(source, 10, 0)
    make_recording(replay, 20, 1)
    video = tmp_path / 'comparison.mp4'
    with pytest.raises(ValueError, match='markers'):
        compare(source, replay, video, markers={1: 'BOUNDARY'})
    assert not video.exists()


def test_policy_comparison_allows_different_phases_after_takeover(tmp_path):
    source, replay = tmp_path / 'source', tmp_path / 'replay'
    make_recording(source, 10, 0)
    make_recording(replay, 20, 1)
    path = replay / 'manifest.json'
    manifest = json.loads(path.read_text())
    manifest['frames'][0]['phase'] = 'continuation'
    path.write_text(json.dumps(manifest))
    report = compare(source, replay, tmp_path / 'comparison.mp4', max_frames=1, replay_policy_start=0)
    assert report['frames_per_camera'] == 1

import numpy as np
import pytest

from feedback_pipeline import openloop_camera_export as exporter


def test_export_preserves_bgr_pixels_and_camera_order(tmp_path, monkeypatch):
    cv2 = pytest.importorskip('cv2')
    names = exporter.CAMERAS
    frame = {'id': 'frame', 'frame_number': 3,
             'artifacts': {name: {'digest': name} for name in names}}
    monkeypatch.setattr(exporter, 'read_window', lambda *_: {'frames': [frame]})
    pixel = np.array([[[1, 33, 210, 255]]], dtype=np.uint8)
    monkeypatch.setattr(exporter, 'read_image', lambda *_: pixel)
    output = tmp_path / 'export'
    manifest = exporter.export_camera_sample('unused', 'window', 0, output)
    assert not manifest['training_ready']
    assert manifest['camera_order'] == list(names)
    for name in names:
        actual = cv2.imread(str(output / (name + '.png')), cv2.IMREAD_COLOR)
        np.testing.assert_array_equal(actual, pixel[:, :, :3])
    with pytest.raises(FileExistsError):
        exporter.export_camera_sample('unused', 'window', 0, output)


def test_export_rejects_invalid_index_before_creating_output(tmp_path, monkeypatch):
    monkeypatch.setattr(exporter, 'read_window', lambda *_: {'frames': [{}]})
    with pytest.raises(ValueError, match='frame index'):
        exporter.export_camera_sample('unused', 'window', -1, tmp_path / 'export')
    assert not (tmp_path / 'export').exists()

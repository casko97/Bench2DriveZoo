import copy

import pytest
from feedback_pipeline.controlled_root_camera_timing import comparison_timing


def fixture():
    bundle = {'payload_sha256': 'abc', 'payload': {'candidate': {'frame': 101, 'journal': {'frames': [{}, {}]}},
        'camera_plan': {'first_capture_tick': 1}, 'full_journal': {'frames': [{}, {}, {}]},
        'continuation': [{}, {}], 'trigger_frame': 102}}
    source = {'failure': None, 'controlled_bundle_sha256': 'abc', 'selected_boundary_exact': True,
              'live_root_continuation_exact': True, 'source_camera_frames': 5,
              'trigger_frame': 102, 'trigger_selected_frame': 101, 'trigger_selected_tick': 2}
    replay = {'failure': None, 'bundle_sha256': 'abc', 'selected_boundary_exact': True, 'prefix_exact': True,
              'continuation_exact': True, 'camera_frames': 5, 'selected_tick': 2, 'selected_target_frame': 501}
    def manifest(first):
        return {'frames': [{'frame': first + i, 'elapsed_seconds': 4. + .05 * i} for i in range(5)]}
    return bundle, source, replay, manifest(100), manifest(500)


def test_finds_boundary_and_source_only_callback_from_reported_frames():
    result = comparison_timing(*fixture())
    assert result['selected_boundary']['frame_index'] == 1
    assert result['selected_boundary']['video_seconds'] == pytest.approx(.05)
    assert result['synthetic_source_callback']['frame_index'] == 2
    assert result['synthetic_source_callback']['source_frame'] == 102


@pytest.mark.parametrize('kind', ['bundle', 'failure', 'boundary', 'trigger', 'clock', 'frame_count'])
def test_rejects_mismatched_comparison_inputs(kind):
    bundle, source, replay, original, reconstructed = copy.deepcopy(fixture())
    if kind == 'bundle':
        replay['bundle_sha256'] = 'wrong'
    elif kind == 'failure':
        replay['continuation_exact'] = False
    elif kind == 'boundary':
        replay['selected_target_frame'] = 999
    elif kind == 'trigger':
        source['trigger_frame'] = 103
    elif kind == 'clock':
        original['frames'][2]['elapsed_seconds'] += .1
    else:
        reconstructed['frames'].pop()
    with pytest.raises(ValueError):
        comparison_timing(bundle, source, replay, original, reconstructed)

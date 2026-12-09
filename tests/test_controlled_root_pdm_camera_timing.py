import copy

import pytest
from feedback_pipeline.controlled_root_pdm_camera_timing import pdm_comparison_timing


def fixture():
    bundle = {'payload_sha256': 'abc', 'payload': {'candidate': {'frame': 101, 'journal': {'frames': [{}, {}]}},
        'camera_plan': {'first_capture_tick': 1}, 'trigger_frame': 102}}
    source = {'failure': None, 'controlled_bundle_sha256': 'abc', 'selected_boundary_exact': True,
              'live_root_continuation_exact': True, 'source_camera_frames': 5,
              'trigger_frame': 102, 'trigger_selected_frame': 101, 'trigger_selected_tick': 2}
    pdm = {'failure': None, 'bundle_sha256': 'abc', 'selected_boundary_exact': True,
           'selected_boundary_navigation_exact': True, 'prefix_exact': True, 'policy': 'PDM-Lite',
           'pdm_proposal_applied': True, 'control_observations': {'mismatched_ticks': 0},
           'camera_frames': 4, 'pdm_rollout_ticks': 2, 'selected_tick': 2, 'selected_target_frame': 501}
    def manifest(first, n):
        return {'frames': [{'frame': first + i, 'elapsed_seconds': 4. + .05 * i} for i in range(n)]}
    return bundle, source, pdm, manifest(100, 5), manifest(500, 4)


def test_pdm_video_positions_follow_the_selected_boundary():
    result = pdm_comparison_timing(*fixture())
    assert result['selected_boundary']['frame_index'] == 1
    assert result['pdm_first_applied_frame_index'] == 2
    assert result['synthetic_source_callback']['frame_index'] == 2
    assert result['frames_per_camera'] == 4


@pytest.mark.parametrize('bad', ['bundle', 'control', 'anchor', 'callback', 'clock', 'length'])
def test_pdm_video_rejects_mismatched_inputs(bad):
    bundle, source, pdm, original, reconstructed = copy.deepcopy(fixture())
    if bad == 'bundle':
        pdm['bundle_sha256'] = 'wrong'
    elif bad == 'control':
        pdm['control_observations']['mismatched_ticks'] = 1
    elif bad == 'anchor':
        pdm['selected_target_frame'] = 999
    elif bad == 'callback':
        source['trigger_frame'] = 999
    elif bad == 'clock':
        original['frames'][2]['elapsed_seconds'] += .1
    else:
        reconstructed['frames'].pop()
    with pytest.raises(ValueError):
        pdm_comparison_timing(bundle, source, pdm, original, reconstructed)


def test_pdm_video_rejects_camera_configuration_mismatch():
    bundle, source, pdm, original, reconstructed = fixture()
    bundle['payload']['camera_plan']['configs'] = {'front': {'width': 640}}
    original['camera_configurations'] = {'front': {'width': 640}}
    reconstructed['camera_configurations'] = {'front': {'width': 320}}
    with pytest.raises(ValueError, match='configurations'):
        pdm_comparison_timing(bundle, source, pdm, original, reconstructed)

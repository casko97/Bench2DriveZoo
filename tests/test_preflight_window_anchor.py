import json
import hashlib
from types import SimpleNamespace

import pytest

from feedback_pipeline.preflight_window_anchor import select_preflight_window_anchor


def sample():
    frames = [SimpleNamespace(number=i, time=i / 10) for i in range(61)]
    preflight = {'status': 'sampled', 'frame': 20, 'simulation_time_seconds': 2.,
                 'trigger_time_seconds': 3., 'actual_before_seconds': 1., 'checkpoint_capture_allowed': False}
    report = json.dumps({'schema': 'feedback-rolling-checkpoint-preflight-v1', 'candidate_frame': 20,
                         'candidate_time_seconds': 2., 'checkpoint_capture_allowed': False}).encode()
    preflight['sha256'] = hashlib.sha256(report).hexdigest()
    return preflight, report, frames


def test_selects_candidate_and_reports_observation_coverage():
    preflight, report, frames = sample()
    result = select_preflight_window_anchor(preflight, report, frames, 30, 3., None)
    assert result['status'] == 'pending' and result['frame'] == 20
    assert result['history_seconds'] == 2. and result['continuation_seconds'] == 4.
    assert not result['checkpoint_capture_allowed'] and not result['replay_verified']


@pytest.mark.parametrize('which', ['frame', 'timing', 'report', 'missing', 'future'])
def test_rejects_unlinked_or_unavailable_preflight_candidates(which):
    preflight, report, frames = sample()
    if which == 'frame':
        preflight['frame'] = 21
    elif which == 'timing':
        preflight['trigger_time_seconds'] = 9.
    elif which == 'report':
        report = b'{}'
        preflight['sha256'] = hashlib.sha256(report).hexdigest()
    elif which == 'missing':
        frames = [frame for frame in frames if frame.number != 20]
    else:
        preflight.update(frame=40, simulation_time_seconds=4., actual_before_seconds=0.)
    result = select_preflight_window_anchor(preflight, report, frames, 30, 3., None)
    assert result['status'] == 'failed' and 'frame' not in result


def test_insufficient_coverage_and_incomplete_window_are_explicit():
    preflight, report, frames = sample()
    result = select_preflight_window_anchor(preflight, report, frames[15:41], 30, 3., 'missing frames')
    assert result['status'] == 'failed' and result['frame'] == 20
    assert 'incomplete' in result['reason'] and 'pre-candidate' in result['reason']
    assert 'post-candidate' in result['reason']

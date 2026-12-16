import pytest

from feedback_pipeline.stall_guard import STALLED
from scripts.run_event_replay_pair import simulate


def run(tmp_path, statuses, matches, attempts=3):
    output, statuses, matches = tmp_path / 'pair', iter(statuses), iter(matches)

    def once():
        output.mkdir()
        return next(statuses)
    status, aside = simulate(once, lambda: next(matches), output, attempts)
    assert output.is_dir() and all((tmp_path / 'pair_attempt{}'.format(i + 1)).is_dir() for i in range(len(aside)))
    return status, [a['reason'] for a in aside]


@pytest.mark.parametrize('statuses,matches,attempts,expected', [
    ([0], [True], 3, (0, [])),
    ([0, 0], [False, True], 3, (0, ['start mismatch'])),
    ([0, 0, 0], [False, False], 3, (0, ['start mismatch'] * 2)),
    ([0], [], 1, (0, [])),
    ([0], [None], 3, (0, [])),
    ([1], [], 3, (1, [])),
    ([STALLED, 0], [True], 3, (0, ['stalled'])),
    ([STALLED, STALLED], [], 3, (STALLED, ['stalled'])),
])
def test_attempts(tmp_path, statuses, matches, attempts, expected):
    assert run(tmp_path, statuses, matches, attempts) == expected

from scripts.export_partial_reconstruction_pair import terminal_without_decision


def test_only_next_observed_terminal_frame_may_omit_decision():
    decisions = {159: {'target_frame': 459}}
    assert terminal_without_decision(160, 100, {'source_replay_frame': 160, 'target_frame': 460}, decisions)
    assert not terminal_without_decision(158, 100, {'source_replay_frame': 160, 'target_frame': 460}, decisions)
    assert not terminal_without_decision(160, 100, {'source_replay_frame': 160, 'target_frame': 461}, decisions)
    assert not terminal_without_decision(160, 100, {'source_replay_frame': 160, 'target_frame': 460}, {})

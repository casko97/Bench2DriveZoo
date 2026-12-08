import json
import sys

import pytest


def test_invalid_bundle_is_rejected_before_connecting_or_creating_output(tmp_path, monkeypatch):
    pytest.importorskip('carla')
    pytest.importorskip('checkpoint_tm_lifecycle_experiment')
    pytest.importorskip('leaderboard.scenarios.route_scenario')
    from scripts import reconstruct_controlled_root_bundle as probe
    bundle = tmp_path / 'bundle.json'
    bundle.write_text(json.dumps({'schema': 'wrong'}))
    output = tmp_path / 'output'
    monkeypatch.setattr(sys, 'argv', ['probe', '--bundle', str(bundle), '--port', '38000', '--tm-port', '8800',
                                     '--output-dir', str(output), '--confirm-dedicated-server'])
    def no_connection(*args):
        raise AssertionError('invalid bundle must not connect to CARLA')
    monkeypatch.setattr(probe.carla, 'Client', no_connection)
    with pytest.raises(ValueError, match='bundle'):
        probe.main()
    assert not output.exists()

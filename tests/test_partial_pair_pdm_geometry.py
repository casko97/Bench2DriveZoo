import hashlib
import json
import sys

import pytest
from scripts.audit_partial_pair_pdm_geometry import main


def encoded(value):
    return json.dumps(value).encode()


def test_geometry_reports_overlap_and_rejects_route_mismatch(tmp_path, monkeypatch):
    route = [{'location': {'x': 0, 'y': 0, 'z': 0}}, {'location': {'x': 100, 'y': 0, 'z': 0}}]
    route_raw = encoded(route)
    actor = lambda ident, x: {'id': ident, 'type': 'vehicle.test', 'location': [x, 0, 0],
        'rotation': [0, 0, 0], 'velocity': [1, 0, 0],
        'bounding_box': {'location': [0, 0, 0], 'extent': [1, 1, 1], 'rotation': [0, 0, 0]}}
    decisions = [{'source_frame': 20+i, 'target_frame': i//2,
                  'control': {'steer': 0, 'throttle': .5, 'brake': 0}} for i in range(61)]
    probe = {'status': 'completed', 'training_ready': False,
             'pdm_provenance': {'route_sha256': hashlib.sha256(route_raw).hexdigest()},
             'camera_capture': {'source_replay_frame': 20}, 'ego_spawn': {'target_actor_id': 1},
             'pdm_decisions': decisions}
    probe_raw = encoded(probe)
    pair = {'schema': 'feedback-partial-reconstruction-pair-merged-v1', 'training_ready': False,
            'probe_sha256': hashlib.sha256(probe_raw).hexdigest(), 'candidate_source_frame': 100,
            'samples': [{'original_source_frame': 100+i*2, 'relative_time_seconds': i/10, 'target_frame': i,
                         'reconstructed': {'policy': 'pdm', 'pdm_decision': decisions[i*2],
                                           'ego_state': {'location': [i, 0, 0]},
                                           'actor_states': [actor(1, i), actor(2, i+1)]}} for i in range(31)]}
    for name, data in [('route', route_raw), ('probe', probe_raw), ('pair', encoded(pair))]:
        (tmp_path / name).write_bytes(data)
    output = tmp_path / 'output'
    monkeypatch.setattr(sys, 'argv', ['audit', '--pair', str(tmp_path/'pair'), '--probe', str(tmp_path/'probe'),
                                    '--route', str(tmp_path/'route'), '--output', str(output)])
    main()
    report = json.loads(output.read_text())
    assert len(report['overlap_samples']) == 31
    assert report['route_progress_m'] == pytest.approx([0, 30])
    assert report['minimum_separating_axis_gap_m'] == 0
    probe['pdm_decisions'] = decisions[:60]
    probe_raw = encoded(probe)
    pair['probe_sha256'] = hashlib.sha256(probe_raw).hexdigest()
    pair['samples'][-1]['reconstructed']['pdm_decision'] = None
    pair['samples'][-1]['reconstructed']['terminal_without_decision'] = True
    (tmp_path/'probe').write_bytes(probe_raw)
    (tmp_path/'pair').write_bytes(encoded(pair))
    monkeypatch.setattr(sys, 'argv', ['audit', '--pair', str(tmp_path/'pair'), '--probe', str(tmp_path/'probe'),
                                    '--route', str(tmp_path/'route'), '--output', str(tmp_path/'terminal')])
    main()
    assert json.loads((tmp_path/'terminal').read_text())['sampled_states'] == 31
    pair['samples'][-1]['target_frame'] += 1
    (tmp_path/'pair').write_bytes(encoded(pair))
    with pytest.raises(ValueError, match='not frame-aligned'):
        main()
    (tmp_path/'route').write_text('[]')
    with pytest.raises(ValueError, match='incompatible'):
        main()

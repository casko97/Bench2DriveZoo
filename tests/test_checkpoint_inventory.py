import pytest

from feedback_pipeline.checkpoint_inventory import inventory_anchor
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore


def test_inventory_reports_evidence_and_radius_limited_changes(tmp_path):
    with FeedbackStore(tmp_path) as store:
        frames = [Frame('f0', run_id='run', frame_number=10, simulation_time_seconds=0,
                        ego_state={'id': 1}, actor_states=[{'id': 2, 'type': 'vehicle.audi.tt'}]),
                  Frame('f1', run_id='run', frame_number=11, simulation_time_seconds=.05,
                        ego_state={'id': 1}, actor_states=[{'id': 3, 'type': 'static.prop.mesh'}],
                        traffic_lights=[{'id': 5, 'state': 'Green'}])]
        store.save(TrainingRound('round', configuration={'sensors': [{'id': 'CAM_FRONT',
                   'type': 'sensor.camera.rgb'}], 'window': {'actor_radius_m': 60}}),
                   CollectionRun('run', round_id='round', simulator={'map': 'Town02'}), *frames,
                   Trigger('trigger', run_id='run', frame_id='f1', trigger_type='collision'),
                   Anchor('anchor', trigger_id='trigger', frame_id='f1'),
                   EventWindow('window', trigger_id='trigger', frame_ids=['f0', 'f1'], status='complete'))
        result = inventory_anchor(store, 'anchor')
        assert result['nearby_actor_types'] == {'static.prop.mesh': 1}
        assert result['nearby_traffic_light_count'] == 1
        assert result['recording_radius_m'] == 60
        assert result['window_actor_appearances'] == result['window_actor_disappearances'] == 1
        assert result['configured_sensors'][0]['id'] == 'CAM_FRONT'
        assert not result['simulator_checkpoint_present'] and not result['replay_verified']
        assert 'boundary crossings' in result['limitations'][0]


def test_inventory_rejects_a_non_anchor(tmp_path):
    with FeedbackStore(tmp_path) as store:
        store.save(TrainingRound('round'))
        with pytest.raises(ValueError, match='expected an anchor'):
            inventory_anchor(store, 'round')

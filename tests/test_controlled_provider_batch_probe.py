from types import SimpleNamespace
import pytest
from feedback_pipeline.controlled_provider_batch_probe import BatchClientProbe, correlate_batch_responses


def test_proxy_preserves_raw_response_and_other_client_attributes():
    responses = [SimpleNamespace(actor_id=0, error='collision'), SimpleNamespace(actor_id=7, error='')]
    class Client:
        tag = 'client'
        def apply_batch_sync(self, batch, do_tick):
            assert do_tick is False
            return responses
    command = SimpleNamespace(transform=None)
    probe = BatchClientProbe(Client(), lambda: 10)
    assert probe.tag == 'client'
    assert probe.apply_batch_sync([command, command]) is responses
    assert probe.calls[0]['responses'] == [{'actor_id': 0, 'error': 'collision'}, {'actor_id': 7, 'error': ''}]
    assert probe.calls[0]['frame_before'] == probe.calls[0]['frame_after'] == 10


def test_proxy_preserves_failure():
    class Client:
        def apply_batch_sync(self, batch, do_tick):
            raise RuntimeError('rpc failed')
    probe = BatchClientProbe(Client(), lambda: 3)
    with pytest.raises(RuntimeError, match='rpc failed'):
        probe.apply_batch_sync([])
    assert probe.calls[0]['error']['message'] == 'rpc failed'


def test_correlates_partial_success_and_missing_return_by_response_index():
    responses = [{'actor_id': 0, 'error': 'collision'}, {'actor_id': 7, 'error': ''},
                 {'actor_id': 8, 'error': ''}]
    result = correlate_batch_responses([{}, {}, {}], responses, [8, 7])
    assert [(row['command_index'], row['actor_id'], row['returned']) for row in result] == [
        (0, None, False), (1, 7, True), (2, 8, True)]
    assert correlate_batch_responses([{}, {}, {}], responses, [8])[1]['returned'] is False


@pytest.mark.parametrize('responses,returned', [
    ([{'actor_id': 7, 'error': ''}], []),
    ([{'actor_id': 7, 'error': ''}, {'actor_id': 7, 'error': ''}], []),
    ([{'actor_id': 0, 'error': ''}, {'actor_id': 8, 'error': ''}], []),
    ([{'actor_id': 7, 'error': ''}, {'actor_id': 8, 'error': ''}], [9]),
])
def test_rejects_ambiguous_or_inconsistent_responses(responses, returned):
    with pytest.raises(ValueError):
        correlate_batch_responses([{}, {}], responses, returned)

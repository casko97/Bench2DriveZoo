from types import SimpleNamespace
import pytest
from feedback_pipeline.provider_batch_fix import command_pairs, install, _shape


def test_pairs_partial_success_by_response_id_not_return_order():
    commands = [object(), object(), object()]
    responses = [SimpleNamespace(actor_id=0, error='collision'), SimpleNamespace(actor_id=20, error=''),
                 SimpleNamespace(actor_id=30, error='')]
    a, b = SimpleNamespace(id=30), SimpleNamespace(id=20)
    assert command_pairs(commands, responses, [a, None, b]) == [(a, commands[2]), (b, commands[1])]
    assert command_pairs(commands, responses, [a]) == [(a, commands[2])]


@pytest.mark.parametrize('bad', ['wrong_count', 'duplicate_response', 'unknown_actor', 'duplicate_actor', 'zero_id'])
def test_pairs_reject_inconsistent_responses(bad):
    commands = [object(), object()]
    responses = [SimpleNamespace(actor_id=10, error=''), SimpleNamespace(actor_id=20, error='')]
    actors = [SimpleNamespace(id=10)]
    if bad == 'wrong_count':
        responses.pop()
    elif bad == 'duplicate_response':
        responses[1].actor_id = 10
    elif bad == 'unknown_actor':
        actors = [SimpleNamespace(id=999)]
    elif bad == 'duplicate_actor':
        actors = [SimpleNamespace(id=10), SimpleNamespace(id=10)]
    else:
        responses[0].actor_id = 0
    with pytest.raises(ValueError):
        command_pairs(commands, responses, actors)


def test_install_rejects_unknown_provider_before_mutation():
    class Provider:
        @staticmethod
        def request_new_batch_actors():
            return []

        @staticmethod
        def handle_actor_batch():
            return []

    original = Provider.request_new_batch_actors
    with pytest.raises(ValueError, match='verified protocol'):
        install(Provider, None)
    assert Provider.request_new_batch_actors is original


def test_source_guard_rejects_unexpected_decorators():
    with pytest.raises(ValueError, match='decorator'):
        _shape('@unknown\ndef method():\n    pass\n')

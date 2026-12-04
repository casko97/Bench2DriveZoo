from types import SimpleNamespace
from feedback_pipeline.benchmark_provider_batch_fix_trace import ProviderBatchFixTrace


class Sink:
    def __init__(self):
        self.records = []

    def emit(self, kind, **fields):
        self.records.append({'kind': kind, **fields})


def test_trace_records_response_indices_and_completed_registration():
    sink = Sink()
    trace = ProviderBatchFixTrace(sink, lambda: {'frame': 10, 'elapsed_seconds': .5}, lambda: 23)
    commands = [SimpleNamespace(transform=None), SimpleNamespace(transform=None)]
    responses = [SimpleNamespace(actor_id=0, error='collision'), SimpleNamespace(actor_id=12, error='')]
    actor = SimpleNamespace(id=12, type_id='vehicle.test')
    token = trace.begin(commands, False)
    trace.end(token, commands, responses, [actor], [(actor, commands[1])], None)
    assert [row['kind'] for row in sink.records] == ['provider_batch_fix_begin', 'provider_batch_fix_end']
    end = sink.records[1]
    assert sink.records[0]['parent_call_id'] == end['parent_call_id'] == 23
    assert end['responses']['items'][1] == {'actor_id': 12, 'error': ''}
    assert end['completed_registrations']['items'] == [{'actor_id': 12, 'command_index': 1}]
    assert end['method_error'] is None


def test_trace_marks_bad_context_without_raising():
    sink = Sink()
    trace = ProviderBatchFixTrace(sink, lambda: {})
    token = trace.begin([], False)
    trace.end(token, [], None, None, [], {'type': 'RuntimeError', 'message': 'failed'})
    assert sum(row['kind'] == 'trace_error' for row in sink.records) == 2
    assert next(row for row in sink.records if row['kind'] == 'provider_batch_fix_end')['method_error']['message'] == 'failed'


def test_blueprint_snapshot_survives_later_mutation_and_is_bounded():
    sink = Sink()
    trace = ProviderBatchFixTrace(sink, lambda: {'frame': 1, 'elapsed_seconds': .05})
    class Attribute:
        def __init__(self, index):
            self.id, self.type, self.value, self.is_modifiable = str(index), 'String', 'before', True
        def as_str(self):
            return self.value
    class Blueprint(list):
        id = 'vehicle.test'
    blueprint = Blueprint(Attribute(i) for i in range(65))
    detail = trace.blueprint(blueprint, True, 8000)
    blueprint[0].value = 'after'
    assert detail['attributes']['items'][0]['value'] == 'before'
    assert detail['attributes']['count'] == 65 and detail['attributes']['truncated']
    assert detail['autopilot'] is True and detail['traffic_manager_port'] == 8000
    assert not sink.records


def test_blueprint_failure_is_reported_without_changing_spawn():
    sink = Sink()
    trace = ProviderBatchFixTrace(sink, lambda: {'frame': 1, 'elapsed_seconds': .05})
    assert trace.blueprint(None, False, 8000) is None
    assert sink.records[0]['operation'] == 'provider_batch_fix_blueprint'


def test_typed_blueprint_values():
    from feedback_pipeline.benchmark_provider_batch_fix_trace import _attribute
    attr = SimpleNamespace(id='a', type='Float', is_modifiable=True, as_float=lambda: 1.25)
    assert _attribute(attr) == {'id': 'a', 'type': 'Float', 'value': 1.25, 'is_modifiable': True}

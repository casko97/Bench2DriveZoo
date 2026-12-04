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

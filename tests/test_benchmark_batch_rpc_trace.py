from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_batch_rpc_trace import BatchRpcTrace


def environment():
    class Attr:
        id, type, is_modifiable = 'role_name', 'String', True
        def as_str(self): return 'hero'
    class Blueprint:
        id = 'vehicle.test'
        def __iter__(self): return iter([Attr()])
    class SpawnActor:
        def __init__(self, blueprint, transform):
            self.transform = transform
            self.chain = []
        def then(self, command):
            self.chain.append(command)
            result = SpawnActor.__new__(SpawnActor)
            result.transform, result.chain = self.transform, list(self.chain)
            return result
    class SetAutopilot:
        def __init__(self): self.actor_id, self.enabled, self.tm_port = 0, False, 8800
    class Client:
        def apply_batch_sync(self, commands, do_tick=False):
            return [SimpleNamespace(actor_id=7, error='') for _ in commands]
    point = SimpleNamespace(location=SimpleNamespace(x=1, y=2, z=3),
                            rotation=SimpleNamespace(pitch=4, yaw=5, roll=6))
    carla = SimpleNamespace(command=SimpleNamespace(SpawnActor=SpawnActor), Client=Client)
    return carla, Blueprint, SetAutopilot, point


def test_captures_chain_and_responses_without_changing_return():
    carla, Blueprint, SetAutopilot, point = environment()
    rows = []
    trace = BatchRpcTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                          lambda: {'frame': 3, 'elapsed_seconds': .15})
    trace.install(carla)
    try:
        source = carla.command.SpawnActor(Blueprint(), point)
        command = source.then(SetAutopilot())
        response = carla.Client().apply_batch_sync([command], True)
        assert response[0].actor_id == 7
        begin, end = [row for row in rows if row['kind'].startswith('batch_rpc_')]
        assert begin['do_tick'] is True
        assert begin['commands'][0]['blueprint']['id'] == 'vehicle.test'
        assert begin['commands'][0]['do_after'] == [{'type': 'SetAutopilot', 'actor_id': 0,
                                                      'enabled': False, 'tm_port': 8800}]
        assert end['responses'] == [{'actor_id': 7, 'error': ''}]
        assert trace._lookup(source)['do_after'] == trace._lookup(command)['do_after']
    finally:
        trace.uninstall()
    assert trace.installed is None and not trace.registered


def test_failed_capture_is_explicit_and_original_batch_still_runs():
    carla, Blueprint, SetAutopilot, point = environment()
    rows = []
    trace = BatchRpcTrace(SimpleNamespace(emit=lambda kind, **kw: rows.append({'kind': kind, **kw})),
                          lambda: {'frame': 3, 'elapsed_seconds': .15}, max_registered=1)
    trace.install(carla)
    try:
        command = carla.command.SpawnActor(Blueprint(), point).then(SetAutopilot())
        assert carla.Client().apply_batch_sync([command])[0].actor_id == 7
        assert any(row['kind'] == 'trace_error' and row['operation'] == 'batch_spawn_then' for row in rows)
        begin = next(row for row in rows if row['kind'] == 'batch_rpc_begin')
        assert begin['commands'][0]['unsupported'] is True
    finally:
        trace.uninstall()


def test_audit_reports_failed_response_and_unsupported_chain():
    from feedback_pipeline.benchmark_batch_rpc_audit import audit_batch_rpc
    records = [{'kind': 'batch_rpc_begin', 'call_id': 1, 'frame': 9, 'do_tick': False,
                'commands': [{'type': 'SpawnActor', 'do_after': [{'type': 'Mystery', 'unsupported': True}]}]},
               {'kind': 'batch_rpc_end', 'call_id': 1, 'frame': 9, 'error': None,
                'responses': [{'actor_id': 0, 'error': 'spawn failed'}]}]
    result = audit_batch_rpc(records)
    assert result['all_paired'] and result['command_types'] == {'SpawnActor': 1}
    assert result['recorded_batch_fields_complete'] is False
    assert result['batches'][0]['unsupported_command_indices'] == [0]
    assert result['batches'][0]['failed_response_indices'] == [0]

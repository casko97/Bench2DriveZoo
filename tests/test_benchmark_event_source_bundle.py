from types import SimpleNamespace
import copy
import pytest
from feedback_pipeline.benchmark_event_source_bundle import build_event_source_bundle, emit_collection_run_binding


def inputs():
    controls = {'steer': 0., 'throttle': .5, 'brake': 0., 'gear': 0,
                'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    records, world, frames = [], [], []
    for number in (10, 11, 12):
        records += [{'kind': 'observation', 'frame': number, 'policy_command': controls},
                    {'kind': 'submitted_control', 'frame': number, 'policy_command': controls,
                     'submitted_command': controls}]
        world.append({'frame': number, 'elapsed_seconds': number * .05})
        if number >= 11:
            frames.append(SimpleNamespace(id='f{}'.format(number), run_id='run', frame_number=number,
                simulation_time_seconds=number * .05,
                policy_context={'policy_command': controls, 'benchmark_submitted_command': controls}))
    anchor = SimpleNamespace(kind='anchor', id='anchor', trigger_id='trigger', frame_id='f11')
    trigger = SimpleNamespace(kind='trigger', id='trigger', run_id='run', frame_id='f12')
    window = SimpleNamespace(kind='event_window', id='window', trigger_id='trigger', status='complete',
                             frame_ids=['f11', 'f12'])
    return [records, world, {}, anchor, trigger, window, frames, {'candidate_frame': 11}, 'a' * 64]


def test_bundle_aligns_all_window_commands_and_preserves_full_prefix():
    args = inputs()
    bundle = build_event_source_bundle(*args)
    assert [row['frame'] for row in bundle['ticks']] == [10, 11, 12]
    assert bundle['candidate_frame'] == 11 and bundle['trigger_frame'] == 12
    assert bundle['replayable'] is False
    assert bundle['trace_run_link']['status'] == 'legacy_unbound'
    bad = copy.deepcopy(args)
    bad[6][0].policy_context['benchmark_submitted_command'] = dict(bad[6][0].policy_context['benchmark_submitted_command'], throttle=.9)
    with pytest.raises(ValueError, match='disagree'):
        build_event_source_bundle(*bad)


def test_bundle_rejects_missing_prefix_control_and_candidate_mismatch():
    args = inputs()
    args[0] = [row for row in args[0] if not (row['kind'] == 'submitted_control' and row['frame'] == 10)]
    with pytest.raises(ValueError, match='trace is incomplete'):
        build_event_source_bundle(*args)
    args = inputs()
    args[7]['candidate_frame'] = 10
    with pytest.raises(ValueError, match='candidate'):
        build_event_source_bundle(*args)


def test_bundle_audits_through_window_end_without_certifying_suffix():
    args = inputs()
    args[1].append({'frame': 13, 'elapsed_seconds': .65})
    bundle = build_event_source_bundle(*args)
    assert bundle['trace_control_audit']['valid']
    assert 'through window end only' in bundle['trace_control_audit']['scope']
    assert [row['frame'] for row in bundle['ticks']] == [10, 11, 12]
    args[0] = [row for row in args[0] if not (row['kind'] == 'submitted_control' and row['frame'] == 12)]
    with pytest.raises(ValueError, match='trace is incomplete'):
        build_event_source_bundle(*args)


def test_collection_run_binding_is_emitted_verified_and_rejects_mismatch():
    rows = []
    trace = SimpleNamespace(emit=lambda kind, **fields: rows.append({'kind': kind, **fields}))
    capture = SimpleNamespace(recorder=SimpleNamespace(run_data=SimpleNamespace(id='run', round_id='round')))
    emit_collection_run_binding(trace, capture, 4, 1)
    args = inputs()
    args[0].extend(rows)
    args[2].update(route_index=4, repetition=1, scenario='route', map='Town02', fixed_delta_seconds=.05)
    run = SimpleNamespace(kind='collection_run', id='run', round_id='round', route={'index': 4, 'repetition': 1},
                          scenario={'name': 'route'}, simulator={'map': 'Town02', 'fixed_delta_seconds': .05})
    assert build_event_source_bundle(*args, collection_run=run)['trace_run_link']['status'] == 'verified'
    with pytest.raises(ValueError, match='stored collection run'):
        build_event_source_bundle(*args, collection_run=SimpleNamespace(kind='collection_run', id='run', round_id='other', route={}))
    args[0][-1]['run_id'] = 'another-run'
    with pytest.raises(ValueError, match='binding'):
        build_event_source_bundle(*args)


def test_duplicate_collection_run_binding_is_rejected():
    args = inputs()
    binding = {'kind': 'feedback_collection_run', 'run_id': 'run', 'round_id': 'round',
               'route_index': 4, 'repetition': 1}
    args[0].extend([binding, dict(binding)])
    args[2].update(route_index=4, repetition=1)
    with pytest.raises(ValueError, match='multiple'):
        build_event_source_bundle(*args)


def test_closed_trace_retains_the_collection_run_binding(tmp_path):
    from feedback_pipeline.benchmark_trace import BenchmarkTrace
    from feedback_pipeline.benchmark_trace_compare import read_trace
    args = inputs()
    settings = {'route_index': 4, 'repetition': 1, 'scenario': 'route', 'map': 'Town02',
                'fixed_delta_seconds': .05}
    run = SimpleNamespace(kind='collection_run', id='run', round_id='round', route={'index': 4, 'repetition': 1},
                          scenario={'name': 'route'}, simulator={'map': 'Town02', 'fixed_delta_seconds': .05})
    trace = BenchmarkTrace(tmp_path / 'trace.jsonl')
    trace.emit('run_settings', **settings)
    emit_collection_run_binding(trace, SimpleNamespace(recorder=SimpleNamespace(run_data=run)), 4, 1)
    for row in args[0]:
        trace.emit(row['kind'], **{k: v for k, v in row.items() if k != 'kind'})
    for offset, row in enumerate(args[1]):
        trace.emit('frame', offset=offset, **row)
    trace.close()
    records, world, settings = read_trace(tmp_path / 'trace.jsonl')
    result = build_event_source_bundle(records, world, settings, *args[3:], collection_run=run)
    assert result['trace_run_link']['status'] == 'verified'

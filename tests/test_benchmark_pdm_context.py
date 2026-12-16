from hashlib import sha256
import sys
from types import SimpleNamespace

import feedback_pipeline.benchmark_pdm_context as context


def junction(name='junction'):
    cls = type('T_Junction', (), {'__module__': 'srunner.scenarios.t_junction'})
    item = cls()
    item.config = SimpleNamespace(name=name)
    item.other_actors = []
    return item


def route():
    config = SimpleNamespace(name='junction', type='T_Junction')
    return SimpleNamespace(scenario_configurations=[config], missing_scenario_configurations=[],
                           list_scenarios=[junction()])


def test_only_pinned_initialized_actor_free_junction_is_candidate(tmp_path, monkeypatch):
    source = tmp_path / 't_junction.py'
    source.write_text('source')
    monkeypatch.setattr(context, 'T_JUNCTION_SOURCE_SHA256', sha256(source.read_bytes()).hexdigest())
    monkeypatch.setitem(sys.modules, 'srunner.scenarios.t_junction', SimpleNamespace(__file__=str(source)))
    scenario = route()
    result = context.inspect_junction_context(scenario, source)
    assert result['empty_garage_context_candidate'] and not result['scenario_state_validated']
    scenario.list_scenarios[0].__class__.__module__ = 't_junction'
    monkeypatch.setitem(sys.modules, 't_junction', SimpleNamespace(__file__=str(source)))
    assert context.inspect_junction_context(scenario, source)['empty_garage_context_candidate']
    monkeypatch.setitem(sys.modules, 't_junction', SimpleNamespace(__file__=str(tmp_path / 'other.py')))
    assert not context.inspect_junction_context(scenario, source)['empty_garage_context_candidate']
    monkeypatch.setitem(sys.modules, 't_junction', SimpleNamespace(__file__=str(source)))
    scenario.list_scenarios[0].other_actors.append(SimpleNamespace(id=12))
    assert 'scenario_owned_actors_present' in context.inspect_junction_context(scenario, source)['unsupported_reasons']
    scenario.missing_scenario_configurations.append(scenario.scenario_configurations[0])
    assert 'scenario_initialization_pending' in context.inspect_junction_context(scenario, source)['unsupported_reasons']
    scenario.scenario_configurations.append(SimpleNamespace(name='obstacle', type='Accident'))
    assert 'unsupported_configured_scenarios' in context.inspect_junction_context(scenario, source)['unsupported_reasons']
    source.write_text('changed')
    assert 'unrecognized_t_junction_source' in context.inspect_junction_context(scenario, source)['unsupported_reasons']


def test_missing_or_unrecognized_scenario_is_never_candidate(tmp_path, monkeypatch):
    source = tmp_path / 'scenario.py'
    source.write_text('source')
    monkeypatch.setattr(context, 'T_JUNCTION_SOURCE_SHA256', sha256(source.read_bytes()).hexdigest())
    monkeypatch.setitem(sys.modules, 'srunner.scenarios.t_junction', SimpleNamespace(__file__=str(source)))
    scenario = route()
    scenario.list_scenarios.clear()
    assert not context.inspect_junction_context(scenario, source)['empty_garage_context_candidate']
    scenario.list_scenarios.append(SimpleNamespace(config=SimpleNamespace(name='junction'), other_actors=[]))
    assert not context.inspect_junction_context(scenario, source)['empty_garage_context_candidate']


def test_crossing_candidate_requires_pinned_sources_live_walker_and_no_pending_scenarios(tmp_path, monkeypatch):
    source = tmp_path / 'object_crash_vehicle.py'
    garage = tmp_path / 'garage.py'
    autopilot = tmp_path / 'autopilot.py'
    source.write_text('crossing')
    garage.write_text('crossing')
    autopilot.write_text('autopilot')
    monkeypatch.setattr(context, 'CROSSING_SOURCE_SHA256', sha256(source.read_bytes()).hexdigest())
    monkeypatch.setattr(context, 'GARAGE_AUTOPILOT_SHA256', sha256(autopilot.read_bytes()).hexdigest())
    monkeypatch.setitem(sys.modules, 'srunner.scenarios.object_crash_vehicle', SimpleNamespace(__file__=str(source)))
    cls = type('DynamicObjectCrossing', (), {'__module__': 'srunner.scenarios.object_crash_vehicle'})
    item = cls()
    item.config = SimpleNamespace(name='crossing')
    walker = SimpleNamespace(id=1, type_id='walker.pedestrian.0007', is_alive=True)
    item.other_actors = [walker, SimpleNamespace(id=2, type_id='static.prop.vendingmachine', is_alive=True)]
    config = SimpleNamespace(name='crossing', type='DynamicObjectCrossing')
    scenario = SimpleNamespace(scenario_configurations=[config], missing_scenario_configurations=[], list_scenarios=[item])
    inspect = lambda: context.inspect_crossing_context(scenario, source, garage, autopilot)
    assert inspect()['empty_garage_context_candidate']
    walker.is_alive = False
    assert 'unsupported_scenario_actors' in inspect()['unsupported_reasons']
    walker.is_alive = True
    scenario.missing_scenario_configurations.append(config)
    assert 'scenario_initialization_pending' in inspect()['unsupported_reasons']
    scenario.missing_scenario_configurations.clear()
    garage.write_text('changed')
    assert 'unrecognized_source' in inspect()['unsupported_reasons']


def test_crossing_context_audit_requires_bound_frame_walker_and_worker():
    obs = {'observed_frame': 20, 'scenario_state_validated': False, 'empty_garage_context_candidate': True,
           'unsupported_reasons': [], 'source_sha256': [context.CROSSING_SOURCE_SHA256,
               context.CROSSING_SOURCE_SHA256, context.GARAGE_AUTOPILOT_SHA256],
           'actors': [{'id': 7, 'type_id': 'walker.pedestrian.0007', 'is_alive': True}]}
    worker = {'autopilot_sha256': context.GARAGE_AUTOPILOT_SHA256, 'scenario_state': [], 'training_ready': False}
    result = context.audit_crossing_context_observation(obs, 20, 7, worker)
    assert result['empty_context_observation_consistent'] and result['training_ready'] is False
    result = context.audit_crossing_context_observation(obs, 21, 8, worker)
    assert 'source_frame_mismatch' in result['reasons'] and 'source_walker_missing' in result['reasons']


def test_event_context_audit_rejects_mixed_runs_and_missing_context():
    obs = {'observed_frame': 20, 'scenario_state_validated': False, 'empty_garage_context_candidate': True,
           'unsupported_reasons': [], 'source_sha256': [context.CROSSING_SOURCE_SHA256,
               context.CROSSING_SOURCE_SHA256, context.GARAGE_AUTOPILOT_SHA256],
           'actors': [{'id': 7, 'type_id': 'walker.pedestrian.0007', 'is_alive': True}]}
    bundle = {'candidate_frame': 20, 'trace_sha256': 'a' * 64,
              'preflight': {'candidate_frame': 20, 'diagnostic_pdm_context': obs}}
    rollout = {'training_ready': False, 'source_frame': 20, 'source_trace_sha256': 'a' * 64,
               'diagnostic_pdm_provenance': {'autopilot_sha256': context.GARAGE_AUTOPILOT_SHA256,
                                             'scenario_state': [], 'training_ready': False},
               'diagnostic_actor_mapping': {'7': 8},
               'diagnostic_pdm_decisions': [{'source_frame': 21, 'target_frame': 99,
                  'policy_diagnostic': {'walker_hazard': False, 'walker_forecast': {
                      'available_walkers': [{'id': 8, 'type': 'walker.pedestrian.0007'}],
                      'forecast_walker_ids': [8], 'forecast_lengths': [40]}}}]}
    result = context.audit_event_crossing_context(bundle, rollout, 7)
    assert result['observations_consistent'] and result['training_ready'] is False
    rollout['source_trace_sha256'] = 'b' * 64
    bundle['preflight'].pop('diagnostic_pdm_context')
    result = context.audit_event_crossing_context(bundle, rollout, 7)
    assert 'source_trace_mismatch' in result['reasons']
    assert 'source_context_missing' in result['reasons']
    assert not result['observations_consistent']

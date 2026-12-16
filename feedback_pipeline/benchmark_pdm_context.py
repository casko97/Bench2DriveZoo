"""Conservative PDM context inspection for one benchmark scenario family.

This detects a limited empty Garage-context candidate. It is not a scenario
snapshot, does not stop the ScenarioRunner worker, and must not accept an
anchor or authorize production takeover.
"""
import hashlib
from pathlib import Path
import sys

T_JUNCTION_SOURCE_SHA256 = 'd9148d86caacdfeca4be1c73507bff08cf55f1e7d7576de69451acc54c3fea6b'
CROSSING_SOURCE_SHA256 = 'c6168ffd0402bafc71375424aa755c3278f20c8544ef7fc50b315fec472e17f2'
GARAGE_AUTOPILOT_SHA256 = 'd0d472bc1dc5c01b48f6ce75e10f01c4f286948fa24088b90ba1384014437626'


def inspect_crossing_context(route_scenario, source_path, garage_source, garage_autopilot):
    """Classify one live crossing for an unaccepted empty-context experiment.

    The pinned Garage crossing does not add an active scenario; its autopilot
    forecasts walkers from world actors. This is not a restored scenario or
    proof that the worker observed a particular pedestrian.
    """
    digests = [hashlib.sha256(Path(p).read_bytes()).hexdigest()
               for p in (source_path, garage_source, garage_autopilot)]
    configs = list(route_scenario.scenario_configurations)
    pending = list(route_scenario.missing_scenario_configurations)
    scenarios = list(route_scenario.list_scenarios)
    reasons = []
    if digests != [CROSSING_SOURCE_SHA256, CROSSING_SOURCE_SHA256, GARAGE_AUTOPILOT_SHA256]:
        reasons.append('unrecognized_source')
    if len(configs) != 1 or configs[0].type != 'DynamicObjectCrossing':
        reasons.append('unsupported_configured_scenarios')
    if pending:
        reasons.append('scenario_initialization_pending')
    item = scenarios[0] if len(scenarios) == 1 else None
    module = sys.modules.get(type(item).__module__) if item is not None else None
    loaded_path = getattr(module, '__file__', None)
    if (item is None or type(item).__name__ != 'DynamicObjectCrossing' or
            type(item).__module__ not in ('object_crash_vehicle', 'srunner.scenarios.object_crash_vehicle') or
            not loaded_path or Path(loaded_path).resolve() != Path(source_path).resolve() or
            not configs or item.config.name != configs[0].name):
        reasons.append('unsupported_initialized_scenarios')
    actors = list(item.other_actors) if item is not None else []
    actor_view = [{'id': a.id, 'type_id': a.type_id, 'is_alive': a.is_alive} for a in actors if a is not None]
    if (len(actor_view) != len(actors) or not any(a['type_id'].startswith('walker.pedestrian.') for a in actor_view)
            or any(not a['is_alive'] or not (a['type_id'].startswith('walker.pedestrian.') or
                                             a['type_id'].startswith('static.prop.')) for a in actor_view)):
        reasons.append('unsupported_scenario_actors')
    return {'scope': 'unlocked exploratory crossing observation; not takeover authorization',
            'source_sha256': digests, 'actors': actor_view, 'unsupported_reasons': reasons,
            'empty_garage_context_candidate': not reasons, 'scenario_state_validated': False,
            'limitations': ['scenario worker is not locked', 'pedestrian observation is not verified',
                            'empty context is diagnostic only; not a restored scenario']}


def audit_crossing_context_observation(observation, source_frame, source_walker_id, worker_provenance):
    """Check bound observations; never authorize takeover or training."""
    if (not isinstance(observation, dict) or type(source_frame) is not int or
            type(source_walker_id) is not int or not isinstance(worker_provenance, dict)):
        raise ValueError('invalid crossing context audit input')
    reasons = []
    if observation.get('observed_frame') != source_frame:
        reasons.append('source_frame_mismatch')
    if (observation.get('scenario_state_validated') is not False or
            observation.get('empty_garage_context_candidate') is not True or
            observation.get('unsupported_reasons') != []):
        reasons.append('source_context_unsupported')
    if observation.get('source_sha256') != [CROSSING_SOURCE_SHA256, CROSSING_SOURCE_SHA256, GARAGE_AUTOPILOT_SHA256]:
        reasons.append('source_digest_mismatch')
    actors = observation.get('actors', [])
    if not isinstance(actors, list) or not any(isinstance(actor, dict) and actor.get('id') == source_walker_id and
            str(actor.get('type_id', '')).startswith('walker.pedestrian.') and actor.get('is_alive') is True for actor in actors):
        reasons.append('source_walker_missing')
    if (worker_provenance.get('autopilot_sha256') != GARAGE_AUTOPILOT_SHA256 or
            worker_provenance.get('scenario_state') != [] or worker_provenance.get('training_ready') is not False):
        reasons.append('worker_context_mismatch')
    return {'training_ready': False, 'source_frame': source_frame, 'source_walker_id': source_walker_id,
            'empty_context_observation_consistent': not reasons, 'reasons': reasons,
            'scope': 'frame-bound source observation and worker provenance; not scenario-state or safety validation'}


def audit_event_crossing_context(bundle, rollout, source_walker_id):
    """Bind source context and forecast observations to the same event trace.

    This diagnostic cannot establish scenario restoration or pair acceptance.
    Missing source context is a finding, including for older event bundles.
    """
    from feedback_pipeline.pdm_walker_forecast_audit import audit_walker_forecast

    if not isinstance(bundle, dict) or not isinstance(rollout, dict):
        raise ValueError('invalid event bundle or rollout')
    if type(source_walker_id) is not int or source_walker_id < 1:
        raise ValueError('invalid source walker')
    reasons = []
    frame = bundle.get('candidate_frame')
    trace = bundle.get('trace_sha256')
    if type(frame) is not int or rollout.get('source_frame') != frame:
        reasons.append('candidate_frame_mismatch')
    if (not isinstance(trace, str) or len(trace) != 64 or
            any(c not in '0123456789abcdef' for c in trace) or
            rollout.get('source_trace_sha256') != trace):
        reasons.append('source_trace_mismatch')
    preflight = bundle.get('preflight')
    observation = preflight.get('diagnostic_pdm_context') if isinstance(preflight, dict) else None
    context = None
    if not isinstance(preflight, dict) or preflight.get('candidate_frame') != frame:
        reasons.append('preflight_frame_mismatch')
    if not isinstance(observation, dict):
        reasons.append('source_context_missing')
    elif type(frame) is int:
        provenance = rollout.get('diagnostic_pdm_provenance')
        if not isinstance(provenance, dict):
            reasons.append('worker_provenance_missing')
        else:
            context = audit_crossing_context_observation(observation, frame, source_walker_id, provenance)
            reasons.extend(context['reasons'])
    forecast = audit_walker_forecast(rollout, source_walker_id)
    if type(frame) is not int or forecast['observations'][0]['source_frame'] != frame + 1:
        reasons.append('forecast_start_frame_mismatch')
    if forecast['walker_available_count'] != forecast['decisions']:
        reasons.append('walker_not_always_available')
    if forecast['walker_forecast_count'] != forecast['decisions']:
        reasons.append('walker_not_always_forecast')
    return {'training_ready': False, 'source_frame': frame, 'source_trace_sha256': trace,
            'source_walker_id': source_walker_id, 'source_context': context, 'walker_forecast': forecast,
            'observations_consistent': not reasons, 'reasons': reasons,
            'scope': 'same-trace diagnostic observations; not scenario restoration or safety validation'}


def inspect_junction_context(route_scenario, source_path):
    raw = Path(source_path).read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    configs = list(route_scenario.scenario_configurations)
    pending = list(route_scenario.missing_scenario_configurations)
    scenarios = list(route_scenario.list_scenarios)
    configs_view = [{'name': item.name, 'type': item.type} for item in configs]
    pending_view = [{'name': item.name, 'type': item.type} for item in pending]
    scenario_view = []
    for item in scenarios:
        cls = type(item)
        module = sys.modules.get(cls.__module__)
        loaded_path = getattr(module, '__file__', None)
        scenario_view.append({'name': item.config.name, 'class': cls.__name__, 'module': cls.__module__,
                              'source_matches_pinned_file': bool(loaded_path and
                                  Path(loaded_path).resolve() == Path(source_path).resolve()),
                              'actor_ids': [actor.id if actor is not None else None for actor in item.other_actors]})
    reasons = []
    if digest != T_JUNCTION_SOURCE_SHA256:
        reasons.append('unrecognized_t_junction_source')
    if len(configs_view) != 1 or configs_view[0]['type'] != 'T_Junction':
        reasons.append('unsupported_configured_scenarios')
    if pending_view:
        reasons.append('scenario_initialization_pending')
    if (len(scenario_view) != 1 or scenario_view[0]['class'] != 'T_Junction' or
            scenario_view[0]['module'] not in ('t_junction', 'srunner.scenarios.t_junction') or
            not scenario_view[0]['source_matches_pinned_file'] or
            not configs_view or scenario_view[0]['name'] != configs_view[0]['name']):
        reasons.append('unsupported_initialized_scenarios')
    if any(item['actor_ids'] for item in scenario_view):
        reasons.append('scenario_owned_actors_present')
    return {'scope': 'unlocked diagnostic observation, not scenario validation or takeover authorization',
            't_junction_source_sha256': digest, 'configured': configs_view, 'pending': pending_view,
            'initialized': scenario_view, 'empty_garage_context_candidate': not reasons,
            'unsupported_reasons': reasons, 'scenario_state_validated': False,
            'limitations': ['scenario worker is not locked', 'background actors and hidden scenario state remain live',
                            'other scenario types require explicit Garage context mapping',
                            'candidate classification alone cannot authorize PDM takeover']}

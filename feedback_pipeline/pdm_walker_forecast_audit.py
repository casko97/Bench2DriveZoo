"""Audit whether the mapped source pedestrian reached PDM's forecast."""


def audit_walker_forecast(report, source_walker_id):
    if (not isinstance(report, dict) or report.get('training_ready') is not False or
            type(source_walker_id) is not int or source_walker_id < 1):
        raise ValueError('invalid diagnostic report or source walker')
    mapping = report.get('diagnostic_actor_mapping', {})
    target_id = mapping.get(str(source_walker_id))
    decisions = report.get('diagnostic_pdm_decisions')
    if type(target_id) is not int or target_id < 1 or not isinstance(decisions, list) or not decisions:
        raise ValueError('mapped walker or PDM decisions are missing')
    observations = []
    for row in decisions:
        diagnostic = row.get('policy_diagnostic', {})
        forecast = diagnostic.get('walker_forecast', {})
        available = forecast.get('available_walkers')
        ids, lengths = forecast.get('forecast_walker_ids'), forecast.get('forecast_lengths')
        if (type(row.get('source_frame')) is not int or type(row.get('target_frame')) is not int or
                not isinstance(available, list) or not isinstance(ids, list) or not isinstance(lengths, list) or
                len(ids) != len(lengths) or any(type(i) is not int for i in ids) or
                len(set(ids)) != len(ids) or any(type(n) is not int or n < 0 for n in lengths) or
                any(not isinstance(item, dict) or type(item.get('id')) is not int or
                    not isinstance(item.get('type'), str) for item in available) or
                len({item['id'] for item in available}) != len(available) or
                any(ident not in {item['id'] for item in available} for ident in ids) or
                type(diagnostic.get('walker_hazard')) is not bool):
            raise ValueError('invalid walker forecast observation')
        observations.append({'source_frame': row['source_frame'], 'target_frame': row['target_frame'],
            'walker_available': any(item['id'] == target_id for item in available),
            'walker_forecast': target_id in ids,
            'forecast_length': lengths[ids.index(target_id)] if target_id in ids else None,
            'walker_hazard': diagnostic['walker_hazard'],
            'walker_affecting_id': diagnostic.get('walker_affecting_id')})
    if (len({item['source_frame'] for item in observations}) != len(observations) or
            any(b['source_frame'] != a['source_frame'] + 1 or b['target_frame'] != a['target_frame'] + 1
                for a, b in zip(observations, observations[1:]))):
        raise ValueError('PDM forecast frames are not consecutive')
    return {'training_ready': False, 'source_walker_id': source_walker_id, 'target_walker_id': target_id,
            'decisions': len(observations), 'walker_available_count': sum(x['walker_available'] for x in observations),
            'walker_forecast_count': sum(x['walker_forecast'] for x in observations),
            'walker_hazard_count': sum(x['walker_hazard'] for x in observations), 'observations': observations,
            'scope': 'observed PDM forecast inputs; not scenario-state or safety validation'}

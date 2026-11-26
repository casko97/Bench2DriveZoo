"""Select one unmodified benchmark route and summarize prior VAD evidence."""
import hashlib
import re
import xml.etree.ElementTree as ET


def select_route(source_bytes, route_id, records):
    if not isinstance(route_id, str) or not route_id or not isinstance(records, list):
        raise ValueError('route id and benchmark result records are required')
    root = ET.fromstring(source_bytes)
    if root.tag != 'routes':
        raise ValueError('expected benchmark routes XML')
    routes = [route for route in root.findall('route') if route.get('id') == route_id]
    if len(routes) != 1:
        raise ValueError('route id must identify exactly one route')
    route = routes[0]
    town = route.get('town')
    pattern = re.compile(r'^RouteScenario_{}_rep[0-9]+$'.format(re.escape(route_id)))
    matched = [record for record in records if pattern.fullmatch(str(record.get('route_id', '')))]
    if not matched:
        raise ValueError('no published VAD result matches this route')
    if any(record.get('town_name') != town for record in matched):
        raise ValueError('published result and route town do not agree')
    scenarios = {scenario.get('name') for scenario in route.findall('scenarios/scenario')}
    if scenarios and any(record.get('scenario_name') not in scenarios for record in matched):
        raise ValueError('published result and route scenario do not agree')
    output = ET.Element('routes', root.attrib)
    output.append(route)
    xml_bytes = ET.tostring(output, encoding='utf-8', xml_declaration=True)
    evidence = []
    for record in matched:
        infractions = record.get('infractions', {})
        evidence.append({'route_id': record['route_id'], 'scenario_name': record.get('scenario_name'),
            'status': record.get('status'), 'weather_id': record.get('weather_id'),
            'simulation_duration_seconds': record.get('meta', {}).get('duration_game'),
            'trigger_infractions': {key: infractions.get(key, []) for key in
                ('collisions_layout', 'collisions_vehicle', 'collisions_pedestrian', 'outside_route_lanes')}})
    return xml_bytes, {'route_id': route_id, 'town': town,
        'source_xml_sha256': hashlib.sha256(source_bytes).hexdigest(),
        'selected_xml_sha256': hashlib.sha256(xml_bytes).hexdigest(),
        'prior_results': evidence,
        'scope': 'historical VAD results are route-selection evidence, not a prediction of this run'}

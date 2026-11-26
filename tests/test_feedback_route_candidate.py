import xml.etree.ElementTree as ET
import json
import subprocess
import sys
from pathlib import Path
import pytest
from feedback_pipeline.route_candidate import select_route


def record(route='2', town='Town02'):
    return {'route_id': 'RouteScenario_{}_rep0'.format(route), 'town_name': town,
            'scenario_name': 'test', 'status': 'Completed', 'weather_id': '15',
            'meta': {'duration_game': 16.0},
            'infractions': {'collisions_vehicle': ['vehicle collision']}}


def test_selects_exact_route_and_preserves_its_weather_and_scenario():
    xml = b'<routes><route id="1" town="Town01"/><route id="2" town="Town02"><scenarios><scenario name="T"/></scenarios><weathers><weather fog_density="10"/></weathers></route></routes>'
    result = record()
    result['scenario_name'] = 'T'
    selected, report = select_route(xml, '2', [result])
    root = ET.fromstring(selected)
    assert len(root.findall('route')) == 1
    assert root.find('route/scenarios/scenario').get('name') == 'T'
    assert root.find('route/weathers/weather').get('fog_density') == '10'
    assert report['prior_results'][0]['trigger_infractions']['collisions_vehicle'] == ['vehicle collision']
    assert len(report['source_xml_sha256']) == len(report['selected_xml_sha256']) == 64


def test_rejects_ambiguous_routes_and_unmatched_evidence():
    xml = b'<routes><route id="2" town="Town02"/><route id="2" town="Town02"/></routes>'
    with pytest.raises(ValueError, match='exactly one'):
        select_route(xml, '2', [record()])
    xml = b'<routes><route id="2" town="Town02"/></routes>'
    with pytest.raises(ValueError, match='no published'):
        select_route(xml, '2', [record('3')])
    with pytest.raises(ValueError, match='town'):
        select_route(xml, '2', [record(town='Town01')])
    xml = b'<routes><route id="2" town="Town02"><scenarios><scenario name="T"/></scenarios></route></routes>'
    with pytest.raises(ValueError, match='scenario'):
        select_route(xml, '2', [record()])


def test_cli_saves_selection_and_provenance_without_overwriting(tmp_path):
    routes = tmp_path / 'source.xml'
    results = tmp_path / 'results.json'
    output, report = tmp_path / 'selected.xml', tmp_path / 'selection.json'
    routes.write_text('<routes><route id="2" town="Town02"/></routes>')
    results.write_text(json.dumps({'_checkpoint': {'records': [record()]}}))
    script = Path(__file__).resolve().parents[1] / 'scripts/prepare_feedback_route.py'
    command = [sys.executable, str(script), '--routes', str(routes), '--results', str(results),
               '--route-id', '2', '--output', str(output), '--report', str(report)]
    first = subprocess.run(command, text=True, capture_output=True, check=True)
    provenance = json.loads(report.read_text())
    assert json.loads(first.stdout) == provenance
    assert provenance['route_id'] == '2' and len(provenance['results_sha256']) == 64
    assert ET.parse(output).getroot().find('route').get('town') == 'Town02'
    original = output.read_bytes()
    second = subprocess.run(command, text=True, capture_output=True)
    assert second.returncode != 0 and output.read_bytes() == original

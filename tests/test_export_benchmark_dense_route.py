import json
from pathlib import Path
import subprocess
import sys


def test_export_requires_single_closed_route_trace(tmp_path):
    script = Path(__file__).resolve().parents[1] / 'scripts/export_benchmark_dense_route.py'
    trace, output = tmp_path / 'trace.jsonl', tmp_path / 'route.json'
    point = {'gps': {'lat': 1., 'lon': 2., 'z': 3.}, 'road_option': 4,
             'location': {'x': 4., 'y': 5., 'z': 6.},
             'rotation': {'pitch': 0., 'yaw': 90., 'roll': 0.}}
    rows = [{'kind': 'run_settings'}, {'kind': 'dense_route', 'route': [point]},
            {'kind': 'frame', 'frame': 10, 'offset': 0}, {'kind': 'trace_complete', 'dropped': 0}]
    for i, row in enumerate(rows):
        row['sequence'] = i
    trace.write_text(''.join(json.dumps(row) + '\n' for row in rows))
    args = [sys.executable, str(script), '--trace', str(trace), '--output', str(output)]
    result = subprocess.run(args, capture_output=True, text=True, check=True)
    assert json.loads(result.stdout)['points'] == 1
    assert json.loads(output.read_text()) == [point]
    assert subprocess.run(args, capture_output=True).returncode != 0
    trace.write_text(''.join(json.dumps(row) + '\n' for row in rows[:-1]))
    assert subprocess.run(args[:-1] + [str(tmp_path / 'other.json')], capture_output=True).returncode != 0

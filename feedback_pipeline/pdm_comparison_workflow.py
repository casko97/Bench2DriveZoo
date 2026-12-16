"""Run the supported diagnostic comparisons for one partial PDM probe."""
import hashlib
import json
from pathlib import Path
import subprocess

from .pdm_comparison_assessment import assess_comparisons


def run_pdm_comparisons(*, root, python, output, source_trace, replay_trace, benchmark_trace, probe):
    root, output = Path(root), Path(output)
    common = ['--probe', str(probe), '--replay-trace', str(replay_trace), '--benchmark-pdm-trace', str(benchmark_trace)]
    stages = [
        ('prefix', 'compare_pdm_prefix_background.py', ['--source-trace', str(source_trace), '--target-trace', str(benchmark_trace)]),
        ('pdm_controls', 'compare_partial_pdm_release.py', common),
        ('actor_motion', 'compare_partial_pdm_actor_motion.py', common),
        ('t_junction', 'compare_restored_t_junction.py', common),
        ('triggerer', 'compare_restored_triggerer.py', common),
        ('lane', 'compare_restored_lane_criterion.py', common),
        ('route_completion', 'compare_restored_route_completion.py', common + ['--criterion', 'route_completion', '--initialization-trace', str(replay_trace)]),
        ('in_route', 'compare_restored_route_completion.py', common + ['--criterion', 'in_route', '--initialization-trace', str(replay_trace)]),
    ]
    results, reports = {}, {}
    for name, script, options in stages:
        report = output / (name + '_comparison.json')
        code = subprocess.run([str(python), str(root / 'scripts' / script), *options, '--output', str(report)], check=False).returncode
        digest, detail = None, None
        if code == 0:
            try:
                raw = report.read_bytes()
                reports[name] = json.loads(raw)
                digest = hashlib.sha256(raw).hexdigest()
            except (OSError, ValueError) as exc:
                code, detail = 1, 'comparison report unavailable or invalid: {}'.format(exc)
        results[name] = {'status': 'complete' if code == 0 else 'failed', 'exit_code': code,
                         'report': str(report) if code == 0 else None,
                         'sha256': digest, 'detail': detail}
    return {'comparisons': results, 'observed_assessment': assess_comparisons(reports)}

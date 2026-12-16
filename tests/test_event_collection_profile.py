import os
from pathlib import Path
import shutil
import subprocess

from feedback_pipeline.carla_windows import config_from_environment


ROOT = Path(__file__).resolve().parents[1]


def test_profile_has_lidar_and_sufficient_pretrigger_history(monkeypatch):
    monkeypatch.setenv('FEEDBACK_WINDOW_CONFIG', str(ROOT / 'feedback_pipeline/window_config_event_pair.json'))
    config = config_from_environment()
    assert config['before_seconds'] >= 3.5
    assert config['after_seconds'] >= 2.0
    assert config['actor_radius_m'] >= 100.0
    assert 'LIDAR_TOP' in config['record']['sensors']
    assert len(config['record']['cameras']) >= 6


def test_collection_launcher_sets_defaults_and_preserves_overrides(tmp_path):
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    shutil.copy(ROOT / 'scripts/run_feedback_event_collection.sh', scripts)
    common = scripts / 'closed_loop_common.sh'
    common.write_text('#!/bin/bash\nprintf "%s\\n" "$FEEDBACK_LIDAR_CAPTURE" '
                      '"$FEEDBACK_ACTOR_MUTATION_TRACE" "$FEEDBACK_RANDOM_SEED" '
                      '"$FEEDBACK_AUTO_EXPORT_EVENT_SOURCES" "$FEEDBACK_SCENARIO_NODE_STATE" "$*"\n'
                      'readlink "${PYTHONPATH%%:*}/Bench2DriveZoo"\n')
    common.chmod(0o755)
    env = {k: v for k, v in os.environ.items() if not k.startswith('FEEDBACK_')}
    env['FEEDBACK_RANDOM_SEED'] = '17'
    result = subprocess.run(['bash', str(scripts / 'run_feedback_event_collection.sh'), '--routes', 'route.xml'],
                            env=env, text=True, capture_output=True, check=True)
    assert result.stdout.splitlines() == ['1', '1', '17', '1', '1', 'feedback --routes route.xml', str(tmp_path)]

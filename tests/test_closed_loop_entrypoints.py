"""Verify the two public entry points select shared behavior without conflating modes."""

from pathlib import Path
import os
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('value,collision,message', [
    ('bad', '0', 'FEEDBACK_STOP_AFTER_COMPLETE_WINDOW must be 0 or 1'),
    ('1', '1', 'Stopping after a complete window requires triggers'),
])
def test_stop_after_window_option_requires_safe_configuration(value, collision, message):
    result = subprocess.run([str(ROOT / 'scripts/run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, FEEDBACK_STOP_AFTER_COMPLETE_WINDOW=value,
                                     SUSTAINED_COLLISION_FRAMES=collision))
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('value,trace,message', [
    ('bad', '0', 'FEEDBACK_ACTOR_MUTATION_TRACE must be 0 or 1'),
    ('1', '0', 'Actor mutation observation requires determinism tracing'),
])
def test_actor_mutation_observation_requires_tracing(value, trace, message):
    result = subprocess.run([str(ROOT / 'scripts/run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, FEEDBACK_ACTOR_MUTATION_TRACE=value, FEEDBACK_DETERMINISM_TRACE=trace))
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('overrides,message', [
    ({'FEEDBACK_AUTO_EXPORT_EVENT_SOURCES': 'invalid'}, 'FEEDBACK_AUTO_EXPORT_EVENT_SOURCES must be 0 or 1'),
    ({'FEEDBACK_AUTO_EXPORT_EVENT_SOURCES': '1'}, 'Automatic event-source export requires tracing'),
    ({'FEEDBACK_AUTO_EXPORT_EVENT_SOURCES': '1', 'FEEDBACK_DETERMINISM_TRACE': '1',
      'FEEDBACK_CHECKPOINT_PREFLIGHT': '1', 'FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT': '1',
      'FEEDBACK_ALIGN_PREFLIGHT_ANCHOR': '1', 'FEEDBACK_CAPTURE_WINDOWS': '0'},
     'Automatic event-source export requires tracing'),
])
def test_auto_event_source_export_rejects_incomplete_configuration(overrides, message):
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, **overrides))
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('evaluator_status,export_status,expected_status,expected_calls', [
    (0, 0, 0, ['evaluator', 'export']),
    (23, 0, 23, ['evaluator']),
    (0, 7, 7, ['evaluator', 'export']),
])
def test_auto_export_runs_only_after_success_and_propagates_failure(
        tmp_path, evaluator_status, export_status, expected_status, expected_calls):
    bench, carla, venv = tmp_path / 'bench', tmp_path / 'carla', tmp_path / 'venv'
    checkpoint = bench / 'Bench2DriveZoo/ckpts/vad_b2d_base/vad_b2d_base.pth'
    agent = bench / 'leaderboard/team_code/vad_b2d_agent.py'
    for path in (checkpoint, agent, carla / 'CarlaUE4.sh'):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('fixture')
    (venv / 'bin').mkdir(parents=True)
    (venv / 'bin/activate').write_text('export PATH="{}:$PATH"\n'.format(venv / 'bin'))
    fake_python = venv / 'bin/python'
    fake_python.write_text('#!/bin/bash\n'
        'if [[ "$1" == */validate_feedback_event_source_routes.py ]]; then exit 0; fi\n'
        'if [[ "$1" == -u ]]; then echo evaluator >> "$FAKE_CALLS"; exit "$FAKE_EVALUATOR_STATUS"; fi\n'
        'echo export >> "$FAKE_CALLS"\n'
        '[[ "$1" == */export_benchmark_event_sources.py && "$*" == *--fail-on-rejection* ]] || exit 98\n'
        'exit "$FAKE_EXPORT_STATUS"\n')
    fake_python.chmod(0o755)
    heartbeat_sleep = venv / 'bin/sleep'
    heartbeat_sleep.write_text('#!/bin/bash\nexec /bin/sleep 0.05\n')
    heartbeat_sleep.chmod(0o755)
    route = tmp_path / 'route.xml'
    route.write_text('<routes/>')
    calls = tmp_path / 'calls'
    env = dict(os.environ, BENCH2DRIVE_ROOT=str(bench), CARLA_ROOT=str(carla), B2D_ZOO_VENV=str(venv),
               ROUTES=str(route), SPLIT='all', SAVE_PATH=str(tmp_path / 'run'),
               FEEDBACK_AUTO_EXPORT_EVENT_SOURCES='1', FEEDBACK_DETERMINISM_TRACE='1', FEEDBACK_TRIGGERS='1',
               FEEDBACK_CAPTURE_WINDOWS='1', FEEDBACK_CHECKPOINT_PREFLIGHT='1',
               FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT='1', FEEDBACK_ALIGN_PREFLIGHT_ANCHOR='1',
               FAKE_CALLS=str(calls), FAKE_EVALUATOR_STATUS=str(evaluator_status), FAKE_EXPORT_STATUS=str(export_status))
    result = subprocess.run([str(ROOT / 'scripts/run_feedback_closed_loop_vad_v004.sh')], env=env,
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
    assert result.returncode == expected_status, result.stdout + result.stderr
    assert calls.read_text().splitlines() == expected_calls
    # Not Bench2Drive's link, which may lead to another checkout.
    assert 'Agent: {}\n'.format((ROOT / 'team_code/vad_b2d_agent.py').resolve()) in result.stdout


@pytest.mark.parametrize('value,rolling,message', [
    ('invalid', '0', 'FEEDBACK_ALIGN_PREFLIGHT_ANCHOR must be 0 or 1'),
    ('1', '0', 'Preflight anchor alignment requires rolling preflight'),
])
def test_preflight_anchor_option_requires_rolling_preflight(value, rolling, message):
    env = dict(os.environ, FEEDBACK_ALIGN_PREFLIGHT_ANCHOR=value, FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT=rolling)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('script', ['run_closed_loop_vad_v004.sh', 'run_feedback_closed_loop_vad_v004.sh'])
@pytest.mark.parametrize('value', ['0', '-1', 'not-a-number'])
def test_invalid_evaluator_timeout_is_rejected_before_launch(script, value):
    env = dict(os.environ, B2D_EVALUATOR_TIMEOUT_SECONDS=value)
    result = subprocess.run([str(ROOT / 'scripts' / script)], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2 and 'B2D_EVALUATOR_TIMEOUT_SECONDS must be a positive number' in result.stderr


@pytest.mark.parametrize('script, expected', [
    ('run_evaluator_with_progress.py', ['wrapper', 'evaluator.py', '--routes=test']),
    ('run_feedback_evaluator.py', ['wrapper', '--feedback-pipeline', 'evaluator.py', '--routes=test']),
])
def test_evaluator_entrypoint_selects_mode(monkeypatch, script, expected):
    import runpy
    observed = []
    monkeypatch.setattr(sys, 'argv', ['wrapper', 'evaluator.py', '--routes=test'])
    monkeypatch.setattr(runpy, 'run_path', lambda path, run_name: observed.append((path, run_name, list(sys.argv))))
    path = ROOT / 'scripts' / script
    exec(compile(path.read_text(), str(path), 'exec'), {'__file__': str(path), '__name__': '__main__'})
    assert observed == [(str(ROOT / 'scripts' / 'closed_loop_evaluator.py'), '__main__', expected)]


@pytest.mark.parametrize('script', ['run_closed_loop_vad_v004.sh', 'run_feedback_closed_loop_vad_v004.sh'])
def test_launcher_preserves_argument_validation(script):
    result = subprocess.run([str(ROOT / 'scripts' / script), '--not-an-option'],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert result.returncode == 2
    assert 'Unknown argument: --not-an-option' in result.stderr


def test_benchmark_checkpoint_capture_fails_before_launching_unsupported_scenario():
    env = dict(os.environ, FEEDBACK_CAPTURE_CHECKPOINTS='1', FEEDBACK_CHECKPOINT_PREFLIGHT='1')
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert 'excludes sensors and ScenarioRunner' in result.stderr


def test_invalid_preflight_flag_is_rejected_before_launch():
    env = dict(os.environ, FEEDBACK_CHECKPOINT_PREFLIGHT='invalid')
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert 'FEEDBACK_CHECKPOINT_PREFLIGHT must be 0 or 1' in result.stderr


@pytest.mark.parametrize('value,message', [
    ('invalid', 'FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES must be 0 or 1'),
    ('1', 'Retaining preflight candidates requires rolling preflight'),
])
def test_preflight_candidate_retention_requires_rolling_preflight(value, message):
    env = dict(os.environ, FEEDBACK_RETAIN_PREFLIGHT_CANDIDATES=value, FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT='0')
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert message in result.stderr


@pytest.mark.parametrize('overrides', [
    {'FEEDBACK_CHECKPOINT_PREFLIGHT': '0'},
    {'FEEDBACK_CHECKPOINT_PREFLIGHT': '1', 'FEEDBACK_TRIGGERS': '0'},
    {'FEEDBACK_CHECKPOINT_PREFLIGHT': '1', 'FEEDBACK_CAPTURE_WINDOWS': '0'},
])
def test_rolling_preflight_requires_startup_preflight_triggers_and_windows(overrides):
    env = dict(os.environ, FEEDBACK_CHECKPOINT_ROLLING_PREFLIGHT='1', **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert 'Rolling preflight requires' in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_BACKGROUND_RPC_TRACE': 'invalid'}, 'FEEDBACK_BACKGROUND_RPC_TRACE must be 0 or 1'),
    ({'FEEDBACK_BACKGROUND_RPC_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism tracing'),
    ({'FEEDBACK_BACKGROUND_RPC_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '1',
      'FEEDBACK_BACKGROUND_MUTATION_TRACE': '1'}, 'cannot be enabled together'),
])
def test_background_rpc_trace_rejects_invalid_modes_before_launch(overrides, message):
    env = dict(os.environ, **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_BACKGROUND_TM_TRACE': 'invalid'}, 'FEEDBACK_BACKGROUND_TM_TRACE must be 0 or 1'),
    ({'FEEDBACK_BACKGROUND_TM_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism tracing'),
])
def test_background_tm_trace_rejects_invalid_modes_before_launch(overrides, message):
    env = dict(os.environ, **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_BACKGROUND_SPEED_TRACE': 'invalid'}, 'FEEDBACK_BACKGROUND_SPEED_TRACE must be 0 or 1'),
    ({'FEEDBACK_BACKGROUND_SPEED_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism'),
    ({'FEEDBACK_BACKGROUND_SPEED_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '1',
      'FEEDBACK_BACKGROUND_TM_TRACE': '0'}, 'requires determinism'),
])
def test_background_speed_trace_rejects_invalid_modes_before_launch(overrides, message):
    env = dict(os.environ, **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_PROVIDER_BATCH_FIX': 'invalid'}, 'FEEDBACK_PROVIDER_BATCH_FIX must be 0 or 1'),
    ({'FEEDBACK_PROVIDER_BATCH_FIX': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism'),
    ({'FEEDBACK_PROVIDER_BATCH_FIX': '1', 'FEEDBACK_DETERMINISM_TRACE': '1',
      'FEEDBACK_PROVIDER_MUTATION_TRACE': '0'}, 'requires determinism'),
])
def test_provider_batch_fix_rejects_invalid_modes_before_launch(overrides, message):
    env = dict(os.environ, **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2
    assert message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_SCENARIO_TREE_INVENTORY': 'bad'}, 'FEEDBACK_SCENARIO_TREE_INVENTORY must be 0 or 1'),
    ({'FEEDBACK_SCENARIO_TREE_INVENTORY': '1'}, 'Scenario tree inventory requires rolling preflight'),
    ({'FEEDBACK_SCENARIO_NODE_STATE': 'bad'}, 'FEEDBACK_SCENARIO_NODE_STATE must be 0 or 1'),
    ({'FEEDBACK_SCENARIO_NODE_STATE': '1'}, 'Scenario node state observation requires scenario tree inventory'),
])
def test_scenario_observation_modes_validate_before_launch(overrides, message):
    env = dict(os.environ, **overrides)
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_SPAWN_RECIPE_TRACE': 'bad'}, 'FEEDBACK_SPAWN_RECIPE_TRACE must be 0 or 1'),
    ({'FEEDBACK_SPAWN_RECIPE_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism tracing'),
])
def test_spawn_recipe_mode_is_validated_before_launch(overrides, message):
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, **overrides))
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_BATCH_RPC_TRACE': 'bad'}, 'FEEDBACK_BATCH_RPC_TRACE must be 0 or 1'),
    ({'FEEDBACK_BATCH_RPC_TRACE': '1', 'FEEDBACK_DETERMINISM_TRACE': '0'}, 'requires determinism tracing'),
])
def test_batch_rpc_mode_is_validated_before_launch(overrides, message):
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, **overrides))
    assert result.returncode == 2 and message in result.stderr


@pytest.mark.parametrize('overrides, message', [
    ({'FEEDBACK_CONTROL_REPLAY_TRACE': '/missing/source'}, 'requires determinism tracing'),
    ({'FEEDBACK_CONTROL_REPLAY_TRACE': '/missing/source', 'FEEDBACK_DETERMINISM_TRACE': '1',
      'FEEDBACK_CAPTURE_WINDOWS': '0'}, 'source trace does not exist'),
    ({'FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME': '10'}, 'last frame requires a source trace'),
])
def test_control_replay_modes_validate_before_launch(overrides, message):
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, **overrides))
    assert result.returncode == 2 and message in result.stderr


def test_replay_tree_capture_requires_source_before_launch():
    result = subprocess.run([str(ROOT / 'scripts' / 'run_feedback_closed_loop_vad_v004.sh')],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            env=dict(os.environ, FEEDBACK_CONTROL_REPLAY_TREE_FRAME='42'))
    assert result.returncode == 2 and 'Replay tree frame requires a source trace' in result.stderr

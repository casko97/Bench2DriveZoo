"""Verify the two public entry points select shared behavior without conflating modes."""

from pathlib import Path
import os
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]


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

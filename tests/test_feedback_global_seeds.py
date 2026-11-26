import os
import random
import subprocess
from pathlib import Path

import numpy as np
import pytest
import torch

from feedback_pipeline.global_seeds import seed_feedback_process


def test_reseeding_repeats_python_numpy_and_torch(monkeypatch):
    monkeypatch.setenv('PYTHONHASHSEED', '17')
    python_state, numpy_state, torch_state = random.getstate(), np.random.get_state(), torch.get_rng_state()
    benchmark, deterministic = torch.backends.cudnn.benchmark, torch.backends.cudnn.deterministic
    try:
        seed_feedback_process('17')
        first = (random.random(), np.random.rand(), torch.rand(1).item())
        seed_feedback_process('17')
        assert (random.random(), np.random.rand(), torch.rand(1).item()) == first
        assert torch.backends.cudnn.deterministic and not torch.backends.cudnn.benchmark
    finally:
        random.setstate(python_state)
        np.random.set_state(numpy_state)
        torch.set_rng_state(torch_state)
        torch.backends.cudnn.benchmark, torch.backends.cudnn.deterministic = benchmark, deterministic


@pytest.mark.parametrize('value', ['', '-1', '1.2', '4294967296', '١'])
def test_rejects_invalid_seed(value):
    with pytest.raises(ValueError, match='FEEDBACK_RANDOM_SEED'):
        seed_feedback_process(value)


def test_requires_hash_seed_before_interpreter(monkeypatch):
    monkeypatch.setenv('PYTHONHASHSEED', '4')
    with pytest.raises(ValueError, match='PYTHONHASHSEED'):
        seed_feedback_process('3')


@pytest.mark.parametrize('value', ['-1', '4294967296', 'abc'])
def test_launcher_rejects_bad_seed_before_starting_evaluator(value, tmp_path):
    script = Path(__file__).resolve().parents[1] / 'scripts/run_feedback_closed_loop_vad_v004.sh'
    env = dict(os.environ, FEEDBACK_RANDOM_SEED=value)
    result = subprocess.run(['bash', str(script)], cwd=tmp_path, env=env,
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 2
    assert 'FEEDBACK_RANDOM_SEED must be an integer' in result.stderr

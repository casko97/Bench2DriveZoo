import numpy as np
import pytest

from feedback_pipeline.benchmark_spawn_recipe_trace import _scalar
from feedback_pipeline.pdm_actor_observation import single_walker_forecast


def test_skipped_forecast_is_allowed_only_with_scenario_entries():
    assert single_walker_forecast([], True) is None
    assert single_walker_forecast(['x'], False) == 'x'
    for samples, entries in (([], False), (['x', 'y'], True)):
        with pytest.raises(RuntimeError):
            single_walker_forecast(samples, entries)


def test_numpy_scalars_become_plain_values():
    value = _scalar(np.random.choice(['vehicle.diamondback.century']))
    assert type(value) is str and type(_scalar(np.float64(1.))) is float
    with pytest.raises(ValueError):
        _scalar(np.array([1, 2]))

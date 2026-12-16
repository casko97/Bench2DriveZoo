import threading

import pytest

from feedback_pipeline.scenario_worker_observation_guard import ScenarioWorkerObservationGuard, WorkerBusy


def test_busy_worker_skips_read_without_waiting_for_tick():
    guard = ScenarioWorkerObservationGuard()
    started, release = threading.Event(), threading.Event()
    def worker():
        guard.run_worker(lambda: (started.set(), release.wait(5)))
    thread = threading.Thread(target=worker)
    thread.start()
    try:
        assert started.wait(2)
        with pytest.raises(WorkerBusy, match='sample skipped'):
            guard.observe(lambda: {})
    finally:
        release.set()
        thread.join(2)
    assert not thread.is_alive()
    assert guard.observe(lambda: {'nodes': []})['scenario_worker_observation_guard']['status'] == 'held'


def test_worker_waits_for_sample_and_locks_release_after_errors():
    guard = ScenarioWorkerObservationGuard()
    started, release, worker_entered = threading.Event(), threading.Event(), threading.Event()
    def sample():
        def capture():
            started.set()
            release.wait(5)
            return {}
        guard.observe(capture)
    sampling = threading.Thread(target=sample)
    sampling.start()
    assert started.wait(2)
    worker = threading.Thread(target=lambda: guard.run_worker(worker_entered.set))
    worker.start()
    try:
        assert not worker_entered.wait(.05)
    finally:
        release.set()
        sampling.join(2)
        worker.join(2)
    assert worker_entered.is_set()
    with pytest.raises(ValueError):
        guard.observe(lambda: None)
    assert guard.run_worker(lambda: 42) == 42

"""Opt-in exclusion between known worker operations and diagnostic reads.

This does not protect collision sensor callbacks, CARLA server state, other
threads, or operations that do not pass through the wrapped worker methods.
"""
import threading


class WorkerBusy(RuntimeError):
    pass


class ScenarioWorkerObservationGuard:
    def __init__(self):
        self._lock = threading.RLock()

    def run_worker(self, operation, *args, **kwargs):
        with self._lock:
            return operation(*args, **kwargs)

    def observe(self, operation):
        # Never block the tick owner: an active worker may need a world tick
        # to complete a spawn. Missing this sample is preferable to deadlock.
        if not self._lock.acquire(blocking=False):
            raise WorkerBusy('scenario worker is active; sample skipped')
        try:
            value = operation()
            if not isinstance(value, dict):
                raise ValueError('scenario inventory must be a dictionary')
            value['scenario_worker_observation_guard'] = {
                'status': 'held',
                'protected_operations': ['build_scenarios', 'spawn_parked_vehicles'],
                'limitations': ['collision sensor callbacks are not locked',
                                'other threads and server state are not locked',
                                'this is not a restorable scenario snapshot']}
            return value
        finally:
            self._lock.release()

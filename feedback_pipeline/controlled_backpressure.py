"""Wait for a bounded writer with one producer and a synchronous simulator."""
import math
import time


def enqueue_with_backpressure(recorder, frame, timeout=120):
    """Wait without advancing the simulator and return time spent waiting in seconds."""
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    size = sum(image.nbytes for _, image in frame.sensors.values())
    if size > recorder.max_raw_bytes:
        raise ValueError('frame exceeds the raw image byte budget')
    deadline = time.monotonic() + timeout
    wait_started = None
    while not recorder.frame(frame, count_drop=False):
        if time.monotonic() >= deadline:
            raise TimeoutError('window writer did not drain in time')
        if wait_started is None:
            wait_started = time.monotonic()
        time.sleep(.01)
    return time.monotonic() - wait_started if wait_started is not None else 0.0

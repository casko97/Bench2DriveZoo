"""Wait for a bounded writer in a single-producer synchronous experiment."""
import math
import time


def enqueue_with_backpressure(recorder, frame, timeout=120):
    """Wait without advancing a synchronous simulator; production capture stays nonblocking."""
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    size = sum(image.nbytes for _, image in frame.sensors.values())
    if size > recorder.max_raw_bytes:
        raise ValueError('frame exceeds the raw image byte budget')
    deadline = time.monotonic() + timeout
    while recorder.raw_bytes_in_use + size > recorder.max_raw_bytes or recorder.queue.full():
        if recorder.error is not None:
            raise RuntimeError('window writer failed') from recorder.error
        if time.monotonic() >= deadline:
            raise TimeoutError('window writer did not drain in time')
        time.sleep(.01)
    if not recorder.frame(frame):
        raise RuntimeError('window recorder unexpectedly rejected a synchronized frame')

"""Experimental frame-triggered handoff to a scenario worker thread."""
import threading
import time
import math


class FrameScenarioSchedule:
    """Schedule starts at tick boundaries without waiting for task completion.

    Scenario initialization may wait for a future CARLA tick. The tick owner
    waits only for the worker's start acknowledgement, then continues ticking.
    Thus this controls handoff frames, not the completion or effects of a task.
    """
    def __init__(self, interval_frames=20, handoff_timeout=10.0):
        if type(interval_frames) is not int or interval_frames <= 0:
            raise ValueError('interval_frames must be a positive integer')
        if (isinstance(handoff_timeout, bool) or not isinstance(handoff_timeout, (float, int)) or
                not math.isfinite(handoff_timeout) or handoff_timeout <= 0):
            raise ValueError('handoff timeout must be positive')
        self.interval_frames, self.handoff_timeout = interval_frames, handoff_timeout
        self.condition = threading.Condition()
        self.pending = None
        self.active = None
        self.next_frame = None
        self.acknowledged = None
        self.closed = False

    def request(self, frame):
        """Request one task and wait only until its worker acknowledges start."""
        with self.condition:
            if self.closed or self.pending is not None or self.active is not None:
                return False
            if self.next_frame is not None and frame < self.next_frame:
                return False
            self.pending = frame
            self.next_frame = frame + self.interval_frames
            self.condition.notify_all()
            deadline = time.monotonic() + self.handoff_timeout
            while self.acknowledged != frame and not self.closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('scenario worker did not acknowledge frame handoff')
                self.condition.wait(remaining)
            if self.closed:
                raise RuntimeError('scenario schedule closed during handoff')
            return True

    def wait_for_request(self):
        with self.condition:
            while self.pending is None and not self.closed:
                self.condition.wait()
            if self.closed:
                return None
            frame = self.pending
            self.pending = None
            self.active = frame
            return frame

    def acknowledge(self, frame):
        with self.condition:
            if frame != self.active:
                raise ValueError('worker acknowledged a different frame')
            self.acknowledged = frame
            self.condition.notify_all()

    def finish(self, frame):
        with self.condition:
            if frame != self.active:
                raise ValueError('worker finished a different frame')
            self.active = None
            self.condition.notify_all()

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify_all()

"""Connect accepted feedback triggers to an experimental CARLA checkpoint buffer.

The checkpoint backend remains owned by CARLA. The caller must initialize its
supported controlled scenario before constructing this adapter and call
``observe`` on the sole tick-owning thread after every controlled tick.
"""
from collections import deque
import copy
import math
import threading


class CheckpointEvents:
    """Journal controls, select checkpoints and forward annotated events."""

    def __init__(self, world, backend, source, emit, *, max_history_frames=10000,
                 max_pending_events=64):
        if type(max_history_frames) is not int or max_history_frames <= 0:
            raise ValueError('max_history_frames must be a positive integer')
        if type(max_pending_events) is not int or max_pending_events <= 0:
            raise ValueError('max_pending_events must be a positive integer')
        self.world, self.backend, self.source, self.emit = world, backend, dict(source), emit
        self.max_history_frames, self.max_pending_events = max_history_frames, max_pending_events
        self._times = {}
        self._order = deque()
        self._pending = deque()
        self._failure = None
        self._closed = False
        self._lock = threading.RLock()

    def observe(self, applied_control):
        """Record one completed simulation tick and process queued triggers."""
        with self._lock:
            if self._closed:
                raise RuntimeError('checkpoint events are closed')
            snapshot = self.world.get_snapshot()
            frame, timestamp = snapshot.frame, snapshot.timestamp.elapsed_seconds
            if type(frame) is not int or frame < 0 or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
                raise ValueError('invalid world snapshot')
            if self._order and frame <= self._order[-1]:
                raise ValueError('observed frames must increase')
            self._times[frame] = float(timestamp)
            self._order.append(frame)
            while len(self._order) > self.max_history_frames:
                del self._times[self._order.popleft()]
            if self._failure is None:
                try:
                    self.backend.observe_reactive(applied_control, **self.source)
                except Exception as exc:
                    self._failure = '{}: {}'.format(type(exc).__name__, exc)
            self._drain(frame)

    def trigger(self, event):
        """Accept a benchmark trigger from any thread without advancing CARLA."""
        if not isinstance(event, dict) or type(event.get('frame')) is not int or event['frame'] < 0:
            raise ValueError('event must contain a valid frame')
        with self._lock:
            if self._closed:
                raise RuntimeError('checkpoint events are closed')
            event = copy.deepcopy(event)
            if len(self._pending) >= self.max_pending_events:
                self._emit_failed(event, 'pending checkpoint trigger limit reached')
                return
            self._pending.append(event)
            if self._order:
                self._drain(self._order[-1])

    def _drain(self, latest):
        pending = self._pending
        self._pending = deque()
        while pending:
            event = pending.popleft()
            if event['frame'] > latest:
                self._pending.append(event)
                continue
            if self._failure is not None:
                self._emit_failed(event, 'checkpoint backend unavailable: ' + self._failure)
                continue
            timestamp = self._times.get(event['frame'])
            if timestamp is None:
                self._emit_failed(event, 'trigger frame is outside the checkpoint timing history')
                continue
            try:
                chosen = self.backend.buffer.select_and_pin(event['frame'], timestamp)
            except (LookupError, ValueError, RuntimeError) as exc:
                self._emit_failed(event, str(exc))
                continue
            try:
                event['_checkpoint'] = {'status': 'captured', 'frame': chosen.frame,
                    'simulation_time_seconds': chosen.elapsed_seconds,
                    'trigger_time_seconds': timestamp,
                    'actual_before_seconds': timestamp - chosen.elapsed_seconds,
                    'episode_id': chosen.episode_id, 'sha256': chosen.sha256,
                    'recipe_bytes': chosen.recipe_bytes}
                self.emit(event)
            finally:
                self.backend.buffer.release(chosen)

    def _emit_failed(self, event, reason):
        event['_checkpoint'] = {'status': 'failed', 'reason': reason}
        self.emit(event)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            while self._pending:
                self._emit_failed(self._pending.popleft(), 'route ended before trigger frame was observed')

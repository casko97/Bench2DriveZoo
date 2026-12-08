"""Bounded timed selection of explicitly captured controlled boundary records."""
from collections import Counter, deque
from dataclasses import dataclass
import hashlib
import json
import math
import threading

from .controlled_reactive_boundary import SCHEMA, canonical_bytes, validate_boundary


@dataclass(frozen=True)
class BoundaryCandidate:
    frame: int
    elapsed_seconds: float
    episode_id: int
    recipe_bytes: bytes

    @property
    def sha256(self):
        return hashlib.sha256(self.recipe_bytes).hexdigest()


class ControlledBoundaryBuffer:
    """Explicit candidates only; does not capture world state or journal mutations."""
    def __init__(self, world, before_seconds, max_candidates=16, max_bytes=8 * 1024 * 1024):
        if (type(before_seconds) not in (int, float) or not math.isfinite(before_seconds) or before_seconds < 0 or
                type(max_candidates) is not int or max_candidates < 1 or type(max_bytes) is not int or max_bytes < 1):
            raise ValueError('invalid controlled boundary buffer limits')
        self.world, self.before_seconds = world, float(before_seconds)
        self.max_candidates, self.max_bytes = max_candidates, max_bytes
        self.buffer = self  # CheckpointEvents selects and releases via backend.buffer.
        self.entries, self.pins = deque(), Counter()
        self.last_frame, self.last_time, self.episode_id = None, None, None
        self.lock = threading.RLock()

    def _encode_candidate(self, boundary):
        value = validate_boundary(boundary)
        if value['schema'] != SCHEMA:
            raise ValueError('timed selection requires a timed boundary')
        return value, canonical_bytes(value)

    def add(self, boundary):
        value, encoded = self._encode_candidate(boundary)
        with self.lock:
            snapshot = self.world.get_snapshot()
            if (self.world.id != value['episode_id'] or snapshot.frame != value['frame'] or
                    snapshot.timestamp.elapsed_seconds != value['elapsed_seconds']):
                raise ValueError('candidate does not match the current world frame')
            if self.entries and (value['episode_id'] != self.entries[-1].episode_id or value['frame'] <= self.entries[-1].frame):
                raise ValueError('candidates must belong to one episode and increase in frame')
            if len(encoded) > self.max_bytes:
                raise RuntimeError('candidate exceeds buffer byte limit')
            entries = list(self.entries)
            while len(entries) >= self.max_candidates or sum(len(item.recipe_bytes) for item in entries) + len(encoded) > self.max_bytes:
                victim = next((entry for entry in entries if not self.pins[entry.frame]), None)
                if victim is None:
                    raise RuntimeError('buffer is full of pinned candidates')
                entries.remove(victim)
            candidate = BoundaryCandidate(value['frame'], value['elapsed_seconds'], value['episode_id'], encoded)
            self.entries = deque(entries + [candidate])
            return candidate

    def observe_reactive(self, applied_control):
        if not isinstance(applied_control, dict):
            raise ValueError('control must be a dictionary')
        json.dumps(applied_control, allow_nan=False)
        with self.lock:
            snapshot = self.world.get_snapshot()
            frame, timestamp, episode = snapshot.frame, snapshot.timestamp.elapsed_seconds, self.world.id
            if (type(frame) is not int or frame < 0 or type(timestamp) not in (int, float) or
                    not math.isfinite(timestamp) or timestamp < 0 or
                    (self.episode_id is not None and episode != self.episode_id) or
                    (self.entries and self.entries[-1].episode_id != episode) or
                    (self.last_frame is not None and (frame != self.last_frame + 1 or timestamp <= self.last_time))):
                raise ValueError('controlled observations must be consecutive in one episode')
            self.episode_id, self.last_frame, self.last_time = episode, frame, float(timestamp)

    def select_and_pin(self, trigger_frame, trigger_seconds):
        with self.lock:
            if (type(trigger_frame) is not int or type(trigger_seconds) not in (int, float) or
                    not math.isfinite(trigger_seconds) or self.last_frame is None or
                    trigger_frame > self.last_frame or trigger_seconds > self.last_time + 1e-9):
                raise ValueError('trigger has not been observed')
            candidates = [entry for entry in self.entries if entry.episode_id == self.episode_id and
                          entry.frame <= trigger_frame and entry.elapsed_seconds <= trigger_seconds - self.before_seconds + 1e-9]
            if not candidates:
                raise LookupError('no controlled boundary at the requested pre-trigger time')
            chosen = candidates[-1]
            self.pins[chosen.frame] += 1
            return chosen

    def release(self, candidate):
        with self.lock:
            if not any(item is candidate for item in self.entries) or not self.pins[candidate.frame]:
                raise ValueError('candidate is not pinned')
            self.pins[candidate.frame] -= 1
            if not self.pins[candidate.frame]:
                del self.pins[candidate.frame]

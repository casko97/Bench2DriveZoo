"""Bounded asynchronous event-window collection and persistence."""

from collections import deque
from dataclasses import dataclass, field
import hashlib
import math
import operator
import queue
import threading
import time
import traceback
import uuid

from .contracts import Anchor, EventWindow, Frame, Trigger
from .preflight_window_anchor import (select_preflight_window_anchor, PREFLIGHT_HISTORY_SECONDS,
                                      PREFLIGHT_CONTINUATION_SECONDS)
from .store import FeedbackStore


@dataclass
class CapturedFrame:
    number: int
    time: float
    ego: dict
    actors: list
    lights: list
    context: dict
    sensors: dict  # name -> (frame number, array-like data)
    missing: list = field(default_factory=list)


@dataclass
class EncodedFrame:
    number: int
    time: float
    ego: dict
    actors: list
    lights: list
    context: dict
    sensors: dict  # name -> (sensor frame, encoded bytes)
    missing: list = field(default_factory=list)
    raw_sha256: dict = field(default_factory=dict)  # Original pixels of JPEG images.

    @property
    def size(self):
        return sum(len(value[1]) for value in self.sensors.values())


class WindowAssembler:
    """Match late triggers by frame number and emit complete or incomplete windows."""

    def __init__(self, before, after, max_bytes, max_pending, callback, *, align_preflight_anchor=False):
        if before < 0 or after < 0 or max_bytes <= 0 or max_pending <= 0:
            raise ValueError('Window durations must be non-negative and limits positive')
        self.before, self.after = before, after
        self.max_bytes, self.max_pending = max_bytes, max_pending
        self.callback = callback
        if type(align_preflight_anchor) is not bool:
            raise ValueError('align_preflight_anchor must be a boolean')
        self.align_preflight_anchor = align_preflight_anchor
        self.buffer = deque()
        self.buffer_bytes = 0
        self.pending = []

    def frame(self, frame):
        self.buffer.append(frame)
        self.buffer_bytes += frame.size
        # Keep extra time for post-trigger frames and late benchmark callbacks.
        while self.buffer and (self.buffer_bytes > self.max_bytes or
                frame.time - self.buffer[0].time > self.before + self.after + 2):
            self.buffer_bytes -= self.buffer.popleft().size
        self._advance()
        self._enforce_memory_limit()

    def trigger(self, event):
        if len(self.pending) >= self.max_pending:
            self._finish(self.pending.pop(0), 'pending event limit reached')
        self.pending.append({'event': event, 'frames': {}, 'anchor_time': None})
        self._advance()
        self._enforce_memory_limit()

    def _enforce_memory_limit(self):
        # Windows can retain frames that have left the rolling buffer. Count
        # distinct frame objects once. Discard older rolling-only frames first:
        # an active window must not fail merely because spare late-trigger
        # history competes with its frames and associated reports.
        while self.pending:
            unique = {id(frame): frame for frame in self.buffer}
            for item in self.pending:
                unique.update({id(frame): frame for frame in item['frames'].values()})
            payloads = {}
            for item in self.pending:
                event = item['event']
                values = [event.get('_checkpoint', {}).get('recipe_bytes'),
                          event.get('_preflight', {}).get('report_bytes')]
                candidates = event.get('_preflight_candidates', {}).get('samples', [])
                if isinstance(candidates, list):
                    values.extend(row.get('report_bytes') for row in candidates if isinstance(row, dict))
                for data in values:
                    if isinstance(data, bytes):
                        payloads[id(data)] = data
            if sum(frame.size for frame in unique.values()) + sum(map(len, payloads.values())) <= self.max_bytes:
                break
            retained = {id(frame) for item in self.pending for frame in item['frames'].values()}
            if len(self.buffer) > 1 and id(self.buffer[0]) not in retained:
                self.buffer_bytes -= self.buffer.popleft().size
                continue
            self._finish(self.pending.pop(0), 'window buffer memory limit reached')

    def _advance(self):
        if not self.buffer:
            return
        for item in list(self.pending):
            if item['anchor_time'] is None:
                anchor = next((frame for frame in self.buffer if frame.number == item['event']['frame']), None)
                if anchor is not None:
                    item['anchor_time'] = anchor.time
            if item['anchor_time'] is not None:
                start = item['anchor_time'] - self.before
                end = item['anchor_time'] + self.after
                preflight = item['event'].get('_preflight')
                if self.align_preflight_anchor and isinstance(preflight, dict) and preflight.get('status') == 'sampled':
                    candidate_time = preflight.get('simulation_time_seconds')
                    candidate_frame = preflight.get('frame')
                    if (type(candidate_time) in (int, float) and math.isfinite(candidate_time) and
                            candidate_time <= item['anchor_time'] + 1e-6 and type(candidate_frame) is int and
                            candidate_frame <= item['event']['frame']):
                        start = min(start, candidate_time - PREFLIGHT_HISTORY_SECONDS)
                        end = max(end, candidate_time + PREFLIGHT_CONTINUATION_SECONDS)
                item['end_time'] = end
                for frame in self.buffer:
                    if start - 1e-6 <= frame.time <= end + 1e-6:
                        item['frames'][frame.number] = frame
        # Budget retained image and checkpoint bytes before publishing a
        # completed window, including windows whose last frame just arrived.
        self._enforce_memory_limit()
        for item in list(self.pending):
            if (item['anchor_time'] is not None and
                    self.buffer[-1].time >= item['end_time'] - 1e-6):
                self.pending.remove(item)
                self._finish(item, None)

    def finish(self):
        for item in self.pending:
            self._finish(item, 'route ended before window was complete')
        self.pending.clear()

    def _finish(self, item, reason):
        frames = sorted(item['frames'].values(), key=lambda frame: frame.number)
        anchor = item['anchor_time']
        if anchor is None:
            reason = reason or 'trigger frame was not captured'
        if anchor is not None:
            actual_before = anchor - frames[0].time if frames else 0.0
            actual_after = frames[-1].time - anchor if frames else 0.0
            if actual_before + 1e-6 < self.before or actual_after + 1e-6 < self.after:
                reason = reason or 'insufficient window coverage'
            if any(b.number != a.number + 1 for a, b in zip(frames, frames[1:])):
                reason = reason or 'missing simulation frames'
            if any(frame.missing for frame in frames):
                reason = reason or 'missing or unsynchronized sensor data'
        else:
            actual_before = actual_after = 0.0
        self.callback(item['event'], frames, anchor, max(0.0, actual_before),
                      max(0.0, actual_after), reason)


class AsyncWindowRecorder:
    """One writer thread owns SQLite and image encoding; frames may be dropped under load."""

    def __init__(self, root, round_data, run_data, before=1.0, after=1.0,
                 max_bytes=256 * 1024 * 1024, queue_size=2, max_pending=4,
                 max_raw_bytes=None, align_preflight_anchor=False, jpeg=False):
        self.jpeg = jpeg
        if queue_size <= 0:
            raise ValueError('queue_size must be positive')
        if type(align_preflight_anchor) is not bool:
            raise ValueError('align_preflight_anchor must be a boolean')
        self.align_preflight_anchor = align_preflight_anchor
        if max_raw_bytes is None:
            max_raw_bytes = max_bytes
        if type(max_raw_bytes) is not int or max_raw_bytes <= 0:
            raise ValueError('max_raw_bytes must be a positive integer')
        self.max_raw_bytes = max_raw_bytes
        self._raw_bytes = 0
        self.peak_raw_bytes = 0
        self.raw_budget_dropped_frames = 0
        self.drops_during_persistence = 0
        self.persistence_count = 0
        self._completed_window_count = self._failed_window_count = 0
        self.persistence_seconds = 0.0
        self.persistence_max_seconds = 0.0
        self._persisting = False
        self._raw_lock = threading.Lock()
        self.root, self.round_data, self.run_data = root, round_data, run_data
        self.before, self.after = before, after
        self.queue = queue.Queue(maxsize=queue_size)
        self.dropped_frames = 0
        self.error = None
        self.error_traceback = None
        self._closed = False
        self.assembler = WindowAssembler(before, after, max_bytes, max_pending, self._persist_measured,
                                         align_preflight_anchor=align_preflight_anchor)
        self.thread = threading.Thread(target=self._run, name='feedback-window-writer', daemon=True)
        self.thread.start()

    @property
    def raw_bytes_in_use(self):
        """Pixel bytes admitted to the queue, including the active encoder."""
        with self._raw_lock:
            return self._raw_bytes

    @property
    def completed_window_count(self):
        """Successfully persisted windows with no coverage or sensor failure."""
        with self._raw_lock:
            return self._completed_window_count

    @property
    def failed_window_count(self):
        """Windows that were saved as incomplete and cannot be used."""
        with self._raw_lock:
            return self._failed_window_count

    @staticmethod
    def _raw_frame_bytes(frame):
        total = 0
        for _, image in frame.sensors.values():
            try:
                size = operator.index(image.nbytes)
            except (AttributeError, TypeError) as exc:
                raise ValueError('camera image must expose its pixel byte size') from exc
            if size < 0:
                raise ValueError('camera image byte size cannot be negative')
            total += size
        return total

    def _release_raw_bytes(self, size):
        with self._raw_lock:
            self._raw_bytes -= size

    def frame(self, frame, *, count_drop=True):
        size = self._raw_frame_bytes(frame)
        with self._raw_lock:
            if self._closed or self.error:
                raise RuntimeError('Window recorder is closed or failed')
            if self._raw_bytes + size > self.max_raw_bytes:
                if count_drop:
                    self.dropped_frames += 1
                    self.raw_budget_dropped_frames += 1
                    self.drops_during_persistence += int(self._persisting)
                return False
            try:
                self.queue.put_nowait(('frame', (frame, size)))
            except queue.Full:
                if count_drop:
                    self.dropped_frames += 1
                    self.drops_during_persistence += int(self._persisting)
                return False
            self._raw_bytes += size
            self.peak_raw_bytes = max(self.peak_raw_bytes, self._raw_bytes)
            return True

    def trigger(self, event):
        if self._closed or self.error:
            raise RuntimeError('Window recorder is closed or failed')
        # Events are rare and must not be silently lost; wait for a writer slot.
        while not self.error:
            try:
                self.queue.put(('trigger', dict(event)), timeout=0.2)
                return
            except queue.Full:
                pass
        raise RuntimeError('Window recorder failed') from self.error

    def close(self):
        if self._closed:
            return
        self._closed = True
        while self.thread.is_alive():
            try:
                self.queue.put(('close', None), timeout=0.2)
                break
            except queue.Full:
                pass
        self.thread.join()
        if self.error:
            raise RuntimeError('Window recorder failed') from self.error

    def _run(self):
        try:
            with FeedbackStore(self.root) as self.store:
                try:
                    existing_round = self.store.get(self.round_data.id, verify_artifacts=False)
                except KeyError:
                    self.store.save(self.round_data)
                else:
                    if (existing_round.kind != 'training_round' or
                            existing_round.policy_checkpoint != self.round_data.policy_checkpoint or
                            existing_round.configuration != self.round_data.configuration):
                        raise ValueError('Round ID already exists with different checkpoint or configuration')
                self.store.save(self.run_data)
                while True:
                    kind, payload = self.queue.get()
                    if kind == 'close':
                        self.assembler.finish()
                        break
                    if kind == 'trigger':
                        self.assembler.trigger(payload)
                    else:
                        frame, size = payload
                        try:
                            self.assembler.frame(self._encode(frame, True) if self.jpeg else self._encode(frame))
                        finally:
                            del frame, payload
                            self._release_raw_bytes(size)
        except Exception as exc:
            # Traceback frames from an encoder can retain entire image arrays.
            self.error_traceback = ''.join(traceback.format_exception(type(exc), exc, exc.__traceback__))
            pending_errors, seen_errors = [exc], set()
            while pending_errors:
                error = pending_errors.pop()
                if id(error) in seen_errors:
                    continue
                seen_errors.add(id(error))
                pending_errors.extend(item for item in (error.__cause__, error.__context__) if item is not None)
                if error.__traceback__ is not None:
                    traceback.clear_frames(error.__traceback__)
                    error.__traceback__ = None
            with self._raw_lock:
                self.error = exc
            # Do not retain admitted raw images after the writer has failed.
            while True:
                try:
                    kind, payload = self.queue.get_nowait()
                except queue.Empty:
                    break
                if kind == 'frame':
                    _, size = payload
                    self._release_raw_bytes(size)

    @staticmethod
    def _encode(frame, jpeg=False):
        from .saved_images import encode
        sensors, raw_sha256 = {}, {}
        missing = list(frame.missing)
        for name, (sensor_frame, image) in frame.sensors.items():
            if name == 'LIDAR_TOP':
                from .lidar_capture import encode_lidar_points
                sensors[name] = (sensor_frame, encode_lidar_points(image))
                continue
            try:
                sensors[name] = (sensor_frame, encode(image, jpeg))
            except RuntimeError:
                missing.append(name + ': encoding failed')
                continue
            if jpeg:
                raw_sha256[name] = hashlib.sha256(image.tobytes()).hexdigest()
        return EncodedFrame(frame.number, frame.time, frame.ego, frame.actors,
                            frame.lights, frame.context, sensors, missing, raw_sha256)

    def _persist_measured(self, *args):
        with self._raw_lock:
            self._persisting = True
        start = time.monotonic()
        try:
            self._persist(*args)
            if args[-1] is None:
                with self._raw_lock:
                    self._completed_window_count += 1
            else:
                with self._raw_lock:
                    self._failed_window_count += 1
        finally:
            elapsed = time.monotonic() - start
            with self._raw_lock:
                self._persisting = False
                self.persistence_count += 1
                self.persistence_seconds += elapsed
                self.persistence_max_seconds = max(self.persistence_max_seconds, elapsed)

    def _persist(self, event, frames, anchor_time, actual_before, actual_after, reason):
        with self.store.artifact_batch():
            self._persist_artifacts(event, frames, anchor_time, actual_before, actual_after, reason)

    def _persist_artifacts(self, event, frames, anchor_time, actual_before, actual_after, reason):
        event_id = uuid.uuid4().hex
        run_id = self.run_data.id
        records = []
        for frame in frames:
            artifacts = {name: self.store.put_artifact(data, 'application/x-npy' if name == 'LIDAR_TOP' else
                                                     'image/jpeg' if name in frame.raw_sha256 else 'image/png')
                         for name, (_, data) in frame.sensors.items()}
            records.append(Frame('{}:{}'.format(run_id, frame.number), run_id=run_id,
                frame_number=frame.number, simulation_time_seconds=frame.time,
                coordinate_frames={'ego_state': 'CARLA world', 'actor_states': 'CARLA world'},
                ego_state=frame.ego, actor_states=frame.actors, traffic_lights=frame.lights,
                policy_context=frame.context, artifacts=artifacts,
                metadata={'sensor_frames': {name: number for name, (number, _) in frame.sensors.items()},
                          'missing': frame.missing,
                          **({'raw_sha256': frame.raw_sha256} if frame.raw_sha256 else {})}))
        trigger_frame_id = '{}:{}'.format(run_id, event['frame'])
        if not any(frame.number == event['frame'] for frame in frames):
            records.append(Frame(trigger_frame_id, run_id=run_id, frame_number=event['frame'],
                simulation_time_seconds=event['simulation_time_seconds'], status='failed',
                reason='trigger frame not captured', metadata={'placeholder': True}))
        checkpoint = event.get('_checkpoint')
        checkpoint_metadata = None
        checkpoint_bytes = None
        if checkpoint is not None:
            checkpoint_metadata = {key: value for key, value in checkpoint.items() if key != 'recipe_bytes'}
            if checkpoint_metadata.get('status') == 'captured':
                checkpoint_bytes = checkpoint.get('recipe_bytes')
                if (not isinstance(checkpoint_bytes, bytes) or
                        hashlib.sha256(checkpoint_bytes).hexdigest() != checkpoint_metadata.get('sha256')):
                    checkpoint_metadata = {'status': 'failed', 'reason': 'checkpoint artifact digest mismatch'}
                    checkpoint_bytes = None
        trigger_metadata = {'processing_time_seconds': event['simulation_time_seconds']}
        if checkpoint_metadata is not None:
            trigger_metadata['simulator_checkpoint'] = checkpoint_metadata
        trigger_artifacts = {}
        preflight = event.get('_preflight')
        preflight_metadata = None
        if preflight is not None:
            preflight_metadata = {key: value for key, value in preflight.items() if key != 'report_bytes'}
            if preflight_metadata.get('status') == 'sampled':
                report_bytes = preflight.get('report_bytes')
                if (not isinstance(report_bytes, bytes) or
                        hashlib.sha256(report_bytes).hexdigest() != preflight_metadata.get('sha256')):
                    preflight_metadata = {'status': 'failed', 'reason': 'preflight report digest mismatch',
                                          'checkpoint_capture_allowed': False}
                else:
                    trigger_artifacts['checkpoint_preflight'] = self.store.put_artifact(report_bytes, 'application/json')
            trigger_metadata['checkpoint_preflight'] = preflight_metadata
        candidate_value = event.get('_preflight_candidates')
        if candidate_value is not None:
            from .preflight_candidate_reports import select_retained_candidate_reports
            candidates, candidate_metadata = select_retained_candidate_reports(
                candidate_value, frames, event['frame'], anchor_time)
            if candidate_metadata['status'] == 'sampled':
                candidate_metadata['samples'] = []
                for candidate in candidates:
                    artifact_name = 'checkpoint_preflight_candidate_{:010d}'.format(candidate['frame'])
                    trigger_artifacts[artifact_name] = self.store.put_artifact(candidate['report_bytes'], 'application/json')
                    candidate_metadata['samples'].append({'frame': candidate['frame'],
                        'simulation_time_seconds': candidate['simulation_time_seconds'],
                        'capability_status': candidate['capability_status'], 'sha256': candidate['sha256'],
                        'artifact': artifact_name})
            trigger_metadata['checkpoint_preflight_candidates'] = candidate_metadata
        preflight_anchor = None
        if self.align_preflight_anchor and checkpoint is None:
            preflight_anchor = select_preflight_window_anchor(
                preflight_metadata, preflight.get('report_bytes') if isinstance(preflight, dict) else None,
                frames, event['frame'], anchor_time, reason)
            trigger_metadata['preflight_anchor'] = preflight_anchor
        trigger = Trigger(event_id, run_id=run_id, frame_id=trigger_frame_id,
                          trigger_type=event['type'], evidence=event['evidence'],
                          metadata=trigger_metadata, artifacts=trigger_artifacts)
        window = EventWindow(uuid.uuid4().hex, trigger_id=event_id,
            frame_ids=[record.id for record in records if not record.metadata.get('placeholder')],
            requested_before_seconds=self.before, requested_after_seconds=self.after,
            actual_before_seconds=actual_before, actual_after_seconds=actual_after,
            status='complete' if reason is None else 'failed', reason=reason,
            metadata={'trigger_frame_time_seconds': anchor_time, 'dropped_frames': self.dropped_frames,
                      'raw_budget_dropped_frames': self.raw_budget_dropped_frames,
                      'raw_budget_bytes': self.max_raw_bytes, 'peak_raw_bytes': self.peak_raw_bytes})
        anchors = []
        if checkpoint_bytes is not None:
            checkpoint_frame = checkpoint_metadata['frame']
            checkpoint_frame_id = '{}:{}'.format(run_id, checkpoint_frame)
            captured = any(frame.number == checkpoint_frame for frame in frames)
            if not captured and not any(record.id == checkpoint_frame_id for record in records):
                records.append(Frame(checkpoint_frame_id, run_id=run_id, frame_number=checkpoint_frame,
                    simulation_time_seconds=checkpoint_metadata['simulation_time_seconds'], status='failed',
                    reason='checkpoint frame not captured in event window', metadata={'placeholder': True}))
            history = ['{}:{}'.format(run_id, frame.number) for frame in frames if frame.number < checkpoint_frame]
            artifact = self.store.put_artifact(checkpoint_bytes, 'application/json')
            anchor_reason = ('checkpoint frame not captured in event window' if not captured else
                             ('event window incomplete: ' + reason if reason else None))
            anchors.append(Anchor(uuid.uuid4().hex, trigger_id=event_id, frame_id=checkpoint_frame_id,
                observation_history=history, artifacts={'simulator_checkpoint': artifact},
                status='failed' if anchor_reason else 'pending', reason=anchor_reason,
                metadata={'selection': 'latest checkpoint before configured lookback',
                          'simulator_checkpoint': checkpoint_metadata,
                          'temporal_bev_captured': False, 'replay_verified': False}))
        elif preflight_anchor is not None:
            if 'frame' in preflight_anchor:
                selected_number = preflight_anchor['frame']
                history = ['{}:{}'.format(run_id, frame.number) for frame in frames if frame.number < selected_number]
                anchors.append(Anchor(uuid.uuid4().hex, trigger_id=event_id,
                    frame_id='{}:{}'.format(run_id, selected_number), observation_history=history,
                    status=preflight_anchor['status'], reason=preflight_anchor['reason'],
                    metadata={'selection': 'diagnostic preflight candidate; no simulator checkpoint',
                              'preflight_anchor': preflight_anchor,
                              'temporal_bev_captured': False, 'replay_verified': False}))
        elif checkpoint is None and anchor_time is not None and self.before > 0:
            target = anchor_time - self.before / 2
            candidates = [frame for frame in frames if frame.time < anchor_time]
            if candidates:
                selected = min(candidates, key=lambda frame: (abs(frame.time - target), frame.number))
                history = ['{}:{}'.format(run_id, frame.number) for frame in frames if frame.number < selected.number]
                anchors.append(Anchor(uuid.uuid4().hex, trigger_id=event_id,
                    frame_id='{}:{}'.format(run_id, selected.number), observation_history=history,
                    metadata={'selection': 'captured pre-trigger frame closest to window midpoint',
                              'temporal_bev_captured': False, 'replay_verified': False}))
        self.store.save(*(records + [trigger, window] + anchors))

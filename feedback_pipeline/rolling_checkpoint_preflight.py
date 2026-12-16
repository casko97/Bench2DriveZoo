"""Bounded, read-only capability samples for pre-trigger candidate frames."""
from collections import deque
import copy
import hashlib
import json
import math
import threading

from .checkpoint_preflight import _load_backend, inspect_backend


class RollingCheckpointPreflight:
    """Sample on the tick owner; queue callbacks without accessing CARLA.

    A sample is diagnostic evidence, not a simulator checkpoint. Selection
    uses the recorded trigger frame's time, not callback processing time.
    """
    def __init__(self, world, backend_path, emit, *, interval_frames=20,
                 lookback_seconds=1.0, max_history_frames=400,
                 max_report_bytes=8 * 1024 * 1024, max_pending_events=64,
                 scenario_inventory=None, retain_candidates=False, diagnostic_vehicle_sample=None,
                 diagnostic_sample_sink=None, diagnostic_retry_frames=0, diagnostic_traffic_lights_sample=None,
                 diagnostic_pdm_context=None):
        if any(type(v) is not int or v <= 0 for v in
               (interval_frames, max_history_frames, max_report_bytes, max_pending_events)):
            raise ValueError('rolling preflight limits must be positive integers')
        if isinstance(lookback_seconds, bool) or not isinstance(lookback_seconds, (int, float)) or \
                not math.isfinite(lookback_seconds) or lookback_seconds < 0:
            raise ValueError('lookback_seconds must be non-negative and finite')
        self.world, self.emit = world, emit
        if type(retain_candidates) is not bool:
            raise ValueError('retain_candidates must be a boolean')
        if retain_candidates and (max_history_frames > 400 or max_report_bytes > 8 * 1024 * 1024):
            raise ValueError('retained candidate limits exceed recorder bounds')
        self.retain_candidates = retain_candidates
        if scenario_inventory is not None and not callable(scenario_inventory):
            raise ValueError('scenario_inventory must be callable')
        self.scenario_inventory = scenario_inventory
        if diagnostic_vehicle_sample is not None and not callable(diagnostic_vehicle_sample):
            raise ValueError('diagnostic vehicle sampler must be callable')
        self.diagnostic_vehicle_sample = diagnostic_vehicle_sample
        if diagnostic_traffic_lights_sample is not None and not callable(diagnostic_traffic_lights_sample):
            raise ValueError('diagnostic traffic-light sampler must be callable')
        self.diagnostic_traffic_lights_sample = diagnostic_traffic_lights_sample
        if diagnostic_pdm_context is not None and not callable(diagnostic_pdm_context):
            raise ValueError('diagnostic PDM context observer must be callable')
        self.diagnostic_pdm_context = diagnostic_pdm_context
        if diagnostic_sample_sink is not None and not callable(diagnostic_sample_sink):
            raise ValueError('diagnostic sample sink must be callable')
        self.diagnostic_sample_sink = diagnostic_sample_sink
        if type(diagnostic_retry_frames) is not int or not 0 <= diagnostic_retry_frames <= 10:
            raise ValueError('diagnostic retry count must be between 0 and 10')
        if diagnostic_retry_frames and diagnostic_vehicle_sample is None:
            raise ValueError('diagnostic retries require a vehicle sampler')
        self.diagnostic_retry_frames = diagnostic_retry_frames
        self.diagnostic_retries_left = 0
        self.backend, self.identity = _load_backend(backend_path)
        self.interval_frames, self.lookback = interval_frames, float(lookback_seconds)
        self.max_history_frames, self.max_report_bytes = max_history_frames, max_report_bytes
        self.max_pending_events = max_pending_events
        self.times, self.frames, self.samples, self.pending = {}, deque(), deque(), deque()
        self.sample_bytes = 0
        self.first_frame = None
        self.failure = None
        self.closed = False
        self.observed_count = self.samples_taken = self.events_sampled = self.events_failed = 0
        self.lock = threading.RLock()

    def observe(self):
        """Read a snapshot and possibly inspect it; call on the tick owner."""
        with self.lock:
            if self.closed:
                raise RuntimeError('rolling preflight is closed')
            try:
                snapshot = self.world.get_snapshot()
                frame, time = snapshot.frame, snapshot.timestamp.elapsed_seconds
                if type(frame) is not int or frame < 0 or isinstance(time, bool) or \
                        not isinstance(time, (int, float)) or not math.isfinite(time):
                    raise ValueError('invalid world snapshot')
                if self.frames and (frame <= self.frames[-1] or time <= self.times[self.frames[-1]]):
                    raise ValueError('observed frames and timestamps must increase')
                if self.first_frame is None:
                    self.first_frame = frame
                self.frames.append(frame)
                self.times[frame] = float(time)
                self.observed_count += 1
                while len(self.frames) > self.max_history_frames:
                    del self.times[self.frames.popleft()]
                scheduled = (frame - self.first_frame) % self.interval_frames == 0
                if self.failure is None and (scheduled or self.diagnostic_retries_left > 0):
                    if scheduled:
                        self.diagnostic_retries_left = self.diagnostic_retry_frames
                    else:
                        self.diagnostic_retries_left -= 1
                    report = inspect_backend(self.backend, self.world)
                    if report['start_frame'] != frame:
                        raise RuntimeError('world advanced before the capability sample began')
                    envelope = {'schema': 'feedback-rolling-checkpoint-preflight-v1',
                                'backend': self.identity, 'candidate_frame': frame,
                                'candidate_time_seconds': float(time),
                                'checkpoint_capture_allowed': False, 'report': report}
                    if self.scenario_inventory is not None:
                        try:
                            observation = self.scenario_inventory()
                            if not isinstance(observation, dict):
                                raise ValueError('scenario inventory must be a dictionary')
                            observation['matches_candidate_frame'] = (
                                observation.get('start_frame') == frame and observation.get('end_frame') == frame)
                            envelope['scenario_tree_inventory'] = observation
                        except Exception as exc:
                            envelope['scenario_tree_inventory_error'] = '{}: {}'.format(type(exc).__name__, str(exc)[:300])
                    if self.diagnostic_vehicle_sample is not None:
                        try:
                            sample = self.diagnostic_vehicle_sample()
                            if (not isinstance(sample, dict) or sample.get('schema') != 'feedback-diagnostic-vehicle-checkpoints-v1' or
                                    sample.get('frame') != frame or sample.get('training_ready') is not False):
                                raise ValueError('invalid or out-of-frame diagnostic vehicle sample')
                            envelope['diagnostic_vehicle_checkpoints'] = sample
                            if sample.get('complete') is True:
                                self.diagnostic_retries_left = 0
                        except Exception as exc:
                            envelope['diagnostic_vehicle_checkpoint_error'] = '{}: {}'.format(type(exc).__name__, str(exc)[:300])
                        if self.world.get_snapshot().frame != frame:
                            raise RuntimeError('world advanced during diagnostic vehicle sampling')
                    if self.diagnostic_traffic_lights_sample is not None:
                        try:
                            sample = self.diagnostic_traffic_lights_sample()
                            if (not isinstance(sample, dict) or
                                    sample.get('schema') != 'feedback-diagnostic-traffic-lights-checkpoint-v1' or
                                    sample.get('frame') != frame or sample.get('training_ready') is not False):
                                raise ValueError('invalid or out-of-frame diagnostic traffic-light sample')
                            envelope['diagnostic_traffic_lights_checkpoint'] = sample
                        except Exception as exc:
                            envelope['diagnostic_traffic_lights_checkpoint_error'] = '{}: {}'.format(type(exc).__name__, str(exc)[:300])
                        if self.world.get_snapshot().frame != frame:
                            raise RuntimeError('world advanced during diagnostic traffic-light sampling')
                    if self.diagnostic_pdm_context is not None:
                        try:
                            context = self.diagnostic_pdm_context()
                            if not isinstance(context, dict) or context.get('scenario_state_validated') is not False:
                                raise ValueError('invalid diagnostic PDM context observation')
                            envelope['diagnostic_pdm_context'] = dict(context, observed_frame=frame)
                        except Exception as exc:
                            envelope['diagnostic_pdm_context_error'] = '{}: {}'.format(type(exc).__name__, str(exc)[:300])
                        if self.world.get_snapshot().frame != frame:
                            raise RuntimeError('world advanced during diagnostic PDM context observation')
                    raw = (json.dumps(envelope, sort_keys=True, allow_nan=False) + '\n').encode('utf-8')
                    if len(raw) > self.max_report_bytes:
                        raise ValueError('capability sample exceeds rolling byte budget')
                    if self.diagnostic_sample_sink is not None:
                        self.diagnostic_sample_sink(envelope, raw)
                    self.samples.append((frame, float(time), report['status'], raw))
                    self.sample_bytes += len(raw)
                    self.samples_taken += 1
                while self.samples and (self.samples[0][0] < self.frames[0] or
                                        self.sample_bytes > self.max_report_bytes):
                    self.sample_bytes -= len(self.samples.popleft()[3])
            except Exception as exc:
                self.failure = '{}: {}'.format(type(exc).__name__, exc)
            self._drain()

    def trigger(self, event):
        """Queue an accepted trigger from any thread without reading CARLA."""
        if not isinstance(event, dict) or type(event.get('frame')) is not int or event['frame'] < 0:
            raise ValueError('event must contain a non-negative integer frame')
        with self.lock:
            if self.closed:
                raise RuntimeError('rolling preflight is closed')
            event = copy.deepcopy(event)
            if len(self.pending) >= self.max_pending_events:
                self._emit_failed(event, 'pending preflight event limit reached')
            else:
                self.pending.append(event)
                self._drain()

    def _drain(self):
        pending, self.pending = self.pending, deque()
        while pending:
            event = pending.popleft()
            if self.failure is not None:
                self._emit_failed(event, 'preflight sampling failed: ' + self.failure)
                continue
            if not self.frames or event['frame'] > self.frames[-1]:
                self.pending.append(event)
                continue
            event_time = self.times.get(event['frame'])
            if event_time is None:
                self._emit_failed(event, 'trigger frame is outside observed timing history')
                continue
            samples = [sample for sample in self.samples if sample[0] <= event['frame'] and
                       sample[1] <= event_time - self.lookback + 1e-9]
            if not samples:
                self._emit_failed(event, 'no retained candidate meets the requested lookback')
                continue
            selection = 'latest_eligible'
            if self.diagnostic_vehicle_sample is not None:
                complete = [sample for sample in samples if
                            json.loads(sample[3]).get('diagnostic_vehicle_checkpoints', {}).get('complete') is True]
                if complete:
                    samples_for_selection = complete
                    selection = 'latest_eligible_complete_vehicle_sample'
                else:
                    samples_for_selection = samples
                    selection = 'latest_eligible_no_complete_vehicle_sample'
            else:
                samples_for_selection = samples
            frame, time, status, raw = samples_for_selection[-1]
            event['_preflight'] = {'status': 'sampled', 'frame': frame,
                'simulation_time_seconds': time, 'trigger_time_seconds': event_time,
                'actual_before_seconds': event_time - time, 'capability_status': status,
                'selection_policy': selection,
                'checkpoint_capture_allowed': False,
                'sha256': hashlib.sha256(raw).hexdigest(), 'report_bytes': raw}
            if self.retain_candidates:
                event['_preflight_candidates'] = {'schema': 'feedback-retained-preflight-candidates-v1',
                    'samples': [{'frame': n, 'simulation_time_seconds': t, 'capability_status': state,
                                 'sha256': hashlib.sha256(data).hexdigest(), 'report_bytes': data}
                                for n, t, state, data in samples],
                    'history_is_bounded': True, 'checkpoint_capture_allowed': False}
            self.emit(event)
            self.events_sampled += 1

    def _emit_failed(self, event, reason):
        event['_preflight'] = {'status': 'failed', 'reason': reason, 'checkpoint_capture_allowed': False}
        self.emit(event)
        self.events_failed += 1

    def close(self):
        with self.lock:
            if self.closed:
                return self._summary()
            self.closed = True
            while self.pending:
                self._emit_failed(self.pending.popleft(), 'route ended before trigger frame was observed')
            return self._summary()

    def latest_report_bytes(self):
        """Return the latest retained diagnostic report, if any."""
        with self.lock:
            return self.samples[-1][3] if self.samples else None

    def _summary(self):
        return {'observed_frames': self.observed_count, 'samples_taken': self.samples_taken,
                'retained_samples': len(self.samples), 'retained_report_bytes': self.sample_bytes,
                'events_sampled': self.events_sampled, 'events_failed': self.events_failed,
                'sampling_error': self.failure, 'interval_frames': self.interval_frames,
                'lookback_seconds': self.lookback, 'retain_candidates': self.retain_candidates,
                'checkpoint_capture_allowed': False}

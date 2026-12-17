"""Bounded full-resolution diagnostic capture; never creates training records."""
import hashlib
import json
from pathlib import Path
import queue
import threading
import time

from .carla_windows import plain
from .replay_candidate_images import CAMERAS
from .saved_images import encode


def diagnostic_capture_start(first_available, boundary, include_lidar):
    """Keep the preceding half-sweep needed by the first 10 Hz LiDAR sample."""
    if type(first_available) is not int or type(boundary) is not int or type(include_lidar) is not bool:
        raise ValueError('invalid diagnostic capture start')
    return max(first_available, boundary - (21 if include_lidar else 20))


def diagnostic_frame_markers(records, boundary):
    """Map video frames and pre-video source-control frames without fabricating video."""
    if type(boundary) is not int:
        raise ValueError('invalid diagnostic boundary')
    markers = {}
    for row in records:
        if row.get('kind') != 'diagnostic_pdm_video_frame':
            continue
        frame = row.get('frame')
        if type(frame) is not int or frame in markers:
            raise ValueError('duplicate or invalid diagnostic video frame')
        markers[frame] = row
    seen = set()
    for row in records:
        if row.get('kind') != 'replayed_control':
            continue
        frame, source = row.get('frame'), row.get('source_frame')
        if type(frame) is not int or type(source) is not int or frame in seen:
            raise ValueError('duplicate or invalid replayed-control frame')
        seen.add(frame)
        if source >= boundary:
            raise ValueError('replayed control at or after diagnostic boundary')
        if frame in markers:
            if markers[frame].get('source_frame') != source or markers[frame].get('policy') != 'recorded_source_control':
                raise ValueError('video and replay frame markers disagree')
        else:
            markers[frame] = {'frame': frame, 'source_frame': source, 'policy': 'recorded_source_control'}
    return markers


def diagnostic_sample_rows(rows, boundary):
    """Select 10 Hz samples aligned to the boundary, excluding the extra sweep."""
    if type(boundary) is not int:
        raise ValueError('invalid diagnostic boundary')
    return [row for row in rows if row['source_frame'] >= boundary - 20 and
            (row['source_frame'] - boundary) % 2 == 0]


class DiagnosticMulticameraCapture:
    def __init__(self, path, first_source_frame, last_source_frame, boundary, queue_frames=3, timeout=30.,
                 include_lidar=False, jpeg=False):
        if (any(type(v) is not int for v in (first_source_frame, last_source_frame, boundary, queue_frames)) or
                not first_source_frame <= boundary <= last_source_frame or queue_frames < 1 or timeout <= 0):
            raise ValueError('invalid diagnostic capture bounds')
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=False)
        self.first, self.last, self.boundary = first_source_frame, last_source_frame, boundary
        if type(include_lidar) is not bool:
            raise ValueError('include_lidar must be a Boolean')
        self.include_lidar, self.jpeg = include_lidar, jpeg
        self.expected = last_source_frame - first_source_frame + 1
        self.queue, self.timeout = queue.Queue(queue_frames), timeout
        self.error, self.accepted, self.written, self.closed = None, 0, 0, False
        self.previous_target = None
        self.thread = threading.Thread(target=self._write, name='diagnostic-camera-writer', daemon=True)
        self.thread.start()

    def _enqueue(self, item):
        deadline = time.monotonic() + self.timeout
        while True:
            if self.error is not None:
                raise RuntimeError('diagnostic camera writer failed: {}'.format(self.error))
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('diagnostic camera writer backpressure timed out')
            try:
                self.queue.put(item, timeout=min(.1, remaining))
                return
            except queue.Full:
                continue

    def capture(self, source_frame, target_frame, simulation_time, input_data, command, camera_poses):
        if self.closed:
            raise RuntimeError('diagnostic capture is closed')
        if not self.first <= source_frame <= self.last:
            return False
        if source_frame != self.first + self.accepted:
            raise ValueError('diagnostic source frame is missing or out of sequence')
        if type(target_frame) is not int or (self.previous_target is not None and target_frame != self.previous_target + 1):
            raise ValueError('diagnostic target frame is missing or out of sequence')
        cameras = {}
        for name in CAMERAS:
            frame, image = input_data[name]
            if frame != target_frame:
                raise ValueError('diagnostic camera frame mismatch: {}'.format(name))
            cameras[name] = image.copy()
        lidar = None
        if self.include_lidar:
            from .lidar_capture import validate_lidar_points
            frame, points = input_data['LIDAR_TOP']
            if frame != target_frame:
                raise ValueError('diagnostic LiDAR frame mismatch')
            lidar = validate_lidar_points(points).copy()
        navigation = {}
        for name in ('GPS', 'IMU', 'SPEED'):
            frame, value = input_data[name]
            if frame != target_frame:
                raise ValueError('diagnostic navigation frame mismatch: {}'.format(name))
            navigation[name] = {'frame': frame, 'value': plain(value)}
        row = {'source_frame': source_frame, 'target_frame': target_frame, 'simulation_time_seconds': simulation_time,
               'policy': 'pdm' if source_frame >= self.boundary else 'recorded_source_control',
               'wrapper_submitted_command': plain(command), 'navigation': navigation,
               'camera_pose_observations': camera_poses, 'training_ready': False}
        self._enqueue((row, cameras, lidar))
        self.accepted += 1
        self.previous_target = target_frame
        return True

    def _write(self):
        kind, suffix = ('jpeg', 'jpg') if self.jpeg else ('png', 'png')
        try:
            with (self.path / 'frames.jsonl').open('x', encoding='utf-8') as stream:
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    row, cameras, lidar = item
                    row['cameras'] = {}
                    for name, image in cameras.items():
                        data = encode(image, self.jpeg)
                        filename = '{:08d}_{}.{}'.format(row['source_frame'], name, suffix)
                        with (self.path / filename).open('xb') as out:
                            out.write(data)
                        row['cameras'][name] = {'file': filename, 'sensor_frame': row['target_frame'],
                            'shape': list(image.shape), 'dtype': str(image.dtype),
                            'raw_sha256': hashlib.sha256(image.tobytes()).hexdigest(),
                            kind + '_sha256': hashlib.sha256(data).hexdigest()}
                    if lidar is not None:
                        from .lidar_capture import encode_lidar_points
                        data = encode_lidar_points(lidar)
                        filename = '{:08d}_LIDAR_TOP.npy'.format(row['source_frame'])
                        with (self.path / filename).open('xb') as out:
                            out.write(data)
                        row['lidar'] = {'file': filename, 'sensor_frame': row['target_frame'],
                                        'shape': list(lidar.shape), 'dtype': str(lidar.dtype),
                                        'raw_sha256': hashlib.sha256(lidar.tobytes()).hexdigest(),
                                        'npy_sha256': hashlib.sha256(data).hexdigest()}
                    stream.write(json.dumps(row, sort_keys=True, allow_nan=False) + '\n')
                    stream.flush()
                    self.written += 1
        except Exception as exc:
            self.error = '{}: {}'.format(type(exc).__name__, exc)

    def end_here(self):
        """Accept the frames so far as the complete range, when the run ends before its limit."""
        self.last, self.expected = self.first + self.accepted - 1, self.accepted

    def close(self):
        if self.closed:
            raise RuntimeError('diagnostic capture already closed')
        self.closed = True
        try:
            if self.thread.is_alive():
                self._enqueue(None)
            self.thread.join(timeout=self.timeout)
            if self.thread.is_alive():
                raise TimeoutError('diagnostic camera writer did not finish')
            if self.error is not None:
                raise RuntimeError('diagnostic camera writer failed: {}'.format(self.error))
            if self.accepted != self.expected or self.written != self.expected:
                raise RuntimeError('diagnostic camera capture incomplete: {}/{} frames'.format(self.written, self.expected))
            summary = {'schema': 'feedback-diagnostic-multicamera-v1', 'status': 'complete',
                       'training_ready': False, 'first_source_frame': self.first, 'last_source_frame': self.last,
                       'boundary_source_frame': self.boundary, 'frames': self.written,
                       'includes_lidar': self.include_lidar,
                       'scope': 'diagnostic camera inputs, not an accepted event or training dataset'}
            with (self.path / 'summary.json').open('x', encoding='utf-8') as stream:
                json.dump(summary, stream, indent=2, allow_nan=False)
                stream.write('\n')
            return summary
        finally:
            self.closed = True

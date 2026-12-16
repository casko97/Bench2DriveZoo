"""Bounded frame-aligned RGB recording for a dedicated controlled CARLA probe."""
import hashlib
import json
import copy
import math
from pathlib import Path
import queue
import re
import threading
import time


CAMERAS = {
    'front': {'x': 1.5, 'y': 0., 'z': 2.4, 'pitch': 0., 'yaw': 0., 'roll': 0.},
    'overhead': {'x': -3., 'y': 0., 'z': 14., 'pitch': -90., 'yaw': 0., 'roll': 0.},
}


def default_camera_configs():
    return {name: {'pose': copy.deepcopy(pose), 'width': 640, 'height': 360, 'fov': 80, 'sensor_tick': .05}
            for name, pose in CAMERAS.items()}


def validate_camera_configs(configs):
    if not isinstance(configs, dict) or not 1 <= len(configs) <= 7:
        raise ValueError('expected one to seven camera configurations')
    for name, spec in configs.items():
        if not isinstance(name, str) or re.fullmatch(r'[A-Za-z0-9_]+', name) is None:
            raise ValueError('invalid camera name')
        if (not isinstance(spec, dict) or set(spec) != {'pose', 'width', 'height', 'fov', 'sensor_tick'} or
                type(spec['width']) is not int or not 1 <= spec['width'] <= 1600 or
                type(spec['height']) is not int or not 1 <= spec['height'] <= 900):
            raise ValueError('invalid camera configuration')
        if (type(spec['fov']) not in (int, float) or not math.isfinite(spec['fov']) or not 1 <= spec['fov'] < 180 or
                type(spec['sensor_tick']) not in (int, float) or not math.isfinite(spec['sensor_tick']) or
                spec['sensor_tick'] not in (0., .05)):
            raise ValueError('invalid camera field of view or cadence')
        pose = spec['pose']
        if (not isinstance(pose, dict) or set(pose) != {'x', 'y', 'z', 'pitch', 'yaw', 'roll'} or
                any(type(value) not in (int, float) or not math.isfinite(value) for value in pose.values())):
            raise ValueError('invalid camera pose')
    return copy.deepcopy(configs)


class ControlledCameraCapture:
    """Record actual camera callbacks; image writing happens off the tick thread."""
    def __init__(self, world, ego, carla, output, capture_metadata=False, camera_configs=None,
                 capture_arrival_time=False):
        self.world, self.output = world, Path(output)
        self.capture_metadata = capture_metadata
        self.capture_arrival_time = capture_arrival_time
        if capture_arrival_time and not capture_metadata:
            raise ValueError('arrival time capture requires sensor metadata')
        self.wait_for_writes = camera_configs is not None
        self.configs = validate_camera_configs(default_camera_configs() if camera_configs is None else camera_configs)
        self.names = tuple(self.configs)
        self.output.mkdir(parents=True, exist_ok=False)
        self.sensors, self.queues, self.workers = {}, {}, {}
        self.targets, self.errors, self.saved = [], [], {name: set() for name in self.names}
        self.deferred = False
        self.lock, self.closed = threading.Lock(), False
        self.ready = threading.Condition(self.lock)
        self.received = {name: {} for name in self.names}
        self.pixel_hashes = {name: {} for name in self.names}
        self.conflicting = {name: set() for name in self.names}
        self.duplicate_hashes = {name: {} for name in self.names}
        self.measurement_metadata = {name: {} for name in self.names}
        try:
            for name, spec in self.configs.items():
                pose = spec['pose']
                (self.output / name).mkdir()
                (self.output / (name + '_duplicates')).mkdir()
                bp = world.get_blueprint_library().find('sensor.camera.rgb')
                for key, value in {'image_size_x': spec['width'], 'image_size_y': spec['height'],
                                   'fov': spec['fov'], 'sensor_tick': spec['sensor_tick']}.items():
                    bp.set_attribute(key, str(value))
                transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                    carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
                sensor = world.spawn_actor(bp, transform, attach_to=ego)
                self.sensors[name] = sensor
                q = queue.Queue(maxsize=256 if camera_configs is None else 16)
                self.queues[name] = q
                worker = threading.Thread(target=self._write, args=(name, q), daemon=True)
                self.workers[name] = worker
                worker.start()
                def callback(image, label=name, target=q):
                    try:
                        arrival_ns = time.monotonic_ns() if self.capture_arrival_time else None
                        digest = hashlib.sha256(image.raw_data).digest()
                        if self.capture_metadata:
                            transform = image.transform
                            metadata = {'timestamp': float(image.timestamp),
                                'location': [transform.location.x, transform.location.y, transform.location.z],
                                'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]}
                            if self.capture_arrival_time:
                                metadata['arrival_monotonic_ns'] = arrival_ns
                    except Exception as exc:
                        with self.lock:
                            self.errors.append({'camera': label, 'frame': image.frame, 'error': str(exc)})
                        return
                    with self.ready:
                        counts = self.received[label]
                        counts[image.frame] = counts.get(image.frame, 0) + 1
                        occurrence = counts[image.frame]
                        previous = self.pixel_hashes[label].setdefault(image.frame, digest)
                        if self.capture_metadata:
                            prior_metadata = self.measurement_metadata[label].setdefault(image.frame, metadata)
                            if {k: v for k, v in prior_metadata.items() if k != 'arrival_monotonic_ns'} != {
                                    k: v for k, v in metadata.items() if k != 'arrival_monotonic_ns'}:
                                self.conflicting[label].add(image.frame)
                        if occurrence > 1:
                            self.duplicate_hashes[label].setdefault(image.frame, []).append(digest.hex())
                        if previous != digest:
                            self.conflicting[label].add(image.frame)
                        self.ready.notify_all()
                    try:
                        target.put_nowait((image, occurrence))
                    except queue.Full:
                        with self.lock:
                            self.errors.append({'camera': label, 'frame': image.frame, 'error': 'queue full'})
                sensor.listen(callback)
        except Exception:
            self.close()
            raise

    def _write(self, name, images):
        while True:
            item = images.get()
            try:
                if item is None:
                    return
                image, occurrence = item
                frame = image.frame
                path = (self.output / name / ('%010d.png' % frame) if occurrence == 1 else
                        self.output / (name + '_duplicates') / ('%010d_%03d.png' % (frame, occurrence)))
                if path.exists():
                    raise RuntimeError('duplicate output path')
                image.save_to_disk(str(path))
                if not path.is_file():
                    raise RuntimeError('camera image was not written')
                if occurrence == 1:
                    with self.ready:
                        self.saved[name].add(frame)
                        self.ready.notify_all()
            except Exception as exc:
                with self.ready:
                    self.errors.append({'camera': name, 'error': str(exc)})
                    self.ready.notify_all()
            finally:
                images.task_done()

    def observe(self, snapshot, phase, *, wait_for_frame=True):
        frame = snapshot.frame
        if phase not in ('prefix', 'continuation') or (self.targets and frame != self.targets[-1]['frame'] + 1):
            raise ValueError('invalid phase or nonconsecutive camera target frame')
        self.targets.append({'frame': frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds, 'phase': phase})
        if not wait_for_frame:
            self.deferred = True
            return
        deadline = time.monotonic() + 10.
        with self.ready:
            while any(not self.received[name].get(frame) for name in self.names):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    missing = [name for name in self.names if not self.received[name].get(frame)]
                    raise RuntimeError('camera timeout waiting for frame {}: {}'.format(frame, missing))
                self.ready.wait(remaining)
            if self.wait_for_writes:
                while any(frame not in self.saved[name] for name in self.names):
                    if self.errors:
                        raise RuntimeError('camera writer failed: ' + str(self.errors[:3]))
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        missing = [name for name in self.names if frame not in self.saved[name]]
                        raise RuntimeError('camera writer timeout for frame {}: {}'.format(frame, missing))
                    self.ready.wait(remaining)

    def wait_capacity(self, limit=4, timeout=60.):
        deadline = time.monotonic() + timeout
        with self.ready:
            while any(q.qsize() > limit for q in self.queues.values()) and not self.errors:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('camera writer queues did not drain')
                self.ready.wait(remaining)
            if self.errors:
                raise RuntimeError('camera writer failed: ' + str(self.errors[:3]))

    def wait_received(self, frame, timeout=30.):
        deadline = time.monotonic() + timeout
        with self.ready:
            while any(not self.received[name].get(frame) for name in self.names) and not self.errors:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('camera callbacks missing for frame {}'.format(frame))
                self.ready.wait(remaining)
            if self.errors:
                raise RuntimeError('camera capture failed: ' + str(self.errors[:3]))

    def finish(self, post_sequence_flush_ticks=0):
        if not isinstance(post_sequence_flush_ticks, int) or post_sequence_flush_ticks < 0:
            raise ValueError('post_sequence_flush_ticks must be a nonnegative integer')
        if not self.targets:
            raise ValueError('no target frames')
        if self.deferred:
            deadline = time.monotonic() + 120.
            with self.ready:
                while any(row['frame'] not in self.saved[name] for row in self.targets for name in self.names):
                    if self.errors:
                        raise RuntimeError('camera writer failed: ' + str(self.errors[:3]))
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('deferred camera frames did not arrive')
                    self.ready.wait(remaining)
        self.close()
        diagnostics = {'target_frames': [row['frame'] for row in self.targets], 'errors': self.errors,
                       'cameras': {name: {
                           'missing_targets': [row['frame'] for row in self.targets
                                               if not self.received[name].get(row['frame'])],
                           'conflicting_targets': sorted(self.conflicting[name].intersection(
                               row['frame'] for row in self.targets)),
                           'duplicate_raw_sha256': {str(frame): {'first': self.pixel_hashes[name][frame].hex(),
                               'later': digests} for frame, digests in self.duplicate_hashes[name].items()}}
                           for name in self.names}}
        (self.output / 'diagnostics.json').write_text(json.dumps(diagnostics, indent=2, allow_nan=False) + '\n')
        if self.errors:
            raise RuntimeError('camera capture failed: ' + str(self.errors[:3]))
        frames = []
        for target in self.targets:
            files = {}
            for name in self.names:
                frame = target['frame']
                if not self.received[name].get(frame) or frame in self.conflicting[name]:
                    raise RuntimeError('{} conflicting or missing target frame {}'.format(name, frame))
                if frame not in self.saved[name]:
                    raise RuntimeError('{} missing target frame {}'.format(name, frame))
                path = self.output / name / ('%010d.png' % frame)
                files[name] = {'path': str(path.relative_to(self.output)),
                               'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
                if self.capture_metadata:
                    files[name]['measurement_metadata'] = self.measurement_metadata[name][frame]
            frames.append({**target, 'images': files})
        def common_value(field):
            values = {spec[field] for spec in self.configs.values()}
            return next(iter(values)) if len(values) == 1 else None
        manifest = {'scope': 'controlled camera observations, not a sensor checkpoint',
                    'width': common_value('width'), 'height': common_value('height'),
                    'fov': common_value('fov'), 'sensor_tick': common_value('sensor_tick'),
                    'frame_association': 'CARLA reported frame IDs; capture-time alignment not independently verified',
                    'cameras': {name: spec['pose'] for name, spec in self.configs.items()},
                    'camera_configurations': self.configs, 'frames': frames,
                    'post_sequence_flush_ticks': post_sequence_flush_ticks,
                    'identical_duplicate_callbacks': {name: sum(max(self.received[name].get(row['frame'], 0) - 1, 0)
                                                               for row in self.targets) for name in self.names}}
        (self.output / 'manifest.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n')
        return manifest

    def close(self):
        if self.closed:
            return
        self.closed = True
        for name, sensor in self.sensors.items():
            try:
                sensor.stop()
                sensor.destroy()
            except Exception as exc:
                with self.lock:
                    self.errors.append({'camera': name, 'error': str(exc)})
        for name, images in self.queues.items():
            images.put(None)
        for name, worker in self.workers.items():
            worker.join(timeout=120)
            if worker.is_alive():
                with self.lock:
                    self.errors.append({'camera': name, 'error': 'writer did not stop'})

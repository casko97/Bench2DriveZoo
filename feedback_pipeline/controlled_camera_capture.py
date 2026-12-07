"""Bounded frame-aligned RGB recording for a dedicated controlled CARLA probe."""
import hashlib
import json
from pathlib import Path
import queue
import threading
import time


CAMERAS = {
    'front': {'x': 1.5, 'y': 0., 'z': 2.4, 'pitch': 0., 'yaw': 0., 'roll': 0.},
    'overhead': {'x': -3., 'y': 0., 'z': 14., 'pitch': -90., 'yaw': 0., 'roll': 0.},
}


class ControlledCameraCapture:
    """Record actual camera callbacks; image writing happens off the tick thread."""
    def __init__(self, world, ego, carla, output, capture_metadata=False):
        self.world, self.output = world, Path(output)
        self.capture_metadata = capture_metadata
        self.output.mkdir(parents=True, exist_ok=False)
        self.sensors, self.queues, self.workers = {}, {}, {}
        self.targets, self.errors, self.saved = [], [], {name: set() for name in CAMERAS}
        self.lock, self.closed = threading.Lock(), False
        self.ready = threading.Condition(self.lock)
        self.received = {name: {} for name in CAMERAS}
        self.pixel_hashes = {name: {} for name in CAMERAS}
        self.conflicting = {name: set() for name in CAMERAS}
        self.duplicate_hashes = {name: {} for name in CAMERAS}
        self.measurement_metadata = {name: {} for name in CAMERAS}
        try:
            for name, pose in CAMERAS.items():
                (self.output / name).mkdir()
                (self.output / (name + '_duplicates')).mkdir()
                bp = world.get_blueprint_library().find('sensor.camera.rgb')
                for key, value in {'image_size_x': '640', 'image_size_y': '360', 'fov': '80', 'sensor_tick': '0.05'}.items():
                    bp.set_attribute(key, value)
                transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
                    carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
                sensor = world.spawn_actor(bp, transform, attach_to=ego)
                self.sensors[name] = sensor
                q = queue.Queue(maxsize=256)
                self.queues[name] = q
                worker = threading.Thread(target=self._write, args=(name, q), daemon=True)
                self.workers[name] = worker
                worker.start()
                def callback(image, label=name, target=q):
                    try:
                        digest = hashlib.sha256(image.raw_data).digest()
                        if self.capture_metadata:
                            transform = image.transform
                            metadata = {'timestamp': float(image.timestamp),
                                'location': [transform.location.x, transform.location.y, transform.location.z],
                                'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]}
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
                            if prior_metadata != metadata:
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
                    with self.lock:
                        self.saved[name].add(frame)
            except Exception as exc:
                with self.lock:
                    self.errors.append({'camera': name, 'error': str(exc)})
            finally:
                images.task_done()

    def observe(self, snapshot, phase):
        frame = snapshot.frame
        if phase not in ('prefix', 'continuation') or (self.targets and frame != self.targets[-1]['frame'] + 1):
            raise ValueError('invalid phase or nonconsecutive camera target frame')
        self.targets.append({'frame': frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds, 'phase': phase})
        deadline = time.monotonic() + 10.
        with self.ready:
            while any(not self.received[name].get(frame) for name in CAMERAS):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    missing = [name for name in CAMERAS if not self.received[name].get(frame)]
                    raise RuntimeError('camera timeout waiting for frame {}: {}'.format(frame, missing))
                self.ready.wait(remaining)

    def finish(self):
        if not self.targets:
            raise ValueError('no target frames')
        self.close()
        diagnostics = {'target_frames': [row['frame'] for row in self.targets], 'errors': self.errors,
                       'cameras': {name: {
                           'missing_targets': [row['frame'] for row in self.targets
                                               if not self.received[name].get(row['frame'])],
                           'conflicting_targets': sorted(self.conflicting[name].intersection(
                               row['frame'] for row in self.targets)),
                           'duplicate_raw_sha256': {str(frame): {'first': self.pixel_hashes[name][frame].hex(),
                               'later': digests} for frame, digests in self.duplicate_hashes[name].items()}}
                           for name in CAMERAS}}
        (self.output / 'diagnostics.json').write_text(json.dumps(diagnostics, indent=2, allow_nan=False) + '\n')
        if self.errors:
            raise RuntimeError('camera capture failed: ' + str(self.errors[:3]))
        frames = []
        for target in self.targets:
            files = {}
            for name in CAMERAS:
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
        manifest = {'scope': 'controlled camera observations, not a sensor checkpoint',
                    'width': 640, 'height': 360, 'fov': 80, 'sensor_tick': 0.05,
                    'frame_association': 'CARLA reported frame IDs; capture-time alignment not independently verified',
                    'cameras': CAMERAS, 'frames': frames, 'post_sequence_flush_ticks': 0,
                    'identical_duplicate_callbacks': {name: sum(max(self.received[name].get(row['frame'], 0) - 1, 0)
                                                               for row in self.targets) for name in CAMERAS}}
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

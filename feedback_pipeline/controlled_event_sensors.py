"""Bounded real sensor capture around a controlled reconstruction boundary."""
import hashlib
import json
from pathlib import Path
import queue
import threading
import time

from .benchmark_common_start import CAMERAS
from .lidar_capture import collector_lidar_spec, collector_lidar_attributes


class ControlledEventSensors:
    def __init__(self, path, candidate_target_frame, candidate_source_frame, candidate_original_frame, camera_specs,
                 include_lidar=True, include_navigation=False, lidar_phase_delay_ticks=0, phase_reference=None,
                 post_only=False):
        self.path = Path(path)
        self.path.mkdir(parents=True, exist_ok=False)
        self.candidate_target = candidate_target_frame
        self.candidate_source = candidate_source_frame
        self.candidate_original = candidate_original_frame
        if type(post_only) is not bool:
            raise ValueError('post_only must be a Boolean')
        if post_only and phase_reference is not None:
            raise ValueError('post-only capture has no pre-boundary LiDAR phase reference')
        self.post_only = post_only
        if type(include_lidar) is not bool:
            raise ValueError('include_lidar must be a Boolean')
        self.include_lidar = include_lidar
        if type(include_navigation) is not bool:
            raise ValueError('include_navigation must be a Boolean')
        self.include_navigation = include_navigation
        if type(lidar_phase_delay_ticks) is not int or lidar_phase_delay_ticks not in (0, 1):
            raise ValueError('unsupported LiDAR phase delay')
        self.lidar_phase_delay_ticks = lidar_phase_delay_ticks
        if phase_reference is not None and (not include_lidar or lidar_phase_delay_ticks):
            raise ValueError('automatic LiDAR phase selection requires two undelayed configurations')
        self.phase_reference = phase_reference
        self.phase_reference_frame = candidate_target_frame-22 if phase_reference is not None else None
        self.phase_candidates, self.phase_selection, self.phase_sensors = {}, None, []
        self.phase_first_frame = None
        self.phase_latest_frame = None
        self.camera_specs = [x for x in camera_specs if x.get('id') in CAMERAS]
        if len(self.camera_specs) != len(CAMERAS) or {x['id'] for x in self.camera_specs} != set(CAMERAS):
            raise ValueError('incomplete camera specifications')
        self.camera_frames = set(range(candidate_target_frame + (2 if post_only else -20), candidate_target_frame+61, 2))
        # Retain the preceding half-sweep for the first 10 Hz merged sample.
        self.lidar_frames = set(range(candidate_target_frame + (1 if post_only else -21),
                                      candidate_target_frame + (62 if post_only else 61)))
        if min(self.lidar_frames) < 0:
            raise ValueError('insufficient pre-boundary frame numbers')
        self.expected = {(name, frame) for name in CAMERAS for frame in self.camera_frames}
        if include_lidar:
            self.expected.update(('LIDAR_TOP', frame) for frame in self.lidar_frames)
        if include_navigation:
            self.expected.update((name, frame) for name in ('GPS', 'IMU') for frame in self.lidar_frames)
        self.queue = queue.Queue(maxsize=64)
        self.condition = threading.Condition()
        self.seen, self.saved, self.errors = set(), {}, []
        self.navigation_lifecycle_frames = {'GPS': [], 'IMU': []}
        self.navigation_runtime = {}
        self.sensor, self.gnss_sensor, self.closed = None, None, False
        self.thread = threading.Thread(target=self._writer, name='controlled-event-sensor-writer', daemon=True)
        self.thread.start()

    def start_lidar(self, world, carla, ego, phase_index=None):
        if not self.include_lidar:
            raise ValueError('LiDAR disabled for this diagnostic capture')
        spec = collector_lidar_spec()
        bp = world.get_blueprint_library().find(spec['type'])
        for key, value in collector_lidar_attributes({}).items():
            bp.set_attribute(key, str(value))
        # In a fixed 20 Hz world, zero means every tick and avoids a sensor
        # scheduler phase occasionally skipping a frame after late spawn.
        bp.set_attribute('sensor_tick', '0.0' if self.post_only else '0.05')
        bp.set_attribute('noise_seed', '0')
        pose = carla.Transform(carla.Location(x=spec['x'], y=spec['y'], z=spec['z']),
                               carla.Rotation(pitch=spec['pitch'], yaw=spec['yaw'], roll=spec['roll']))
        sensor = world.spawn_actor(bp, pose, attach_to=ego)
        if self.phase_reference is None:
            if phase_index is not None or self.sensor is not None:
                raise ValueError('unexpected duplicate LiDAR')
            self.sensor = sensor
            sensor.listen(lambda data: self._capture('LIDAR_TOP', data))
        else:
            if phase_index not in (0, 1) or len(self.phase_sensors) != phase_index:
                sensor.destroy()
                raise ValueError('LiDAR phase sensors must start in order')
            self.phase_sensors.append(sensor)
            sensor.listen(lambda data, index=phase_index: self._phase_callback(index, data))

    @staticmethod
    def _phase_histogram(raw):
        import numpy as np
        points = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
        if not len(points) or not np.isfinite(points).all():
            raise ValueError('invalid phase reference points')
        angles = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
        return np.histogram(angles, bins=np.linspace(-180., 180., 13))[0].astype(float)

    def _phase_callback(self, index, data):
        if index == 0:
            with self.condition:
                if self.phase_first_frame is None:
                    self.phase_first_frame = data.frame
                self.phase_latest_frame = data.frame
                self.condition.notify_all()
        if data.frame == self.phase_reference_frame:
            try:
                import numpy as np
                histogram = self._phase_histogram(bytes(data.raw_data))
                with self.condition:
                    if index in self.phase_candidates:
                        raise ValueError('duplicate phase reference')
                    self.phase_candidates[index] = histogram
                    if len(self.phase_candidates) == 2:
                        reference = self._phase_histogram(self.phase_reference)
                        scores = [float(np.dot(reference, self.phase_candidates[i]) /
                                        (np.linalg.norm(reference) * np.linalg.norm(self.phase_candidates[i]))) for i in (0, 1)]
                        selected = int(np.argmax(scores))
                        equivalent = (min(scores) >= .95 and float(np.dot(self.phase_candidates[0], self.phase_candidates[1]) /
                                      (np.linalg.norm(self.phase_candidates[0]) * np.linalg.norm(self.phase_candidates[1]))) >= .99)
                        if scores[selected] < .6 or (scores[selected] - scores[1-selected] < .3 and not equivalent):
                            raise ValueError('LiDAR phase comparison is ambiguous: scores={}'.format(scores))
                        self.phase_selection = {'selected_sensor': selected, 'scores': scores,
                            'equivalent_matching_candidates': equivalent,
                            'reference_target_frame': data.frame, 'reference_bins': reference.astype(int).tolist(),
                            'candidate_bins': [self.phase_candidates[i].astype(int).tolist() for i in (0, 1)]}
                    self.condition.notify_all()
            except Exception as exc:
                with self.condition:
                    self.errors.append('LiDAR phase selection: {}'.format(exc))
                    self.condition.notify_all()
        if self.phase_selection is not None and self.phase_selection['selected_sensor'] == index:
            self._capture('LIDAR_TOP', data)

    def wait_phase_selection(self, timeout=30.):
        if self.phase_reference is None:
            return
        deadline = time.monotonic() + timeout
        with self.condition:
            while self.phase_selection is None and not self.errors:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('LiDAR phase selection did not receive both reference frames')
                self.condition.wait(remaining)
            if self.errors:
                raise RuntimeError('event sensor capture failed: {}'.format(self.errors[:3]))

    def wait_first_lidar(self, frame, timeout=2.):
        deadline = time.monotonic() + timeout
        with self.condition:
            while self.phase_latest_frame != frame:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    return False
                self.condition.wait(remaining)
            return True

    def camera_callback(self, name, image):
        self._capture(name, image)

    def start_navigation(self, world, carla, ego, specs, runtime_sensor_tick=None):
        if not self.include_navigation:
            raise ValueError('navigation disabled for this diagnostic capture')
        gps = [item for item in specs if item.get('id') == 'GPS']
        imu = [item for item in specs if item.get('id') == 'IMU']
        if (len(gps) != 1 or len(imu) != 1 or gps[0].get('type') != 'sensor.other.gnss' or
                imu[0].get('type') != 'sensor.other.imu' or
                any(imu[0].get(k) != v for k, v in {'x': -1.4, 'y': 0., 'z': 0., 'pitch': 0.,
                                                     'yaw': 0., 'roll': 0., 'sensor_tick': .05}.items())):
            raise ValueError('unsupported benchmark navigation sensor configuration')
        spec = gps[0]
        bp = world.get_blueprint_library().find('sensor.other.gnss')
        for key, value in {'noise_alt_stddev': 0.000005, 'noise_lat_stddev': 0.000005,
                'noise_lon_stddev': 0.000005, 'noise_alt_bias': 0., 'noise_lat_bias': 0.,
                'noise_lon_bias': 0., 'noise_seed': 0, 'sensor_tick': (spec['sensor_tick'] if runtime_sensor_tick is None else runtime_sensor_tick)}.items():
            bp.set_attribute(key, str(value))
        self.gnss_sensor = world.spawn_actor(bp, carla.Transform(carla.Location(x=spec['x'], y=spec['y'], z=spec['z'])),
                                            attach_to=ego)
        self.observe_navigation_spawn('GPS', self.gnss_sensor, world.get_snapshot().frame)
        self.gnss_sensor.listen(lambda data: self.navigation_callback('GPS', data))
        self.navigation_specs = {'GPS': gps[0], 'IMU': imu[0], 'gps_noise_seed': 0, 'imu_noise_seed': 1}

    def observe_navigation_spawn(self, name, sensor, frame):
        if name not in ('GPS', 'IMU') or name in self.navigation_runtime or type(frame) is not int:
            raise ValueError('invalid navigation sensor registration')
        self.navigation_runtime[name] = {'sensor_id': int(sensor.id), 'attributes': dict(sensor.attributes),
                                         'post_spawn_world_frame': frame}

    def navigation_callback(self, name, data):
        if not self.include_navigation:
            return
        with self.condition:
            if name in self.navigation_lifecycle_frames:
                self.navigation_lifecycle_frames[name].append(data.frame)
        if (name, data.frame) not in self.expected:
            return
        try:
            from .controlled_navigation_capture import measurement
            row = measurement(name, data)
            with self.condition:
                key = (name, data.frame)
                if key in self.seen:
                    raise ValueError('duplicate navigation frame')
                self.seen.add(key)
                self.saved[key] = row
                self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.errors.append('{} frame {}: {}'.format(name, data.frame, exc))
                self.condition.notify_all()

    def _capture(self, name, measurement):
        key = (name, measurement.frame)
        if key not in self.expected:
            return
        try:
            with self.condition:
                if key in self.seen:
                    raise ValueError('duplicate sensor frame')
                self.seen.add(key)
            transform = measurement.transform
            metadata = {'target_frame': measurement.frame, 'timestamp': float(measurement.timestamp),
                        'location': [transform.location.x, transform.location.y, transform.location.z],
                        'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]}
            if name != 'LIDAR_TOP':
                metadata.update(width=measurement.width, height=measurement.height)
            # Never block CARLA's sensor callback threads: the tick owner
            # applies backpressure before advancing the synchronous world.
            self.queue.put_nowait((key, bytes(measurement.raw_data), metadata))
            with self.condition:
                self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.errors.append('{} frame {}: {}'.format(name, measurement.frame, exc))
                self.condition.notify_all()

    def _writer(self):
        import cv2
        import numpy as np
        from .lidar_capture import encode_lidar_points
        while True:
            item = self.queue.get()
            try:
                if item is None:
                    return
                (name, frame), raw, meta = item
                if name == 'LIDAR_TOP':
                    array = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
                    data, extension = encode_lidar_points(array), 'npy'
                else:
                    array = np.frombuffer(raw, dtype=np.uint8).reshape(meta['height'], meta['width'], 4)
                    ok, encoded = cv2.imencode('.png', array)
                    if not ok:
                        raise RuntimeError('camera encoding failed')
                    data, extension = encoded.tobytes(), 'png'
                filename = '{:010d}_{}.{}'.format(frame, name, extension)
                with (self.path / filename).open('xb') as out:
                    out.write(data)
                meta.update(file=filename, raw_sha256=hashlib.sha256(raw).hexdigest(),
                            file_sha256=hashlib.sha256(data).hexdigest(), shape=list(array.shape), dtype=str(array.dtype))
                with self.condition:
                    self.saved[(name, frame)] = meta
                    self.condition.notify_all()
            except Exception as exc:
                with self.condition:
                    self.errors.append('writer: {}'.format(exc))
                    self.condition.notify_all()
            finally:
                self.queue.task_done()

    def finish(self, timeout=120.):
        deadline = time.monotonic() + timeout
        with self.condition:
            while len(self.saved) < len(self.expected) and not self.errors:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('event sensor frames missing: {}'.format(len(self.expected-set(self.saved))))
                self.condition.wait(remaining)
            if self.errors:
                raise RuntimeError('event sensor capture failed: {}'.format(self.errors[:3]))
        frames = []
        camera_timing_mismatches = []
        for target in sorted(self.lidar_frames if self.include_lidar else self.camera_frames):
            offset = target-self.candidate_target
            row = {'target_frame': target, 'source_replay_frame': self.candidate_source+offset,
                   'original_source_frame': self.candidate_original+offset}
            if self.include_lidar:
                row['lidar'] = self.saved[('LIDAR_TOP', target)]
            if self.include_navigation:
                row['navigation'] = {name: self.saved[(name, target)] for name in ('GPS', 'IMU')}
            if target in self.camera_frames:
                row['cameras'] = {name: self.saved[(name, target)] for name in CAMERAS}
                reference = (row['lidar']['timestamp'] if self.include_lidar else
                             row['navigation']['IMU']['timestamp'] if self.include_navigation else None)
                if reference is not None:
                    for name, camera in row['cameras'].items():
                        difference = camera['timestamp'] - reference
                        if abs(difference) > 1e-5:
                            camera_timing_mismatches.append({'target_frame': target, 'camera': name,
                                                             'timestamp_difference_seconds': difference})
            frames.append(row)
        with self.condition:
            lifecycle = {name: list(rows) for name, rows in self.navigation_lifecycle_frames.items()}
        result = {'schema': 'feedback-controlled-event-sensors-v1', 'status': 'complete', 'training_ready': False,
                  'post_only': self.post_only,
                  'candidate_target_frame': self.candidate_target, 'candidate_source_frame': self.candidate_source,
                  'candidate_original_frame': self.candidate_original, 'camera_specs': self.camera_specs,
                  'lidar_spec': collector_lidar_spec() if self.include_lidar else None,
                  'lidar_phase_delay_ticks': self.lidar_phase_delay_ticks,
                  'lidar_phase_selection': self.phase_selection,
                  'navigation_specs': self.navigation_specs if self.include_navigation else None, 'frames': frames,
                  'navigation_callback_frames': lifecycle if self.include_navigation else None,
                  'navigation_runtime': dict(self.navigation_runtime) if self.include_navigation else None,
                  'camera_timestamp_check': {'status': ('mismatch' if camera_timing_mismatches else
                      'matched' if self.include_lidar or self.include_navigation else 'unavailable'),
                      'reference': 'lidar' if self.include_lidar else 'imu' if self.include_navigation else None,
                      'tolerance_seconds': 1e-5, 'mismatches': camera_timing_mismatches},
                  'scope': 'actual sensor callbacks from partial scenario reconstruction; not accepted training data',
                  'limitations': ['camera callbacks and ego snapshots are not atomic',
                                  'simulator and full benchmark scenario are not fully restored']}
        if self.post_only:
            result['limitations'].append('pre-boundary and candidate sensor frames are not captured')
            result['limitations'].append('post-only LiDAR uses every simulator tick rather than an explicit sensor period')
        with (self.path / 'manifest.json').open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
        return result

    def progress(self, stage, source_frame, target_frame):
        with self.condition:
            row = {'stage': stage, 'source_replay_frame': source_frame, 'target_frame': target_frame,
                   'accepted': len(self.seen), 'saved': len(self.saved), 'errors': list(self.errors),
                   'queued': self.queue.qsize()}
        with (self.path / 'progress.jsonl').open('a') as out:
            out.write(json.dumps(row, allow_nan=False) + '\n')

    def wait_capacity(self, limit=8, timeout=60.):
        deadline = time.monotonic() + timeout
        with self.condition:
            while self.queue.qsize() > limit and not self.errors:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('event sensor writer did not drain')
                self.condition.wait(remaining)
            if self.errors:
                raise RuntimeError('event sensor capture failed: {}'.format(self.errors[:3]))

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.sensor is not None:
            self.sensor.stop()
            self.sensor.destroy()
        for sensor in self.phase_sensors:
            sensor.stop()
            sensor.destroy()
        if self.gnss_sensor is not None:
            self.gnss_sensor.stop()
            self.gnss_sensor.destroy()
        self.queue.put(None, timeout=30.)
        self.thread.join(timeout=120.)
        if self.thread.is_alive():
            raise TimeoutError('event sensor writer did not stop')

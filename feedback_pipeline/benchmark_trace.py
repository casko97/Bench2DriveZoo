"""Opt-in observation-only tracing for benchmark repeatability experiments."""
import hashlib
import json
import queue
import threading
import time

from .carla_windows import control_dict, plain


WEATHER_FIELDS = ('cloudiness', 'precipitation', 'precipitation_deposits', 'wind_intensity',
                  'sun_azimuth_angle', 'sun_altitude_angle', 'wetness', 'fog_distance',
                  'fog_density', 'fog_falloff', 'scattering_intensity', 'mie_scattering_scale',
                  'rayleigh_scattering_scale', 'dust_storm')


def _vector(value):
    return [value.x, value.y, value.z]


def _transform(value):
    return {'location': _vector(value.location),
            'rotation': [value.rotation.pitch, value.rotation.yaw, value.rotation.roll]}


class BenchmarkTrace:
    """One asynchronous writer; tracing adds overhead but no simulator commands."""
    def __init__(self, path, max_pending=4096, *, background_vehicle_controls=False):
        if type(background_vehicle_controls) is not bool:
            raise ValueError('background_vehicle_controls must be boolean')
        self.background_vehicle_controls = background_vehicle_controls
        self.path = path
        self.queue = queue.Queue(max_pending)
        self.lock = threading.Lock()
        self.sequence = 0
        self.dropped = 0
        self.error = None
        self.first_frame = None
        self.first_time = None
        self.previous_actors = None
        self.thread = threading.Thread(target=self._write, name='benchmark-trace-writer', daemon=True)
        self.thread.start()

    def emit(self, kind, **fields):
        with self.lock:
            record = {'kind': kind, 'sequence': self.sequence, 'wall_time_ns': time.time_ns(), **fields}
            self.sequence += 1
            try:
                self.queue.put_nowait(record)
            except queue.Full:
                self.dropped += 1

    def dense_route(self, gps_route, world_route):
        """Record the benchmark's paired route before agent downsampling."""
        from .controlled_route import serialize_dense_route
        self.emit('dense_route', route=serialize_dense_route(gps_route, world_route))

    def _write(self):
        try:
            with open(self.path, 'x', encoding='utf-8') as stream:
                while True:
                    record = self.queue.get()
                    if record is None:
                        break
                    stream.write(json.dumps(record, sort_keys=True, allow_nan=False) + '\n')
        except Exception as exc:
            self.error = '{}: {}'.format(type(exc).__name__, exc)

    def close(self):
        self.emit('trace_complete', dropped=self.dropped)
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=.2)
                break
            except queue.Full:
                pass
        self.thread.join()
        if self.error or self.dropped:
            raise RuntimeError('benchmark trace incomplete: error={}, dropped={}'.format(self.error, self.dropped))

    def context(self, world):
        snapshot = world.get_snapshot()
        return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}

    def observation_inputs(self, world, inputs):
        snapshot = world.get_snapshot()
        sensors = {}
        for name, (frame, value) in sorted(inputs.items()):
            if hasattr(value, 'dtype') and hasattr(value, 'shape') and len(value.shape) >= 2:
                sensors[name] = {'frame': frame, 'shape': list(value.shape), 'dtype': str(value.dtype),
                                 'sha256': hashlib.sha256(value.tobytes()).hexdigest()}
            else:
                sensors[name] = {'frame': frame, 'value': plain(value)}
        return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds, 'sensors': sensors}

    def observation(self, captured, command):
        self.emit('observation', **captured, policy_command=control_dict(command))

    def submitted_control(self, world, policy_command, submitted_command):
        self.emit('submitted_control', **self.context(world), policy_command=policy_command,
                  submitted_command=control_dict(submitted_command))

    def frame(self, world, ego_id):
        snapshot = world.get_snapshot()
        if self.first_frame is None:
            self.first_frame = snapshot.frame
            self.first_time = snapshot.timestamp.elapsed_seconds
        actors, lights, failures = [], [], []
        for actor in world.get_actors():
            is_light = actor.type_id.startswith('traffic.traffic_light')
            if not is_light and not actor.type_id.startswith(('vehicle.', 'walker.pedestrian.', 'static.prop.')):
                continue
            state = snapshot.find(actor.id)
            if state is None:
                failures.append({'id': actor.id, 'type': actor.type_id, 'reason': 'actor missing from snapshot'})
                continue
            try:
                row = {'id': actor.id, 'type': actor.type_id,
                       'role': actor.attributes.get('role_name', ''),
                       'transform': _transform(state.get_transform())}
                if is_light:
                    row.update(state=str(actor.get_state()), elapsed=actor.get_elapsed_time(),
                               frozen=actor.is_frozen())
                    lights.append(row)
                else:
                    row.update(velocity=_vector(state.get_velocity()),
                               angular_velocity=_vector(state.get_angular_velocity()),
                               acceleration=_vector(state.get_acceleration()))
                    if actor.id == ego_id or (self.background_vehicle_controls and actor.type_id.startswith('vehicle.')):
                        row['observed_control'] = control_dict(actor.get_control())
                    if self.background_vehicle_controls and actor.type_id.startswith('vehicle.'):
                        row['observed_speed_limit_kmh'] = float(actor.get_speed_limit())
                    actors.append(row)
            except RuntimeError as exc:
                failures.append({'id': actor.id, 'type': actor.type_id, 'reason': str(exc)})
        weather = world.get_weather()
        observed_weather = {name: float(getattr(weather, name)) for name in WEATHER_FIELDS}
        end = world.get_snapshot().frame
        current_actors = {actor['id']: actor for actor in actors}
        if self.previous_actors is not None:
            for actor_id in sorted(current_actors.keys() - self.previous_actors.keys()):
                self.emit('actor_first_observed', frame=snapshot.frame, offset=snapshot.frame-self.first_frame,
                          actor=current_actors[actor_id])
            for actor_id in sorted(self.previous_actors.keys() - current_actors.keys()):
                self.emit('actor_no_longer_observed', frame=snapshot.frame, offset=snapshot.frame-self.first_frame,
                          actor=self.previous_actors[actor_id])
        self.previous_actors = current_actors
        self.emit('frame', frame=snapshot.frame, offset=snapshot.frame-self.first_frame,
                  elapsed_seconds=snapshot.timestamp.elapsed_seconds,
                  relative_seconds=snapshot.timestamp.elapsed_seconds-self.first_time,
                  end_frame=end, ego_id=ego_id, actors=actors, traffic_lights=lights,
                  weather=observed_weather, failures=failures)

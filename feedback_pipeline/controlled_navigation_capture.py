"""Bounded GNSS, IMU and sampled speed observations in a controlled CARLA run."""
import copy
import json
import math
from pathlib import Path
import threading
import time


def forward_speed(velocity, rotation):
    pitch, yaw = math.radians(rotation.pitch), math.radians(rotation.yaw)
    return (velocity.x * math.cos(pitch) * math.cos(yaw) +
            velocity.y * math.cos(pitch) * math.sin(yaw) + velocity.z * math.sin(pitch))


def measurement(name, data):
    if name == 'GPS':
        values = [data.latitude, data.longitude, data.altitude]
    elif name == 'IMU':
        values = [data.accelerometer.x, data.accelerometer.y, data.accelerometer.z,
                  data.gyroscope.x, data.gyroscope.y, data.gyroscope.z, data.compass]
    else:
        raise ValueError('unsupported navigation sensor')
    transform = data.transform
    result = {'frame': data.frame, 'timestamp': data.timestamp, 'values': values,
              'location': [transform.location.x, transform.location.y, transform.location.z],
              'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]}
    if type(data.frame) is not int or any(type(v) not in (int, float) or not math.isfinite(v)
            for v in [data.timestamp] + values + result['location'] + result['rotation']):
        raise ValueError('non-finite or invalid navigation measurement')
    return result


class ControlledNavigationCapture:
    """Record explicitly configured navigation sensors; not sensor state serialization."""
    def __init__(self, world, ego, carla, config):
        self.world, self.ego, self.config = world, ego, copy.deepcopy(config)
        self.sensors, self.attributes, self.rows = {}, {}, []
        self.received = {'GPS': {}, 'IMU': {}}
        self.conflicts, self.errors, self.closed = set(), [], False
        self.ready = threading.Condition()
        pose = config['transform']
        transform = carla.Transform(carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
            carla.Rotation(pitch=pose['pitch'], yaw=pose['yaw'], roll=pose['roll']))
        try:
            for kind, name in (('gnss', 'GPS'), ('imu', 'IMU')):
                spec = config[kind]
                bp = world.get_blueprint_library().find(spec['blueprint'])
                for key, value in spec['attributes'].items():
                    bp.set_attribute(key, value)
                sensor = world.spawn_actor(bp, transform, attach_to=ego)
                self.sensors[name] = sensor
                attrs = sensor.attributes
                if any(key not in attrs or float(attrs[key]) != float(value) for key, value in spec['attributes'].items()):
                    raise ValueError('navigation sensor attributes differ: ' + name)
                self.attributes[name] = {key: attrs[key] for key in spec['attributes']}
                def callback(data, label=name):
                    try:
                        row = measurement(label, data)
                        with self.ready:
                            records = self.received[label]
                            if row['frame'] not in records and len(records) >= 512:
                                self.errors.append(label + ' exceeded the bounded measurement history')
                            elif row['frame'] in records and records[row['frame']] != row:
                                self.conflicts.add((label, row['frame']))
                            else:
                                records.setdefault(row['frame'], row)
                            self.ready.notify_all()
                    except Exception as exc:
                        with self.ready:
                            self.errors.append(label + ': ' + str(exc))
                            self.ready.notify_all()
                sensor.listen(callback)
        except Exception:
            self.close()
            raise

    def observe(self, snapshot, phase):
        frame = snapshot.frame
        if phase not in ('prefix', 'continuation') or (self.rows and frame != self.rows[-1]['frame'] + 1):
            raise ValueError('invalid navigation phase or nonconsecutive frame')
        deadline = time.monotonic() + 10.
        with self.ready:
            while any(frame not in self.received[name] for name in ('GPS', 'IMU')):
                if self.errors:
                    raise RuntimeError('navigation capture failed: ' + str(self.errors[:3]))
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('navigation timeout for frame {}'.format(frame))
                self.ready.wait(remaining)
            values = {name: copy.deepcopy(self.received[name][frame]) for name in ('GPS', 'IMU')}
        velocity, transform = self.ego.get_velocity(), self.ego.get_transform()
        speed = forward_speed(velocity, transform.rotation)
        actor_snapshot = snapshot.find(self.ego.id)
        if actor_snapshot is None or self.world.get_snapshot().frame != frame or not math.isfinite(speed):
            raise RuntimeError('navigation speed sample is invalid or frame advanced')
        snap_velocity, snap_transform = actor_snapshot.get_velocity(), actor_snapshot.get_transform()
        snapshot_speed = forward_speed(snap_velocity, snap_transform.rotation)
        self.rows.append({'frame': frame, 'phase': phase, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
                          'GPS': values['GPS'], 'IMU': values['IMU'],
                          'speed_mps': speed, 'snapshot_speed_mps': snapshot_speed})

    def finish(self, output):
        if not self.rows:
            raise ValueError('no navigation observations')
        self.close()
        target = {row['frame'] for row in self.rows}
        if self.errors or any(frame in target for _, frame in self.conflicts):
            raise RuntimeError('navigation capture has errors or conflicting target measurements')
        result = {'scope': 'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint',
                  'config': self.config, 'attributes': self.attributes, 'frames': self.rows,
                  'limitations': ['speed is a synchronous projection, not the leaderboard threaded speedometer',
                    'sensor callback and actor API frames do not prove an atomic server snapshot',
                    'sensor internals, scenario state and policy state are not serialized']}
        with Path(output).open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
        return result

    def close(self):
        if self.closed:
            return
        self.closed = True
        for sensor in self.sensors.values():
            try:
                sensor.stop()
                sensor.destroy()
            except Exception as exc:
                with self.ready:
                    self.errors.append('sensor cleanup: ' + str(exc))

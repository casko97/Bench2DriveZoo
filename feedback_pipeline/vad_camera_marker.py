"""Read VAD's static RGB sensor definitions without importing the model."""
import ast
import hashlib
from pathlib import Path


NAMES = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def _static_vad_sensors(path):
    raw = Path(path).read_bytes()
    tree = ast.parse(raw, filename=str(path))
    classes = [node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'VadAgent']
    if len(classes) != 1:
        raise ValueError('VAD agent class is missing or ambiguous')
    methods = [node for node in classes[0].body if isinstance(node, ast.FunctionDef) and node.name == 'sensors']
    if len(methods) != 1:
        raise ValueError('VAD sensor method is missing or ambiguous')
    assignments = [node for node in methods[0].body if isinstance(node, ast.Assign) and
                   any(isinstance(target, ast.Name) and target.id == 'sensors' for target in node.targets)]
    if len(assignments) != 1:
        raise ValueError('VAD static sensor list is missing or ambiguous')
    try:
        sensors = ast.literal_eval(assignments[0].value)
    except (ValueError, TypeError) as exc:
        raise ValueError('VAD sensor definitions are not static literals') from exc
    if not isinstance(sensors, list):
        raise ValueError('VAD sensor definitions must be a list')
    return sensors, hashlib.sha256(raw).hexdigest()


def load_vad_cameras(path):
    sensors, digest = _static_vad_sensors(path)
    rgb = [sensor for sensor in sensors if isinstance(sensor, dict) and sensor.get('type') == 'sensor.camera.rgb']
    if tuple(sensor.get('id') for sensor in rgb) != NAMES:
        raise ValueError('VAD RGB camera identities or order changed')
    result = {}
    for sensor in rgb:
        required = {'type', 'id', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'width', 'height', 'fov'}
        if set(sensor) != required:
            raise ValueError('VAD camera fields changed')
        result[sensor['id']] = {'pose': {key: sensor[key] for key in ('x', 'y', 'z', 'pitch', 'yaw', 'roll')},
                                'width': sensor['width'], 'height': sensor['height'],
                                'fov': sensor['fov'], 'sensor_tick': 0.0}
    return result, digest


def load_vad_navigation(path):
    """Return the declared static sensor specs; the wrapper applies its own defaults."""
    sensors, digest = _static_vad_sensors(path)
    selected = [sensor for sensor in sensors if isinstance(sensor, dict) and sensor.get('id') in ('GPS', 'IMU', 'SPEED')]
    if len(selected) != 3 or {sensor.get('id') for sensor in selected} != {'GPS', 'IMU', 'SPEED'}:
        raise ValueError('VAD navigation sensor identities changed')
    by_id = {sensor['id']: sensor for sensor in selected}
    for name, kind in (('GPS', 'sensor.other.gnss'), ('IMU', 'sensor.other.imu')):
        if (by_id[name].get('type') != kind or
                set(by_id[name]) != {'type', 'id', 'x', 'y', 'z', 'pitch', 'yaw', 'roll', 'sensor_tick'}):
            raise ValueError('VAD navigation sensor fields changed')
    if (set(by_id['SPEED']) != {'type', 'id', 'reading_frequency'} or
            by_id['SPEED'].get('type') != 'sensor.speedometer' or by_id['SPEED'].get('reading_frequency') != 20):
        raise ValueError('VAD speedometer definition changed')
    return by_id, digest


def validate_spawned_camera_attributes(sensors, configs):
    """Check the Python-visible RGB actor attributes against the requested rig."""
    if set(sensors) != set(configs):
        raise ValueError('spawned camera identities differ from configuration')
    result = {}
    for name, sensor in sensors.items():
        attrs = sensor.attributes
        fields = ('image_size_x', 'image_size_y', 'fov', 'sensor_tick')
        if any(field not in attrs for field in fields):
            raise ValueError('missing camera attributes: ' + name)
        result[name] = {field: attrs[field] for field in fields}
        spec = configs[name]
        if (int(attrs['image_size_x']) != spec['width'] or int(attrs['image_size_y']) != spec['height'] or
                float(attrs['fov']) != spec['fov'] or float(attrs['sensor_tick']) != spec['sensor_tick']):
            raise ValueError('camera actor attributes differ from VAD configuration: ' + name)
    return result

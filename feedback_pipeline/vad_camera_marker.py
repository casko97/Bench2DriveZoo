"""Read VAD's static RGB sensor definitions without importing the model."""
import ast
import hashlib
from pathlib import Path


NAMES = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def load_vad_cameras(path):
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
    return result, hashlib.sha256(raw).hexdigest()

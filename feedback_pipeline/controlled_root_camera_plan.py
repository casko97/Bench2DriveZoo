"""Restricted camera schedule for the controlled root reconstruction probe."""
from .controlled_camera_capture import default_camera_configs, validate_camera_configs

SCHEMA = 'controlled-root-camera-plan-v1'


def camera_plan():
    return {'schema': SCHEMA, 'spawn_after_tick': 5, 'first_capture_tick': 11,
            'configs': default_camera_configs()}


def validate_camera_plan(value, prefix_ticks, selected_ticks):
    if (not isinstance(value, dict) or set(value) != {'schema', 'spawn_after_tick', 'first_capture_tick', 'configs'} or
            value.get('schema') != SCHEMA or type(value.get('spawn_after_tick')) is not int or
            type(value.get('first_capture_tick')) is not int or
            (value['spawn_after_tick'], value['first_capture_tick']) not in ((5, 11), (15, 21)) or
            type(prefix_ticks) is not int or type(selected_ticks) is not int or
            not value['spawn_after_tick'] < value['first_capture_tick'] <= selected_ticks < prefix_ticks or
            validate_camera_configs(value['configs']) != default_camera_configs()):
        raise ValueError('unsupported controlled root camera plan')
    return {'schema': SCHEMA, 'spawn_after_tick': value['spawn_after_tick'],
            'first_capture_tick': value['first_capture_tick'], 'configs': validate_camera_configs(value['configs'])}

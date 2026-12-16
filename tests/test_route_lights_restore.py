import copy

import pytest

from feedback_pipeline.route_lights_restore import select_route_lights_state
from test_event_source_readiness import bundle


def test_source_route_lights_configuration_is_selected():
    value = bundle()
    assert select_route_lights_state(value) == {
        'previous_night_mode': True, 'radius': 100., 'radius_increase': 15.}


@pytest.mark.parametrize('change', ['missing', 'duplicate', 'unaligned', 'nonfinite', 'wrong_mode'])
def test_unsupported_source_lights_are_rejected(change):
    value = bundle()
    inventory = value['preflight']['scenario_tree_inventory']
    node = inventory['nodes'][0]
    if change == 'missing':
        inventory['nodes'].clear()
    elif change == 'duplicate':
        inventory['nodes'].append(copy.deepcopy(node))
    elif change == 'unaligned':
        inventory['end_frame'] += 1
    elif change == 'nonfinite':
        node['state_observation']['state']['radius'] = float('nan')
    else:
        node['state_observation']['state']['previous_night_mode'] = 1
    with pytest.raises(ValueError):
        select_route_lights_state(value)

"""Select the source-observed RouteLightsBehavior configuration."""
import math


def select_route_lights_state(bundle):
    frame = bundle.get('candidate_frame')
    inventory = bundle.get('preflight', {}).get('scenario_tree_inventory', {})
    if (type(frame) is not int or inventory.get('start_frame') != frame or
            inventory.get('end_frame') != frame or inventory.get('truncated') or inventory.get('errors') or
            not inventory.get('same_frame') or not inventory.get('matches_candidate_frame')):
        raise ValueError('source route-light inventory is not frame aligned')
    nodes = [node for node in inventory.get('nodes', []) if node.get('type') ==
             'srunner.scenariomanager.lights_sim.RouteLightsBehavior']
    if (len(nodes) != 1 or nodes[0].get('status') != 'RUNNING' or
            nodes[0].get('state_observation', {}).get('status') != 'partial'):
        raise ValueError('source route-light behavior is missing or ambiguous')
    state = nodes[0]['state_observation'].get('state')
    if (not isinstance(state, dict) or set(state) != {'previous_night_mode', 'radius', 'radius_increase'} or
            type(state['previous_night_mode']) is not bool or any(
                type(state[key]) not in (int, float) or not math.isfinite(state[key]) or state[key] <= 0
                for key in ('radius', 'radius_increase'))):
        raise ValueError('source route-light configuration is unsupported')
    return dict(state)

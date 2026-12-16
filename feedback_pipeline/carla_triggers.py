"""Optional CARLA adapter for the evaluator; no simulator control is changed."""

import json
import os
from pathlib import Path
import threading

from .stuck_detector import StuckDetector, waiting_at_light
from .triggers import TriggerMonitor, TriggerPolicy


class CarlaTriggerAdapter:
    def __init__(self, path, cooldown=2.0, collision_policy=None, route_lanes_policy=None,
                 global_mode='multiple', stuck_policy=None, stuck_limits=None):
        self.path = path
        self.monitor = TriggerMonitor(cooldown, collision_policy, route_lanes_policy, global_mode, stuck_policy)
        self.stuck_detector = StuckDetector(**(stuck_limits or {}))
        self.route = None
        self.lock = threading.RLock()
        self.on_trigger = None

    def reset(self, route):
        with self.lock:
            self.route = route
            self.monitor.reset()
            self.stuck_detector.reset()

    def _write(self, event):
        if event is not None:
            event['route'] = self.route
            with open(self.path, 'a', encoding='utf-8') as handle:
                handle.write(json.dumps(event, allow_nan=False, sort_keys=True) + '\n')
            print('[feedback trigger] {} frame={}'.format(event['type'], event['frame']), flush=True)
            if self.on_trigger is not None:
                self.on_trigger(event)

    def observe_motion(self, ego, vehicles, frame, simulation_time):
        """Check for a stuck driver once per frame; ``vehicles`` is a callable."""
        with self.lock:
            if self.monitor.policies['stuck'].mode == 'disabled':
                return
            place = ego.get_location()
            evidence = self.stuck_detector.observe(simulation_time, (place.x, place.y),
                                                   lambda: waiting_at_light(ego, vehicles()))
            if evidence is not None:
                evidence['location'] = [place.x, place.y, place.z]
                self._write(self.monitor.stuck(frame, simulation_time, evidence))

    def benchmark_event(self, event, change, frame, simulation_time):
        event_type = event.get_type().name
        with self.lock:
            if event_type in ('COLLISION_STATIC', 'COLLISION_VEHICLE', 'COLLISION_PEDESTRIAN') and change == 'created':
                if self.monitor.policies['collision'].mode == 'disabled':
                    return
                actor = event.get_dict()['other_actor']
                self._write(self.monitor.collision(frame, simulation_time, actor.id,
                            {'actor_id': str(actor.id), 'actor_type': actor.type_id,
                             'source': event_type, 'message': event.get_message()}))
            elif event_type == 'OUTSIDE_ROUTE_LANES_INFRACTION' and change == 'updated':
                if self.monitor.policies['outside_route_lanes_infraction'].mode == 'disabled':
                    return
                self._write(self.monitor.route_lanes_infraction(frame, simulation_time,
                            {'source': event_type, 'details': dict(event.get_dict()),
                             'message': event.get_message()}))

def load_trigger_config(path):
    """Read global and reason policies; legacy files default to multiple globally."""
    with open(path, 'r', encoding='utf-8') as handle:
        config = json.load(handle)
    reasons = {'collision', 'outside_route_lanes_infraction'}
    if not isinstance(config, dict) or not reasons.issubset(config) or set(config) - (reasons | {'global', 'stuck'}):
        raise ValueError('Trigger config requires both reason policies and optional global and stuck')
    global_values = config.get('global', {'mode': 'multiple'})
    if not isinstance(global_values, dict) or set(global_values) != {'mode'}:
        raise ValueError('global must contain only mode')
    if global_values['mode'] not in ('once', 'multiple'):
        raise ValueError('Global trigger mode must be once or multiple')
    policies = {}
    for reason in sorted(reasons | ({'stuck'} & set(config))):
        values = config[reason]
        fields = {'mode', 'cooldown_seconds'} | ({'seconds', 'max_distance_m'} if reason == 'stuck' else set())
        if not isinstance(values, dict) or set(values) != fields:
            raise ValueError('{} must contain {}'.format(reason, ' and '.join(sorted(fields, reverse=True))
                             if len(fields) == 2 else ', '.join(sorted(fields))))
        cooldown = values['cooldown_seconds']
        if isinstance(cooldown, bool) or not isinstance(cooldown, (int, float)):
            raise ValueError('{} cooldown_seconds must be a number'.format(reason))
        policies[reason] = TriggerPolicy(values['mode'], cooldown)
    if 'stuck' in config:
        policies['stuck_limits'] = {k: config['stuck'][k] for k in ('seconds', 'max_distance_m')}
        StuckDetector(**policies['stuck_limits'])  # Reject invalid limits at startup.
    policies['global_mode'] = global_values['mode']
    return policies


def adapter_from_environment():
    if os.environ.get('FEEDBACK_TRIGGERS', '0') != '1':
        return None
    default_path = Path(__file__).with_name('trigger_config.json')
    policies = load_trigger_config(os.environ.get('FEEDBACK_TRIGGER_CONFIG', str(default_path)))
    return CarlaTriggerAdapter(os.path.join(os.environ['SAVE_PATH'], 'feedback_triggers.jsonl'),
                               collision_policy=policies['collision'],
                               route_lanes_policy=policies['outside_route_lanes_infraction'],
                               global_mode=policies['global_mode'], stuck_policy=policies.get('stuck'),
                               stuck_limits=policies.get('stuck_limits'))

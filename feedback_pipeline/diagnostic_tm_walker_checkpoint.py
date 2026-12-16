"""Experimental same-episode TM and manually controlled walker checkpoint.

Requires the CARLA workspace's checkpoint helpers on PYTHONPATH. This is a
diagnostic building block, not a complete scenario or portable checkpoint.
"""
import copy

import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_live_walkers as walkers
import checkpoint_scenario_bundle as common
from checkpoint_tm_same_episode import SameEpisodeTrafficCheckpoint


class DiagnosticTrafficWalkerCheckpoint(SameEpisodeTrafficCheckpoint):
    """One fixed walker and fixed vehicle set, with a single tick owner.

    The caller must separately restore scenario behavior and exclude all
    concurrent commands. Capture and restore are non-atomic: discard the
    episode if either operation fails. Slots must not be overwritten elsewhere.
    """

    def __init__(self, client, world, traffic_manager, actors, fixed_props_guard,
                 walker, walker_spawn_transform, walker_helper, port):
        super().__init__(client, world, traffic_manager, actors, fixed_props_guard)
        if not walker.type_id.startswith('walker.pedestrian.'):
            raise ValueError('a manually controlled pedestrian is required')
        self.walker = walker
        self.walker_id = walker.id
        self.walker_helper = walker_helper
        self.port = port
        self.walker_transforms = {'walker': copy.deepcopy(walker_spawn_transform)}
        walkers.validate_selection({'walker': self.walker_id}, self.walker_transforms, walker_helper)
        self.walker_slots = None
        self.walker_control = None

    def _check_world(self):
        if self.client.get_world().id != self.episode_id or self.world.id != self.episode_id:
            raise RuntimeError('world episode changed')
        live.check_settings(self.world)
        snapshot = self.world.get_snapshot()
        visible = list(self.world.get_actors())
        vehicles = {actor.id for actor in visible if actor.type_id.startswith('vehicle.')}
        pedestrians = {actor.id for actor in visible if actor.type_id.startswith('walker.')}
        if vehicles != set(self.actor_ids.values()) or pedestrians != {self.walker_id}:
            raise RuntimeError('visible vehicle or walker set differs from checkpoint actors')
        if any(actor.type_id.startswith(('controller.ai.', 'sensor.')) for actor in visible):
            raise RuntimeError('AI controllers and sensors are outside this diagnostic')
        if any(snapshot.find(actor_id) is None for actor_id in (*self.actor_ids.values(), self.walker_id)):
            raise RuntimeError('checkpoint actor missing from snapshot')
        fixed_props.validate_current(self.world, self.guard)
        weather = common.get_weather(self.world)
        if self.weather is not None and weather != self.weather:
            raise RuntimeError('weather changed since checkpoint')
        if self.world.get_snapshot().frame != snapshot.frame:
            raise RuntimeError('world advanced during checkpoint preflight')
        return snapshot.frame, weather

    def capture(self):
        if self.state != 'new':
            raise RuntimeError('coordinator cannot capture again')
        try:
            frame, _ = self._check_world()
            control = self.walker.get_control()
            self.walker_control = {'direction': [control.direction.x, control.direction.y, control.direction.z],
                                   'speed': control.speed, 'jump': control.jump}
            self.walker_slots = walkers.capture(self.world, {'walker': self.walker_id},
                                                self.walker_transforms, self.walker_helper, self.port, frame)
            if super().capture() != frame:
                raise RuntimeError('world advanced during combined checkpoint')
            return frame
        except Exception:
            self.state = 'failed'
            raise

    def restore(self):
        if self.state != 'ready':
            raise RuntimeError('coordinator has no usable checkpoint')
        try:
            decoded = walkers.decode(self.walker_slots)
            frame = super().restore()
            walkers.apply_controls(self.client, self.world, {'walker': self.walker},
                                   {'walker': self.walker_control})
            walkers.restore(self.client, self.world, {'walker': self.walker}, self.walker_slots,
                            decoded, self.walker_helper, self.port, frame)
            if self.world.get_snapshot().frame != frame:
                raise RuntimeError('world advanced during combined restore')
            return frame
        except Exception:
            self.state = 'failed'
            raise

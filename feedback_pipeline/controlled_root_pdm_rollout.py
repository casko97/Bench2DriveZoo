"""Frame-checked PDM decisions for the restricted controlled-root rollout."""
import math
from .controlled_vad_policy import journalable_vad_control


class ControlledPdmDecisionStream:
    def __init__(self, worker, world, navigation, first_action):
        self.worker, self.world, self.navigation = worker, world, navigation
        self.first_action = first_action
        self.start_frame = world.get_snapshot().frame
        self.decisions = []

    def next(self):
        snapshot = self.world.get_snapshot()
        index = len(self.decisions)
        if (snapshot.frame != self.start_frame + index or not self.navigation.rows or
                self.navigation.rows[-1]['frame'] != snapshot.frame):
            raise RuntimeError('PDM decision does not match the current navigation frame')
        imu = self.navigation.rows[-1]['IMU']
        if (imu['frame'] != snapshot.frame or not isinstance(imu['values'], list) or len(imu['values']) != 7 or
                any(type(value) not in (int, float) or not math.isfinite(value) for value in imu['values'])):
            raise RuntimeError('PDM IMU is invalid or out of frame')
        action = self.first_action if index == 0 else self.worker.step(snapshot.frame, snapshot.timestamp.elapsed_seconds, imu['values'])
        command = journalable_vad_control(action)
        for field, low, high in (('throttle', 0., 1.), ('steer', -1., 1.), ('brake', 0., 1.)):
            if type(command[field]) not in (int, float) or not math.isfinite(command[field]) or not low <= command[field] <= high:
                raise ValueError('invalid PDM control value')
        if self.world.get_snapshot().frame != snapshot.frame:
            raise RuntimeError('world advanced during PDM inference')
        row = {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
               'imu': list(imu['values']), 'policy_control': dict(action), 'requested_control': command}
        self.decisions.append(row)
        return row


def reference_expert_locations(payload, selected_tick, count):
    """Align recorded source positions to ticks after the selected boundary."""
    prefix = payload['prefix_samples'][selected_tick:]
    continuation = payload['continuation']
    if type(count) is not int or count < 1 or count > len(prefix) + len(continuation):
        raise ValueError('PDM rollout exceeds saved source observations')
    locations = [row['boundary']['vehicles']['expert']['location'] for row in prefix]
    locations.extend(row['physics']['states']['expert']['location'] for row in continuation)
    selected = locations[:count]
    if any(not isinstance(point, list) or len(point) != 3 or
           any(type(value) not in (int, float) or not math.isfinite(value) for value in point) for point in selected):
        raise ValueError('invalid recorded source location')
    return selected

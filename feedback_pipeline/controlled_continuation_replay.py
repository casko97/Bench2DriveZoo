"""Replay two recorded road-speed calls while checking the controlled worker."""
import copy
import math


class ControlledContinuationReplay:
    def __init__(self, tm, traffic, auxiliary, frames):
        if (type(traffic.id) is not int or type(auxiliary.id) is not int or traffic.id == auxiliary.id or
                not isinstance(frames, list) or not frames):
            raise ValueError('invalid controlled continuation replay')
        self.tm, self.actor_ids = tm, {traffic.id, auxiliary.id}
        self.traffic_id, self.auxiliary_id = traffic.id, auxiliary.id
        self.frames, self.calls, self.expected, self.index = copy.deepcopy(frames), [], None, 0

    def begin_tick(self, index):
        if type(index) is not int or self.expected is not None or index != self.index or index >= len(self.frames):
            raise ValueError('invalid continuation replay tick')
        frame = self.frames[index]
        if (not isinstance(frame, dict) or set(frame) != {'events', 'control', 'speed_updates', 'tm_settings', 'batch_aux_speed'} or
                frame['events'] or frame['tm_settings'] or not isinstance(frame['control'], dict) or
                not isinstance(frame['speed_updates'], list) or len(frame['speed_updates']) != 1 or
                not isinstance(frame['speed_updates'][0], dict) or
                set(frame['speed_updates'][0]) != {'label', 'speed'} or
                frame['speed_updates'][0]['label'] != 'traffic_new'):
            raise ValueError('unsupported continuation replay frame')
        values = (frame['speed_updates'][0]['speed'], frame['batch_aux_speed'])
        if any(type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 90 for value in values):
            raise ValueError('invalid continuation replay speed')
        self.expected = [(self.traffic_id, values[0]), (self.auxiliary_id, values[1])]
        self.calls.clear()

    def set_desired_speed(self, actor, speed):
        if (self.expected is None or len(self.calls) >= len(self.expected) or
                (actor.id, speed) != self.expected[len(self.calls)]):
            raise ValueError('live road-speed call differs from continuation journal')
        actor_id, recorded_speed = self.expected[len(self.calls)]
        self.calls.append((actor_id, recorded_speed))
        return self.tm.set_desired_speed(actor, recorded_speed)

    def finish_tick(self):
        if self.expected is None or self.calls != self.expected:
            raise ValueError('incomplete continuation journal speed calls')
        self.expected = None
        self.index += 1

    def control(self, index):
        if type(index) is not int or index < 0 or self.expected is not None or index != self.index - 1 or index >= len(self.frames):
            raise ValueError('invalid continuation journal control index')
        return copy.deepcopy(self.frames[index]['control'])

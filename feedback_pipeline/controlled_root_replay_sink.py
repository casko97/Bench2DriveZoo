"""Check and forward only the road-speed calls expected by a controlled replay."""
import math


class ControlledRootReplaySink:
    def __init__(self, recorder, tm, actors):
        self.recorder, self.tm, self.actors = recorder, tm, actors
        self.calls = []
        self.expected = None
        self.index = 0

    def begin_frame(self, updates):
        if self.expected is not None or not isinstance(updates, list):
            raise ValueError('invalid or overlapping replay frame')
        for item in updates:
            if (not isinstance(item, dict) or set(item) != {'label', 'speed'} or
                    not isinstance(item['label'], str) or not item['label'] or
                    type(item['speed']) not in (int, float) or not math.isfinite(item['speed'])):
                raise ValueError('invalid recorded speed update')
        self.expected, self.index = [dict(item) for item in updates], 0

    def set_desired_speed(self, actor, speed):
        labels = [label for label, item in self.actors.items() if label != 'expert' and item.id == actor.id]
        if (self.expected is None or self.index >= len(self.expected) or len(labels) != 1 or
                type(speed) not in (int, float) or not math.isfinite(speed) or
                self.expected[self.index] != {'label': labels[0], 'speed': speed}):
            raise RuntimeError('live road request differs from the recorded journal')
        label = labels[0]
        result = self.recorder.invoke('set_desired_speed', label, {'actor_id': actor.id, 'speed': speed},
                                      lambda: self.tm.set_desired_speed(actor, speed))
        self.calls.append((actor.id, speed))
        self.index += 1
        return result

    def finish_frame(self):
        if self.expected is None or self.index != len(self.expected):
            raise RuntimeError('live road requests did not consume the recorded frame')
        self.expected = None

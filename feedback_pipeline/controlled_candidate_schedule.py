"""Schedule controlled candidates and a synthetic callback in the settled prefix."""


class ControlledCandidateSchedule:
    def __init__(self, *, first_index, final_index, interval, trigger_index):
        values = (first_index, final_index, interval, trigger_index)
        if (any(type(value) is not int for value in values) or first_index < 0 or interval < 1 or
                not first_index < trigger_index < final_index):
            raise ValueError('invalid controlled candidate schedule')
        self.first_index, self.final_index = first_index, final_index
        self.interval, self.trigger_index = interval, trigger_index

    def capture(self, index):
        if type(index) is not int or index < 0 or index > self.final_index:
            raise ValueError('invalid controlled prefix index')
        # The final candidate is captured by the existing final-boundary path.
        return (self.first_index <= index < self.final_index and
                (index - self.first_index) % self.interval == 0)

    def trigger(self, index):
        return index == self.trigger_index

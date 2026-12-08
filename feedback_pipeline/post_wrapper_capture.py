"""Join a policy observation to the control returned by the benchmark wrapper."""


class PostWrapperCapture:
    def __init__(self, capture):
        self.capture = capture
        self.pending = None

    def prepare(self, input_data, previous_controls, policy_command):
        if self.pending is not None:
            raise RuntimeError('multiple policy steps in one benchmark wrapper call')
        self.pending = (input_data, previous_controls, policy_command)

    def call(self, wrapper_call):
        if self.pending is not None:
            raise RuntimeError('stale policy capture before benchmark wrapper call')
        try:
            submitted_command = wrapper_call()
            if self.pending is None:
                raise RuntimeError('benchmark wrapper did not invoke the instrumented policy')
            self.capture(*self.pending, submitted_command)
            return submitted_command
        finally:
            self.pending = None

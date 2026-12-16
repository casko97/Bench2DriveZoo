"""Opt-in single-event collection stop once the event's window is saved or lost."""


class StopAfterCompleteWindow:
    def __init__(self, trigger_monitor):
        if trigger_monitor is None or trigger_monitor.global_mode != 'once':
            raise ValueError('stopping after a complete window requires global trigger mode once')
        if not any(policy.mode != 'disabled' for policy in trigger_monitor.policies.values()):
            raise ValueError('stopping after a complete window requires an enabled trigger reason')
        self.monitor = trigger_monitor

    def ready(self, capture):
        # No second event can follow, so driving on after a failed window would be useless.
        return capture is not None and (capture.recorder.completed_window_count > 0 or
                                        capture.recorder.failed_window_count > 0)

    def waiting(self, capture):
        """Whether the event has happened but its window is not saved yet."""
        return capture is not None and bool(self.monitor._emitted_reasons) and not self.ready(capture)

"""Keep simulating past the route end while an event still needs driving."""


class RouteEndHold:
    """Wrap the criteria that end a completed route.

    ``needed`` tells whether more driving is wanted. The route's own result is
    unchanged; only its end is postponed, by at most ``limit`` updates.
    """
    def __init__(self, needed, limit, status, report=print):
        self.needed, self.limit, self.status, self.report = needed, limit, status, report
        self.reset()

    def reset(self):
        self.completed, self.held = False, 0

    def update(self, criterion, result, completion=False):
        if completion and result == self.status.SUCCESS and not self.completed:
            self.completed = True
            if self.needed():
                self.report('[feedback] route complete; continuing for the event')
        if not self.completed or result == self.status.RUNNING or not self.needed() or self.held >= self.limit:
            return result
        self.held += completion  # Only one criterion counts the steps.
        return self.status.RUNNING

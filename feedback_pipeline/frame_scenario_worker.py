"""Opt-in prototype for handing scenario work to its worker on frame boundaries."""
from .frame_scenario_schedule import FrameScenarioSchedule


def install_frame_scenario_worker(manager_class, frame_context, emit, interval_frames=1):
    """Install an experimental scheduler on a dedicated evaluator process.

    Work still runs on the scenario thread and can wait for later world ticks.
    Only handoff starts are synchronized; completion and actor mutations may
    span frames and are not guaranteed deterministic.
    """
    original_run = manager_class.run_scenario
    original_loop = manager_class.build_scenarios_loop
    original_tick = manager_class._tick_scenario
    original_stop = manager_class.stop_scenario

    def run(self, *args, **kwargs):
        schedule = FrameScenarioSchedule(interval_frames=interval_frames)
        self._feedback_frame_schedule = schedule
        try:
            return original_run(self, *args, **kwargs)
        finally:
            schedule.close()

    def loop(self, debug):
        schedule = getattr(self, '_feedback_frame_schedule', None)
        if schedule is None:
            return original_loop(self, debug)
        while self._running:
            requested = schedule.wait_for_request()
            if requested is None:
                return
            try:
                context = frame_context()
                emit('scenario_frame_handoff', requested_frame=requested, **context)
                schedule.acknowledge(requested)
                self.scenario.build_scenarios(self.ego_vehicles[0], debug=debug)
                self.scenario.spawn_parked_vehicles(self.ego_vehicles[0])
            except Exception as exc:
                emit('trace_error', operation='frame_scenario_worker', error=str(exc))
                schedule.close()
                raise
            finally:
                schedule.finish(requested)

    def tick(self, *args, **kwargs):
        result = original_tick(self, *args, **kwargs)
        schedule = getattr(self, '_feedback_frame_schedule', None)
        if schedule is not None:
            if self._running:
                context = frame_context()
                schedule.request(context['frame'])
            else:
                schedule.close()
        return result

    def stop(self, *args, **kwargs):
        schedule = getattr(self, '_feedback_frame_schedule', None)
        if schedule is not None:
            schedule.close()
        return original_stop(self, *args, **kwargs)

    manager_class.run_scenario = run
    manager_class.build_scenarios_loop = loop
    manager_class._tick_scenario = tick
    manager_class.stop_scenario = stop

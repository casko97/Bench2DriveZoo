import threading
from feedback_pipeline.frame_scenario_schedule import FrameScenarioSchedule
from feedback_pipeline.frame_scenario_worker import install_frame_scenario_worker


def test_handoff_waits_for_start_but_not_completion_and_skips_busy_ticks():
    schedule = FrameScenarioSchedule(interval_frames=20)
    started, release = threading.Event(), threading.Event()
    def worker():
        frame = schedule.wait_for_request()
        assert frame == 100
        schedule.acknowledge(frame)
        started.set()
        assert release.wait(5)
        schedule.finish(frame)
        assert schedule.wait_for_request() is None
    thread = threading.Thread(target=worker)
    thread.start()
    assert schedule.request(100) and started.wait(1)
    assert schedule.request(101) is False
    release.set()
    schedule.close()
    thread.join(5)
    assert not thread.is_alive()


def test_close_releases_idle_worker():
    schedule = FrameScenarioSchedule()
    seen = []
    thread = threading.Thread(target=lambda: seen.append(schedule.wait_for_request()))
    thread.start()
    schedule.close()
    thread.join(5)
    assert seen == [None]


def test_worker_can_wait_for_next_tick_without_blocking_tick_owner():
    next_tick = threading.Event()
    events = []
    class Scenario:
        def build_scenarios(self, ego, debug=False):
            assert next_tick.wait(5), 'tick owner waited for scenario completion'
        def spawn_parked_vehicles(self, ego):
            pass
    class Manager:
        def __init__(self):
            self.frame, self._running = 0, False
            self.scenario, self.ego_vehicles = Scenario(), [object()]
        def build_scenarios_loop(self, debug):
            raise AssertionError('original loop should not be used')
        def _tick_scenario(self):
            self.frame += 1
            if self.frame == 2:
                next_tick.set()
            if self.frame == 3:
                self._running = False
        def run_scenario(self):
            self._running = True
            self.thread = threading.Thread(target=self.build_scenarios_loop, args=(False,))
            self.thread.start()
            while self._running:
                self._tick_scenario()
        def stop_scenario(self):
            self.thread.join(5)
    manager = Manager()
    install_frame_scenario_worker(Manager, lambda: {'frame': manager.frame, 'elapsed_seconds': manager.frame*.05},
                                  lambda kind, **data: events.append((kind, data)))
    manager.run_scenario()
    manager.stop_scenario()
    assert not manager.thread.is_alive()
    assert events[0][0] == 'scenario_frame_handoff'
    assert events[0][1]['frame'] == events[0][1]['requested_frame'] == 1

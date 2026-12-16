"""Wait for a freshly launched CARLA server without losing the first request.

A request sent just before the server is ready is never answered, so it blocks
for the client's whole timeout (180 s in benchmark runs). Short polls avoid it.
"""
import time


def wait_until_ready(client_class, host, port, deadline_seconds=240., poll_seconds=5., clock=time.monotonic,
                     sleep=time.sleep):
    """Poll with short timeouts; return seconds waited or raise TimeoutError."""
    start, last = clock(), None
    while clock() - start < deadline_seconds:
        began = clock()
        try:
            probe = client_class(host, port)
            probe.set_timeout(poll_seconds)
            probe.get_world()
            return clock() - start
        except RuntimeError as exc:
            last = exc
            if clock() - began < .5:  # An immediate refusal must not busy-loop.
                sleep(.5)
    raise TimeoutError('CARLA was not ready after {:.0f} s: {}'.format(deadline_seconds, last))


def skip_fixed_wait(time_module, seconds=30):
    """Skip the evaluator's fixed sleep after launching CARLA, once.

    Only for use with ``install_ready_wait``, which then polls for readiness.
    """
    original = time_module.sleep

    def sleep(duration):
        if duration == seconds:
            time_module.sleep = original
        else:
            original(duration)

    time_module.sleep = sleep


def keep_other_simulators(subprocess_module):
    """Stop the evaluator from killing every CARLA with the same GPU number.

    It does so after a crash, which would end other runs on this machine. Its
    own CARLA is still stopped by its exit handler.
    """
    original = subprocess_module.Popen

    class Popen(original):
        def __init__(self, args, *rest, **options):
            if isinstance(args, str) and args.startswith("ps -ef | grep '-graphicsadapter="):
                args = 'true'
            super().__init__(args, *rest, **options)

    subprocess_module.Popen = Popen


def install_ready_wait(carla_module, report=print, **options):
    """Make the first ``carla.Client(...)`` wait for readiness, then restore the class."""
    original = carla_module.Client

    def first_client(host, port, *args, **kwargs):
        carla_module.Client = original
        try:
            report('[feedback] CARLA ready after a further {:.1f} s'.format(
                wait_until_ready(original, host, port, **options)), flush=True)
        except TimeoutError as exc:
            # Keep the evaluator's own retries as the fallback.
            report('[feedback] {}'.format(exc), flush=True)
        return original(host, port, *args, **kwargs)

    carla_module.Client = first_client

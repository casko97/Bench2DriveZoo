from types import SimpleNamespace

import pytest

from feedback_pipeline.carla_startup import install_ready_wait, wait_until_ready


def fake_client(failures):
    state = {'left': failures, 'timeouts': []}

    class Client:
        def __init__(self, host, port):
            self.address = (host, port)

        def set_timeout(self, seconds):
            state['timeouts'].append(seconds)

        def get_world(self):
            if state['left']:
                state['left'] -= 1
                raise RuntimeError('time-out')
    return Client, state


def fake_time():
    now = [0.]
    def clock():
        now[0] += .1
        return now[0]
    return clock, lambda seconds: now.__setitem__(0, now[0] + seconds)


def test_polls_with_short_timeouts_until_ready():
    client, state = fake_client(3)
    clock, sleep = fake_time()
    assert wait_until_ready(client, 'localhost', 1, clock=clock, sleep=sleep) > 0
    assert state['timeouts'] == [5.] * 4


def test_gives_up_at_deadline():
    client, _ = fake_client(10**6)
    clock, sleep = fake_time()
    with pytest.raises(TimeoutError):
        wait_until_ready(client, 'localhost', 1, deadline_seconds=10, clock=clock, sleep=sleep)


@pytest.mark.parametrize('failures,options', [(1, {}), (10**6, {'deadline_seconds': .01})])
def test_only_first_client_waits_and_class_is_restored(failures, options):
    client, _ = fake_client(failures)
    module, messages = SimpleNamespace(Client=client), []
    install_ready_wait(module, report=lambda text, **_: messages.append(text), **options)
    assert module.Client is not client
    assert isinstance(module.Client('localhost', 7), client)
    assert module.Client is client and len(messages) == 1


def test_fixed_wait_is_skipped_once():
    from feedback_pipeline.carla_startup import skip_fixed_wait
    calls = []
    module = SimpleNamespace(sleep=calls.append)
    skip_fixed_wait(module)
    for duration in (5, 30, 30):
        module.sleep(duration)
    assert calls == [5, 30]


def test_crash_cleanup_spares_other_simulators():
    import subprocess
    from feedback_pipeline.carla_startup import keep_other_simulators
    module = SimpleNamespace(Popen=subprocess.Popen)
    keep_other_simulators(module)
    spared = module.Popen("ps -ef | grep '-graphicsadapter=0' | echo killed", shell=True, stdout=subprocess.PIPE)
    other = module.Popen('echo run', shell=True, stdout=subprocess.PIPE)
    assert spared.communicate()[0] == b'' and other.communicate()[0] == b'run\n'

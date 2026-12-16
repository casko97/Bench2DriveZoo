import sys
import time

import psutil

from feedback_pipeline.stall_guard import STALLED, TIMED_OUT, run_guarded


def test_exit_status_is_passed_through(tmp_path):
    assert run_guarded([sys.executable, '-c', 'raise SystemExit(3)'], tmp_path / 'trace', poll=.05) == 3


def test_growing_trace_is_left_alone(tmp_path):
    code = 'import sys,time\nfor i in range(12):\n open(sys.argv[1],"a").write("x"); time.sleep(.1)'
    trace = tmp_path / 'trace'
    assert run_guarded([sys.executable, '-c', code, str(trace)], trace, stall_seconds=.8, poll=.05) == 0


def test_stalled_run_and_its_detached_child_are_stopped(tmp_path):
    trace, pid = tmp_path / 'trace', tmp_path / 'pid'
    code = ('import subprocess,sys,time\nc=subprocess.Popen(["sleep","60"],start_new_session=True)\n'
            'open(sys.argv[2],"w").write(str(c.pid)); open(sys.argv[1],"w").write("x"); time.sleep(60)')
    began = time.monotonic()
    assert run_guarded([sys.executable, '-c', code, str(trace), str(pid)], trace, stall_seconds=.5, poll=.05) == STALLED
    assert time.monotonic() - began < 20 and not psutil.pid_exists(int(pid.read_text()))


def test_time_limit(tmp_path):
    assert run_guarded(['sleep', '60'], tmp_path / 'trace', poll=.05, max_seconds=.3) == TIMED_OUT


def test_empty_trace_counts_as_starting_up(tmp_path):
    trace = tmp_path / 'trace'
    trace.touch()
    # A slow map load: nothing is written for longer than the stall limit.
    command = [sys.executable, '-c', 'import time; time.sleep(1.5)']
    assert run_guarded(command, trace, start_seconds=20., stall_seconds=.3, poll=.1) == 0
    assert run_guarded(command, trace, start_seconds=.3, stall_seconds=20., poll=.1) == STALLED

"""Run a simulation command and stop it if its trace stops growing.

CARLA occasionally loses a tick, after which the client waits 180 s and the
evaluator can hang in cleanup for ever. Exit status 75 means "stalled, retry".

    python feedback_pipeline/stall_guard.py --watch RUN/determinism_trace.jsonl -- COMMAND...
"""
import argparse
from pathlib import Path
import subprocess
import sys
import time

import psutil

STALLED, TIMED_OUT = 75, 124
# The trace stays empty until the map is loaded, which takes 200 s or more when
# CARLA's files are not cached. After that, only a lost tick stops it; the limit
# is longer than the client's own 180 s timeout.
START_SECONDS, STALL_SECONDS = 600., 200.


def _size(path):
    try:
        return Path(path).stat().st_size
    except OSError:
        return None


def stop_tree(process):
    """Kill only this process and its descendants, including a detached CARLA."""
    try:
        tree = psutil.Process(process.pid).children(recursive=True) + [psutil.Process(process.pid)]
    except psutil.NoSuchProcess:
        return
    for item in tree:
        try:
            item.kill()
        except psutil.NoSuchProcess:
            pass
    process.wait()
    psutil.wait_procs(tree, timeout=20)


def run_guarded(command, watch, env=None, start_seconds=START_SECONDS, stall_seconds=STALL_SECONDS, poll=2.,
                max_seconds=None):
    process = subprocess.Popen(command, env=env)
    began = time.monotonic()
    size, changed = _size(watch), began
    try:
        while True:
            try:
                return process.wait(timeout=poll)
            except subprocess.TimeoutExpired:
                pass
            if max_seconds is not None and time.monotonic() - began > max_seconds:
                print('[stall guard] time limit reached; stopping the run', flush=True)
                return TIMED_OUT
            current = _size(watch)
            if current != size:
                size, changed = current, time.monotonic()
            elif time.monotonic() - changed > (stall_seconds if size else start_seconds):
                print('[stall guard] no progress in {}; stopping the run'.format(watch), flush=True)
                return STALLED
    finally:
        if process.poll() is None:
            stop_tree(process)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--watch', required=True)
    parser.add_argument('--max-seconds', type=float)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    options = parser.parse_args()
    sys.exit(run_guarded([c for i, c in enumerate(options.command) if i or c != '--'], options.watch,
                         max_seconds=options.max_seconds))

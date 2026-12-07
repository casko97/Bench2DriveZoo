import sys

import pytest

from feedback_pipeline.pdm_worker_client import PdmWorkerClient


WORKER = '''
import json, os, sys
fd = int(sys.argv[sys.argv.index('--fd') + 1])
stream = os.fdopen(fd, 'r+b', buffering=0)
def send(obj):
    stream.write((json.dumps(obj) + '\\n').encode()); stream.flush()
send({'status': 'connected', 'episode_id': 42})
initial = json.loads(stream.readline())
if initial.get('stop'): sys.exit(0)
send({'status': 'ready', 'frame': initial['frame'], 'provenance': {'revision': 'test'}})
for line in stream:
    request = json.loads(line)
    if request.get('stop'): break
    result_frame = request['frame'] + (1 if request['imu'][0] == 99 else 0)
    send({'status': 'control', 'frame': result_frame, 'control': {'throttle': 0.25}})
'''


def test_worker_round_trip_and_frame_guard(tmp_path):
    worker = tmp_path / 'worker.py'
    worker.write_text(WORKER)
    client = PdmWorkerClient(sys.executable, worker, port=1, tm_port=2, episode_id=42,
                             log_path=tmp_path / 'worker.log')
    process = client.process
    try:
        client.initialize(ego_id=3, actor_ids=[3, 4], route=tmp_path / 'route', frame=5)
        assert client.provenance == {'revision': 'test'}
        assert client.step(5, 1.0, [0] * 7) == {'throttle': 0.25}
        with pytest.raises(RuntimeError, match='frame differs'):
            client.step(6, 1.05, [99] * 7)
    finally:
        client.close()
    assert process.poll() == 0


def test_worker_can_stop_before_policy_initialization(tmp_path):
    worker = tmp_path / 'worker.py'
    worker.write_text(WORKER)
    client = PdmWorkerClient(sys.executable, worker, port=1, tm_port=2, episode_id=42,
                             log_path=tmp_path / 'worker.log')
    process = client.process
    client.close()
    assert process.poll() == 0


def test_worker_rejects_wrong_episode(tmp_path):
    worker = tmp_path / 'worker.py'
    worker.write_text(WORKER)
    with pytest.raises(RuntimeError, match='wrong episode'):
        PdmWorkerClient(sys.executable, worker, port=1, tm_port=2, episode_id=99,
                        log_path=tmp_path / 'worker.log')
